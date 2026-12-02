/**
 * In-flight adaptive gain tuning (control/gain_adapter.hpp, UAVVehicle ATUNE_*).
 *
 * Part 1, the adapter on its own against a known plant  y' = b u  (with motor lag):
 *   identification and scaling, bounds, no learning without excitation, bad input,
 *   learn=false freezes, lock / cap, the oscillation detector (rings vs one-off steps).
 * Part 2, closed loop on the SITL quad (tests/sitl_rig.hpp):
 *   - tuning off: gains exactly the saved ones
 *   - gains 3x too hot + 16 ms latency: oscillates without tuning, settles with it,
 *     saved gains untouched
 *   - gains 1/3 of needed: raised; payload (inertia x1.6): raised in proportion
 *   - each arm starts from the saved gains again
 *   - gains raised into an oscillation -> fallback to the saved gains
 *   - motor failure on a hexa -> fallback to the saved gains, still flying; and a
 *     sweep: hexa / octa motor failures right as the pilot releases a manoeuvre
 *     are survived at least as often with tuning on as with it off
 *   - parameters: ATUNE_ENABLE, ATUNE_SAVE (only disarmed, writes saved x scale, one-shot)
 */
#include "comms/vehicle_params.hpp"
#include "control/gain_adapter.hpp"
#include "tests/sitl_rig.hpp"
#include "tests/test_common.hpp"
#include <cmath>
#include <cstdio>
#include <limits>
#include <random>

using namespace autopilot;
using namespace autopilot::sitl;
using vehicles::UAVPid;
using TuneState = vehicles::UAVVehicle::TuneState;

namespace {

// ------------------------------------------------------------ part 1: synthetic plant

struct Plant {
    double b, tau = 0.03, w = 0.0, act = 0.0;
    void step(double u, double dt) {
        act += (u - act) * dt / (tau + dt);
        w += b * act * dt;
    }
};

/**
 * P + D rate loop with the adapter's scale on a plant of effectiveness b_true,
 * setpoint steps every 0.5 s (excite = false: setpoint 0, only sensor noise).
 */
control::GainAdapter run_loop(double b_true, float kp_saved, float target_bw, double seconds, bool excite = true,
                              unsigned seed = 1) {
    control::GainAdapter::Config cfg;
    cfg.target_bw = target_bw;
    control::GainAdapter a;
    a.configure(cfg, kp_saved);
    Plant p{b_true};
    std::mt19937 rng(seed);
    std::normal_distribution<double> noise(0.0, 0.004);
    const double dt = 0.004;
    double u = 0.0, sp = 0.0;
    for (int k = 0; k * dt < seconds; ++k) {
        if (excite && k % 125 == 0) sp = (k / 125) % 2 ? -0.8 : 0.8;
        const double y = p.w + noise(rng);
        a.update(static_cast<float>(u), static_cast<float>(y), static_cast<float>(sp), static_cast<float>(dt), true);
        u = std::clamp(kp_saved * a.scale() * (sp - y), -0.5, 0.5);
        p.step(u, dt);
    }
    return a;
}

void test_adapter_unit() {
    std::printf("-- GainAdapter against a known plant\n");
    const float kp = 0.15f, bw = 28.0f;   // nominal b = 186.7
    {
        // Twice the effectiveness the saved gains expect -> half the gains; half -> double.
        auto hi = run_loop(373.3, kp, bw, 15.0);
        auto lo = run_loop(93.3, kp, bw, 15.0);
        std::printf("  b 2x nominal: b_hat %.0f scale %.2f | b 0.5x: b_hat %.0f scale %.2f\n", hi.effectiveness(),
                    hi.scale(), lo.effectiveness(), lo.scale());
        CHECK_NEAR(hi.scale(), 0.5, 0.06);
        CHECK_NEAR(lo.scale(), 2.0, 0.2);
        CHECK_NEAR(hi.effectiveness(), 373.3, 40.0);
        CHECK(hi.converged() && lo.converged());
    }
    {
        // Way outside what is plausible (10x): ignored, stays on the saved gains.
        auto a = run_loop(1867.0, kp, bw, 10.0);
        std::printf("  b 10x nominal (implausible): scale %.2f converged %d\n", a.scale(), a.converged());
        CHECK_NEAR(a.scale(), 1.0, 1e-3);
        CHECK(!a.converged());
        // 6x: real but beyond the bounds -> clamped at min_scale (0.25).
        auto b = run_loop(1120.0, kp, bw, 15.0);
        CHECK_NEAR(b.scale(), 0.25, 1e-3);
        // Gains far too low for the plant: raised, but never past max_scale (4).
        auto c = run_loop(186.7, 0.02f, bw, 20.0);
        std::printf("  saved kp 0.02 (needs ~0.15): scale %.2f\n", c.scale());
        CHECK(c.scale() <= 4.0f + 1e-4f);
        CHECK(c.scale() > 3.5f);
    }
    {
        // Hover with nothing happening: noise only -> nothing learned, saved gains.
        auto a = run_loop(373.3, kp, bw, 20.0, false);
        std::printf("  no excitation: scale %.3f converged %d\n", a.scale(), a.converged());
        CHECK_NEAR(a.scale(), 1.0, 1e-3);
        CHECK(!a.converged());
    }
    {
        // Slew limit: after 1 s the scale has moved at most ~60 %/s from 1.
        control::GainAdapter::Config cfg;
        cfg.target_bw = bw;
        cfg.slew_per_s = 0.6f;
        control::GainAdapter a;
        a.configure(cfg, kp);
        Plant p{93.3};
        double u = 0, sp = 0;
        float max_step = 0.0f, prev = 1.0f;
        for (int k = 0; k < 2500; ++k) {
            if (k % 125 == 0) sp = (k / 125) % 2 ? -0.8 : 0.8;
            a.update(float(u), float(p.w), float(sp), 0.004f, true);
            max_step = std::max(max_step, std::fabs(a.scale() - prev));
            prev = a.scale();
            u = std::clamp(kp * a.scale() * (sp - p.w), -0.5, 0.5);
            p.step(u, 0.004);
        }
        CHECK(max_step <= 0.6f * 0.004f * 4.0f + 1e-6f);
    }
    {
        // NaN / inf input is skipped; learn=false freezes the scale.
        control::GainAdapter::Config cfg;
        cfg.target_bw = bw;
        control::GainAdapter a;
        a.configure(cfg, kp);
        const float nan = std::numeric_limits<float>::quiet_NaN();
        for (int k = 0; k < 1000; ++k) a.update(nan, 1.0f, 0.0f, 0.004f, true);
        for (int k = 0; k < 1000; ++k) a.update(0.1f, std::numeric_limits<float>::infinity(), 0.0f, 0.004f, true);
        CHECK(std::isfinite(a.scale()) && std::isfinite(a.effectiveness()));
        CHECK_NEAR(a.scale(), 1.0, 1e-6);
        Plant p{93.3};
        double u = 0, sp = 0;
        for (int k = 0; k < 2500; ++k) {
            if (k % 125 == 0) sp = (k / 125) % 2 ? -0.8 : 0.8;
            a.update(float(u), float(p.w), float(sp), 0.004f, false);
            u = std::clamp(kp * (sp - p.w), -0.5, 0.5);
            p.step(u, 0.004);
        }
        CHECK_NEAR(a.scale(), 1.0, 1e-6);
        CHECK(!a.converged());
    }
    {
        // cap_scale / lock_to_saved / reset
        auto a = run_loop(93.3, kp, bw, 15.0);
        CHECK(a.scale() > 1.5f);
        a.cap_scale(0.6f * a.scale());
        const float capped = a.scale();
        CHECK(capped < 1.3f);
        a.update(0.0f, 0.0f, 0.0f, 0.004f, true);
        CHECK(a.scale() <= capped + 1e-6f);
        a.lock_to_saved();
        CHECK(a.locked());
        CHECK_NEAR(a.scale(), 1.0, 1e-6);
        for (int k = 0; k < 500; ++k) a.update(0.3f * float(k % 2), 0.0f, 0.0f, 0.004f, true);
        CHECK_NEAR(a.scale(), 1.0, 1e-6);
        a.reset();
        CHECK(!a.locked() && !a.converged());
        CHECK_NEAR(a.effectiveness(), a.nominal_effectiveness(), 1e-3);
    }
    {
        // Oscillation detector: an 8 Hz ring is an event (once); a stick step
        // and sensor noise are not.
        control::GainAdapter::Config cfg;
        cfg.target_bw = bw;
        control::GainAdapter a;
        a.configure(cfg, kp);
        int events = 0;
        double first_t = -1;
        for (int k = 0; k < 1000; ++k) {
            const double t = k * 0.004;
            const float y = 0.4f * float(std::sin(2.0 * M_PI * 8.0 * t));
            a.update(0.0f, y, 0.0f, 0.004f, true);
            if (a.take_oscillation_event()) { ++events; if (first_t < 0) first_t = t; }
        }
        std::printf("  8 Hz ring 0.4 rad/s: %d event(s), first at %.2f s (rms %.2f)\n", events, first_t,
                    a.oscillation_rms());
        CHECK(events == 1);
        CHECK(first_t > 0.8 && first_t < 2.0);

        control::GainAdapter b;
        b.configure(cfg, kp);
        Plant p{186.7};
        std::mt19937 rng(3);
        std::normal_distribution<double> noise(0.0, 0.004);
        double u = 0, sp = 0;
        int false_events = 0;
        for (int k = 0; k < 5000; ++k) {
            if (k % 250 == 0) sp = (k / 250) % 2 ? -1.5 : 1.5;   // big rate steps every second
            const double y = p.w + noise(rng);
            b.update(float(u), float(y), float(sp), 0.004f, true);
            if (b.take_oscillation_event()) ++false_events;
            u = std::clamp(0.15 * (sp - y), -0.5, 0.5);
            p.step(u, 0.004);
        }
        CHECK(false_events == 0);
    }
}

// ------------------------------------------------------------ part 2: SITL

void set_rate_gains(Rig& r, float k) {
    for (auto p : {UAVPid::ROLL_RATE, UAVPid::PITCH_RATE, UAVPid::YAW_RATE}) {
        const auto c = r.uav->pid(p).config();
        r.uav->pid(p).set_gains(c.kp * k, c.ki * k, c.kd * k);
    }
}

void takeoff(Rig& r) {
    r.uav->set_mode(vehicles::UAVFlightMode::ALT_HOLD);
    r.run(1.0);
    std::string err;
    CHECK(r.vm->arm(err));
    r.rc[3] = 0.8f;
    r.run(2.5);
    r.rc[3] = 0.5f;
    r.run(3.0);
}

/** Stick doublets on roll / pitch / yaw (the excitation a pilot or a mission gives). */
void manoeuvre(Rig& r, int reps) {
    for (int rep = 0; rep < reps; ++rep) {
        for (int k = 0; k < 4; ++k) {
            r.rc[0] = k % 2 ? -0.3f : 0.3f;
            r.rc[1] = k % 2 ? 0.2f : -0.2f;
            r.rc[2] = k % 2 ? 0.3f : -0.3f;
            r.run(1.0);
        }
    }
    r.rc[0] = r.rc[1] = r.rc[2] = 0.0f;
}

/** Largest true roll / pitch rate over the next `seconds` of hover (rad/s). */
double hover_rate(Rig& r, double seconds) {
    double m = 0;
    const double end = r.t + seconds;
    while (r.t < end) {
        r.step();
        m = std::max({m, std::fabs(r.quad.omega.x), std::fabs(r.quad.omega.y)});
    }
    return m;
}

void test_off_is_untouched() {
    std::printf("-- tuning off: the saved gains, exactly\n");
    Rig r;
    CHECK(!r.uav->adaptive_tuning());
    takeoff(r);
    manoeuvre(r, 2);
    CHECK(r.uav->tune_state() == TuneState::OFF);
    for (auto p : {UAVPid::ROLL_RATE, UAVPid::PITCH_RATE, UAVPid::YAW_RATE, UAVPid::CLIMB_RATE}) {
        CHECK(r.uav->pid(p).gain_scale() == 1.0f);
    }
}

void test_hot_gains() {
    std::printf("-- rate gains 3x too hot, 16 ms latency\n");
    double osc[2];
    for (int tune = 0; tune < 2; ++tune) {
        Rig r;
        r.quad.latency = 0.016;
        set_rate_gains(r, 3.0f);
        r.uav->set_adaptive_tuning(tune == 1);
        takeoff(r);
        manoeuvre(r, 2);
        r.run(3.0);
        osc[tune] = hover_rate(r, 3.0);
        std::printf("  tuning %s: hover max rate %.3f rad/s, alt %.1f m, scale roll %.2f pitch %.2f yaw %.2f, state %d\n",
                    tune ? "on " : "off", osc[tune], r.quad.altitude(), r.uav->tune_scale(UAVPid::ROLL_RATE),
                    r.uav->tune_scale(UAVPid::PITCH_RATE), r.uav->tune_scale(UAVPid::YAW_RATE),
                    static_cast<int>(r.uav->tune_state()));
        if (tune) {
            CHECK(r.uav->tune_scale(UAVPid::ROLL_RATE) < 0.5f);
            CHECK(r.uav->tune_scale(UAVPid::PITCH_RATE) < 0.5f);
            CHECK(r.uav->tune_scale(UAVPid::YAW_RATE) < 0.5f);   // ... but it can come down
            CHECK(r.uav->tune_state() == TuneState::TUNED);
            CHECK(r.quad.altitude() > 1.0 && r.quad.altitude() < 5.0);
            // The saved gains are what they were: only the run-time scale changed.
            CHECK_NEAR(r.uav->pid(UAVPid::ROLL_RATE).config().kp, 0.45, 1e-6);
        }
    }
    CHECK(osc[0] > 0.2);    // rings without tuning
    CHECK(osc[1] < 0.05);   // settled with it
}

void test_soft_and_payload() {
    std::printf("-- soft gains and a payload\n");
    {
        Rig r;
        set_rate_gains(r, 0.3f);
        r.uav->set_adaptive_tuning(true);
        takeoff(r);
        manoeuvre(r, 3);
        std::printf("  gains 0.3x: scale roll %.2f pitch %.2f yaw %.2f (needs ~3.3)\n",
                    r.uav->tune_scale(UAVPid::ROLL_RATE), r.uav->tune_scale(UAVPid::PITCH_RATE),
                    r.uav->tune_scale(UAVPid::YAW_RATE));
        CHECK_NEAR(r.uav->tune_scale(UAVPid::ROLL_RATE), 3.33, 0.5);
        CHECK_NEAR(r.uav->tune_scale(UAVPid::PITCH_RATE), 3.33, 0.5);
        CHECK(r.uav->tune_scale(UAVPid::YAW_RATE) == 1.0f);   // yaw is never raised
    }
    {
        Rig r;
        r.uav->set_adaptive_tuning(true);
        takeoff(r);
        manoeuvre(r, 1);
        const float before = r.uav->tune_scale(UAVPid::ROLL_RATE);
        r.quad.mass = 1.7;
        r.quad.inertia_scale = 1.6;
        manoeuvre(r, 3);
        r.run(5.0);
        const float after = r.uav->tune_scale(UAVPid::ROLL_RATE);
        std::printf("  payload (1.7 kg, inertia x1.6): roll scale %.2f -> %.2f, pitch %.2f, climb %.2f, hover %.2f\n",
                    before, after, r.uav->tune_scale(UAVPid::PITCH_RATE), r.uav->tune_scale(UAVPid::CLIMB_RATE),
                    r.uav->get_hover_throttle());
        CHECK_NEAR(before, 1.0, 0.15);
        CHECK_NEAR(after, 1.6, 0.25);
        CHECK_NEAR(r.uav->tune_scale(UAVPid::PITCH_RATE), 1.6, 0.25);
        CHECK(r.uav->tune_scale(UAVPid::YAW_RATE) <= 1.0f);
        // Climb loop: x hover ratio (0.70 / 0.49)
        CHECK_NEAR(r.uav->tune_scale(UAVPid::CLIMB_RATE), r.uav->get_hover_throttle() / 0.49, 0.15);
        CHECK(r.quad.altitude() > 1.0);

        // Land, disarm, arm again: the next flight starts from the saved gains.
        r.vm->disarm();
        CHECK(r.uav->learned_gains_available());
        r.run(4.0);   // unpowered: drops back onto the ground
        CHECK(r.quad.on_ground);
        std::string err;
        CHECK(r.vm->arm(err));
        CHECK(r.uav->tune_scale(UAVPid::ROLL_RATE) == 1.0f);
        CHECK(r.uav->tune_state() == TuneState::LEARNING);
    }
}

void test_fallbacks() {
    std::printf("-- fallback to the saved gains\n");
    {
        // Raised gains that start to ring (target bandwidth set far too high for an
        // airframe with latency): back to the saved gains, for the rest of the flight.
        Rig r;
        r.quad.latency = 0.016;
        auto c = r.uav->tune_config();
        c.rp_bw = 100.0f;
        r.uav->set_tune_config(c);
        r.uav->set_adaptive_tuning(true);
        takeoff(r);
        manoeuvre(r, 4);
        r.run(3.0);
        const double osc = hover_rate(r, 3.0);
        std::printf("  over-ambitious target: state %d, roll scale %.2f, hover max rate %.3f\n",
                    static_cast<int>(r.uav->tune_state()), r.uav->tune_scale(UAVPid::ROLL_RATE), osc);
        CHECK(r.uav->tune_state() == TuneState::FALLBACK);
        CHECK(r.uav->tune_scale(UAVPid::ROLL_RATE) == 1.0f);
        CHECK(r.uav->tune_scale(UAVPid::PITCH_RATE) == 1.0f);
        CHECK(osc < 0.05);
        CHECK(!r.uav->learned_gains_available());
    }
    {
        // A motor dies on a hexa: the airframe changed under the tuner.
        Rig r(false, 6);
        r.uav->set_adaptive_tuning(true);
        takeoff(r);
        manoeuvre(r, 2);
        CHECK(r.uav->tune_state() == TuneState::TUNED);
        r.run(2.0);
        r.fail_motor(2);
        r.run(3.0);
        std::printf("  hexa motor 3 dead: failed motor %d, state %d, alt %.1f m\n", r.uav->last_failed_motor() + 1,
                    static_cast<int>(r.uav->tune_state()), r.quad.altitude());
        CHECK(r.uav->last_failed_motor() == 2);
        CHECK(r.uav->tune_state() == TuneState::FALLBACK);
        CHECK(r.uav->tune_scale(UAVPid::ROLL_RATE) == 1.0f);
        CHECK(r.quad.altitude() > 1.0);
    }
}

/**
 * Motor failure right as the pilot lets go of a roll / pitch / yaw manoeuvre (the
 * hardest moment for the failure detector): with tuning on, at least as many
 * flights end with the right motor found and no hard touchdown as with it off.
 * (Raising the yaw gain made this worse, which is why yaw is never raised.)
 */
void test_failure_sweep() {
    std::printf("-- hexa: motor failure as the sticks are released, tuning off vs on\n");
    int correct[2] = {0, 0}, crashes[2] = {0, 0}, n = 0;
    for (int tune = 0; tune < 2; ++tune) {
        n = 0;
        for (int m = 0; m < 6; ++m) {
            for (int off = 0; off < 4; ++off) {
                Rig r(false, 6);
                r.uav->set_adaptive_tuning(tune == 1);
                takeoff(r);
                for (int rep = 0; rep < 2; ++rep) {
                    for (int k = 0; k < 4; ++k) {
                        r.rc[0] = k % 2 ? -0.3f : 0.3f;
                        r.rc[1] = k % 2 ? 0.2f : -0.2f;
                        r.rc[2] = k % 2 ? 0.3f : -0.3f;
                        r.run(1.0);
                    }
                }
                r.run(off * 0.26);
                r.fail_motor(m);
                r.rc[0] = r.rc[1] = r.rc[2] = 0.0f;
                r.run(4.0);
                ++n;
                if (r.uav->last_failed_motor() == m) ++correct[tune];
                if (r.quad.max_touchdown_speed > 2.0) ++crashes[tune];
            }
        }
    }
    std::printf("  off: right motor %d/%d, hard touchdowns %d | on: right motor %d/%d, hard touchdowns %d\n",
                correct[0], n, crashes[0], correct[1], n, crashes[1]);
    CHECK(correct[1] >= correct[0] - 1);
    CHECK(crashes[1] <= crashes[0]);
}

void test_params() {
    std::printf("-- parameters: ATUNE_ENABLE / ATUNE_SAVE\n");
    Rig r;
    comms::ParamStore ps;
    comms::register_vehicle_params(ps, *r.vm);
    using SR = comms::ParamStore::SetResult;
    CHECK(ps.find("ATUNE_ENABLE") >= 0 && ps.value(ps.find("ATUNE_ENABLE")) == 0.0f);
    CHECK(ps.set("MC_ROLLRATE_P", 0.05f) == SR::OK);
    CHECK(ps.set("MC_PITCHRATE_P", 0.05f) == SR::OK);
    CHECK(ps.set("ATUNE_ENABLE", 1.0f) == SR::OK);
    CHECK(r.uav->adaptive_tuning());
    takeoff(r);
    CHECK(ps.set("ATUNE_RP_BW", 30.0f) == SR::REJECTED);   // not while armed
    manoeuvre(r, 3);
    CHECK(ps.set("ATUNE_SAVE", 1.0f) == SR::REJECTED);     // not while armed
    const float s = r.uav->tune_scale(UAVPid::ROLL_RATE);
    r.vm->disarm();
    CHECK(ps.set("ATUNE_SAVE", 1.0f) == SR::OK);
    comms::sync_learned_params(ps, *r.vm);
    const float p = ps.value(ps.find("MC_ROLLRATE_P"));
    std::printf("  roll rate P 0.050 x %.2f learned -> saved %.3f\n", s, p);
    CHECK_NEAR(p, 0.05f * s, 1e-4);
    CHECK(p > 0.12f && p < 0.2f);
    CHECK_NEAR(r.uav->pid(UAVPid::ROLL_RATE).config().kp, p, 1e-6);
    CHECK(ps.value(ps.find("ATUNE_SAVE")) == 0.0f);   // one-shot
    CHECK(!r.uav->learned_gains_available());
    CHECK(r.uav->tune_scale(UAVPid::ROLL_RATE) == 1.0f);
    // Saving again: nothing new learned, nothing changes.
    CHECK(ps.set("ATUNE_SAVE", 1.0f) == SR::OK);
    comms::sync_learned_params(ps, *r.vm);
    CHECK_NEAR(ps.value(ps.find("MC_ROLLRATE_P")), p, 1e-6);
    CHECK(ps.set("ATUNE_ENABLE", 0.0f) == SR::OK);
    CHECK(!r.uav->adaptive_tuning());
}

} // namespace

int main() {
    std::printf("== adaptive gain tuning ==\n");
    test_adapter_unit();
    test_off_is_untouched();
    test_hot_gains();
    test_soft_and_payload();
    test_fallbacks();
    test_failure_sweep();
    test_params();
    return test::finish("test_adaptive_tuning");
}
