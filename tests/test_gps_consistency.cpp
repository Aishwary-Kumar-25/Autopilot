/**
 * SITL: GPS consistency checking and GPS altitude as the baro backup.
 *
 *  1. Spoofing: in a hover the GPS velocity suddenly shifts by 3 m/s and the fix by
 *     36 m. GPS velocity aids the tilt estimate, and before the consistency check
 *     this pulled roll/pitch off by 10-15 deg (scenario quad_gps_spoof). Now the
 *     jump is rejected (the IMU didn't feel it) and counted as a GPS glitch.
 *  2. No false alarms while flying hard: full-stick roll/pitch bangs, 1 Hz and
 *     5 Hz receivers, a landing while drifting.
 *  4. Slow spoofing: the GPS solution is dragged away at 0.7 m/s^2, gently enough to
 *     pass the per-fix gates. Its fake acceleration tilts the GPS-aided attitude; the
 *     rotor-drag model (no GPS in it) sees the tilt error and the GPS is ignored until
 *     landing (scenario quad_gps_drag). A 6 m/s gust must not look like spoofing.
 *  3. Baro failure in ALT_HOLD: GPS altitude (offset learned while the baro worked)
 *     becomes the height reference, so the quad keeps holding altitude instead of
 *     drifting open loop (scenario quad_baro_failure).
 */
#include "tests/sitl_rig.hpp"
#include "tests/test_common.hpp"
#include <cstdio>

using namespace autopilot;
using namespace autopilot::sitl;

static void climb_and_hold(Rig& r) {
    r.uav->set_mode(vehicles::UAVFlightMode::ALT_HOLD);
    r.run(1.0);
    std::string err;
    CHECK(r.vm->arm(err));
    r.rc[3] = 0.8f;
    r.run(2.5);
    r.rc[3] = 0.5f;
    r.run(6.0);
}

int main() {
    std::printf("== GPS consistency and GPS altitude backup ==\n");
    {
        Rig r(true);
        climb_and_hold(r);
        auto* f = r.vm->get_fusion();
        CHECK(f->gps_glitches() == 0);
        r.gps->vel_offset = sim::V3(3.0, 1.0, 0.0);
        r.gps->pos_offset = sim::V3(30.0, -20.0, 0.0);
        double worst = 0.0;
        bool seen = false;
        for (int i = 0; i < 2000; ++i) {          // 8 s
            r.step();
            worst = std::fmax(worst, r.est_err_deg());
            seen = seen || f->gps_rejected();
        }
        std::printf("  spoof (3 m/s, 36 m): rejected %d, glitches %u, worst tilt error %.2f deg\n", seen,
                    f->gps_glitches(), worst);
        CHECK(seen);
        CHECK(f->gps_glitches() >= 1);
        CHECK(worst < 4.0);
        CHECK(r.vm->is_armed());
    }
    {
        const uint32_t periods[] = {100, 200, 1000};
        for (uint32_t p : periods) {
            Rig r(true);
            r.gps->period_ms = p;
            climb_and_hold(r);
            // Bang the sticks: hard sideways accelerations the GPS sees and the IMU feels.
            const float seq[][2] = {{1, 0}, {-1, 0}, {0, 1}, {0, -1}, {0.7f, 0.7f}, {-0.7f, -0.7f}, {0, 0}};
            for (int k = 0; k < 3; ++k) {
                for (const auto& s : seq) {
                    r.rc[0] = s[0];
                    r.rc[1] = s[1];
                    r.run(0.6);
                }
            }
            r.rc[0] = r.rc[1] = 0.0f;
            r.rc[0] = 0.4f;                       // drift sideways, then land while drifting
            r.run(1.5);
            r.rc[3] = 0.1f;
            r.run(8.0);
            const auto g = r.vm->get_fusion()->gps_glitches();
            std::printf("  hard flying + drifting landing, %u ms GPS: glitches %u (on ground %d)\n", p, g, r.quad.on_ground);
            CHECK(g == 0);
            CHECK(!r.vm->get_latest_state().gps_spoof_suspected);
        }
    }
    {
        Rig r(true);
        r.quad.wind = sim::V3(1.0, 0.0, 0.0);
        climb_and_hold(r);
        r.run(4.0);
        CHECK(!r.vm->get_latest_state().gps_spoof_suspected);
        r.gps->drag_accel = sim::V3(0.7, 0.3, 0.0);
        r.gps->drag_max_speed = 15.0;
        double worst = 0.0, caught = -1.0;
        for (int i = 0; i < 250 * 20; ++i) {      // 20 s
            r.step();
            if (caught < 0 && r.vm->get_latest_state().gps_spoof_suspected) caught = i / 250.0;
            if (caught >= 0 && i / 250.0 > caught + 2.0) worst = std::fmax(worst, r.est_err_deg());
        }
        const auto& st = r.vm->get_latest_state();
        std::printf("  slow spoof (0.76 m/s^2): caught after %.1f s, tilt error afterwards %.2f deg, still ignored %d\n",
                    caught, worst, st.gps_spoof_suspected);
        CHECK(caught > 0.0 && caught < 8.0);
        CHECK(worst < 2.0);
        CHECK(st.gps_spoof_suspected && st.gps_rejected);
        CHECK(r.vm->is_armed());
    }
    {
        const double gusts[][2] = {{6, 0}, {-4, 4}, {0, -6}};
        for (const auto& gu : gusts) {
            Rig r(true);
            climb_and_hold(r);
            r.run(4.0);
            r.quad.wind = sim::V3(gu[0], gu[1], 0.0);
            r.run(5.0);
            r.quad.wind = sim::V3(0, 0, 0);
            r.run(8.0);
            const auto& st = r.vm->get_latest_state();
            std::printf("  gust %.0f/%.0f m/s: spoof alarm %d, glitches %u\n", gu[0], gu[1], st.gps_spoof_suspected,
                        r.vm->get_fusion()->gps_glitches());
            CHECK(!st.gps_spoof_suspected);
            CHECK(r.vm->get_fusion()->gps_glitches() == 0);
        }
    }
    {
        Rig r(true);
        climb_and_hold(r);
        r.run(10.0);                              // let the GPS altitude offset settle
        const double alt0 = r.quad.altitude();
        r.baro->set_fault(sim::Fault::DROPOUT);
        double lo = 1e9, hi = -1e9;
        for (int i = 0; i < 250 * 30; ++i) {      // 30 s
            r.step();
            lo = std::fmin(lo, r.quad.altitude());
            hi = std::fmax(hi, r.quad.altitude());
        }
        const auto& st = r.vm->get_latest_state();
        std::printf("  baro dead for 30 s in ALT_HOLD: alt %.2f m -> %.2f..%.2f m, source %d, valid %d\n", alt0, lo, hi,
                    st.alt_source, st.altitude_valid);
        CHECK(st.altitude_valid);
        CHECK(st.alt_source == 1);
        CHECK(lo > alt0 - 2.0);
        CHECK(hi < alt0 + 2.0);
        CHECK(!r.quad.on_ground);
    }
    {
        // Baro dead, then the GPS altitude jumps 3 m (multipath, a new satellite set).
        // GPS vertical velocity does not jump, so the height estimate must only drift
        // slowly towards the new GPS altitude instead of dragging the quad down with it.
        Rig r(true);
        climb_and_hold(r);
        r.run(10.0);
        r.baro->set_fault(sim::Fault::DROPOUT);
        r.run(3.0);
        const double alt0 = r.quad.altitude();
        r.gps->pos_offset = sim::V3(0, 0, -3.0);   // NED: GPS now reads 3 m higher
        double lo = 1e9;
        for (int i = 0; i < 250 * 5; ++i) {       // 5 s
            r.step();
            lo = std::fmin(lo, r.quad.altitude());
        }
        const auto& st = r.vm->get_latest_state();
        std::printf("  baro dead, GPS altitude jumps +3 m: alt %.2f m -> low %.2f m after 5 s, source %d\n", alt0, lo,
                    st.alt_source);
        CHECK(st.alt_source == 1);
        CHECK(lo > alt0 - 1.2);
    }
    {
        // Baro and GPS both lost: no height reference left, the open-loop fallback.
        Rig r(true);
        climb_and_hold(r);
        r.baro->set_fault(sim::Fault::DROPOUT);
        r.gps->set_fault(sim::Fault::DROPOUT);
        r.run(3.0);
        const auto& st = r.vm->get_latest_state();
        std::printf("  baro and GPS lost: altitude valid %d, source %d\n", st.altitude_valid, st.alt_source);
        CHECK(!st.altitude_valid);
    }
    return test::finish("test_gps_consistency");
}
