/**
 * Predictive failsafe (control/predictive_failsafe.hpp):
 *   - the trip-home time model
 *   - energy to get home vs energy left (capacity + current), debounce, latch, reset
 *   - the voltage-trend fallback, with load steps that must NOT trip it
 *   - the GPS trend: a steady fix never trips it, a fading one does (only away from
 *     home, only when the vehicle would fly home)
 *   - Failsafe integration: the predicted reasons give a committed LAND
 *   - closed loop in SITL: a quad on a long leg turns home on its own when the
 *     battery only just covers the trip, and when the GPS fades
 */
#include "control/failsafe.hpp"
#include "control/predictive_failsafe.hpp"
#include "nav/geo.hpp"
#include "nav/mission.hpp"
#include "sitl_rig.hpp"
#include "test_common.hpp"
#include <cmath>
#include <cstdio>
#include <vector>

using namespace autopilot;
using control::PredictInputs;
using control::PredictiveFailsafe;

namespace {

PredictInputs flying_at(float dist_m, float height_m = 10.0f) {
    PredictInputs in;
    in.dt = 0.01f;
    in.flying = true;
    in.ret.can_return = true;
    in.ret.home_valid = true;
    in.ret.position_valid = true;
    in.ret.dist_home_m = dist_m;
    in.ret.height_m = height_m;
    in.gps.present = true;
    in.gps.has_fix = true;
    in.gps.satellites = 14;
    in.gps.hdop = 0.8f;
    return in;
}

void test_time_model() {
    std::printf("-- trip-home time model\n");
    control::ReturnProfile r = flying_at(100.0f).ret;
    // climb 10->15 m at 2 m/s (2.5 s) + 100 m at 5 m/s (20 s) + 2 x 2 s braking + 3 s settle
    // + descent 15 m: 10 m at 1.5 (6.7 s) + 5 m at 0.6 (8.3 s) + 3 s touchdown
    CHECK_NEAR(PredictiveFailsafe::time_to_home(r), 2.5 + 20 + 4 + 3 + 6.667 + 8.333 + 3, 0.05);
    r.dist_home_m = 2.0f;   // inside the home radius: just land
    CHECK_NEAR(PredictiveFailsafe::time_to_home(r), 3.333 + 8.333 + 3, 0.05);
    r = flying_at(100.0f).ret;
    r.can_return = false;   // lands here: brake + descend from 10 m
    CHECK_NEAR(PredictiveFailsafe::time_to_home(r), 2 + 3.333 + 8.333 + 3, 0.05);
    r = flying_at(100.0f).ret;
    r.position_valid = false;   // can't navigate: lands here too
    CHECK_NEAR(PredictiveFailsafe::time_to_home(r), 2 + 3.333 + 8.333 + 3, 0.05);
    r = flying_at(50.0f).ret;
    r.ground_vehicle = true;
    r.return_speed_m_s = 2.0f;
    CHECK_NEAR(PredictiveFailsafe::time_to_home(r), 25 + 2 * 0.8, 0.05);
}

void test_energy() {
    std::printf("-- energy to get home vs energy left\n");
    PredictiveFailsafe::Config c;
    c.capacity_mah = 5000.0f;
    c.reserve_pct = 15.0f;
    c.margin = 1.2f;
    PredictiveFailsafe pf(c);
    // 14 A, 100 m out: ~47.5 s home -> ~185 mAh, x1.2 = 222. Left = 4250 - consumed.
    PredictInputs in = flying_at(100.0f);
    in.battery = {15.5f, 14.0f, 3000.0f};
    uint32_t t = 0;
    for (int i = 0; i < 500; ++i, t += 10) { in.now_ms = t; pf.update(in); }
    CHECK(pf.reasons() == 0);
    CHECK_NEAR(pf.status().mah_needed, 14.0 * PredictiveFailsafe::time_to_home(in.ret) / 3.6, 1.0);
    CHECK_NEAR(pf.status().mah_left, 1250.0, 0.1);
    CHECK(!pf.take_warning());

    // Short spike in the shortfall (shorter than the 2 s debounce): nothing.
    in.battery.consumed_mah = 4100.0f;   // left 150 < 222
    for (int i = 0; i < 150; ++i, t += 10) { in.now_ms = t; pf.update(in); }
    CHECK(pf.reasons() == 0);
    CHECK(pf.take_warning());            // but the "head home soon" warning is out
    in.battery.consumed_mah = 3000.0f;
    for (int i = 0; i < 50; ++i, t += 10) { in.now_ms = t; pf.update(in); }
    CHECK(pf.reasons() == 0);

    // Sustained: latches FS_ENERGY after 2 s.
    in.battery.consumed_mah = 4100.0f;
    for (int i = 0; i < 190; ++i, t += 10) { in.now_ms = t; pf.update(in); }
    CHECK(pf.reasons() == 0);
    for (int i = 0; i < 20; ++i, t += 10) { in.now_ms = t; pf.update(in); }
    CHECK(pf.reasons() == control::FS_ENERGY);
    // Latched: getting closer to home does not clear it.
    in.ret.dist_home_m = 5.5f;
    in.now_ms = t += 10;
    CHECK(pf.update(in) == control::FS_ENERGY);
    pf.reset();
    CHECK(pf.reasons() == 0);
    CHECK_NEAR(pf.config().capacity_mah, 5000.0, 0.0);   // reset keeps the settings

    // A spike in current (a climb) is averaged out: 30 A for 1 s barely moves the 10 s average.
    pf.reset();
    in = flying_at(100.0f);
    in.battery = {15.5f, 14.0f, 3950.0f};   // left 300 vs ~222 needed
    for (int i = 0; i < 500; ++i, t += 10) { in.now_ms = t; pf.update(in); }
    in.battery.current_a = 30.0f;
    for (int i = 0; i < 100; ++i, t += 10) { in.now_ms = t; pf.update(in); }
    in.battery.current_a = 14.0f;
    for (int i = 0; i < 300; ++i, t += 10) { in.now_ms = t; pf.update(in); }
    CHECK(pf.reasons() == 0);

    // On the ground nothing is predicted or latched.
    pf.reset();
    in = flying_at(100.0f);
    in.flying = false;
    in.battery = {15.5f, 1.0f, 4900.0f};
    for (int i = 0; i < 500; ++i, t += 10) { in.now_ms = t; pf.update(in); }
    CHECK(pf.reasons() == 0);

    // Feature off
    pf.reset();
    pf.config().enable = PredictiveFailsafe::GPS_TREND;
    in.flying = true;
    for (int i = 0; i < 500; ++i, t += 10) { in.now_ms = t; pf.update(in); }
    CHECK(pf.reasons() == 0);
}

/** Simulated pack: v = 13.6 + 3.2 soc - R i (the SITL battery's model). */
float pack_v(float used_mah, float i, float r = 0.012f) { return 13.6f + 3.2f * (1.0f - used_mah / 5000.0f) - r * i; }

void test_voltage_trend() {
    std::printf("-- voltage trend (no capacity known)\n");
    PredictiveFailsafe pf;   // capacity 0: only the trend
    PredictInputs in = flying_at(150.0f);
    in.battery_low_v = 14.0f;
    float used = 3000.0f;
    uint32_t t = 0;
    int fired_at_s = -1;
    float tl_at_fire = -1.0f, th = PredictiveFailsafe::time_to_home(in.ret);
    // 14 A with a 6 A load step every 7 s (climbs, gusts): the fit must remove the sag.
    for (int s = 0; s < 400 && fired_at_s < 0; ++s) {
        for (int k = 0; k < 100; ++k, t += 10) {
            const float i = ((s / 7) % 2) ? 20.0f : 14.0f;
            used += i * 0.01f / 3.6f;
            in.now_ms = t;
            in.battery = {pack_v(used, i), i, -1.0f};
            if (pf.update(in) && fired_at_s < 0) {
                fired_at_s = s;
                tl_at_fire = pf.status().time_to_low_v_s;
            }
        }
    }
    // Truth: at 14 A the pack reaches 14.0 V at used = 5000 (1 - (14.0 + 0.168 - 13.6) / 3.2).
    const float used_low = 5000.0f * (1.0f - (14.0f + 0.012f * 14.0f - 13.6f) / 3.2f);
    std::printf("   fired after %d s, predicted %.1f s to 14.0 V (trip home %.1f s), R fit %.4f ohm, used %.0f of %.0f mAh\n",
                fired_at_s, tl_at_fire, th, pf.status().r_internal_ohm, used, used_low);
    CHECK(fired_at_s > 30);
    CHECK(pf.reasons() == control::FS_ENERGY);
    CHECK_NEAR(pf.status().r_internal_ohm, 0.012, 0.004);
    // When it fired, the real time left at the average draw (~17 A) was about the trip home x margin.
    const float true_left_s = (used_low - used) / (17.0f / 3.6f);
    CHECK(true_left_s > th * 1.0f);
    CHECK(true_left_s < th * 1.6f);

    // Load steps alone on a full pack: never fires.
    pf.reset();
    used = 500.0f;
    for (int s = 0; s < 200; ++s) {
        for (int k = 0; k < 100; ++k, t += 10) {
            const float i = ((s / 5) % 2) ? 25.0f : 10.0f;
            used += i * 0.01f / 3.6f;
            in.now_ms = t;
            in.battery = {pack_v(used, i), i, -1.0f};
            pf.update(in);
        }
    }
    CHECK(pf.reasons() == 0);

    // No current sensor: plain voltage slope still works on a steady draw.
    pf.reset();
    used = 3800.0f;
    for (int s = 0; s < 200 && !pf.reasons(); ++s) {
        for (int k = 0; k < 100; ++k, t += 10) {
            used += 14.0f * 0.01f / 3.6f;
            in.now_ms = t;
            in.battery = {pack_v(used, 14.0f), -1.0f, -1.0f};
            pf.update(in);
        }
    }
    CHECK(pf.reasons() == control::FS_ENERGY);
}

void test_gps_trend() {
    std::printf("-- GPS trend\n");
    PredictiveFailsafe pf;
    PredictInputs in = flying_at(150.0f);
    uint32_t t = 0;
    // Steady good fix with the satellite count flickering 13..15: nothing.
    for (int s = 0; s < 120; ++s) {
        in.gps.satellites = static_cast<uint8_t>(13 + s % 3);
        in.gps.hdop = 0.8f + 0.1f * (s % 2);
        for (int k = 0; k < 10; ++k, t += 100) { in.now_ms = t; pf.update(in); }
    }
    CHECK(pf.reasons() == 0);

    // Fading: 14 -> 3 satellites, HDOP 0.8 -> 9 over 90 s.
    int fired = -1;
    for (int s = 0; s < 90 && fired < 0; ++s) {
        const float f = s / 90.0f;
        in.gps.satellites = static_cast<uint8_t>(std::lround(14 - 11 * f));
        in.gps.hdop = 0.8f + 8.2f * f;
        for (int k = 0; k < 10; ++k, t += 100) {
            in.now_ms = t;
            if (pf.update(in) && fired < 0) fired = s;
        }
    }
    std::printf("   fade: fired after %d s (fix lost at ~74 s)\n", fired);
    CHECK(fired > 3 && fired < 25);
    CHECK(pf.reasons() == control::FS_GPS_TREND);

    // Same fade near home, or on a vehicle that would not fly home: nothing.
    for (int variant = 0; variant < 2; ++variant) {
        pf.reset();
        in = flying_at(variant == 0 ? 8.0f : 150.0f);
        if (variant == 1) in.ret.can_return = false;
        for (int s = 0; s < 70; ++s) {
            const float f = s / 90.0f;
            in.gps.satellites = static_cast<uint8_t>(std::lround(14 - 11 * f));
            in.gps.hdop = 0.8f + 8.2f * f;
            for (int k = 0; k < 10; ++k, t += 100) { in.now_ms = t; pf.update(in); }
        }
        CHECK(pf.reasons() == 0);
    }

    // A receiver that reports no HDOP (99.99): the satellite trend alone does it.
    pf.reset();
    in = flying_at(150.0f);
    fired = -1;
    for (int s = 0; s < 90 && fired < 0; ++s) {
        in.gps.satellites = static_cast<uint8_t>(std::lround(14 - 11 * s / 90.0f));
        in.gps.hdop = 99.99f;
        for (int k = 0; k < 10; ++k, t += 100) {
            in.now_ms = t;
            if (pf.update(in) && fired < 0) fired = s;
        }
    }
    std::printf("   satellites only: fired after %d s\n", fired);
    CHECK(fired > 0 && fired < 50);

    // Moderate but stable reception (9 sats, HDOP 1.8): marginal, but no trend -> nothing.
    pf.reset();
    in = flying_at(150.0f);
    for (int s = 0; s < 120; ++s) {
        in.gps.satellites = static_cast<uint8_t>(9 + s % 2);
        in.gps.hdop = 1.8f;
        for (int k = 0; k < 10; ++k, t += 100) { in.now_ms = t; pf.update(in); }
    }
    CHECK(pf.reasons() == 0);
}

void test_failsafe_integration() {
    std::printf("-- Failsafe: predicted reasons -> committed LAND\n");
    control::Failsafe fs;
    control::FailsafeInputs in;
    in.now_ms = 1000;
    in.last_rc_ms = 1000;
    in.rc_ever_received = true;
    in.attitude_valid = true;
    in.imu_usable = true;
    CHECK(fs.update(in) == control::FailsafeAction::NONE);
    in.predicted = control::FS_GPS_TREND;
    CHECK(fs.update(in) == control::FailsafeAction::LAND);
    CHECK(fs.reasons() & control::FS_GPS_TREND);
    in.predicted = 0;   // even if the predictor were cleared, the landing stays committed
    CHECK(fs.update(in) == control::FailsafeAction::LAND);
}

// ---------------------------------------------------------------- closed loop
nav::MissionItem wp(float n, float e, float alt, float hold = 0) {
    nav::MissionItem it;
    it.command = nav::CMD_NAV_WAYPOINT;
    it.frame = nav::FRAME_GLOBAL_RELATIVE_ALT_INT;
    nav::GeoOrigin o;
    o.valid = true;
    o.lat_deg = sim::SimGPS::HOME_LAT;
    o.lon_deg = sim::SimGPS::HOME_LON;
    double lat, lon;
    o.to_latlon(n, e, lat, lon);
    it.x = nav::to_e7(lat);
    it.y = nav::to_e7(lon);
    it.z = alt;
    it.param1 = hold;
    return it;
}
nav::MissionItem takeoff(float alt) {
    nav::MissionItem it;
    it.command = nav::CMD_NAV_TAKEOFF;
    it.frame = nav::FRAME_GLOBAL_RELATIVE_ALT_INT;
    it.z = alt;
    return it;
}

struct FlightResult {
    double max_north{0}, end_dist{0}, fired_at{-1}, fired_north{0}, disarmed_at{-1};
    uint8_t reasons{0};
    float consumed{0};
    bool fix_while_armed{true};
};

/** Quad flies a mission out to (far_n, 0); a synthetic pack draws 14 A in the air. */
FlightResult fly(float far_n, float start_used_mah, float capacity, double gps_fade_at, double gps_fade_s,
                 double timeout) {
    sitl::Rig r(true);
    r.rc_on = false;
    r.vm->get_predictor().config().capacity_mah = capacity;
    r.run(3.0);
    std::vector<nav::MissionItem> m = {takeoff(10), wp(far_n, 0, 10, 120)};
    r.vm->get_mission().replace(m.data(), static_cast<uint16_t>(m.size()));
    CHECK(r.uav->set_mode(vehicles::UAVFlightMode::AUTO));
    std::string why;
    CHECK(r.vm->arm(why));
    FlightResult fr;
    float used = start_used_mah;
    const double end = r.t + timeout;
    bool faded = false;
    while (r.t < end && r.vm->is_armed()) {
        const float i = r.uav->multirotor_in_air() ? 14.0f : 0.4f;
        used += i * 0.004f / 3.6f;
        control::BatteryStatus b;
        b.voltage_v = pack_v(used, i);
        b.current_a = i;
        b.consumed_mah = used;
        r.vm->set_battery(b);
        if (gps_fade_at > 0 && !faded && r.t >= gps_fade_at) {
            r.gps->degrade(gps_fade_s, 3, 9.0);
            faded = true;
        }
        r.step();
        fr.max_north = std::fmax(fr.max_north, r.quad.pos.x);
        if (fr.fired_at < 0 && r.uav->get_failsafe().active()) {
            fr.fired_at = r.t;
            fr.fired_north = r.quad.pos.x;
        }
        if (!r.gps->get_data().has_fix) fr.fix_while_armed = false;
        fr.reasons |= r.uav->get_failsafe().reasons();
    }
    fr.disarmed_at = r.vm->is_armed() ? -1 : r.t;
    fr.end_dist = std::hypot(r.quad.pos.x, r.quad.pos.y);
    fr.consumed = used;
    return fr;
}

void test_closed_loop() {
    std::printf("-- SITL: energy runs short on a 400 m leg\n");
    FlightResult a = fly(400.0f, 3800.0f, 5000.0f, -1, 0, 200.0);
    std::printf("   turned home at t=%.1f, %.0f m out (max %.0f m); disarmed at t=%.1f, %.1f m from home, used %.0f mAh\n",
                a.fired_at, a.fired_north, a.max_north, a.disarmed_at, a.end_dist, a.consumed);
    CHECK(a.reasons & control::FS_ENERGY);
    CHECK(a.max_north < 300.0);
    CHECK(a.disarmed_at > 0);
    CHECK(a.end_dist < 2.5);
    CHECK(a.consumed <= 4250.0f);   // landed with the 15 % reserve intact

    std::printf("-- SITL: GPS fades while loitering 150 m out\n");
    FlightResult g = fly(150.0f, 0.0f, 5000.0f, 40.0, 100.0, 200.0);
    std::printf("   turned home at t=%.1f, %.0f m out; disarmed at t=%.1f, %.1f m from home, fix kept while armed: %d\n",
                g.fired_at, g.fired_north, g.disarmed_at, g.end_dist, g.fix_while_armed);
    CHECK(g.reasons & control::FS_GPS_TREND);
    CHECK(!(g.reasons & control::FS_ENERGY));
    CHECK(g.disarmed_at > 0);
    CHECK(g.end_dist < 2.5);
    CHECK(g.fix_while_armed);
}

} // namespace

int main() {
    std::printf("== Predictive failsafe ==\n");
    test_time_model();
    test_energy();
    test_voltage_trend();
    test_gps_trend();
    test_failsafe_integration();
    test_closed_loop();
    return test::finish("test_predictive_failsafe");
}
