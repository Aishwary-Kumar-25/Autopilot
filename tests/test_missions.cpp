/**
 * Missions: item validation, the navigator's sequencing (takeoff, waypoints, hold,
 * DO_JUMP, DO_CHANGE_SPEED, RTL, land), the multicopter position controller in
 * SITL (POS_HOLD, AUTO in calm air and in wind, RTL, LAND, failsafe RTL, GPS loss),
 * a rover driving a mission, and the MAVLink mission protocol as QGroundControl
 * speaks it (upload, refused item, retries, download, clear, set current).
 */
#include "comms/gcs_link.hpp"
#include "comms/vehicle_params.hpp"
#include "gcs_rig.hpp"
#include "nav/geo.hpp"
#include "nav/mission.hpp"
#include "nav/navigator.hpp"
#include "sitl_rig.hpp"
#include "sitl_vehicle_rig.hpp"
#include "test_common.hpp"
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <vector>

using namespace autopilot;
using nav::MissionItem;
using sitl::RAD2DEG;

namespace {

nav::GeoOrigin sim_origin() {
    nav::GeoOrigin o;
    o.valid = true;
    o.lat_deg = sim::SimGPS::HOME_LAT;
    o.lon_deg = sim::SimGPS::HOME_LON;
    return o;
}

MissionItem item(uint16_t cmd, float north, float east, float alt, float p1 = 0, float p2 = 0) {
    MissionItem it;
    it.command = cmd;
    it.frame = nav::FRAME_GLOBAL_RELATIVE_ALT_INT;
    double lat, lon;
    sim_origin().to_latlon(north, east, lat, lon);
    it.x = nav::to_e7(lat);
    it.y = nav::to_e7(lon);
    it.z = alt;
    it.param1 = p1;
    it.param2 = p2;
    return it;
}
MissionItem wp(float n, float e, float alt, float hold = 0) { return item(nav::CMD_NAV_WAYPOINT, n, e, alt, hold); }
MissionItem takeoff(float alt) { MissionItem it = item(nav::CMD_NAV_TAKEOFF, 0, 0, alt); it.x = it.y = 0; return it; }
MissionItem rtl() { MissionItem it; it.command = nav::CMD_NAV_RETURN_TO_LAUNCH; it.frame = nav::FRAME_MISSION; return it; }
MissionItem land_here() { MissionItem it = item(nav::CMD_NAV_LAND, 0, 0, 0); it.x = it.y = 0; return it; }
MissionItem do_item(uint16_t cmd, float p1, float p2) {
    MissionItem it; it.command = cmd; it.frame = nav::FRAME_MISSION; it.param1 = p1; it.param2 = p2; return it;
}

void load(vehicles::VehicleManager& vm, const std::vector<MissionItem>& m) {
    vm.get_mission().replace(m.data(), static_cast<uint16_t>(m.size()));
}

void print_events(vehicles::VehicleManager& vm, double t) {
    nav::Navigator::Event ev;
    while (vm.get_navigator().pop_event(ev)) std::printf("    t=%5.1f nav: %s\n", t, ev.text);
    vehicles::VehicleBase::Event ve;
    while (vm.get_active_vehicle()->pop_event(ve)) std::printf("    t=%5.1f veh: %s\n", t, ve.text);
}

double hdist(const sim::QuadModel& q, double n, double e) { return std::hypot(q.pos.x - n, q.pos.y - e); }

/** Distance from p to the segment a-b (2D). */
double seg_dist(double pn, double pe, double an, double ae, double bn, double be) {
    const double dn = bn - an, de = be - ae, l2 = dn * dn + de * de;
    double t = l2 > 0 ? ((pn - an) * dn + (pe - ae) * de) / l2 : 0.0;
    t = std::fmax(0.0, std::fmin(1.0, t));
    return std::hypot(pn - (an + t * dn), pe - (ae + t * de));
}

// ------------------------------------------------------------------ validation

void test_validation() {
    std::printf("-- item validation\n");
    using nav::Mission;
    CHECK(Mission::validate(takeoff(10), 3) == nav::MISSION_ACCEPTED);
    CHECK(Mission::validate(wp(10, 0, 5), 3) == nav::MISSION_ACCEPTED);
    CHECK(Mission::validate(rtl(), 3) == nav::MISSION_ACCEPTED);
    MissionItem w0 = wp(10, 0, 5); w0.x = w0.y = 0;
    CHECK(Mission::validate(w0, 3) == nav::MISSION_INVALID_PARAM5_X);   // a waypoint at 0,0 is a mistake
    MissionItem local = wp(10, 0, 5); local.frame = 1;                  // MAV_FRAME_LOCAL_NED
    CHECK(Mission::validate(local, 3) == nav::MISSION_UNSUPPORTED_FRAME);
    MissionItem spline = wp(10, 0, 5); spline.command = 82;            // NAV_SPLINE_WAYPOINT
    CHECK(Mission::validate(spline, 3) == nav::MISSION_UNSUPPORTED);
    CHECK(Mission::validate(do_item(206, 5, 0), 3) == nav::MISSION_ACCEPTED);   // camera trigger: skipped later
    CHECK(Mission::validate(do_item(nav::CMD_DO_JUMP, 2, 3), 3) == nav::MISSION_ACCEPTED);
    CHECK(Mission::validate(do_item(nav::CMD_DO_JUMP, 3, 3), 3) == nav::MISSION_INVALID_PARAM1);
    MissionItem nanalt = wp(10, 0, NAN);
    CHECK(Mission::validate(nanalt, 3) == nav::MISSION_INVALID_PARAM7);
    nav::Mission m;
    std::vector<MissionItem> big(Mission::MAX_ITEMS + 1, wp(1, 1, 1));
    CHECK(!m.replace(big.data(), static_cast<uint16_t>(big.size())));
    CHECK(m.replace(big.data(), Mission::MAX_ITEMS));
}

// ------------------------------------------------------------------ navigator logic (no physics)

/** Teleport the "vehicle" onto each setpoint: checks sequencing only. */
void test_navigator_sequencing() {
    std::printf("-- navigator sequencing (DO_JUMP, DO_CHANGE_SPEED, skipped DO, hold, land)\n");
    nav::Mission mission;
    nav::Navigator nv(&mission);
    nv.set_origin(sim_origin());
    fusion::VehicleState st;
    st.position_valid = st.altitude_valid = st.attitude_valid = true;
    nv.update_home(st, true, 100.0f, false);
    CHECK(nv.home_valid());
    std::vector<MissionItem> m = {takeoff(10),                                  // 0
                                  do_item(nav::CMD_DO_CHANGE_SPEED, 1, 3.0f),   // 1
                                  wp(10, 0, 10),                                // 2
                                  do_item(206, 5, 0),                           // 3 (skipped)
                                  wp(10, 10, 10, 1.0f),                         // 4 hold 1 s
                                  do_item(nav::CMD_DO_JUMP, 2, 2),              // 5 -> 2, twice
                                  land_here()};                                 // 6
    mission.replace(m.data(), static_cast<uint16_t>(m.size()));
    const char* why = nullptr;
    CHECK(!nv.ready_for_mission(st, true, &why) == false);
    nv.update_home(st, true, 100.0f, true);   // armed
    CHECK(nv.start(nav::Navigator::Task::MISSION, st, &why));
    std::vector<int> reached;
    bool landed = false;
    float speed_seen = 0.0f;
    for (int i = 0; i < 20000 && !nv.done_on_ground(); ++i) {
        const auto& sp = nv.update(st, landed, 0.01f);
        if (sp.kind == nav::NavSetpoint::Kind::POSITION || sp.kind == nav::NavSetpoint::Kind::TAKEOFF) {
            st.position_ned.x = sp.north;
            st.position_ned.y = sp.east;
            st.altitude_m = sp.alt;
            if (sp.kind == nav::NavSetpoint::Kind::POSITION && !sp.holding) speed_seen = sp.speed;
        } else if (sp.kind == nav::NavSetpoint::Kind::LAND) {
            st.altitude_m -= sp.descent_rate * 0.01f;
            if (st.altitude_m <= 0.0f) landed = true;
        }
        uint16_t s;
        while (nv.pop_reached(s)) reached.push_back(s);
    }
    std::printf("   reached:");
    for (int s : reached) std::printf(" %d", s);
    std::printf("\n");
    const std::vector<int> expect = {0, 2, 4, 2, 4, 2, 4, 6};   // the jump runs the loop 2 more times
    CHECK(reached == expect);
    CHECK_NEAR(speed_seen, 3.0, 1e-6);
    CHECK(nv.done_on_ground());
    CHECK(nv.mission_state() == nav::Navigator::MissionState::COMPLETE);
    // A new start after completion begins again at item 0.
    st.altitude_m = 0.0f;
    nv.update_home(st, true, 100.0f, false);
    nv.update_home(st, true, 100.0f, true);
    CHECK(nv.start(nav::Navigator::Task::MISSION, st, nullptr));
    CHECK(nv.current_seq() == 0);

    // Ground vehicles skip TAKEOFF and stop at a LAND point.
    nav::Navigator gnd(&mission);
    gnd.config().ground_vehicle = true;
    gnd.set_origin(sim_origin());
    fusion::VehicleState g = st;
    g.position_ned.x = g.position_ned.y = 0;
    gnd.update_home(g, true, 100.0f, true);
    CHECK(gnd.ready_for_mission(g, true, nullptr));   // no takeoff needed for a rover
    std::vector<MissionItem> gm = {takeoff(10), wp(5, 0, 0), land_here()};
    mission.replace(gm.data(), 3);
    CHECK(gnd.start(nav::Navigator::Task::MISSION, g, nullptr));
    CHECK(gnd.current_seq() == 1);   // takeoff skipped
    for (int i = 0; i < 100; ++i) {
        const auto& sp = gnd.update(g, true, 0.01f);
        if (sp.kind == nav::NavSetpoint::Kind::POSITION) { g.position_ned.x = sp.north; g.position_ned.y = sp.east; }
    }
    CHECK(gnd.mission_state() == nav::Navigator::MissionState::COMPLETE);
    CHECK(gnd.setpoint().kind == nav::NavSetpoint::Kind::IDLE);

    // Aircraft on the ground: the mission must start with a TAKEOFF.
    std::vector<MissionItem> no_to = {wp(5, 0, 10), rtl()};
    mission.replace(no_to.data(), 2);
    nav::Navigator air(&mission);
    air.set_origin(sim_origin());
    air.update_home(g, true, 100.0f, false);
    why = nullptr;
    CHECK(!air.ready_for_mission(g, true, &why));
    std::printf("   no takeoff: %s\n", why ? why : "?");
    CHECK(air.ready_for_mission(g, false, nullptr));   // already flying: fine
}

// ------------------------------------------------------------------ multicopter SITL

struct Track {
    double max_tilt{0}, max_xtrack{0};
    double xt_n{0}, xt_e{0}, xt_t{0};   // where the worst cross-track error was
};

/** Fly until disarmed (or timeout); records the worst tilt and cross-track error on legs. */
Track fly_mission(sitl::Rig& r, double timeout_s, const std::vector<std::pair<double, double>>& legs = {}) {
    Track tr;
    const double end = r.t + timeout_s;
    while (r.t < end && r.vm->is_armed()) {
        r.step();
        tr.max_tilt = std::fmax(tr.max_tilt, std::fmax(std::fabs(r.quad.roll()), std::fabs(r.quad.pitch())) * RAD2DEG);
        if (legs.size() >= 2) {
            double best = 1e9;
            for (size_t i = 0; i + 1 < legs.size(); ++i) {
                best = std::fmin(best, seg_dist(r.quad.pos.x, r.quad.pos.y, legs[i].first, legs[i].second,
                                                legs[i + 1].first, legs[i + 1].second));
            }
            if (-r.quad.pos.z > 3.0 && best > tr.max_xtrack) {
                tr.max_xtrack = best;
                tr.xt_n = r.quad.pos.x; tr.xt_e = r.quad.pos.y; tr.xt_t = r.t;
            }
        }
        print_events(*r.vm, r.t);
        if (std::getenv("MISSION_TRACE") && static_cast<int>(r.t * 250) % 125 == 0)
            std::printf("      t=%.1f pos (%.1f, %.1f, %.1f) vel (%.1f, %.1f) yaw %.0f tgt (%.1f, %.1f)\n", r.t, r.quad.pos.x,
                        r.quad.pos.y, -r.quad.pos.z, r.quad.vel.x, r.quad.vel.y, r.quad.yaw() * RAD2DEG,
                        r.uav->pos_target_north(), r.uav->pos_target_east());
    }
    return tr;
}

void test_quad_mission(double wind_n, double wind_e) {
    std::printf("-- quad mission, wind (%.0f, %.0f) m/s\n", wind_n, wind_e);
    sitl::Rig r(true);
    r.quad.wind = sim::V3(wind_n, wind_e, 0);
    r.rc_on = false;   // no RC at all: a GCS-only mission
    r.run(3.0);
    load(*r.vm, {takeoff(10), wp(40, 0, 10), wp(40, 30, 15, 3.0f), wp(0, 30, 10), rtl()});
    CHECK(r.uav->set_mode(vehicles::UAVFlightMode::AUTO));
    std::string why;
    CHECK(r.vm->arm(why));
    const Track tr = fly_mission(r, 150.0, {{0, 0}, {40, 0}, {40, 30}, {0, 30}, {0, 0}});
    std::printf("   end t=%.1f armed=%d at (%.2f, %.2f), max tilt %.1f deg, max cross-track %.2f m (t=%.1f at %.1f, %.1f)\n",
                r.t, r.vm->is_armed(), r.quad.pos.x, r.quad.pos.y, tr.max_tilt, tr.max_xtrack, tr.xt_t, tr.xt_n, tr.xt_e);
    CHECK(!r.vm->is_armed());                    // landed at home and disarmed itself
    CHECK(hdist(r.quad, 0, 0) < 2.0);
    CHECK(tr.max_tilt < 30.0);
    // Waypoints are passed through (reached at 2 m): a 90 degree corner at 5 m/s overshoots a little.
    CHECK(tr.max_xtrack < 3.5);
    CHECK(r.vm->get_navigator().mission_state() == nav::Navigator::MissionState::COMPLETE);
    CHECK(!r.uav->get_failsafe().active());      // no RC, but AUTO doesn't need it
}

void test_pos_hold() {
    std::printf("-- POS_HOLD: fly with the stick, release, hold in wind\n");
    sitl::Rig r(true);
    r.run(3.0);
    CHECK(r.uav->set_mode(vehicles::UAVFlightMode::POS_HOLD));
    r.rc[3] = 0.5f;
    { std::string e; CHECK(r.vm->arm(e)); }
    r.rc[3] = 0.9f;
    r.run(4.0);                 // climb
    r.rc[3] = 0.5f;
    r.run(3.0);
    r.rc[1] = -0.6f;            // forward stick
    r.run(4.0);
    const double fwd_speed = r.quad.vel.x;
    r.rc[1] = 0.0f;             // release
    r.run(4.0);                 // brake and settle
    const double hold_n = r.quad.pos.x, hold_e = r.quad.pos.y;
    r.quad.wind = sim::V3(0, 6, 0);   // 6 m/s crosswind gust
    double worst = 0;
    for (int i = 0; i < 250 * 15; ++i) {
        r.step();
        if (i > 250 * 3) worst = std::fmax(worst, hdist(r.quad, hold_n, hold_e));
    }
    std::printf("   stick speed %.1f m/s, held at (%.1f, %.1f), worst drift in 6 m/s wind after 3 s: %.2f m\n", fwd_speed,
                hold_n, hold_e, worst);
    CHECK(fwd_speed > 2.0);
    CHECK(hold_n > 5.0);
    CHECK(worst < 1.5);
    CHECK(std::fabs(-r.quad.pos.z - r.uav->get_target_altitude()) < 1.0);
}

void test_failsafe_rtl(bool rtl_enabled) {
    std::printf("-- RC loss 25 m from home, FS_RTL=%d\n", rtl_enabled ? 1 : 0);
    sitl::Rig r(true);
    r.uav->set_failsafe_rtl(rtl_enabled);
    r.run(3.0);
    CHECK(r.uav->set_mode(vehicles::UAVFlightMode::POS_HOLD));
    r.rc[3] = 0.5f;
    std::string why;
    CHECK(r.vm->arm(why));
    r.rc[3] = 0.85f;
    r.run(4.0);
    r.rc[3] = 0.5f;
    r.rc[1] = -0.7f;
    r.run(6.0);
    r.rc[1] = 0.0f;
    r.run(4.0);
    const double away = hdist(r.quad, 0, 0);
    const double fn = r.quad.pos.x, fe = r.quad.pos.y;
    r.rc_on = false;   // radio link gone
    fly_mission(r, 90.0);
    std::printf("   was %.1f m from home; ended at (%.1f, %.1f), armed=%d\n", away, r.quad.pos.x, r.quad.pos.y,
                r.vm->is_armed());
    CHECK(away > 15.0);
    CHECK(!r.vm->is_armed());
    if (rtl_enabled) CHECK(hdist(r.quad, 0, 0) < 2.5);
    else CHECK(hdist(r.quad, fn, fe) < 4.0);
}

void test_rc_loss_in_auto_and_gps_loss() {
    std::printf("-- RC lost in AUTO (mission goes on), then GPS lost (lands in place)\n");
    sitl::Rig r(true);
    r.run(3.0);
    load(*r.vm, {takeoff(8), wp(30, 0, 8), wp(30, 30, 8), rtl()});
    CHECK(r.uav->set_mode(vehicles::UAVFlightMode::AUTO));
    std::string why;
    CHECK(r.vm->arm(why));
    r.run(5.0);
    r.rc_on = false;
    r.run(8.0);
    CHECK(!r.uav->get_failsafe().active());
    CHECK(r.uav->get_mode() == vehicles::UAVFlightMode::AUTO);
    CHECK(r.vm->get_navigator().current_seq() >= 1);
    print_events(*r.vm, r.t);
    r.gps->set_fault(sim::Fault::DROPOUT);
    const double gn = r.quad.pos.x, ge = r.quad.pos.y;
    fly_mission(r, 60.0);
    std::printf("   GPS lost at (%.1f, %.1f); landed at (%.1f, %.1f), mode %d, armed=%d\n", gn, ge, r.quad.pos.x,
                r.quad.pos.y, static_cast<int>(r.uav->get_mode()), r.vm->is_armed());
    CHECK(r.uav->get_mode() == vehicles::UAVFlightMode::LAND);
    CHECK(!r.vm->is_armed());
    CHECK(-r.quad.pos.z < 0.1);
    CHECK(hdist(r.quad, gn, ge) < 15.0);   // no position: drifts a little while descending
}

void test_mode_refusals() {
    std::printf("-- mode / arming refusals\n");
    sitl::Rig nogps(false);
    nogps.run(2.0);
    const char* why = nullptr;
    CHECK(!nogps.uav->set_mode(vehicles::UAVFlightMode::POS_HOLD, &why));
    std::printf("   POS_HOLD without GPS: %s\n", why ? why : "?");
    CHECK(!nogps.uav->set_mode(vehicles::UAVFlightMode::AUTO, &why));
    std::printf("   AUTO without a mission: %s\n", why ? why : "?");
    CHECK(nogps.uav->get_mode() == vehicles::UAVFlightMode::STABILIZE);

    sitl::Rig r(true);
    r.run(3.0);
    load(*r.vm, {wp(10, 0, 10), rtl()});   // no TAKEOFF
    CHECK(r.uav->set_mode(vehicles::UAVFlightMode::AUTO));
    std::string err;
    CHECK(!r.vm->arm(err));
    std::printf("   arm in AUTO: %s\n", err.c_str());
    CHECK(r.uav->set_mode(vehicles::UAVFlightMode::RTL));
    CHECK(!r.vm->arm(err));
    std::printf("   arm in RTL: %s\n", err.c_str());
}

void test_land_mode_and_mid_flight_auto() {
    std::printf("-- switch to AUTO mid-flight, then LAND mode\n");
    sitl::Rig r(true);
    r.run(3.0);
    load(*r.vm, {takeoff(10), wp(25, 0, 10), wp(25, 25, 10), rtl()});
    CHECK(r.uav->set_mode(vehicles::UAVFlightMode::ALT_HOLD));
    r.rc[3] = 0.5f;
    std::string why;
    CHECK(r.vm->arm(why));
    r.rc[3] = 0.9f;
    r.run(3.0);
    r.rc[3] = 0.5f;
    r.run(2.0);
    CHECK(r.uav->set_mode(vehicles::UAVFlightMode::AUTO));   // in the air: takeoff completes, on to wp 1
    r.run(12.0);
    print_events(*r.vm, r.t);
    CHECK(r.vm->get_navigator().current_seq() >= 2);
    // LAND lands where the vehicle comes to rest braking (v^2 / 2a ahead), not back where the command came.
    const double v = std::hypot(r.quad.vel.x, r.quad.vel.y);
    const double ahead = v > 0.2 ? std::fmin(v * v / (2.0 * 2.5), 15.0) / v : 0.0;
    const double ln = r.quad.pos.x + r.quad.vel.x * ahead, le = r.quad.pos.y + r.quad.vel.y * ahead;
    CHECK(r.uav->set_mode(vehicles::UAVFlightMode::LAND));
    CHECK(r.vm->get_navigator().mission_state() == nav::Navigator::MissionState::PAUSED);
    fly_mission(r, 40.0);
    std::printf("   LAND at (%.1f, %.1f) -> touched down at (%.1f, %.1f), armed=%d\n", ln, le, r.quad.pos.x, r.quad.pos.y,
                r.vm->is_armed());
    CHECK(!r.vm->is_armed());
    CHECK(hdist(r.quad, ln, le) < 3.0);
}

// ------------------------------------------------------------------ rover

void test_rover_mission() {
    std::printf("-- rover: drive a square, RTL\n");
    sitl::VehicleRig r(vehicles::VehicleType::UGV_GROUND_ROVER);
    r.world->sync();
    r.run(3.0);
    load(*r.vm, {wp(15, 0, 0), wp(15, 15, 0), wp(0, 15, 0), rtl()});
    auto* ugv = r.vehicle<vehicles::UGVVehicle>();
    CHECK(ugv != nullptr);
    if (!ugv) return;
    CHECK(ugv->set_mode(vehicles::UGVMode::AUTO));
    CHECK(r.arm());
    std::vector<int> reached;
    for (int i = 0; i < 250 * 120; ++i) {
        r.step();
        uint16_t s;
        while (r.vm->get_navigator().pop_reached(s)) reached.push_back(s);
        print_events(*r.vm, r.t);
        if (r.vm->get_navigator().mission_state() == nav::Navigator::MissionState::COMPLETE) break;
    }
    r.run(3.0);
    const auto& b = r.body();
    const double speed = std::hypot(b.vel.x, b.vel.y);
    std::printf("   t=%.1f at (%.2f, %.2f), speed %.2f m/s, reached %zu items\n", r.t, b.pos.x, b.pos.y, speed,
                reached.size());
    CHECK(reached.size() == 4);
    CHECK(std::hypot(b.pos.x, b.pos.y) < 2.5);
    CHECK(speed < 0.2);
    CHECK(r.vm->is_armed());   // a rover stays armed, stopped
}

// ------------------------------------------------------------------ MAVLink mission protocol

void test_protocol() {
    std::printf("-- mission protocol (QGC upload / download)\n");
    using namespace autopilot::comms::mavlink;
    rig::Rig r;
    r.run_ms(100);
    auto& g = r.gcs;
    auto send_count = [&](uint16_t n, uint8_t type = MAV_MISSION_TYPE_MISSION) {
        MissionCount c; c.count = n; c.target_system = 1; c.target_component = 1; c.mission_type = type;
        g.send(c);
    };
    auto last_request = [&]() -> int {
        for (auto it = g.inbox.rbegin(); it != g.inbox.rend(); ++it) {
            if (it->msg.msgid == MissionRequestInt::ID) return MissionRequestInt::decode(it->msg.payload).seq;
        }
        return -1;
    };
    auto last_ack = [&]() -> int {
        for (auto it = g.inbox.rbegin(); it != g.inbox.rend(); ++it) {
            if (it->msg.msgid == MissionAck::ID) return MissionAck::decode(it->msg.payload).type;
        }
        return -1;
    };
    auto send_item = [&](uint16_t seq, const MissionItem& it) {
        MissionItemInt m;
        m.seq = seq; m.command = it.command; m.frame = it.frame; m.x = it.x; m.y = it.y; m.z = it.z;
        m.param1 = it.param1; m.param2 = it.param2; m.autocontinue = 1; m.target_system = 1; m.target_component = 1;
        g.send(m);
    };
    const std::vector<MissionItem> plan = {takeoff(10), wp(20, 0, 10), wp(20, 20, 12, 2), rtl()};

    // Upload, answering each request.
    g.inbox.clear();
    send_count(4);
    r.run_ms(20);
    for (int i = 0; i < 4; ++i) {
        CHECK(last_request() == i);
        send_item(static_cast<uint16_t>(i), plan[i]);
        g.inbox.clear();
        r.run_ms(20);
        if (i == 3) break;
    }
    CHECK(last_ack() == nav::MISSION_ACCEPTED);
    CHECK(r.vm.get_mission().count() == 4);
    CHECK(r.vm.get_mission().item(2).z == 12.0f);

    // A refused item: the upload stops, the old plan stays.
    g.inbox.clear();
    send_count(2);
    r.run_ms(20);
    send_item(0, plan[0]);
    r.run_ms(20);
    MissionItem bad = wp(5, 5, 5); bad.command = 82;   // spline waypoint: unsupported
    send_item(1, bad);
    r.run_ms(20);
    CHECK(last_ack() == nav::MISSION_UNSUPPORTED);
    CHECK(r.vm.get_mission().count() == 4);
    CHECK(g.has_text("Mission item 1: unsupported command"));

    // Lost item: the vehicle asks again, then gives up after 5 retries.
    g.inbox.clear();
    send_count(3);
    r.run_ms(20);
    send_item(0, plan[0]);
    r.run_ms(2000);   // item 1 never comes
    size_t requests_for_1 = 0;
    for (const auto& f : g.inbox)
        if (f.msg.msgid == MissionRequestInt::ID && MissionRequestInt::decode(f.msg.payload).seq == 1) ++requests_for_1;
    CHECK(requests_for_1 >= 2);   // first request + a retry
    r.run_ms(8000);
    CHECK(last_ack() == nav::MISSION_OPERATION_CANCELLED);
    CHECK(r.vm.get_mission().count() == 4);

    // Download.
    g.inbox.clear();
    MissionRequestList rl; rl.target_system = 1; rl.target_component = 1;
    g.send(rl);
    r.run_ms(20);
    bool got_count = false;
    for (const auto& f : g.inbox)
        if (f.msg.msgid == MissionCount::ID) got_count = MissionCount::decode(f.msg.payload).count == 4;
    CHECK(got_count);
    bool all_same = true;
    for (uint16_t i = 0; i < 4; ++i) {
        g.inbox.clear();
        MissionRequestInt q; q.seq = i; q.target_system = 1; q.target_component = 1;
        g.send(q);
        r.run_ms(8);
        bool found = false;
        for (const auto& f : g.inbox) {
            if (f.msg.msgid != MissionItemInt::ID) continue;
            const auto m = MissionItemInt::decode(f.msg.payload);
            found = m.seq == i && m.command == plan[i].command && m.x == plan[i].x && m.y == plan[i].y &&
                    m.z == plan[i].z && m.frame == plan[i].frame;
        }
        all_same = all_same && found;
    }
    CHECK(all_same);

    // Legacy float MISSION_REQUEST gets a float MISSION_ITEM.
    g.inbox.clear();
    MissionRequest lq; lq.seq = 1; lq.target_system = 1; lq.target_component = 1;
    g.send(lq);
    r.run_ms(8);
    bool legacy_ok = false;
    for (const auto& f : g.inbox) {
        if (f.msg.msgid != MissionItemFloat::ID) continue;
        const auto m = MissionItemFloat::decode(f.msg.payload);
        legacy_ok = m.seq == 1 && m.frame == nav::FRAME_GLOBAL_RELATIVE_ALT &&
                    std::fabs(m.x - static_cast<float>(nav::from_e7(plan[1].x))) < 1e-5f;
    }
    CHECK(legacy_ok);

    // Fence / rally: empty lists, uploads of them refused.
    g.inbox.clear();
    send_count(0, MAV_MISSION_TYPE_FENCE);
    r.run_ms(8);
    CHECK(last_ack() == nav::MISSION_ACCEPTED);
    g.inbox.clear();
    send_count(3, MAV_MISSION_TYPE_RALLY);
    r.run_ms(8);
    CHECK(last_ack() == nav::MISSION_UNSUPPORTED);

    // Set current, then clear.
    g.inbox.clear();
    MissionSetCurrent sc; sc.seq = 2; sc.target_system = 1; sc.target_component = 1;
    g.send(sc);
    r.run_ms(8);
    CHECK(r.vm.get_mission().current() == 2);
    bool cur2 = false;
    for (const auto& f : g.inbox)
        if (f.msg.msgid == MissionCurrent::ID) cur2 = MissionCurrent::decode(f.msg.payload).seq == 2;
    CHECK(cur2);
    g.inbox.clear();
    MissionClearAll ca; ca.target_system = 1; ca.target_component = 1;
    g.send(ca);
    r.run_ms(8);
    CHECK(r.vm.get_mission().count() == 0);
    CHECK(last_ack() == nav::MISSION_ACCEPTED);

    // Mode list for the GCS (AVAILABLE_MODES) and refusals by command.
    g.inbox.clear();
    g.command(MAV_CMD_REQUEST_MESSAGE, AvailableModes::ID, 0);
    r.run_ms(8);
    CHECK(g.count(AvailableModes::ID) == 7);
    g.inbox.clear();
    g.command(MAV_CMD_MISSION_START);
    r.run_ms(8);
    CHECK(g.ack_result(MAV_CMD_MISSION_START) == MAV_RESULT_DENIED);   // no mission
}

} // namespace

int main() {
    std::printf("== missions ==\n");
    test_validation();
    test_navigator_sequencing();
    test_protocol();
    test_mode_refusals();
    test_quad_mission(0, 0);
    test_quad_mission(4, -3);
    test_pos_hold();
    test_failsafe_rtl(true);
    test_failsafe_rtl(false);
    test_rc_loss_in_auto_and_gps_loss();
    test_land_mode_and_mid_flight_auto();
    test_rover_mission();
    return test::finish("test_missions");
}
