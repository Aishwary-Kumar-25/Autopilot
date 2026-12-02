/**
 * Vision safe landing: LANDING_TARGET encoding (against pymavlink), the frame
 * conversions, the navigator's rules (moves only once over the planned point,
 * ignores spots too far away, freezes the spot near the ground, waits a bounded
 * time for a companion that hasn't found a spot) and closed-loop SITL landings
 * next to an obstacle, with a companion sending a local position or camera angles.
 */
#include "comms/companion_link.hpp"
#include "comms/vehicle_params.hpp"
#include "gcs_rig.hpp"
#include "nav/geo.hpp"
#include "nav/landing_target.hpp"
#include "nav/navigator.hpp"
#include "sitl_rig.hpp"
#include "test_common.hpp"
#include <cmath>
#include <cstdio>
#include <cstring>
#include <vector>

using namespace autopilot;
using namespace autopilot::comms::mavlink;
using nav::MissionItem;

namespace {

// pymavlink 2.4.50, MAVLINK20: LANDING_TARGET seq 7 sys 1 comp 191 and LOCAL_POSITION_NED seq 8 sys 1 comp 1
const uint8_t GOLDEN_LT[] = {
    0xfd, 0x3c, 0x00, 0x00, 0x07, 0x01, 0xbf, 0x95, 0x00, 0x00, 0x15, 0xcd, 0x5b, 0x07, 0x00, 0x00, 0x00, 0x00,
    0xcd, 0xcc, 0xcc, 0x3d, 0xcd, 0xcc, 0x4c, 0xbe, 0x00, 0x00, 0x48, 0x41, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x01, 0x00, 0x00, 0x88, 0x40, 0x00, 0x00, 0x60, 0xc0, 0xcd, 0xcc, 0xcc, 0xbd, 0x00, 0x00,
    0x80, 0x3f, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x02, 0x01, 0x92, 0x52};
const uint8_t GOLDEN_LPN[] = {0xfd, 0x1c, 0x00, 0x00, 0x08, 0x01, 0x01, 0x20, 0x00, 0x00, 0x88, 0x13, 0x00, 0x00,
                              0x00, 0x00, 0xc0, 0x3f, 0x00, 0x00, 0x10, 0xc0, 0x00, 0x00, 0x20, 0xc1, 0x00, 0x00,
                              0x00, 0x3f, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x80, 0xbe, 0x67, 0x22};

void test_messages() {
    std::printf("-- LANDING_TARGET / LOCAL_POSITION_NED byte for byte against pymavlink\n");
    LandingTarget lt;
    lt.time_usec = 123456789;
    lt.frame = 1;
    lt.angle_x = 0.1f;
    lt.angle_y = -0.2f;
    lt.distance = 12.5f;
    lt.x = 4.25f;
    lt.y = -3.5f;
    lt.z = -0.1f;
    lt.type = 2;
    lt.position_valid = 1;
    uint8_t f[MAX_FRAME];
    size_t n = pack(f, 7, 1, 191, lt);
    CHECK(n == sizeof(GOLDEN_LT) && std::memcmp(f, GOLDEN_LT, n) == 0);
    LocalPositionNed p;
    p.time_boot_ms = 5000;
    p.x = 1.5f; p.y = -2.25f; p.z = -10.0f; p.vx = 0.5f; p.vz = -0.25f;
    n = pack(f, 8, 1, 1, p);
    CHECK(n == sizeof(GOLDEN_LPN) && std::memcmp(f, GOLDEN_LPN, n) == 0);
    // Parse the reference frame back.
    Parser parser;
    bool got = false;
    for (uint8_t b : GOLDEN_LT) got = parser.parse(b) || got;
    CHECK(got && parser.msg().msgid == LandingTarget::ID);
    const LandingTarget d = LandingTarget::decode(parser.msg().payload);
    CHECK(d.position_valid == 1 && d.frame == 1 && d.type == 2);
    CHECK_NEAR(d.x, 4.25, 1e-6);
    CHECK_NEAR(d.y, -3.5, 1e-6);
    CHECK_NEAR(d.distance, 12.5, 1e-6);
    CHECK_NEAR(d.angle_y, -0.2, 1e-6);
}

fusion::VehicleState state_at(float n, float e, float alt, float roll, float pitch, float yaw) {
    fusion::VehicleState st;
    st.position_valid = st.attitude_valid = st.altitude_valid = true;
    st.position_ned = math::Vector3f(n, e, -alt);
    st.altitude_m = alt;
    st.euler_rad = math::Vector3f(roll, pitch, yaw);
    // ZYX euler -> quaternion (body -> NED)
    const float cr = std::cos(roll / 2), sr = std::sin(roll / 2), cp = std::cos(pitch / 2), sp = std::sin(pitch / 2);
    const float cy = std::cos(yaw / 2), sy = std::sin(yaw / 2);
    st.attitude_q = math::Quaternion(cr * cp * cy + sr * sp * sy, sr * cp * cy - cr * sp * sy,
                                     cr * sp * cy + sr * cp * sy, cr * cp * sy - sr * sp * cy);
    return st;
}

void test_frames() {
    std::printf("-- frame conversions\n");
    const float d2r = 3.14159265f / 180.0f;
    // Facing east (yaw 90), level, 10 m up at (2, 3).
    fusion::VehicleState st = state_at(2, 3, 10, 0, 0, 90 * d2r);
    float n, e;
    nav::LandingTargetMeas m;
    m.frame = nav::LT_FRAME_LOCAL_NED; m.x = 7; m.y = -1;
    CHECK(nav::landing_target_to_local(m, st, 10, n, e));
    CHECK_NEAR(n, 7, 1e-5); CHECK_NEAR(e, -1, 1e-5);
    m.frame = nav::LT_FRAME_LOCAL_OFFSET_NED; m.x = 1; m.y = 2;
    CHECK(nav::landing_target_to_local(m, st, 10, n, e));
    CHECK_NEAR(n, 3, 1e-5); CHECK_NEAR(e, 5, 1e-5);
    // 4 m forward (= east), 1 m right (= south)
    m.frame = nav::LT_FRAME_BODY_FRD; m.x = 4; m.y = 1; m.z = 10;
    CHECK(nav::landing_target_to_local(m, st, 10, n, e));
    CHECK_NEAR(n, 1, 1e-4); CHECK_NEAR(e, 7, 1e-4);
    m.frame = nav::LT_FRAME_LOCAL_FRD; m.x = 4; m.y = 1;
    CHECK(nav::landing_target_to_local(m, st, 10, n, e));
    CHECK_NEAR(n, 1, 1e-4); CHECK_NEAR(e, 7, 1e-4);
    m.frame = 6;   // GLOBAL_RELATIVE_ALT_INT: not accepted
    CHECK(!nav::landing_target_to_local(m, st, 10, n, e));
    m.frame = nav::LT_FRAME_LOCAL_NED; m.x = NAN;
    CHECK(!nav::landing_target_to_local(m, st, 10, n, e));

    // Camera angles, level, facing north: target 30 deg to the right in the image at 10 m.
    st = state_at(0, 0, 10, 0, 0, 0);
    nav::LandingTargetMeas a;
    a.position_valid = false;
    a.angle_x = 30 * d2r; a.angle_y = 0;
    CHECK(nav::landing_target_to_local(a, st, 10, n, e));
    CHECK_NEAR(n, 0, 1e-4); CHECK_NEAR(e, 10 * std::tan(30 * d2r), 1e-3);
    // Up in the image (angle_y < 0) = ahead.
    a.angle_x = 0; a.angle_y = -20 * d2r;
    CHECK(nav::landing_target_to_local(a, st, 10, n, e));
    CHECK_NEAR(n, 10 * std::tan(20 * d2r), 1e-3); CHECK_NEAR(e, 0, 1e-4);
    // Pitched 10 deg nose-up: the camera looks forward, so the image centre is ahead.
    st = state_at(0, 0, 10, 0, 10 * d2r, 0);
    a.angle_x = 0; a.angle_y = 0;
    CHECK(nav::landing_target_to_local(a, st, 10, n, e));
    CHECK_NEAR(n, 10 * std::tan(10 * d2r), 1e-3);
    // Rolled 10 deg right: the camera looks left (west).
    st = state_at(0, 0, 10, 10 * d2r, 0, 0);
    CHECK(nav::landing_target_to_local(a, st, 10, n, e));
    CHECK_NEAR(e, -10 * std::tan(10 * d2r), 1e-3);
    // Explicit distance along the line of sight wins over the height.
    st = state_at(0, 0, 10, 0, 0, 0);
    a.angle_x = 0; a.angle_y = 0; a.distance = 6;
    CHECK(nav::landing_target_to_local(a, st, 10, n, e));
    CHECK_NEAR(n, 0, 1e-4);
    a.distance = 0;
    CHECK(!nav::landing_target_to_local(a, st, 0.1f, n, e));   // no height, no distance
    a.angle_x = 1.5f;
    CHECK(!nav::landing_target_to_local(a, st, 10, n, e));     // beyond 80 deg
}

nav::GeoOrigin origin() {
    nav::GeoOrigin o;
    o.valid = true;
    o.lat_deg = sim::SimGPS::HOME_LAT;
    o.lon_deg = sim::SimGPS::HOME_LON;
    return o;
}

/** Kinematic landing: the vehicle jumps to every POSITION setpoint and descends at the LAND rate. */
struct Kin {
    nav::Mission mission;
    nav::Navigator nv{&mission};
    fusion::VehicleState st;
    uint32_t ms{100000};
    bool landed{false};
    std::vector<std::string> events;
    Kin() {
        nv.set_origin(origin());
        st = state_at(0, 0, 0, 0, 0, 0);
        nv.set_clock_ms(ms);
        nv.update_home(st, true, 100.0f, false);
        nv.update_home(st, true, 100.0f, true);
        st.altitude_m = 10.0f;
        st.position_ned.z = -10.0f;
    }
    void spot(float n, float e) {
        nav::LandingTargetMeas m;
        m.x = n; m.y = e;
        CHECK(nv.set_landing_target(m, st));
    }
    /** Step `s` seconds; `send` = the companion keeps re-sending the spot every 0.2 s. */
    void run(float s, bool send = false, float sn = 0, float se = 0) {
        for (int i = 0; i < static_cast<int>(s * 100) && !landed; ++i) {
            ms += 10;
            nv.set_clock_ms(ms);
            if (send && i % 20 == 0) spot(sn, se);
            const auto& sp = nv.update(st, landed, 0.01f);
            if (sp.kind == nav::NavSetpoint::Kind::POSITION) {
                st.position_ned.x = sp.north;
                st.position_ned.y = sp.east;
            } else if (sp.kind == nav::NavSetpoint::Kind::LAND) {
                st.position_ned.x = sp.north;
                st.position_ned.y = sp.east;
                st.altitude_m -= sp.descent_rate * 0.01f;
                if (st.altitude_m <= 0.0f) { st.altitude_m = 0.0f; landed = true; nv.update(st, true, 0.01f); }
            }
            st.position_ned.z = -st.altitude_m;
            nav::Navigator::Event ev;
            while (nv.pop_event(ev)) events.push_back(ev.text);
        }
    }
    bool said(const char* needle) const {
        for (const auto& s : events) if (s.find(needle) != std::string::npos) return true;
        return false;
    }
};

void test_navigator_rules() {
    std::printf("-- navigator: when a spot moves the landing\n");
    {   // No companion: LAND goes straight down where it is (unchanged behaviour), no waiting.
        Kin k;
        CHECK(k.nv.start(nav::Navigator::Task::LAND, k.st));
        k.run(30);
        CHECK(k.landed);
        CHECK_NEAR(k.st.position_ned.x, 0, 1e-3);
        CHECK(!k.said("Vision"));
    }
    {   // A spot 4 m east: the landing moves there and touches down on it.
        Kin k;
        k.spot(0, 4);
        CHECK(k.nv.start(nav::Navigator::Task::LAND, k.st));
        k.run(40, true, 0, 4);
        CHECK(k.landed);
        CHECK_NEAR(k.st.position_ned.y, 4, 1e-3);
        CHECK(k.said("Vision: landing spot 4.0 m from plan"));
    }
    {   // Mission LAND at (20, 0): spots sent on the way there are NOT used before
        // the vehicle reaches the planned point (they'd pull it off its route).
        Kin k;
        std::vector<MissionItem> m(1);
        m[0].command = nav::CMD_NAV_LAND;
        m[0].frame = nav::FRAME_GLOBAL_RELATIVE_ALT_INT;
        double lat, lon;
        origin().to_latlon(20, 0, lat, lon);
        m[0].x = nav::to_e7(lat);
        m[0].y = nav::to_e7(lon);
        k.mission.replace(m.data(), 1);
        k.spot(0, 3);   // where it is now, not near the plan
        CHECK(k.nv.start(nav::Navigator::Task::MISSION, k.st));
        k.nv.update(k.st, false, 0.01f);
        CHECK(k.nv.setpoint().kind == nav::NavSetpoint::Kind::POSITION);
        CHECK_NEAR(k.nv.setpoint().north, 20, 0.02);   // still heading to the plan
        CHECK_NEAR(k.nv.setpoint().east, 0, 0.02);
        k.run(40, true, 21, -3);   // near the plan: used once there
        CHECK(k.landed);
        CHECK_NEAR(k.st.position_ned.x, 21, 1e-3);
        CHECK_NEAR(k.st.position_ned.y, -3, 1e-3);
    }
    {   // A spot farther than VLAND_MAX_M is ignored (and the vehicle doesn't wait for ever).
        Kin k;
        k.nv.config().vland_max_m = 10.0f;
        CHECK(k.nv.start(nav::Navigator::Task::LAND, k.st));
        k.run(60, true, 0, 14);
        CHECK(k.landed);
        CHECK_NEAR(k.st.position_ned.y, 0, 1e-3);
        CHECK(k.said("ignored"));
    }
    {   // The spot freezes below VLAND_LOCK_ALT.
        Kin k;
        k.st.altitude_m = 3.0f;
        k.spot(0, 1);
        CHECK(k.nv.start(nav::Navigator::Task::LAND, k.st));
        k.run(2.5f, true, 0, 1);   // 3 m -> ~1.5 m at 0.6 m/s
        CHECK_NEAR(k.st.position_ned.y, 1, 1e-3);
        while (k.st.altitude_m > 1.2f && !k.landed) k.run(0.1f, true, 0, 1);
        k.run(5, true, 0, 1.8f);   // a new spot under 1.5 m: ignored
        CHECK(k.landed);
        CHECK_NEAR(k.st.position_ned.y, 1, 1e-3);
    }
    {   // Companion heard (an earlier spot) but nothing fresh: hover up to VLAND_WAIT, then land as planned.
        Kin k;
        k.nv.config().vland_wait_s = 4.0f;
        k.spot(50, 50);   // old and far: marks the companion as present
        k.ms += 3000;     // ...3 s ago
        k.nv.set_clock_ms(k.ms);
        CHECK(k.nv.start(nav::Navigator::Task::LAND, k.st));
        k.run(3.5f);
        CHECK_NEAR(k.st.altitude_m, 10, 1e-3);    // still hovering, looking
        CHECK(k.said("looking for a landing spot"));
        k.run(40);
        CHECK(k.landed);
        CHECK(k.said("no safe spot seen"));
        CHECK_NEAR(k.st.position_ned.x, 0, 1e-3);
    }
    {   // ...and a spot that turns up while it waits is used.
        Kin k;
        k.spot(50, 50);
        k.ms += 3000;
        CHECK(k.nv.start(nav::Navigator::Task::LAND, k.st));
        k.run(2.0f);
        k.run(40, true, -2, 2);
        CHECK(k.landed);
        CHECK_NEAR(k.st.position_ned.x, -2, 1e-3);
        CHECK_NEAR(k.st.position_ned.y, 2, 1e-3);
    }
    {   // A spot that is still fresh but was sent BEFORE the vehicle got over the planned
        // point (chosen near somewhere else) is not used; the next one is.
        Kin k;
        k.st.position_ned.x = 4.0f;   // RTL lands at home (0, 0), vehicle 4 m away
        CHECK(k.nv.start(nav::Navigator::Task::MISSION, k.st) == false);   // no mission: refused
        k.nv.start(nav::Navigator::Task::RTL, k.st);   // home (0, 0) is within RTL_HOME_RADIUS: lands there
        k.spot(4, 0);                  // sent while still away
        k.run(0.05f);                  // arrives over home (kinematic) within the timeout
        CHECK(!k.nv.vision_landing_active());
        k.run(30, true, 0, -3);        // spots sent from over the point: used
        CHECK(k.landed);
        CHECK_NEAR(k.st.position_ned.y, -3, 1e-3);
    }
    {   // VLAND_ENABLE = 0: spots are ignored.
        Kin k;
        k.nv.config().vland_enable = false;
        CHECK(k.nv.start(nav::Navigator::Task::LAND, k.st));
        k.run(40, true, 0, 4);
        CHECK(k.landed);
        CHECK_NEAR(k.st.position_ned.y, 0, 1e-3);
    }
}

void test_gcs_link_accepts_it() {
    std::printf("-- LANDING_TARGET over the GCS link (a companion behind a MAVLink router)\n");
    rig::Rig r;
    LandingTarget lt;
    lt.frame = 1; lt.position_valid = 1; lt.x = 3; lt.y = 4;
    r.gcs.send(lt);
    r.run_ms(50);
    CHECK(r.vm.get_navigator().landing_targets_received() == 1);
    CHECK_NEAR(r.vm.get_navigator().landing_target_east(), 4, 1e-6);
    CHECK(r.vm.get_navigator().landing_target_fresh());
    r.run_ms(2000);
    CHECK(!r.vm.get_navigator().landing_target_fresh());   // VLAND_TIMEOUT 1.5 s
}

// ------------------------------------------------------------------ closed loop

struct Qd { double w, x, y, z; };
Qd qmul(const Qd& a, const Qd& b) {
    return {a.w * b.w - a.x * b.x - a.y * b.y - a.z * b.z, a.w * b.x + a.x * b.w + a.y * b.z - a.z * b.y,
            a.w * b.y - a.x * b.z + a.y * b.w + a.z * b.x, a.w * b.z + a.x * b.y - a.y * b.x + a.z * b.w};
}
/** A NED vector in the simulated quad's body frame (q is body -> NED, so use q* v q). */
sim::V3 ned_to_body(const sim::QuadModel& quad, const sim::V3& v) {
    const Qd q{quad.q[0], quad.q[1], quad.q[2], quad.q[3]}, qc{q.w, -q.x, -q.y, -q.z};
    const Qd r = qmul(qmul(qc, Qd{0, v.x, v.y, v.z}), q);
    return sim::V3(r.x, r.y, r.z);
}

struct Flight {
    double n{0}, e{0}, ground_h{0};
    bool disarmed{false};
    int collisions{0};
    double max_tilt{0};
    std::vector<std::string> events;
};

/**
 * Mission to (15, 0) at 10 m and LAND there, onto a 3 x 2 m, 1.5 m tall box (a car).
 * companion: 0 none, 1 LOCAL_NED spot, 2 camera angles; the clear spot is (15, 4).
 */
Flight fly_to_car(int companion, bool vland_enable = true) {
    sitl::Rig r(true);
    sim::Terrain terrain;
    sim::Obstacle car;
    car.n = 15; car.e = 0; car.half_n = 1.5; car.half_e = 1.0; car.height = 1.5;
    terrain.obstacles.push_back(car);
    r.quad.terrain = &terrain;
    r.rc_on = false;
    r.vm->get_navigator().config().vland_enable = vland_enable;
    rig::FakeRadio radio;
    comms::CompanionLink link(&radio, r.vm.get());
    Parser companion_rx;   // the companion reads the pose stream
    int poses = 0;

    std::vector<MissionItem> m(3);
    double lat, lon;
    m[0].command = nav::CMD_NAV_TAKEOFF; m[0].z = 10;
    m[1].command = nav::CMD_NAV_WAYPOINT; m[1].z = 10;
    m[2].command = nav::CMD_NAV_LAND;
    nav::GeoOrigin o = origin();
    o.to_latlon(15, 0, lat, lon);
    for (int i = 1; i < 3; ++i) { m[i].x = nav::to_e7(lat); m[i].y = nav::to_e7(lon); }
    for (auto& it : m) it.frame = nav::FRAME_GLOBAL_RELATIVE_ALT_INT;
    r.run(3.0);
    r.vm->get_mission().replace(m.data(), 3);
    CHECK(r.uav->set_mode(vehicles::UAVFlightMode::AUTO));
    std::string why;
    CHECK(r.vm->arm(why));
    Flight f;
    const double spot_n = 15, spot_e = 4;
    uint8_t seq = 0;
    double next_send = r.t;
    while (r.t < 90 && r.vm->is_armed()) {
        r.step();
        link.update(r.hal.time().millis());
        for (uint8_t b : radio.from_vehicle) poses += companion_rx.parse(b) && companion_rx.msg().msgid == LocalPositionNed::ID;
        radio.from_vehicle.clear();
        f.max_tilt = std::fmax(f.max_tilt, std::fmax(std::fabs(r.quad.roll()), std::fabs(r.quad.pitch())) * sitl::RAD2DEG);
        if (companion && r.t >= next_send && -r.quad.pos.z > 2.0) {
            next_send = r.t + 0.2;
            LandingTarget lt;
            if (companion == 1) {
                lt.frame = 1; lt.position_valid = 1; lt.x = float(spot_n); lt.y = float(spot_e);
            } else {
                // What a downward camera sees: the spot's direction in the body frame.
                const sim::V3 b = ned_to_body(r.quad, sim::V3(spot_n - r.quad.pos.x, spot_e - r.quad.pos.y, -r.quad.pos.z));
                if (b.z <= 0.5) continue;
                lt.position_valid = 0;
                lt.angle_x = float(std::atan2(b.y, b.z));
                lt.angle_y = float(std::atan2(-b.x, b.z));
            }
            uint8_t fr[MAX_FRAME];
            const size_t n = pack(fr, seq++, 1, 191, lt);
            radio.to_vehicle.insert(radio.to_vehicle.end(), fr, fr + n);
        }
        nav::Navigator::Event ev;
        while (r.vm->get_navigator().pop_event(ev)) {
            f.events.push_back(ev.text);
            std::printf("    t=%5.1f nav: %s\n", r.t, ev.text);
        }
    }
    f.n = r.quad.pos.x;
    f.e = r.quad.pos.y;
    f.ground_h = terrain.height(f.n, f.e, sim::QuadModel::LEG_RADIUS);
    f.disarmed = !r.vm->is_armed();
    f.collisions = r.quad.collisions;
    CHECK(poses > 100);   // the companion got the pose stream
    std::printf("   touched down at (%.2f, %.2f) on ground %.1f m, disarmed=%d, collisions %d, max tilt %.1f, "
                "%u spots accepted\n",
                f.n, f.e, f.ground_h, f.disarmed, f.collisions, f.max_tilt, link.stats().landing_targets);
    return f;
}

void test_closed_loop() {
    std::printf("-- SITL: mission LAND onto a car, no companion (the hazard is real)\n");
    Flight none = fly_to_car(0);
    CHECK(none.ground_h > 1.0);   // sitting on the car's roof
    std::printf("-- SITL: same, companion sends the clear spot (LOCAL_NED)\n");
    Flight pos = fly_to_car(1);
    CHECK(pos.disarmed);
    CHECK(pos.ground_h == 0.0);
    CHECK(std::hypot(pos.n - 15, pos.e - 4) < 1.0);
    CHECK(pos.collisions == 0);
    CHECK(pos.max_tilt < 30);
    std::printf("-- SITL: same, companion sends camera angles only\n");
    Flight ang = fly_to_car(2);
    CHECK(ang.disarmed);
    CHECK(ang.ground_h == 0.0);
    CHECK(std::hypot(ang.n - 15, ang.e - 4) < 1.0);
    CHECK(ang.collisions == 0);
    std::printf("-- SITL: VLAND_ENABLE = 0 ignores the companion\n");
    Flight off = fly_to_car(1, false);
    CHECK(off.ground_h > 1.0);
}

} // namespace

int main() {
    test_messages();
    test_frames();
    test_navigator_rules();
    test_gcs_link_accepts_it();
    test_closed_loop();
    return test::finish("test_vision_landing");
}
