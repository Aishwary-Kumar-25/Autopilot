#include "sim/sim_bridge.hpp"

#include "comms/vehicle_params.hpp"
#include "control/failsafe.hpp"
#include "nav/geo.hpp"
#include "nav/mission.hpp"
#include "vehicles/uav/uav_vehicle.hpp"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <sstream>

namespace autopilot {
namespace sim {

namespace {

constexpr double RAD2DEG = 57.29577951308232;

/** Tiny JSON writer: just enough for flat numbers, arrays and strings. */
class Json {
public:
    std::string s;
    void raw(const char* t) { s += t; }
    void key(const char* k) {
        comma();
        s += '"';
        s += k;
        s += "\":";
        _first = true;   // the value follows directly, without a comma
    }
    void num(double v) {
        comma();
        if (!std::isfinite(v)) { s += "null"; return; }
        char b[32];
        std::snprintf(b, sizeof(b), "%.7g", v);
        s += b;
    }
    void boolean(bool v) { comma(); s += v ? "true" : "false"; }
    void str(const std::string& v) {
        comma();
        s += '"';
        for (char c : v) {
            if (c == '"' || c == '\\') { s += '\\'; s += c; }
            else if (static_cast<unsigned char>(c) < 0x20) s += ' ';
            else s += c;
        }
        s += '"';
    }
    void arr(const double* v, int n) {
        comma();
        s += '[';
        _first = true;
        for (int i = 0; i < n; ++i) num(v[i]);
        s += ']';
        _first = false;
    }
    void v3(const V3& v) { const double a[3] = {v.x, v.y, v.z}; arr(a, 3); }
    void v3f(const math::Vector3f& v) { const double a[3] = {v.x, v.y, v.z}; arr(a, 3); }
    void begin_obj() { comma(); s += '{'; _first = true; }
    void end_obj() { s += '}'; _first = false; }
    void begin_arr() { comma(); s += '['; _first = true; }
    void end_arr() { s += ']'; _first = false; }

private:
    bool _first{true};
    void comma() {
        if (!_first) s += ',';
        _first = false;
    }
};

const char* health_name(drivers::SensorHealth h) {
    switch (h) {
        case drivers::SensorHealth::HEALTHY: return "HEALTHY";
        case drivers::SensorHealth::DEGRADED: return "DEGRADED";
        case drivers::SensorHealth::FAILED: return "FAILED";
        case drivers::SensorHealth::DISCONNECTED: return "DISCONNECTED";
        default: return "UNINITIALIZED";
    }
}

const char* fault_name(Fault f) {
    switch (f) {
        case Fault::STUCK: return "stuck";
        case Fault::DROPOUT: return "dropout";
        case Fault::GYRO_OFFSET: return "gyro_offset";
        case Fault::NOT_A_NUMBER: return "nan";
        default: return "none";
    }
}

bool parse_fault(const std::string& s, Fault& f) {
    if (s == "none" || s == "ok" || s == "clear") f = Fault::NONE;
    else if (s == "dropout" || s == "dead" || s == "loss") f = Fault::DROPOUT;
    else if (s == "stuck" || s == "frozen") f = Fault::STUCK;
    else if (s == "gyro_offset") f = Fault::GYRO_OFFSET;
    else if (s == "nan") f = Fault::NOT_A_NUMBER;
    else return false;
    return true;
}

std::string failsafe_reason_names(uint8_t r) {
    std::string out;
    auto add = [&](uint8_t bit, const char* n) {
        if (r & bit) { if (!out.empty()) out += '+'; out += n; }
    };
    add(control::FS_RC_LOSS, "rc_loss");
    add(control::FS_BATTERY, "battery");
    add(control::FS_ESTIMATOR, "estimator");
    add(control::FS_NO_IMU, "no_imu");
    add(control::FS_MOTOR, "motor");
    add(control::FS_ENERGY, "energy");
    add(control::FS_GPS_TREND, "gps_trend");
    return out;
}

bool vehicle_from_name(const std::string& v, vehicles::VehicleType& t) {
    if (v == "quad" || v == "uav" || v == "copter" || v == "0") t = vehicles::VehicleType::UAV_MULTICOPTER;
    else if (v == "rover" || v == "ugv" || v == "car" || v == "1") t = vehicles::VehicleType::UGV_GROUND_ROVER;
    else if (v == "sub" || v == "rov" || v == "2") t = vehicles::VehicleType::ROV_SUBMARINE;
    else if (v == "boat" || v == "usv" || v == "3") t = vehicles::VehicleType::USV_SURFACE_BOAT;
    else return false;
    return true;
}

} // namespace

bool SimBridge::open(uint16_t port, double rate_hz, bool any_interface) {
    _period = rate_hz > 0 ? 1.0 / rate_hz : 0.02;
    _sock.follow_sender = true;   // reply to whoever talks to us
    return _sock.open(port, any_interface);
}

void SimBridge::apply_env() {
    if (auto* quad = _world.as<QuadModel>()) {
        quad->wind = _env.wind;
        quad->terrain = _env.terrain.empty() ? nullptr : &_env.terrain;
        if (_env.quad_mass > 0) quad->mass = _env.quad_mass;
        if (_env.quad_max_thrust > 0) quad->max_thrust = _env.quad_max_thrust;
        if (_env.quad_max_rpm > 0) {
            quad->max_rpm = _env.quad_max_rpm;
            for (auto& imu : _s.imu)
                if (imu) imu->vibration_ref_rpm = 0.7 * _env.quad_max_rpm;   // hover ~49 % thrust
        }

        quad->inertia_scale = _env.quad_inertia_scale;
        quad->latency = _env.quad_latency;
        for (int i = 0; i < QuadModel::MAX_MOTORS; ++i) quad->motor_health[i] = _env.motor_health[i];
    }
    if (auto* boat = _world.as<BoatModel>()) boat->current = _env.current;
}

void SimBridge::update(double t) {
    _t = t;
    {
        hal::PWMOutput* pwm = _vm.get_hal() ? _vm.get_hal()->get_pwm() : nullptr;
        const double p = pwm && pwm->is_enabled() && _vm.get_active_actuator_count() > 0 ? pwm->get_channel(0) : 0.0;
        if (_pwm_prev >= 0.0) { _jitter_sum += std::fabs(p - _pwm_prev); ++_jitter_n; }
        _pwm_prev = p;
    }
    // 1) everything that arrived
    char buf[2048];
    for (;;) {
        const int n = _sock.recv(buf, sizeof(buf) - 1, 0);
        if (n < 0) break;
        buf[n] = '\0';
        std::istringstream lines{std::string(buf)};
        std::string line;
        while (std::getline(lines, line)) {
            while (!line.empty() && (line.back() == '\r' || line.back() == ' ')) line.pop_back();
            if (!line.empty()) handle_line(line);
        }
    }
    // 2) scheduled commands that are due, in time then arrival order
    if (!_queue.empty()) {
        std::stable_sort(_queue.begin(), _queue.end(), [](const Scheduled& a, const Scheduled& b) {
            return a.t < b.t || (a.t == b.t && a.seq < b.seq);
        });
        size_t done = 0;
        while (done < _queue.size() && _queue[done].t <= t + 1e-9) {
            std::string msg;
            const bool ok = execute(_queue[done].cmd, msg);
            char when[32];
            std::snprintf(when, sizeof(when), "at %g ", _queue[done].t);
            send_ack(when + _queue[done].cmd, ok, msg);
            ++done;
        }
        _queue.erase(_queue.begin(), _queue.begin() + static_cast<long>(done));
    }
    // 3) telemetry
    if (_sock.has_peer() && t + 1e-9 >= _next_t) {
        send_telemetry();
        _next_t = std::max(_next_t + _period, t);
    }
}

void SimBridge::handle_line(const std::string& line) {
    if (line.rfind("at ", 0) == 0) {
        std::istringstream in(line.substr(3));
        double when = 0;
        if (!(in >> when)) { send_ack(line, false, "usage: at <seconds> <command>"); return; }
        std::string rest;
        std::getline(in, rest);
        rest.erase(0, rest.find_first_not_of(' '));
        if (rest.empty()) { send_ack(line, false, "usage: at <seconds> <command>"); return; }
        _queue.push_back({when, rest, _seq++});
        send_ack(line, true, "scheduled");
        return;
    }
    // Flow control: "seen <t>" = the client has processed telemetry up to t. Silent
    // (no ack), so it costs nothing at high rates.
    if (line.rfind("seen ", 0) == 0) {
        _seen_t = std::atof(line.c_str() + 5);
        _flow = true;
        _seen_wall = std::chrono::steady_clock::now();
        return;
    }
    // A command that acts now (anything but hello / ping / at, incl. "start") lets
    // simulated time run. Scheduled commands don't: "at 0 ..." runs while waiting.
    if (line != "hello" && line != "ping") _started = true;
    std::string msg;
    const bool ok = execute(line, msg);
    send_ack(line, ok, msg);
}

bool SimBridge::execute(const std::string& line, std::string& msg) {
    std::istringstream in(line);
    std::string cmd;
    in >> cmd;
    auto read_v3 = [&](V3& v) -> bool { return static_cast<bool>(in >> v.x >> v.y >> v.z); };
    auto imu_targets = [&](const std::string& which) {
        std::vector<SimIMU*> out;
        if (which == "imu" || which == "imu0" || which == "all") out.push_back(_s.imu[0].get());
        if (which == "imu" || which == "imu1" || which == "all") out.push_back(_s.imu[1].get());
        out.erase(std::remove(out.begin(), out.end(), nullptr), out.end());
        return out;
    };

    if (cmd == "hello" || cmd == "ping") {
        msg = "autopilot_sitl bridge";
        return true;
    }
    if (cmd == "start") {
        msg = "running";
        return true;
    }
    if (cmd == "arm") {
        std::string why;
        if (_vm.arm(why)) { msg = "armed"; return true; }
        msg = why;
        return false;
    }
    if (cmd == "disarm") {
        _vm.disarm();
        msg = "disarmed";
        return true;
    }
    if (cmd == "mode") {
        std::string m;
        in >> m;
        int mode = -1;
        if (!m.empty() && std::isdigit(static_cast<unsigned char>(m[0]))) mode = std::atoi(m.c_str());
        else mode = comms::vehicle_mode_from_name(_vm.get_active_type(), m);
        if (mode < 0) { msg = "unknown mode " + m; return false; }
        const char* why = nullptr;
        if (!comms::set_vehicle_mode(_vm, static_cast<uint32_t>(mode), &why)) {
            msg = std::string("mode ") + m + " refused: " + (why ? why : "not available");
            return false;
        }
        msg = comms::vehicle_mode_name(_vm.get_active_type(), static_cast<uint32_t>(mode));
        return true;
    }
    if (cmd == "mission") {
        // Build a mission in local metres (north east relative to the simulated GPS
        // home), the same items a GCS would upload:
        //   mission clear | takeoff ALT | wp N E ALT [HOLD_S] | speed MPS | rtl | land [N E] | start
        std::string sub;
        in >> sub;
        nav::Mission& ms = _vm.get_mission();
        if (sub == "clear") {
            _mission_items.clear();
            ms.clear();
            msg = "mission cleared";
            return true;
        }
        if (sub == "start") {
            const char* why = nullptr;
            if (!comms::set_vehicle_mode(_vm, comms::MODE_AUTO, &why)) {
                msg = std::string("AUTO refused: ") + (why ? why : "not available");
                return false;
            }
            msg = "AUTO";
            return true;
        }
        nav::GeoOrigin o;
        o.valid = true;
        o.lat_deg = SimGPS::HOME_LAT;
        o.lon_deg = SimGPS::HOME_LON;
        nav::MissionItem it;
        it.frame = nav::FRAME_GLOBAL_RELATIVE_ALT_INT;
        auto put_ne = [&](float n, float e) {
            double lat, lon;
            o.to_latlon(n, e, lat, lon);
            it.x = nav::to_e7(lat);
            it.y = nav::to_e7(lon);
        };
        if (sub == "takeoff") {
            it.command = nav::CMD_NAV_TAKEOFF;
            if (!(in >> it.z)) { msg = "usage: mission takeoff ALT"; return false; }
        } else if (sub == "wp") {
            float n, e;
            it.command = nav::CMD_NAV_WAYPOINT;
            if (!(in >> n >> e >> it.z)) { msg = "usage: mission wp N E ALT [HOLD_S]"; return false; }
            if (!(in >> it.param1)) it.param1 = 0.0f;
            put_ne(n, e);
        } else if (sub == "speed") {
            it.command = nav::CMD_DO_CHANGE_SPEED;
            it.param1 = 1.0f;
            if (!(in >> it.param2)) { msg = "usage: mission speed MPS"; return false; }
            it.param3 = -1.0f;
        } else if (sub == "rtl") {
            it.command = nav::CMD_NAV_RETURN_TO_LAUNCH;
        } else if (sub == "land") {
            float n, e;
            it.command = nav::CMD_NAV_LAND;
            if (in >> n >> e) put_ne(n, e);
        } else {
            msg = "usage: mission clear|takeoff|wp|speed|rtl|land|start";
            return false;
        }
        const auto r = nav::Mission::validate(it, static_cast<uint16_t>(_mission_items.size() + 1));
        if (r != nav::MISSION_ACCEPTED) { msg = "mission item rejected: " + std::to_string(r); return false; }
        _mission_items.push_back(it);
        if (!ms.replace(_mission_items.data(), static_cast<uint16_t>(_mission_items.size()))) {
            _mission_items.pop_back();
            msg = "mission full";
            return false;
        }
        msg = std::to_string(_mission_items.size()) + " items";
        return true;
    }
    if (cmd == "vehicle") {
        std::string v;
        in >> v;
        vehicles::VehicleType type;
        if (!vehicle_from_name(v, type)) { msg = "unknown vehicle " + v; return false; }
        std::string why;
        if (_vm.get_active_type() != type) {
            if (!_vm.switch_vehicle(type, why)) { msg = why; return false; }
            if (_params) _params->apply_all();   // the new vehicle object starts with built-in defaults
        }
        if (_world.sync()) apply_env();
        msg = _vm.get_active_type_name();
        return true;
    }
    if (cmd == "frame") {
        int n = 0;
        in >> n;
        if (_vm.is_armed()) { msg = "disarm first"; return false; }
        bool ok = false;
        if (_vm.get_active_type() == vehicles::VehicleType::UAV_MULTICOPTER) ok = _vm.configure_uav_rotors(static_cast<uint8_t>(n));
        else if (_vm.get_active_type() == vehicles::VehicleType::ROV_SUBMARINE) ok = _vm.configure_rov_thrusters(static_cast<uint8_t>(n));
        if (!ok) { msg = "frame not supported"; return false; }
        if (_world.sync()) apply_env();
        msg = "frame " + std::to_string(n);
        return true;
    }
    if (cmd == "sticks") {
        float v[6]{0, 0, 0, 0, 0, 0};
        int k = 0;
        while (k < 6 && (in >> v[k])) ++k;
        if (k < 4) { msg = "usage: sticks roll pitch yaw throttle [forward lateral]"; return false; }
        for (int i = 0; i < 6; ++i) _env.sticks[i] = std::fmax(-1.0f, std::fmin(1.0f, v[i]));
        _env.sticks_active = true;
        msg = "ok";
        return true;
    }
    if (cmd == "rc") {
        std::string s;
        in >> s;
        if (s == "off" || s == "lost" || s == "loss") _env.rc_lost = true;
        else if (s == "on") _env.rc_lost = false;
        else if (s == "release") _env.sticks_active = false;   // back to joystick / --rc-neutral
        else { msg = "usage: rc off|on|release"; return false; }
        msg = s;
        return true;
    }
    if (cmd == "fault") {
        std::string which, kind;
        in >> which >> kind;
        Fault f;
        if (!parse_fault(kind, f)) { msg = "unknown fault " + kind; return false; }
        if (which.rfind("imu", 0) == 0 || which == "all") {
            auto t = imu_targets(which);
            if (t.empty()) { msg = "unknown sensor " + which; return false; }
            for (auto* i : t) i->set_fault(f);
        } else if (which == "baro") {
            _s.baro->set_fault(f);
        } else if (which == "mag" || which == "compass" || which == "mag1") {
            _s.mag->set_fault(f);
        } else if (which == "mag2" && _s.mag2) {
            _s.mag2->set_fault(f);
        } else if (which == "gps") {
            _s.gps->set_fault(f);
        } else {
            msg = "unknown sensor " + which;
            return false;
        }
        msg = which + " " + fault_name(f);
        return true;
    }
    if (cmd == "gps_offset") { if (!read_v3(_s.gps->pos_offset)) { msg = "usage: gps_offset n e d"; return false; } return true; }
    if (cmd == "gps_drag") {
        // gps_drag a_n a_e [max_speed]: slow spoofer, fake velocity grows at (a_n, a_e) m/s^2
        double an, ae;
        if (!(in >> an >> ae)) { msg = "usage: gps_drag accel_n accel_e [max_speed]"; return false; }
        _s.gps->drag_accel = sim::V3(an, ae, 0.0);
        double mx;
        if (in >> mx) _s.gps->drag_max_speed = mx;
        return true;
    }
    if (cmd == "gps_vel_offset") { if (!read_v3(_s.gps->vel_offset)) { msg = "usage: gps_vel_offset n e d"; return false; } return true; }
    if (cmd == "mag_interference" || cmd == "mag1_interference") {
        // Body-frame field on compass 1 (turns with the vehicle: a hard-iron offset).
        if (!read_v3(_s.mag->interference)) { msg = "usage: mag_interference x y z (gauss, body)"; return false; }
        return true;
    }
    if (cmd == "mag2_interference") {
        if (!_s.mag2) { msg = "no second compass (--compasses 1)"; return false; }
        if (!read_v3(_s.mag2->interference)) { msg = "usage: mag2_interference x y z (gauss, body)"; return false; }
        return true;
    }
    if (cmd == "mag_anomaly") {
        // Ground-fixed field (steel structure, power line): every compass sees it, it does not turn with the vehicle.
        if (!read_v3(_env.mag_anomaly)) { msg = "usage: mag_anomaly n e d (gauss, NED)"; return false; }
        return true;
    }
    if (cmd == "baro_offset") { if (!(in >> _s.baro->offset_m)) { msg = "usage: baro_offset metres"; return false; } return true; }
    if (cmd == "baro_noise") { if (!(in >> _s.baro->noise_m)) { msg = "usage: baro_noise metres"; return false; } return true; }
    if (cmd == "gps_noise") {
        if (!(in >> _s.gps->pos_noise >> _s.gps->vel_noise)) { msg = "usage: gps_noise pos_m vel_m_s [alt_m]"; return false; }
        double a;
        if (in >> a) _s.gps->alt_noise = a;
        return true;
    }
    if (cmd == "max_rpm") {
        if (!(in >> _env.quad_max_rpm) || _env.quad_max_rpm < 0) { msg = "usage: max_rpm RPM (at full thrust)"; return false; }
        apply_env();
        return true;
    }
    if (cmd == "vibration") {
        // vibration imu0|imu1|imu <rad/s at hover> [2nd harmonic ratio]
        std::string which;
        in >> which;
        auto t = imu_targets(which);
        if (t.empty()) { msg = "unknown imu " + which; return false; }
        double a = 0.0, h2 = 0.0;
        if (!(in >> a)) { msg = "usage: vibration imu0|imu1|imu amp_rad_s [h2_ratio]"; return false; }
        in >> h2;
        for (auto* i : t) { i->vibration = std::fmax(0.0, a); i->vibration_h2 = std::fmax(0.0, h2); }
        return true;
    }
    if (cmd == "gyro_bias" || cmd == "accel_noise") {
        std::string which;
        in >> which;
        auto t = imu_targets(which);
        if (t.empty()) { msg = "unknown imu " + which; return false; }
        if (cmd == "gyro_bias") {
            V3 b;
            if (!read_v3(b)) { msg = "usage: gyro_bias imu0|imu1|imu x y z (rad/s)"; return false; }
            for (auto* i : t) i->gyro_bias = math::Vector3f(float(b.x), float(b.y), float(b.z));
        } else {
            double sd;
            if (!(in >> sd)) { msg = "usage: accel_noise imu0|imu1|imu sd"; return false; }
            for (auto* i : t) i->accel_noise = sd;
        }
        return true;
    }
    if (cmd == "motor") {
        int m = 0;
        double h = 1.0;
        if (!(in >> m >> h) || m < 1 || m > 16) { msg = "usage: motor <1..16> <health 0..1>"; return false; }
        _env.motor_health[m - 1] = std::fmax(0.0, std::fmin(1.0, h));
        apply_env();
        msg = "motor " + std::to_string(m);
        return true;
    }
    if (cmd == "obstacle") {
        // obstacle box N E SIZE_N SIZE_E HEIGHT | obstacle cyl N E RADIUS HEIGHT | obstacle clear
        std::string kind;
        in >> kind;
        if (kind == "clear") {
            _env.terrain.obstacles.clear();
            apply_env();
            msg = "obstacles cleared";
            return true;
        }
        Obstacle o;
        bool ok = false;
        if (kind == "box") {
            double sn, se;
            ok = static_cast<bool>(in >> o.n >> o.e >> sn >> se >> o.height) && sn > 0 && se > 0 && o.height > 0;
            o.kind = Obstacle::Kind::BOX;
            o.half_n = sn / 2;
            o.half_e = se / 2;
        } else if (kind == "cyl" || kind == "cylinder") {
            ok = static_cast<bool>(in >> o.n >> o.e >> o.radius >> o.height) && o.radius > 0 && o.height > 0;
            o.kind = Obstacle::Kind::CYLINDER;
        }
        if (!ok) { msg = "usage: obstacle box N E SIZE_N SIZE_E HEIGHT | obstacle cyl N E RADIUS HEIGHT | obstacle clear"; return false; }
        _env.terrain.obstacles.push_back(o);
        apply_env();
        msg = std::to_string(_env.terrain.obstacles.size()) + " obstacles";
        return true;
    }
    if (cmd == "max_ahead") {
        double s;
        if (!(in >> s) || s < 0.02) { msg = "usage: max_ahead SECONDS (>= 0.02)"; return false; }
        _max_ahead_s = s;
        msg = "ok";
        return true;
    }
    if (cmd == "wind") { if (!read_v3(_env.wind)) { msg = "usage: wind n e d (m/s)"; return false; } apply_env(); return true; }
    if (cmd == "current") {
        if (!(in >> _env.current.x >> _env.current.y)) { msg = "usage: current n e (m/s)"; return false; }
        apply_env();
        return true;
    }
    if (cmd == "mass") { if (!(in >> _env.quad_mass)) { msg = "usage: mass kg"; return false; } apply_env(); return true; }
    if (cmd == "max_thrust") { if (!(in >> _env.quad_max_thrust)) { msg = "usage: max_thrust N"; return false; } apply_env(); return true; }
    if (cmd == "inertia_scale") {
        double k = 0;
        if (!(in >> k) || k < 0.2 || k > 5.0) { msg = "usage: inertia_scale k (0.2..5)"; return false; }
        _env.quad_inertia_scale = k;
        apply_env();
        return true;
    }
    if (cmd == "latency") {
        double l = 0;
        if (!(in >> l) || l < 0.0 || l > 0.1) { msg = "usage: latency seconds (0..0.1)"; return false; }
        _env.quad_latency = l;
        apply_env();
        return true;
    }
    if (cmd == "param") {
        std::string name;
        if (!(in >> name)) { msg = "usage: param NAME [value]"; return false; }
        if (!_params) { msg = "no parameter store"; return false; }
        const int i = _params->find(name.c_str());
        if (i < 0) { msg = "no parameter " + name; return false; }
        float v = 0.0f;
        if (in >> v) {
            const auto r = _params->set(static_cast<size_t>(i), v);
            if (r == comms::ParamStore::SetResult::OUT_OF_RANGE) { msg = name + " out of range"; return false; }
            if (r != comms::ParamStore::SetResult::OK) { msg = name + " refused"; return false; }
        }
        char b[64];
        std::snprintf(b, sizeof(b), "%s = %g", name.c_str(), _params->value(static_cast<size_t>(i)));
        msg = b;
        return true;
    }
    if (cmd == "gps_degrade") {
        // gps_degrade SECONDS [to_sats] [to_hdop]: reception fades linearly; "gps_degrade off" restores it
        std::string a;
        in >> a;
        if (a == "off") { _s.gps->restore(); msg = "gps reception restored"; return true; }
        double secs = 0.0;
        try { secs = std::stod(a); } catch (...) { msg = "usage: gps_degrade SECONDS [to_sats] [to_hdop] | off"; return false; }
        int to_sats = 3;
        double to_hdop = 9.0;
        if (in >> to_sats) in >> to_hdop;
        _s.gps->degrade(secs, to_sats, to_hdop);
        msg = "gps degrading";
        return true;
    }
    if (cmd == "gps_quality") {
        int n = 0;
        double h = 0.0;
        if (!(in >> n >> h)) { msg = "usage: gps_quality sats hdop"; return false; }
        _s.gps->degrade(0.0, n, h);
        return true;
    }
    if (cmd == "battery_used") {
        if (!(in >> _bat.used_mah)) { msg = "usage: battery_used mAh"; return false; }
        return true;
    }
    if (cmd == "quit" || cmd == "exit") {
        _env.quit = true;
        msg = "bye";
        return true;
    }
    msg = "unknown command '" + cmd + "'";
    return false;
}

std::string SimBridge::active_faults() const {
    std::string out;
    auto add = [&](const std::string& s) { if (!out.empty()) out += ','; out += s; };
    for (int i = 0; i < 2; ++i) {
        if (!_s.imu[i]) continue;
        if (_s.imu[i]->fault() != Fault::NONE) add("imu" + std::to_string(i) + ":" + fault_name(_s.imu[i]->fault()));
        const auto& b = _s.imu[i]->gyro_bias;
        if (b.x != 0 || b.y != 0 || b.z != 0) add("imu" + std::to_string(i) + ":gyro_bias");
    }
    if (_s.baro->fault() != Fault::NONE) add(std::string("baro:") + fault_name(_s.baro->fault()));
    if (_s.baro->offset_m != 0) add("baro:offset");
    if (_s.mag->fault() != Fault::NONE) add(std::string("mag:") + fault_name(_s.mag->fault()));
    if (_s.mag->interference.norm() > 0) add("mag:interference");
    if (_s.mag2 && _s.mag2->fault() != Fault::NONE) add(std::string("mag2:") + fault_name(_s.mag2->fault()));
    if (_s.mag2 && _s.mag2->interference.norm() > 0) add("mag2:interference");
    if (_env.mag_anomaly.norm() > 0) add("mag:anomaly");
    if (_s.gps->fault() != Fault::NONE) add(std::string("gps:") + fault_name(_s.gps->fault()));
    if (_s.gps->pos_offset.norm() > 0 || _s.gps->vel_offset.norm() > 0 || _s.gps->drag_accel.norm() > 0) add("gps:spoof");
    if (_s.gps->degrading()) add("gps:degrading");
    for (int i = 0; i < 16; ++i) {
        if (_env.motor_health[i] < 1.0) {
            char b[32];
            std::snprintf(b, sizeof(b), "motor%d:%.2f", i + 1, _env.motor_health[i]);
            add(b);
        }
    }
    if (_env.rc_lost) add("rc:lost");
    // Airframe changes (not faults of the firmware's sensors, but labels a dataset needs).
    if (_env.quad_inertia_scale != 1.0) {
        char b[32];
        std::snprintf(b, sizeof(b), "airframe:inertia_x%.2f", _env.quad_inertia_scale);
        add(b);
    }
    if (_env.quad_latency > 0.0) add("airframe:latency");
    return out;
}

void SimBridge::send_ack(const std::string& cmd, bool ok, const std::string& msg) {
    if (!_sock.has_peer()) return;
    Json j;
    j.begin_obj();
    j.key("type"); j.str("ack");
    j.key("t"); j.num(_t);
    j.key("cmd"); j.str(cmd);
    j.key("ok"); j.boolean(ok);
    j.key("msg"); j.str(msg);
    j.end_obj();
    _sock.send(j.s);
}

void SimBridge::send_telemetry() {
    const SimBody& b = _world.body();
    const auto& st = _vm.get_latest_state();
    auto* veh = _vm.get_active_vehicle();
    const uint32_t mode = comms::get_vehicle_mode(_vm);
    Json j;
    j.begin_obj();
    j.key("type"); j.str("telem");
    j.key("t"); j.num(_t);
    j.key("seq"); j.num(_sent);
    j.key("vehicle"); j.str(_vm.get_active_type_name());
    j.key("body"); j.str(b.name());
    j.key("armed"); j.boolean(_vm.is_armed());
    j.key("mode"); j.num(mode);
    j.key("mode_name"); j.str(comms::vehicle_mode_name(_vm.get_active_type(), mode));

    j.key("truth");
    j.begin_obj();
    j.key("pos"); j.v3(b.pos);
    j.key("vel"); j.v3(b.vel);
    j.key("q"); j.arr(b.q, 4);
    const double rpy[3] = {b.roll() * RAD2DEG, b.pitch() * RAD2DEG, b.yaw() * RAD2DEG};
    j.key("rpy"); j.arr(rpy, 3);
    j.key("omega"); j.v3(b.omega);
    j.key("accel"); j.v3(b.accel_ned);
    j.end_obj();

    j.key("est");
    j.begin_obj();
    const double eq[4] = {st.attitude_q.q0, st.attitude_q.q1, st.attitude_q.q2, st.attitude_q.q3};
    j.key("q"); j.arr(eq, 4);
    const double erpy[3] = {st.euler_rad.x * RAD2DEG, st.euler_rad.y * RAD2DEG, st.euler_rad.z * RAD2DEG};
    j.key("rpy"); j.arr(erpy, 3);
    j.key("omega"); j.v3f(st.angular_velocity);
    j.key("alt"); j.num(st.altitude_m);
    j.key("vz_up"); j.num(st.vertical_velocity_m_s);
    j.key("pos"); j.v3f(st.position_ned);
    j.key("vel"); j.v3f(st.velocity_ned);
    j.key("gyro_bias"); j.v3f(st.gyro_bias);
    j.key("att_valid"); j.boolean(st.attitude_valid);
    j.key("alt_valid"); j.boolean(st.altitude_valid);
    j.key("pos_valid"); j.boolean(st.position_valid);
    j.key("att_source"); j.num(st.attitude_source);
    j.key("tilt_aiding"); j.num(st.tilt_aiding);
    j.key("alt_source"); j.num(st.alt_source);
    j.key("gps_rejected"); j.boolean(st.gps_rejected);
    j.key("gps_glitches"); j.num(st.gps_glitches);
    j.key("drag_disagree"); j.num(st.drag_tilt_disagree_deg);
    j.key("gps_spoof"); j.boolean(st.gps_spoof_suspected);
    // Backup estimator and the selector's view
    j.key("att_disagree"); j.num(st.att_disagree_deg);
    j.key("ref_err_primary"); j.num(st.att_ref_err_deg[0]);
    j.key("ref_err_backup"); j.num(st.att_ref_err_deg[1]);
    j.key("rate_err_primary"); j.num(st.rate_ref_err[0]);
    j.key("rate_err_backup"); j.num(st.rate_ref_err[1]);
    if (auto* fu = _vm.get_fusion()) {
        const auto& bq = fu->backup().attitude();
        const double bqa[4] = {bq.q0, bq.q1, bq.q2, bq.q3};
        j.key("backup_q"); j.arr(bqa, 4);
        j.key("backup_imu"); j.str(fu->backup_imu() ? fu->backup_imu()->name() : "");
        j.key("att_switches"); j.num(fu->estimator_switches());
    }

    j.key("mag_used"); j.num(st.mag_in_use ? 1 : 0);
    j.key("mag_incons"); j.num(st.mag_inconsistent);
    j.key("mag_relearns"); j.num(st.mag_relearns);
    j.end_obj();

    // Raw sensor readings, exactly what the firmware's drivers handed to the estimator.
    j.key("imu");
    j.begin_arr();
    for (int i = 0; i < 2; ++i) {
        if (!_s.imu[i]) continue;
        j.begin_obj();
        j.key("name"); j.str(_s.imu[i]->name());
        j.key("accel"); j.v3f(_s.imu[i]->get_accel());
        j.key("gyro"); j.v3f(_s.imu[i]->get_gyro());
        j.end_obj();
    }
    j.end_arr();
    j.key("baro");
    j.begin_obj();
    j.key("alt"); j.num(_s.baro->get_altitude_m());
    j.key("pressure"); j.num(_s.baro->get_pressure_pa());
    j.end_obj();
    j.key("mag"); j.v3f(_s.mag->get_field_gauss());
    if (_s.mag2) { j.key("mag2"); j.v3f(_s.mag2->get_field_gauss()); }
    // Per compass: the firmware's checks and learning, and (sim truth) the calibration
    // error still left: injected interference minus the offset the firmware applied.
    if (auto* fu = _vm.get_fusion()) {
        const auto& cm = fu->compass_monitor();
        j.key("compass");
        j.begin_arr();
        for (int i = 0; i < cm.count(); ++i) {
            const auto& cs = cm.status(i);
            const SimCompass* sc = _s.mag.get() == cs.sensor ? _s.mag.get() : (_s.mag2.get() == cs.sensor ? _s.mag2.get() : nullptr);
            j.begin_obj();
            j.key("name"); j.str(cs.sensor ? cs.sensor->name() : "");
            j.key("ok"); j.num(cs.sample_ok ? 1 : 0);
            j.key("incons"); j.num(cs.inconsistent ? 1 : 0);
            j.key("ratio"); j.num(cs.field_ratio);
            j.key("dip_err"); j.num(cs.dip_err_deg);
            j.key("hdg_innov"); j.num(cs.heading_innov_deg);
            j.key("pair_err"); j.num(cs.pair_err_deg);
            j.key("learned"); j.v3f(cs.learned_offset);
            j.key("learned_std"); j.v3f(cs.offset_std);
            j.key("relearns"); j.num(cs.relearns);
            j.key("offset"); j.v3f(cs.sensor->get_cal_offset());
            if (sc) { j.key("cal_err"); j.num(sc->calibration_error().length()); }
            j.end_obj();
        }
        j.end_arr();
    }
    const auto& g = _s.gps->get_data();
    j.key("gps");
    j.begin_obj();
    j.key("fix"); j.num(g.fix_type);
    j.key("sats"); j.num(g.satellites);
    j.key("hdop"); j.num(g.hdop);
    j.key("lat"); j.num(g.latitude_deg);
    j.key("lon"); j.num(g.longitude_deg);
    j.key("alt"); j.num(g.altitude_msl_m);
    j.key("vel"); j.v3f(g.velocity_ned);
    j.end_obj();

    auto* sm = _vm.get_sensors();
    j.key("active");
    j.begin_obj();
    j.key("imu"); j.str(sm->get_active_imu() ? sm->get_active_imu()->name() : "");
    j.key("baro"); j.str(sm->get_active_baro() ? sm->get_active_baro()->name() : "");
    j.key("mag"); j.str(sm->get_active_compass() ? sm->get_active_compass()->name() : "");
    j.key("gps"); j.str(sm->get_active_gps() ? sm->get_active_gps()->name() : "");
    j.end_obj();
    j.key("health");
    j.begin_obj();
    for (const auto& s : sm->get_all_sensors()) {
        j.key(s->name());
        j.str(health_name(s->health()));
    }
    j.end_obj();

    // Outputs
    j.key("pwm");
    j.begin_arr();
    hal::PWMOutput* pwm = _vm.get_hal() ? _vm.get_hal()->get_pwm() : nullptr;
    const int n = _vm.get_active_actuator_count();
    for (int i = 0; i < n; ++i) j.num(pwm && pwm->is_enabled() ? pwm->get_channel(static_cast<uint8_t>(i)) : 0);
    j.end_arr();
    double rc[6];
    for (int i = 0; i < 6; ++i) rc[i] = _env.sticks[i];
    j.key("sticks"); j.arr(rc, 6);

    vehicles::UAVVehicle* uav = nullptr;
    if constexpr (cfg::VEHICLE_UAV) uav = dynamic_cast<vehicles::UAVVehicle*>(veh);
    // Rate-loop gyro filters (multicopter) and how much vibration reaches the motors.
    j.key("filters");
    j.begin_obj();
    j.key("pwm_jitter"); j.num(_jitter_n ? _jitter_sum / _jitter_n : 0.0);
    _jitter_sum = 0.0;
    _jitter_n = 0;
    if constexpr (cfg::VEHICLE_UAV) {
        if (uav) {
            const auto& fs = uav->gyro_filters().status();
            j.key("lag_deg"); j.num(fs.lag_deg);
            j.key("unclamped_lag_deg"); j.num(fs.unclamped_lag_deg);
            j.key("lpf_hz"); j.num(fs.lpf_hz);
            j.key("motor_hz"); j.num(fs.motor_hz);
            double hz[control::GyroFilterBank::NUM_NOTCHES];
            for (int k = 0; k < control::GyroFilterBank::NUM_NOTCHES; ++k) hz[k] = fs.notch[k].active ? fs.notch[k].hz : 0.0;
            j.key("notch_hz"); j.arr(hz, control::GyroFilterBank::NUM_NOTCHES);
            j.key("clamps"); j.num(fs.clamp_events);
        }
    }
    j.end_obj();
    // Pub/sub: CRITICAL topic deadline misses (flight-loop data that went stale).
    j.key("topics");
    j.begin_obj();
    _vm.topics().check(_vm.get_hal() && _vm.get_hal()->get_time() ? _vm.get_hal()->get_time()->micros() : 0);
    j.key("critical_misses"); j.num(_vm.topics().tier(system::Priority::CRITICAL).misses);
    j.key("critical_worst_gap_ms"); j.num(_vm.topics().tier(system::Priority::CRITICAL).worst_age_us * 1e-3);
    j.end_obj();

    {   // ground under the vehicle (obstacles) and vision safe landing state
        auto* quad = _world.as<QuadModel>();
        j.key("ground_h"); j.num(_env.terrain.height(b.pos.x, b.pos.y, QuadModel::LEG_RADIUS));
        j.key("collisions"); j.num(quad ? quad->collisions : 0);
        auto& nv = _vm.get_navigator();
        j.key("vland");
        j.begin_obj();
        j.key("rx"); j.num(nv.landing_targets_received());
        j.key("fresh"); j.boolean(nv.landing_target_fresh());
        const double lt[2] = {nv.landing_target_north(), nv.landing_target_east()};
        j.key("target"); j.arr(lt, 2);
        j.key("landing"); j.boolean(nv.landing());
        j.key("active"); j.boolean(nv.vision_landing_active());
        j.key("shift"); j.num(nv.vision_shift_m());
        const double sp[2] = {nv.setpoint().north, nv.setpoint().east};
        j.key("sp"); j.arr(sp, 2);
        j.end_obj();
    }
    int motor_failed = 0;   // 1-based, 0 = none
    if constexpr (cfg::VEHICLE_UAV) {
        if (uav) motor_failed = uav->last_failed_motor() + 1;
    }
    j.key("motor_failed"); j.num(motor_failed);
    if constexpr (cfg::VEHICLE_UAV) {
        if (uav) {
            // In-flight adaptive tuning: state 0 off, 1 learning, 2 tuned, 3 fallback (saved gains);
            // gain multipliers on the saved gains; identified effectiveness; oscillation RMS.
            using vehicles::UAVPid;
            j.key("tune");
            j.begin_obj();
            j.key("state"); j.num(static_cast<int>(uav->tune_state()));
            j.key("roll"); j.num(uav->tune_scale(UAVPid::ROLL_RATE));
            j.key("pitch"); j.num(uav->tune_scale(UAVPid::PITCH_RATE));
            j.key("yaw"); j.num(uav->tune_scale(UAVPid::YAW_RATE));
            j.key("climb"); j.num(uav->tune_scale(UAVPid::CLIMB_RATE));
            j.key("b_roll"); j.num(uav->tune_axis(0).effectiveness());
            j.key("b_pitch"); j.num(uav->tune_axis(1).effectiveness());
            j.key("b_yaw"); j.num(uav->tune_axis(2).effectiveness());
            float osc = 0.0f;
            for (int i = 0; i < 3; ++i) osc = std::max(osc, uav->tune_axis(i).oscillation_rms());
            j.key("osc"); j.num(osc);
            j.end_obj();
        }
    }
    if (veh) {
        const auto& fs = veh->get_failsafe();
        static const char* names[] = {"NONE", "LAND", "TERMINATE"};
        j.key("failsafe");
        j.begin_obj();
        j.key("action"); j.str(names[std::min<int>(2, static_cast<int>(fs.action()))]);
        j.key("reasons"); j.str(failsafe_reason_names(fs.reasons()));
        j.end_obj();
    }
    j.key("battery");
    j.begin_obj();
    j.key("v"); j.num(_bat.voltage);
    j.key("a"); j.num(_bat.current_a);
    j.key("pct"); j.num(_bat.remaining_pct());
    j.key("used_mah"); j.num(_bat.used_mah);
    j.end_obj();
    {
        // Predictive failsafe: what it expects (negative = not available yet).
        const auto& pf = _vm.get_predictor();
        const auto& ps = pf.status();
        j.key("predict");
        j.begin_obj();
        j.key("time_home"); j.num(ps.time_home_s);
        j.key("current"); j.num(ps.current_avg_a);
        j.key("mah_needed"); j.num(ps.mah_needed);
        j.key("mah_left"); j.num(ps.mah_left);
        j.key("time_to_low_v"); j.num(ps.time_to_low_v_s);
        j.key("r_int"); j.num(ps.r_internal_ohm);
        j.key("gps_time_left"); j.num(ps.gps_time_left_s);
        j.key("reasons"); j.str(failsafe_reason_names(pf.reasons()));
        j.end_obj();
    }
    j.key("env");
    j.begin_obj();
    j.key("wind"); j.v3(_env.wind);
    j.key("current"); j.v3(_env.current);
    j.end_obj();
    {
        const auto& ms = _vm.get_mission();
        auto& nv = _vm.get_navigator();
        static const char* states[] = {"UNKNOWN", "NO_MISSION", "NOT_STARTED", "ACTIVE", "PAUSED", "COMPLETE"};
        static const char* tasks[] = {"NONE", "MISSION", "RTL", "LAND"};
        j.key("mission");
        j.begin_obj();
        j.key("count"); j.num(ms.count());
        j.key("seq"); j.num(nv.current_seq());
        j.key("state"); j.str(states[std::min<int>(5, static_cast<int>(nv.mission_state()))]);
        j.key("task"); j.str(tasks[std::min<int>(3, static_cast<int>(nv.task()))]);
        j.key("home_valid"); j.boolean(nv.home_valid());
        j.key("home_ne");
        const double h[2] = {nv.home_north(), nv.home_east()};
        j.arr(h, 2);
        j.key("dist"); j.num(nv.distance_to_target());
        j.end_obj();
    }
    j.key("faults"); j.str(active_faults());
    j.end_obj();
    _sock.send(j.s);
    ++_sent;
}

} // namespace sim
} // namespace autopilot
