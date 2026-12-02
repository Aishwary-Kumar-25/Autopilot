#include "nav/navigator.hpp"
#include <algorithm>
#include <cstdarg>
#include <cstdio>
#include <iterator>

namespace autopilot {
namespace nav {

namespace {
constexpr float DEG2RAD_F = 0.0174532925f;
constexpr uint8_t SEV_WARNING = 4, SEV_NOTICE = 5, SEV_INFO = 6;
} // namespace

// ---------------------------------------------------------------- events

void Navigator::post(uint8_t severity, const char* fmt, ...) {
    Event& ev = _events[(_event_head + _event_count) % EVENT_QUEUE];
    if (_event_count == EVENT_QUEUE) _event_head = (_event_head + 1) % EVENT_QUEUE;   // drop the oldest
    else ++_event_count;
    ev.severity = severity;
    va_list ap;
    va_start(ap, fmt);
    std::vsnprintf(ev.text, sizeof(ev.text), fmt, ap);
    va_end(ap);
}

bool Navigator::pop_event(Event& out) {
    if (_event_count == 0) return false;
    out = _events[_event_head];
    _event_head = (_event_head + 1) % EVENT_QUEUE;
    --_event_count;
    return true;
}

void Navigator::push_reached(uint16_t seq) {
    _reached[(_reached_head + _reached_count) % REACHED_QUEUE] = seq;
    if (_reached_count == REACHED_QUEUE) _reached_head = (_reached_head + 1) % REACHED_QUEUE;
    else ++_reached_count;
}

bool Navigator::pop_reached(uint16_t& seq) {
    if (_reached_count == 0) return false;
    seq = _reached[_reached_head];
    _reached_head = (_reached_head + 1) % REACHED_QUEUE;
    --_reached_count;
    return true;
}

Navigator::MissionState Navigator::mission_state() const {
    if (!_mission || _mission->count() == 0) return MissionState::NO_MISSION;
    if (_task == Task::MISSION) return _complete ? MissionState::COMPLETE : MissionState::ACTIVE;
    if (_complete) return MissionState::COMPLETE;
    return _paused ? MissionState::PAUSED : MissionState::NOT_STARTED;
}

// ---------------------------------------------------------------- home

void Navigator::update_home(const fusion::VehicleState& st, bool gps_alt_valid, float gps_alt_msl_m, bool armed) {
    const bool just_armed = armed && !_was_armed;
    _was_armed = armed;
    if (armed && !just_armed && _home_valid) return;   // frozen in flight
    if (!st.position_valid || !_origin.valid) {
        if (!armed) _home_valid = false;
        return;
    }
    _home_n = st.position_ned.x;
    _home_e = st.position_ned.y;
    _home_alt = st.altitude_valid ? st.altitude_m : 0.0f;
    _home_msl_valid = gps_alt_valid;
    _home_msl = gps_alt_valid ? gps_alt_msl_m : 0.0f;
    _home_valid = true;
}

bool Navigator::home_latlon(double& lat, double& lon) const {
    if (!_home_valid || !_origin.valid) return false;
    _origin.to_latlon(_home_n, _home_e, lat, lon);
    return true;
}

// ---------------------------------------------------------------- helpers

float Navigator::item_alt(const MissionItem& it) const {
    if (it.frame == FRAME_GLOBAL || it.frame == FRAME_GLOBAL_INT) {
        // Above mean sea level: relative to the GPS altitude home was taken at.
        return _home_alt + (it.z - (_home_msl_valid ? _home_msl : 0.0f));
    }
    return _home_alt + it.z;
}

void Navigator::item_ne(const MissionItem& it, const fusion::VehicleState& st, float& n, float& e) const {
    if ((it.x == 0 && it.y == 0) || !_origin.valid) {
        n = st.position_ned.x;
        e = st.position_ned.y;
        return;
    }
    _origin.to_ne(from_e7(it.x), from_e7(it.y), n, e);
}

void Navigator::set_position_sp(float n, float e, float alt, float yaw) {
    _sp = NavSetpoint{};
    _sp.kind = NavSetpoint::Kind::POSITION;
    _sp.north = n;
    _sp.east = e;
    _sp.alt = alt;
    _sp.speed = _speed;
    _sp.yaw = yaw;
}

float Navigator::land_rate(const fusion::VehicleState& st) const {
    const float height = st.altitude_m - _home_alt;
    return height > _cfg.land_slow_alt_m ? _cfg.land_speed_high_m_s : _cfg.land_speed_m_s;
}

void Navigator::stop_point(const fusion::VehicleState& st, float& n, float& e) const {
    n = st.position_ned.x;
    e = st.position_ned.y;
    if (_task != Task::NONE && (_sp.kind == NavSetpoint::Kind::POSITION || _sp.kind == NavSetpoint::Kind::TAKEOFF)) {
        const float dn = _sp.north - n, de = _sp.east - e;
        if (dn * dn + de * de <= std::max(_radius, 3.0f) * std::max(_radius, 3.0f)) {
            n = _sp.north;
            e = _sp.east;
            return;
        }
    }
    if (_cfg.ground_vehicle) return;   // a rover stops in well under a metre
    const float vn = st.velocity_ned.x, ve = st.velocity_ned.y;
    const float v = std::sqrt(vn * vn + ve * ve);
    if (v < 0.2f) return;
    const float d = std::min(v * v / (2.0f * std::max(_cfg.brake_accel_m_s2, 0.5f)), 15.0f);
    n += vn / v * d;
    e += ve / v * d;
}

void Navigator::hold_here(const fusion::VehicleState& st, float alt) {
    float n, e;
    stop_point(st, n, e);
    set_position_sp(n, e, alt, NAN);
    _sp.holding = true;
}

// ---------------------------------------------------------------- tasks

bool Navigator::ready_for_mission(const fusion::VehicleState& st, bool on_ground, const char** why) const {
    auto fail = [why](const char* w) { if (why) *why = w; return false; };
    if (!_mission || _mission->count() == 0) return fail("no mission loaded");
    if (!_origin.valid || !st.position_valid) return fail("no position (GPS)");
    if (!_home_valid) return fail("no home position");
    if (on_ground && !_cfg.ground_vehicle) {
        // The first item that moves the vehicle must lift it off the ground first.
        const uint16_t from = (_complete || _mission->current() >= _mission->count()) ? 0 : _mission->current();
        for (uint16_t i = from; i < _mission->count(); ++i) {
            const uint16_t c = _mission->item(i).command;
            if (!is_nav_command(c)) continue;
            if (c == CMD_NAV_TAKEOFF) break;
            return fail("mission must start with TAKEOFF");
        }
    }
    return true;
}

bool Navigator::start(Task t, const fusion::VehicleState& st, const char** why) {
    auto fail = [why](const char* w) { if (why) *why = w; return false; };
    if (t == Task::NONE) {
        stop();
        return true;
    }
    if (!st.position_valid || !_origin.valid) return fail("no position (GPS)");
    if (t == Task::RTL && !_home_valid) return fail("no home position");
    _on_ground = false;
    _hold_forever = false;
    _land_wait_s = 0.0f;
    _dist = 0.0f;
    if (t == Task::MISSION) {
        if (!_mission || _mission->count() == 0) return fail("no mission loaded");
        if (!_home_valid) return fail("no home position");
        uint16_t seq = _mission->current();
        if (_complete || seq >= _mission->count()) {
            seq = 0;
            _fresh = true;
        }
        if (_fresh) {
            std::fill(std::begin(_jump_init), std::end(_jump_init), false);
            _speed = default_speed();
            _fresh = false;
        }
        _complete = false;
        _paused = false;
        _task = Task::MISSION;
        _mission_version = _mission->version();
        post(SEV_INFO, "Mission started at item %u", static_cast<unsigned>(seq));
        enter_item(seq, st);
        return true;
    }
    _speed = default_speed();
    if (_task == Task::MISSION && !_complete) _paused = true;
    _task = t;
    if (t == Task::RTL) {
        begin_rtl(st);
    } else {
        float n, e;
        stop_point(st, n, e);
        start_landing(n, e, st);
    }
    return true;
}

void Navigator::stop() {
    if (_task == Task::MISSION && !_complete) _paused = true;
    _task = Task::NONE;
    _phase = Phase::DONE;
    _on_ground = false;
    _sp = NavSetpoint{};
}

void Navigator::begin_rtl(const fusion::VehicleState& st) {
    _cmd = CMD_NAV_RETURN_TO_LAUNCH;
    _radius = _cfg.wp_radius_m;
    const float dn = _home_n - st.position_ned.x, de = _home_e - st.position_ned.y;
    const float dist = std::sqrt(dn * dn + de * de);
    const float rtl_alt = _home_alt + _cfg.rtl_alt_m;
    float sn, se;
    stop_point(st, sn, se);
    if (dist < _cfg.rtl_home_radius_m) {
        if (_cfg.ground_vehicle) {
            _phase = Phase::DONE;
            _on_ground = true;
            post(SEV_NOTICE, "RTL: at home");
        } else {
            post(SEV_NOTICE, "RTL: at home, landing");
            start_landing(_home_n, _home_e, st);
        }
        return;
    }
    if (!_cfg.ground_vehicle && st.altitude_m < rtl_alt - _cfg.alt_accept_m) {
        _phase = Phase::CLIMB;
        set_position_sp(sn, se, rtl_alt, NAN);
        _sp.holding = true;
        post(SEV_NOTICE, "RTL: climbing to %.0f m", static_cast<double>(_cfg.rtl_alt_m));
    } else {
        _phase = Phase::RETURN;
        set_position_sp(_home_n, _home_e, std::max(st.altitude_m, rtl_alt), NAN);
        post(SEV_NOTICE, "RTL: returning home (%.0f m)", static_cast<double>(dist));
    }
}

void Navigator::start_landing(float north, float east, const fusion::VehicleState& st) {
    _land_plan_n = north;
    _land_plan_e = east;
    _vl_armed = _vl_used = _vl_far_told = _vl_wait_told = _vl_wait_started = _vl_gave_up = false;
    begin_land(north, east, st);
}

void Navigator::begin_land(float north, float east, const fusion::VehicleState& st) {
    _cmd = CMD_NAV_LAND;
    _radius = _cfg.wp_radius_m;
    const float dn = north - st.position_ned.x, de = east - st.position_ned.y;
    if (std::sqrt(dn * dn + de * de) > _radius) {
        // Fly to the landing point at the current altitude first.
        _land_wait_s = 0.0f;
        _phase = Phase::GOTO;
        set_position_sp(north, east, st.altitude_m, NAN);
        return;
    }
    if (_cfg.ground_vehicle) {
        _phase = Phase::DONE;
        _on_ground = true;
        return;
    }
    // Over the landing point: from now on the companion's spot may move it.
    if (!_vl_armed) {
        _vl_armed = true;
        _vl_armed_ms = _now_ms;
    }
    if (wait_for_vision(st)) {
        _phase = Phase::GOTO;
        set_position_sp(north, east, st.altitude_m, NAN);
        _sp.holding = true;
        return;
    }
    // Settle before descending: arriving at speed, the braking overshoot and the
    // swing back would otherwise happen during the descent. Bounded, so a gusty
    // hover that never gets below the limit still lands.
    if (st.position_valid && _land_wait_s < LAND_SETTLE_MAX_S) {
        const float vn = st.velocity_ned.x, ve = st.velocity_ned.y;
        if (vn * vn + ve * ve > LAND_SETTLE_SPEED * LAND_SETTLE_SPEED) {
            _phase = Phase::GOTO;
            set_position_sp(north, east, st.altitude_m, NAN);
            _sp.holding = true;
            return;
        }
    }
    _land_wait_s = 0.0f;
    _phase = Phase::DESCEND;
    _sp = NavSetpoint{};
    _sp.kind = NavSetpoint::Kind::LAND;
    _sp.north = north;
    _sp.east = east;
    _sp.alt = st.altitude_m;
    _sp.descent_rate = land_rate(st);
}

// ---------------------------------------------------------------- vision safe landing

bool Navigator::set_landing_target(const LandingTargetMeas& m, const fusion::VehicleState& st) {
    float n, e;
    if (!landing_target_to_local(m, st, st.altitude_m - _home_alt, n, e)) return false;
    _lt_n = n;
    _lt_e = e;
    _lt_ms = _now_ms;
    ++_lt_count;
    return true;
}

float Navigator::vision_shift_m() const {
    if (!vision_landing_active()) return 0.0f;
    return std::hypot(_sp.north - _land_plan_n, _sp.east - _land_plan_e);
}

bool Navigator::wait_for_vision(const fusion::VehicleState& st) {
    if (!_cfg.vland_enable || _cfg.ground_vehicle || _vl_used || _vl_gave_up || _cfg.vland_wait_s <= 0.0f) return false;
    if (_lt_count == 0 || _now_ms - _lt_ms > COMPANION_RECENT_MS) return false;   // no companion: land as planned
    if (st.altitude_m - _home_alt < _cfg.vland_lock_alt_m) return false;
    if (!_vl_wait_started) {
        _vl_wait_started = true;
        _vl_wait_start_ms = _now_ms;
    }
    const uint32_t waited = _now_ms - _vl_wait_start_ms;
    if (waited >= 1000 && !_vl_wait_told) {   // the companion usually answers within a frame or two
        _vl_wait_told = true;
        post(SEV_INFO, "Vision: looking for a landing spot");
    }
    if (waited < static_cast<uint32_t>(_cfg.vland_wait_s * 1000.0f)) return true;
    _vl_gave_up = true;
    post(SEV_WARNING, "Vision: no safe spot seen, landing as planned");
    return false;
}

void Navigator::apply_vision(const fusion::VehicleState& st) {
    if (!_cfg.vland_enable || _cfg.ground_vehicle || !landing() || !_vl_armed || !st.position_valid) return;
    if (!landing_target_fresh()) return;
    // Only spots the companion picked once the vehicle was over the planned point: one chosen
    // on the way there was the nearest spot to somewhere else.
    if (static_cast<int32_t>(_lt_ms - _vl_armed_ms) < 0) return;
    if (_phase == Phase::DESCEND && st.altitude_m - _home_alt < _cfg.vland_lock_alt_m) return;   // frozen
    const float off = std::hypot(_lt_n - _land_plan_n, _lt_e - _land_plan_e);
    if (off > _cfg.vland_max_m) {
        if (!_vl_far_told) {
            _vl_far_told = true;
            post(SEV_WARNING, "Vision: spot %.0f m from plan ignored", static_cast<double>(off));
        }
        return;
    }
    const float move = std::hypot(_lt_n - _sp.north, _lt_e - _sp.east);
    if (_vl_used && move < 0.2f) return;   // same spot: no jitter
    if (!_vl_used || std::hypot(_lt_n - _vl_told_n, _lt_e - _vl_told_e) > 2.0f) {
        _vl_told_n = _lt_n;
        _vl_told_e = _lt_e;
        post(SEV_NOTICE, "Vision: landing spot %.1f m from plan", static_cast<double>(off));
    }
    _vl_used = true;
    if (_phase == Phase::DESCEND) {
        const float dv = std::hypot(_lt_n - st.position_ned.x, _lt_e - st.position_ned.y);
        if (dv > _radius) {   // too far to slide over while descending: stop, fly over, settle, descend
            begin_land(_lt_n, _lt_e, st);
            return;
        }
    }
    _sp.north = _lt_n;
    _sp.east = _lt_e;
}

void Navigator::enter_item(uint16_t seq, const fusion::VehicleState& st) {
    if (!_mission) return;
    // DO_* items run immediately; bounded so a loop of DO_JUMPs can't hang the loop.
    for (int guard = 0; guard <= Mission::MAX_ITEMS + 1; ++guard) {
        if (seq >= _mission->count()) {
            finish_mission(st);
            return;
        }
        _mission->set_current(seq);
        const MissionItem& it = _mission->item(seq);
        if (!is_nav_command(it.command)) {
            if (it.command == CMD_DO_CHANGE_SPEED) {
                if (it.param2 > 0.0f) {
                    _speed = it.param2;
                    post(SEV_INFO, "Mission: speed %.1f m/s", static_cast<double>(_speed));
                }
            } else if (it.command == CMD_DO_JUMP) {
                const uint16_t target = static_cast<uint16_t>(std::max(0L, std::lround(it.param1)));
                const int repeat = static_cast<int>(std::lround(it.param2));
                if (!_jump_init[seq]) {
                    _jump_init[seq] = true;
                    _jump_left[seq] = static_cast<int16_t>(std::clamp(repeat, -1, 32767));
                }
                if (_jump_left[seq] != 0 && target < _mission->count()) {
                    if (_jump_left[seq] > 0) --_jump_left[seq];
                    post(SEV_INFO, "Mission: jump to item %u", static_cast<unsigned>(target));
                    seq = target;
                    continue;
                }
            } else {
                post(SEV_WARNING, "Mission: item %u (cmd %u) skipped", static_cast<unsigned>(seq),
                     static_cast<unsigned>(it.command));
            }
            ++seq;
            continue;
        }

        // A navigation item.
        _cmd = it.command;
        _hold_s = 0.0f;
        _hold_forever = false;
        _radius = (std::isfinite(it.param2) && it.param2 > 0.0f && it.command == CMD_NAV_WAYPOINT) ? it.param2
                                                                                                    : _cfg.wp_radius_m;
        float n = 0.0f, e = 0.0f;
        item_ne(it, st, n, e);
        const float yaw = (it.command == CMD_NAV_WAYPOINT && std::isfinite(it.param4)) ? it.param4 * DEG2RAD_F : NAN;
        switch (it.command) {
            case CMD_NAV_TAKEOFF:
                if (_cfg.ground_vehicle) {
                    push_reached(seq);
                    ++seq;
                    continue;
                }
                _phase = Phase::GOTO;
                _sp = NavSetpoint{};
                _sp.kind = NavSetpoint::Kind::TAKEOFF;
                _sp.north = st.position_ned.x;   // straight up
                _sp.east = st.position_ned.y;
                _sp.alt = std::max(item_alt(it), _home_alt + 1.0f);
                _sp.speed = _speed;
                post(SEV_INFO, "Mission: takeoff to %.0f m", static_cast<double>(_sp.alt - _home_alt));
                return;
            case CMD_NAV_RETURN_TO_LAUNCH:
                begin_rtl(st);
                return;
            case CMD_NAV_LAND:
                post(SEV_INFO, "Mission: land (item %u)", static_cast<unsigned>(seq));
                start_landing(n, e, st);
                return;
            case CMD_NAV_DELAY:
                _phase = Phase::HOLD;
                _hold_s = std::max(0.0f, it.param1);
                hold_here(st, st.altitude_m);
                return;
            case CMD_NAV_LOITER_UNLIM:
            case CMD_NAV_LOITER_TIME:
            case CMD_NAV_WAYPOINT:
            default:
                _phase = Phase::GOTO;
                set_position_sp(n, e, _cfg.ground_vehicle ? st.altitude_m : item_alt(it), yaw);
                if (it.command == CMD_NAV_LOITER_UNLIM) _hold_forever = true;
                else _hold_s = std::isfinite(it.param1) ? std::max(0.0f, it.param1) : 0.0f;
                post(SEV_INFO, "Mission: %s %u", command_name(it.command), static_cast<unsigned>(seq));
                return;
        }
    }
    finish_mission(st);
}

void Navigator::advance(const fusion::VehicleState& st) {
    enter_item(static_cast<uint16_t>(_mission->current() + 1), st);
}

void Navigator::finish_mission(const fusion::VehicleState& st) {
    if (!_complete) post(SEV_NOTICE, "Mission complete");
    _complete = true;
    _paused = false;
    _fresh = true;
    if (_phase == Phase::DONE && _on_ground) return;   // ended with a landing
    _phase = Phase::DONE;
    _on_ground = _cfg.ground_vehicle;
    // Hold at the last target (multicopter hovers there; rover / boat stop).
    if (_sp.kind != NavSetpoint::Kind::POSITION) hold_here(st, st.altitude_m);
    _sp.holding = true;
}

// ---------------------------------------------------------------- update

const NavSetpoint& Navigator::update(const fusion::VehicleState& st, bool landed, float dt) {
    if (_task == Task::NONE) {
        _sp = NavSetpoint{};
        return _sp;
    }
    // A new plan uploaded while flying it: restart it (item 0; a TAKEOFF already
    // above its altitude completes at once).
    if (_task == Task::MISSION && _mission && _mission->version() != _mission_version) {
        _mission_version = _mission->version();
        if (_mission->count() == 0) {
            post(SEV_WARNING, "Mission cleared: holding");
            _complete = true;
            _phase = Phase::DONE;
            _on_ground = _cfg.ground_vehicle || landed;
            hold_here(st, st.altitude_m);
        } else {
            post(SEV_NOTICE, "New mission: restarting");
            _complete = false;
            std::fill(std::begin(_jump_init), std::end(_jump_init), false);
            _speed = default_speed();
            enter_item(_mission->current(), st);
        }
    }

    apply_vision(st);

    const float dn = _sp.north - st.position_ned.x, de = _sp.east - st.position_ned.y;
    _dist = std::sqrt(dn * dn + de * de);
    _bearing = std::atan2(de, dn);

    switch (_phase) {
        case Phase::GOTO: {
            if (_sp.kind == NavSetpoint::Kind::TAKEOFF) {
                if (st.altitude_m >= _sp.alt - _cfg.alt_accept_m) {
                    push_reached(_mission->current());
                    advance(st);
                }
                break;
            }
            const bool alt_ok = _cfg.ground_vehicle || std::fabs(st.altitude_m - _sp.alt) <= _cfg.alt_accept_m;
            if (_dist > _radius || !alt_ok) break;
            if (_cmd == CMD_NAV_LAND) {          // reached the landing point: descend (once settled)
                _land_wait_s += dt;
                begin_land(_sp.north, _sp.east, st);
                break;
            }
            if (_task == Task::MISSION) push_reached(_mission->current());
            if (_hold_forever || _hold_s > 0.0f) {
                _phase = Phase::HOLD;
                _sp.holding = true;
                break;
            }
            advance(st);
            break;
        }
        case Phase::HOLD:
            _sp.holding = true;
            if (_hold_forever) break;
            _hold_s -= dt;
            if (_hold_s <= 0.0f) advance(st);
            break;
        case Phase::CLIMB:
            if (st.altitude_m >= _sp.alt - _cfg.alt_accept_m) {
                _phase = Phase::RETURN;
                set_position_sp(_home_n, _home_e, _sp.alt, NAN);
                post(SEV_NOTICE, "RTL: returning home");
            }
            break;
        case Phase::RETURN:
            if (_dist <= _radius) {
                if (_cfg.ground_vehicle) {
                    _phase = Phase::DONE;
                    _on_ground = true;
                    post(SEV_NOTICE, "RTL: home");
                } else {
                    post(SEV_NOTICE, "RTL: home, landing");
                    start_landing(_home_n, _home_e, st);
                }
            }
            break;
        case Phase::DESCEND:
            _sp.descent_rate = land_rate(st);
            _sp.alt = st.altitude_m;
            if (landed) {
                _phase = Phase::DONE;
                _on_ground = true;
                post(SEV_NOTICE, "Landed");
            }
            break;
        case Phase::DONE:
            break;
    }

    // A mission whose LAND / RTL item just ended on the ground is complete.
    if (_task == Task::MISSION && _phase == Phase::DONE && _on_ground && !_complete) {
        push_reached(_mission->current());
        finish_mission(st);
    }
    if (_phase == Phase::DONE && _on_ground) {
        const float n = _sp.north, e = _sp.east;
        _sp = NavSetpoint{};
        _sp.kind = NavSetpoint::Kind::IDLE;
        _sp.north = n;
        _sp.east = e;
        _sp.alt = st.altitude_m;
    }
    return _sp;
}

} // namespace nav
} // namespace autopilot
