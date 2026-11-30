/**
 * GcsLink, part 2: the MAVLink mission protocol, mission commands and the
 * navigation telemetry (MISSION_CURRENT, HOME_POSITION, NAV_CONTROLLER_OUTPUT,
 * AVAILABLE_MODES). See comms/gcs_link.hpp and docs/MISSIONS.md.
 *
 * Upload (GCS -> vehicle), as QGroundControl does it:
 *   GCS  MISSION_COUNT(n)
 *   us   MISSION_REQUEST_INT(0)      GCS  MISSION_ITEM_INT(0)
 *   ...  (each item validated as it arrives; a bad one ends the upload with its error)
 *   us   MISSION_ACK(ACCEPTED)       -> the new plan replaces the old one, all at once
 * A missing item is requested again every 1.5 s, five times, then the upload is
 * abandoned (MISSION_ACK OPERATION_CANCELLED) and the old plan is kept.
 *
 * Download (vehicle -> GCS):
 *   GCS  MISSION_REQUEST_LIST        us  MISSION_COUNT(n)
 *   GCS  MISSION_REQUEST_INT(i)      us  MISSION_ITEM_INT(i)     ... GCS MISSION_ACK
 */
#include "comms/gcs_link.hpp"
#include "comms/vehicle_params.hpp"
#include "nav/geo.hpp"
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>

namespace autopilot {
namespace comms {

using namespace mavlink;

namespace {
constexpr float RAD2DEG_F = 57.2957795f;

nav::MissionItem from_int(const MissionItemInt& m) {
    nav::MissionItem it;
    it.command = m.command;
    it.frame = m.frame;
    it.autocontinue = m.autocontinue;
    it.param1 = m.param1; it.param2 = m.param2; it.param3 = m.param3; it.param4 = m.param4;
    it.x = m.x; it.y = m.y; it.z = m.z;
    return it;
}

nav::MissionItem from_float(const MissionItemFloat& m) {
    nav::MissionItem it;
    it.command = m.command;
    it.autocontinue = m.autocontinue;
    it.param1 = m.param1; it.param2 = m.param2; it.param3 = m.param3; it.param4 = m.param4;
    it.z = m.z;
    // Float lat/lon in degrees -> degE7. The frame is stored as its _INT twin, so a
    // later MISSION_ITEM_INT download says what it holds.
    if (nav::is_global_frame(m.frame)) {
        it.x = nav::to_e7(m.x);
        it.y = nav::to_e7(m.y);
        it.frame = m.frame == nav::FRAME_GLOBAL ? nav::FRAME_GLOBAL_INT
                 : m.frame == nav::FRAME_GLOBAL_RELATIVE_ALT ? nav::FRAME_GLOBAL_RELATIVE_ALT_INT : m.frame;
    } else {
        it.x = static_cast<int32_t>(m.x);
        it.y = static_cast<int32_t>(m.y);
        it.frame = m.frame;
    }
    return it;
}

const char* mission_result_name(uint8_t r) {
    switch (r) {
        case nav::MISSION_UNSUPPORTED_FRAME: return "unsupported frame";
        case nav::MISSION_UNSUPPORTED: return "unsupported command";
        case nav::MISSION_NO_SPACE: return "too many items";
        case nav::MISSION_INVALID_PARAM1: return "bad param1";
        case nav::MISSION_INVALID_PARAM2: return "bad param2";
        case nav::MISSION_INVALID_PARAM5_X: return "bad latitude";
        case nav::MISSION_INVALID_PARAM6_Y: return "bad longitude";
        case nav::MISSION_INVALID_PARAM7: return "bad altitude";
        case nav::MISSION_INVALID_SEQUENCE: return "out of sequence";
        default: return "error";
    }
}
} // namespace

bool GcsLink::mission_mode_active() const {
    if (!_vm) return false;
    const auto* v = const_cast<vehicles::VehicleManager*>(_vm)->get_active_vehicle();
    return v && v->rc_optional();   // AUTO / RTL / LAND fly themselves
}

// ---------------------------------------------------------------- receive

bool GcsLink::handle_mission(const Message& msg) {
    nav::Mission& mission = _vm->get_mission();
    switch (msg.msgid) {
        case MissionCount::ID: {
            const auto m = MissionCount::decode(msg.payload);
            if (!for_us(m.target_system, m.target_component)) return true;
            if (m.mission_type != MAV_MISSION_TYPE_MISSION) {
                // No geofence / rally storage: an empty list is fine, anything else is refused.
                send_mission_ack(msg.sysid, msg.compid, m.count == 0 ? nav::MISSION_ACCEPTED : nav::MISSION_UNSUPPORTED,
                                 m.mission_type);
                return true;
            }
            if (m.count > nav::Mission::MAX_ITEMS) {
                char t[51];
                std::snprintf(t, sizeof(t), "Mission too long: %u items (max %u)", static_cast<unsigned>(m.count),
                              static_cast<unsigned>(nav::Mission::MAX_ITEMS));
                send_statustext(MAV_SEVERITY_WARNING, t);
                send_mission_ack(msg.sysid, msg.compid, nav::MISSION_NO_SPACE, m.mission_type);
                return true;
            }
            if (m.count == 0) {
                _mup.active = false;
                mission.clear();
                send_mission_ack(msg.sysid, msg.compid, nav::MISSION_ACCEPTED, m.mission_type);
                send_statustext(MAV_SEVERITY_INFO, "Mission cleared");
                return true;
            }
            // A new MISSION_COUNT restarts any upload in progress.
            _mup = MissionUpload{};
            _mup.active = true;
            _mup.count = m.count;
            _mup.next = 0;
            _mup.sysid = msg.sysid;
            _mup.compid = msg.compid;
            mission_request_next();
            return true;
        }
        case MissionItemInt::ID: {
            const auto m = MissionItemInt::decode(msg.payload);
            if (!for_us(m.target_system, m.target_component)) return true;
            mission_upload_item(from_int(m), m.seq, m.mission_type, msg.sysid, msg.compid, false);
            return true;
        }
        case MissionItemFloat::ID: {
            const auto m = MissionItemFloat::decode(msg.payload);
            if (!for_us(m.target_system, m.target_component)) return true;
            mission_upload_item(from_float(m), m.seq, m.mission_type, msg.sysid, msg.compid, true);
            return true;
        }
        case MissionRequestList::ID: {
            const auto m = MissionRequestList::decode(msg.payload);
            if (!for_us(m.target_system, m.target_component)) return true;
            MissionCount c;
            c.count = m.mission_type == MAV_MISSION_TYPE_MISSION ? mission.count() : 0;
            c.target_system = msg.sysid;
            c.target_component = msg.compid;
            c.mission_type = m.mission_type;
            send(c);
            return true;
        }
        case MissionRequestInt::ID:
        case MissionRequest::ID: {
            const auto m = MissionRequestInt::decode(msg.payload);   // same layout
            if (!for_us(m.target_system, m.target_component)) return true;
            if (m.mission_type != MAV_MISSION_TYPE_MISSION || m.seq >= mission.count()) {
                send_mission_ack(msg.sysid, msg.compid, nav::MISSION_INVALID_SEQUENCE, m.mission_type);
                return true;
            }
            send_mission_item(m.seq, msg.sysid, msg.compid, msg.msgid == MissionRequest::ID);
            return true;
        }
        case MissionClearAll::ID: {
            const auto m = MissionClearAll::decode(msg.payload);
            if (!for_us(m.target_system, m.target_component)) return true;
            if (m.mission_type == MAV_MISSION_TYPE_MISSION || m.mission_type == MAV_MISSION_TYPE_ALL) {
                _mup.active = false;
                mission.clear();
                send_statustext(MAV_SEVERITY_INFO, "Mission cleared");
            }
            send_mission_ack(msg.sysid, msg.compid, nav::MISSION_ACCEPTED, m.mission_type);
            return true;
        }
        case MissionSetCurrent::ID: {
            const auto m = MissionSetCurrent::decode(msg.payload);
            if (!for_us(m.target_system, m.target_component)) return true;
            const float p[7] = {static_cast<float>(m.seq), 0, 0, 0, 0, 0, 0};
            handle_mission_command(MAV_CMD_DO_SET_MISSION_CURRENT, p);
            send_mission_current();   // the answer to MISSION_SET_CURRENT
            return true;
        }
        case MissionAck::ID:
            return true;   // end of a download: nothing to do
        default:
            return false;
    }
}

void GcsLink::mission_upload_item(const nav::MissionItem& it, uint16_t seq, uint8_t mission_type, uint8_t src_sys,
                                  uint8_t src_comp, bool legacy) {
    if (mission_type != MAV_MISSION_TYPE_MISSION) return;
    if (!_mup.active || src_sys != _mup.sysid || src_comp != _mup.compid) return;   // not part of an upload
    if (seq != _mup.next) {
        // A late duplicate of the previous item: ask for the one we want again.
        if (seq < _mup.next) mission_request_next();
        return;
    }
    const nav::MissionResult r = nav::Mission::validate(it, _mup.count);
    if (r != nav::MISSION_ACCEPTED) {
        char t[51];
        std::snprintf(t, sizeof(t), "Mission item %u: %s", static_cast<unsigned>(seq), mission_result_name(r));
        send_statustext(MAV_SEVERITY_WARNING, t);
        send_mission_ack(src_sys, src_comp, r, mission_type);
        _mup.active = false;   // the old mission stays
        return;
    }
    _mup.legacy = legacy;
    _upload_items[seq] = it;
    ++_mup.next;
    _mup.retries = 0;
    if (_mup.next < _mup.count) {
        mission_request_next();
        return;
    }
    // Complete: swap the whole plan in at once.
    _mup.active = false;
    nav::Mission& mission = _vm->get_mission();
    mission.replace(_upload_items, _mup.count);
    send_mission_ack(src_sys, src_comp, nav::MISSION_ACCEPTED, mission_type);
    char t[51];
    std::snprintf(t, sizeof(t), "Mission received: %u items", static_cast<unsigned>(mission.count()));
    send_statustext(MAV_SEVERITY_INFO, t);
    send_mission_current();
}

void GcsLink::mission_request_next() {
    _mup.last_ms = now();
    if (_mup.last_ms == 0) _mup.last_ms = 1;
    if (_mup.legacy) {
        MissionRequest r;
        r.seq = _mup.next;
        r.target_system = _mup.sysid;
        r.target_component = _mup.compid;
        r.mission_type = MAV_MISSION_TYPE_MISSION;
        send(r);
    } else {
        MissionRequestInt r;
        r.seq = _mup.next;
        r.target_system = _mup.sysid;
        r.target_component = _mup.compid;
        r.mission_type = MAV_MISSION_TYPE_MISSION;
        send(r);
    }
}

void GcsLink::mission_update(uint32_t now_ms) {
    if (!_mup.active || now_ms - _mup.last_ms < MISSION_TIMEOUT_MS) return;
    if (_mup.retries >= MISSION_RETRIES) {
        send_mission_ack(_mup.sysid, _mup.compid, nav::MISSION_OPERATION_CANCELLED, MAV_MISSION_TYPE_MISSION);
        send_statustext(MAV_SEVERITY_WARNING, "Mission upload timed out");
        _mup.active = false;
        return;
    }
    ++_mup.retries;
    mission_request_next();
}

// ---------------------------------------------------------------- commands

uint8_t GcsLink::handle_mission_command(uint16_t command, const float p[7]) {
    auto* v = _vm->get_active_vehicle();
    const bool ground = _vm->get_active_type() != vehicles::VehicleType::UAV_MULTICOPTER;
    switch (command) {
        case MAV_CMD_MISSION_START: {
            // param1 = first item (0 = from the current one); param2 (last item) not supported.
            nav::Mission& mission = _vm->get_mission();
            if (mission.count() == 0) {
                send_statustext(MAV_SEVERITY_WARNING, "Mission start refused: no mission loaded");
                return MAV_RESULT_DENIED;
            }
            const int first = static_cast<int>(std::lround(p[0]));
            if (first > 0 && !mission.set_current(static_cast<uint16_t>(first))) return MAV_RESULT_DENIED;
            if (get_vehicle_mode(*_vm) == MODE_AUTO && v && v->is_armed()) {
                // Already in AUTO: restart from the (possibly new) current item.
                const char* why = nullptr;
                return _vm->get_navigator().start(nav::Navigator::Task::MISSION, _vm->get_latest_state(), &why)
                           ? MAV_RESULT_ACCEPTED : MAV_RESULT_FAILED;
            }
            return set_custom_mode(MODE_AUTO) ? MAV_RESULT_ACCEPTED : MAV_RESULT_DENIED;
        }
        case MAV_CMD_NAV_RETURN_TO_LAUNCH:
            return set_custom_mode(MODE_RTL) ? MAV_RESULT_ACCEPTED : MAV_RESULT_DENIED;
        case MAV_CMD_NAV_LAND:
            if (ground) return set_custom_mode(MODE_POS_HOLD) ? MAV_RESULT_ACCEPTED : MAV_RESULT_DENIED;  // rover: stop
            return set_custom_mode(MODE_LAND) ? MAV_RESULT_ACCEPTED : MAV_RESULT_DENIED;
        case MAV_CMD_DO_SET_MISSION_CURRENT: {
            nav::Mission& mission = _vm->get_mission();
            const int seq = static_cast<int>(std::lround(p[0]));
            if (seq < 0 || !mission.set_current(static_cast<uint16_t>(seq))) {
                send_statustext(MAV_SEVERITY_WARNING, "Mission: no such item");
                return MAV_RESULT_DENIED;
            }
            auto& nv = _vm->get_navigator();
            if (nv.task() == nav::Navigator::Task::MISSION) {
                nv.start(nav::Navigator::Task::MISSION, _vm->get_latest_state(), nullptr);   // jump there now
            }
            return MAV_RESULT_ACCEPTED;
        }
        case MAV_CMD_DO_PAUSE_CONTINUE: {
            const bool resume = std::lround(p[0]) == 1;
            if (resume) return set_custom_mode(MODE_AUTO) ? MAV_RESULT_ACCEPTED : MAV_RESULT_DENIED;
            if (get_vehicle_mode(*_vm) != MODE_AUTO) return MAV_RESULT_DENIED;
            // Pause: hold position (multicopter POS_HOLD / rover HOLD), the mission resumes later.
            return set_custom_mode(MODE_POS_HOLD) ? MAV_RESULT_ACCEPTED : MAV_RESULT_DENIED;
        }
        case MAV_CMD_GET_HOME_POSITION:
            if (!_vm->get_navigator().home_valid()) return MAV_RESULT_TEMPORARILY_REJECTED;
            send_home_position();
            return MAV_RESULT_ACCEPTED;
        default:
            return 255;
    }
}

// ---------------------------------------------------------------- transmit

void GcsLink::send_mission_ack(uint8_t sys, uint8_t comp, uint8_t result, uint8_t mission_type) {
    MissionAck a;
    a.target_system = sys;
    a.target_component = comp;
    a.type = result;
    a.mission_type = mission_type;
    send(a);
}

void GcsLink::send_mission_item(uint16_t seq, uint8_t sys, uint8_t comp, bool legacy) {
    const nav::Mission& mission = _vm->get_mission();
    const nav::MissionItem& it = mission.item(seq);
    const uint8_t current = seq == mission.current() ? 1 : 0;
    if (legacy) {
        MissionItemFloat m;
        m.param1 = it.param1; m.param2 = it.param2; m.param3 = it.param3; m.param4 = it.param4;
        const bool global = nav::is_global_frame(it.frame);
        m.x = global ? static_cast<float>(nav::from_e7(it.x)) : static_cast<float>(it.x);
        m.y = global ? static_cast<float>(nav::from_e7(it.y)) : static_cast<float>(it.y);
        m.z = it.z;
        m.seq = seq; m.command = it.command; m.target_system = sys; m.target_component = comp;
        m.frame = it.frame == nav::FRAME_GLOBAL_INT ? nav::FRAME_GLOBAL
                : it.frame == nav::FRAME_GLOBAL_RELATIVE_ALT_INT ? nav::FRAME_GLOBAL_RELATIVE_ALT : it.frame;
        m.current = current; m.autocontinue = it.autocontinue; m.mission_type = MAV_MISSION_TYPE_MISSION;
        send(m);
        return;
    }
    MissionItemInt m;
    m.param1 = it.param1; m.param2 = it.param2; m.param3 = it.param3; m.param4 = it.param4;
    m.x = it.x; m.y = it.y; m.z = it.z;
    m.seq = seq; m.command = it.command; m.target_system = sys; m.target_component = comp;
    m.frame = it.frame; m.current = current; m.autocontinue = it.autocontinue;
    m.mission_type = MAV_MISSION_TYPE_MISSION;
    send(m);
}

void GcsLink::send_mission_current() {
    const auto& nv = _vm->get_navigator();
    MissionCurrent m;
    m.seq = nv.current_seq();
    m.total = _vm->get_mission().count();
    m.mission_state = static_cast<uint8_t>(nv.mission_state());
    m.mission_mode = get_vehicle_mode(*_vm) == MODE_AUTO ? 1 : 0;
    _last_mission_seq = m.seq;
    _last_mission_state = m.mission_state;
    send(m);
}

void GcsLink::send_home_position() {
    const auto& nv = _vm->get_navigator();
    double lat, lon;
    if (!nv.home_latlon(lat, lon)) return;
    HomePosition m;
    m.latitude = nav::to_e7(lat);
    m.longitude = nav::to_e7(lon);
    m.altitude = static_cast<int32_t>(std::lround(nv.home_alt_msl() * 1000.0f));
    m.x = nv.home_north();
    m.y = nv.home_east();
    m.z = -nv.home_alt();
    m.time_usec = static_cast<uint64_t>(now()) * 1000ull;
    send(m);
}

void GcsLink::send_nav_controller() {
    const auto& nv = _vm->get_navigator();
    if (nv.task() == nav::Navigator::Task::NONE) return;   // only while navigating
    const auto& sp = nv.setpoint();
    const auto& st = _vm->get_latest_state();
    NavControllerOutput m;
    const float bearing = std::fmod(nv.bearing_to_target() * RAD2DEG_F + 360.0f, 360.0f);
    m.nav_bearing = static_cast<int16_t>(bearing);
    m.target_bearing = static_cast<int16_t>(bearing);
    m.wp_dist = static_cast<uint16_t>(std::clamp(nv.distance_to_target(), 0.0f, 65535.0f));
    m.alt_error = sp.kind == nav::NavSetpoint::Kind::NONE ? 0.0f : sp.alt - st.altitude_m;
    const float gs = std::sqrt(st.velocity_ned.x * st.velocity_ned.x + st.velocity_ned.y * st.velocity_ned.y);
    m.aspd_error = sp.speed > 0.0f && !sp.holding ? sp.speed - gs : 0.0f;
    send(m);
}

void GcsLink::send_available_mode(uint8_t index) {
    const auto type = _vm->get_active_type();
    const uint32_t n = vehicle_mode_count(type);
    if (index < 1 || index > n) return;
    const uint32_t mode = index - 1u;
    AvailableModes m;
    m.custom_mode = mode;
    m.number_modes = static_cast<uint8_t>(n);
    m.mode_index = index;
    const bool uav = type == vehicles::VehicleType::UAV_MULTICOPTER;
    if (mode == 2 && uav) m.standard_mode = MAV_STANDARD_MODE_ALTITUDE_HOLD;
    else if (mode == MODE_POS_HOLD) m.standard_mode = MAV_STANDARD_MODE_POSITION_HOLD;
    else if (mode == MODE_AUTO) m.standard_mode = MAV_STANDARD_MODE_MISSION;
    else if (mode == MODE_RTL) m.standard_mode = MAV_STANDARD_MODE_SAFE_RECOVERY;
    else if (mode == MODE_LAND && uav) m.standard_mode = MAV_STANDARD_MODE_LAND;
    std::snprintf(m.mode_name, sizeof(m.mode_name), "%s", vehicle_mode_name(type, mode));
    send(m);
}

void GcsLink::send_current_mode() {
    CurrentMode m;
    m.custom_mode = custom_mode();
    m.intended_custom_mode = m.custom_mode;
    send(m);
}

void GcsLink::send_modes_monitor() {
    AvailableModesMonitor m;
    m.seq = _modes_seq;
    send(m);
}

} // namespace comms
} // namespace autopilot
