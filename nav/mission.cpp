#include "nav/mission.hpp"
#include <cmath>

namespace autopilot {
namespace nav {

bool is_nav_command(uint16_t c) {
    // MAV_CMD_NAV_* are 16..95; DO_* 176..252, CONDITION_* 112..159, others above.
    return c < 100;
}

bool is_global_frame(uint8_t f) {
    return f == FRAME_GLOBAL || f == FRAME_GLOBAL_RELATIVE_ALT || f == FRAME_GLOBAL_INT ||
           f == FRAME_GLOBAL_RELATIVE_ALT_INT;
}

const char* command_name(uint16_t c) {
    switch (c) {
        case CMD_NAV_WAYPOINT: return "WAYPOINT";
        case CMD_NAV_LOITER_UNLIM: return "LOITER";
        case CMD_NAV_LOITER_TIME: return "LOITER_TIME";
        case CMD_NAV_RETURN_TO_LAUNCH: return "RTL";
        case CMD_NAV_LAND: return "LAND";
        case CMD_NAV_TAKEOFF: return "TAKEOFF";
        case CMD_NAV_DELAY: return "DELAY";
        case CMD_DO_JUMP: return "DO_JUMP";
        case CMD_DO_CHANGE_SPEED: return "DO_CHANGE_SPEED";
        default: return "CMD";
    }
}

MissionResult Mission::validate(const MissionItem& it, uint16_t count) {
    switch (it.command) {
        case CMD_NAV_WAYPOINT:
        case CMD_NAV_LOITER_UNLIM:
        case CMD_NAV_LOITER_TIME:
        case CMD_NAV_LAND:
        case CMD_NAV_TAKEOFF: {
            if (!is_global_frame(it.frame)) return MISSION_UNSUPPORTED_FRAME;
            if (it.x < -900000000 || it.x > 900000000) return MISSION_INVALID_PARAM5_X;
            if (it.y < -1800000000 || it.y > 1800000000) return MISSION_INVALID_PARAM6_Y;
            if (!std::isfinite(it.z)) return MISSION_INVALID_PARAM7;
            // Waypoints and loiters need a real position; takeoff / land may use 0,0 = "here".
            const bool needs_pos = it.command == CMD_NAV_WAYPOINT || it.command == CMD_NAV_LOITER_UNLIM ||
                                   it.command == CMD_NAV_LOITER_TIME;
            if (needs_pos && it.x == 0 && it.y == 0) return MISSION_INVALID_PARAM5_X;
            // Unused / NaN hold times and radii mean "default"; negative ones are mistakes.
            if ((it.command == CMD_NAV_LOITER_TIME || it.command == CMD_NAV_WAYPOINT) && it.param1 < 0.0f)
                return MISSION_INVALID_PARAM1;
            if (it.command == CMD_NAV_WAYPOINT && it.param2 < 0.0f) return MISSION_INVALID_PARAM2;
            return MISSION_ACCEPTED;
        }
        case CMD_NAV_RETURN_TO_LAUNCH:
            return MISSION_ACCEPTED;   // no position: goes to home
        case CMD_NAV_DELAY:
            return it.param1 >= 0.0f ? MISSION_ACCEPTED : MISSION_INVALID_PARAM1;   // NaN fails too
        case CMD_DO_JUMP: {
            if (!std::isfinite(it.param1)) return MISSION_INVALID_PARAM1;
            const long target = std::lround(it.param1);
            if (target < 0 || target >= static_cast<long>(count)) return MISSION_INVALID_PARAM1;
            if (it.param2 < -1.0f) return MISSION_INVALID_PARAM2;
            return MISSION_ACCEPTED;
        }
        case CMD_DO_CHANGE_SPEED:
            return MISSION_ACCEPTED;
        default:
            // Unknown NAV commands would move the vehicle in a way we can't do: refuse.
            // Unknown DO / CONDITION commands (camera, servo, ROI...) are skipped in flight.
            return is_nav_command(it.command) ? MISSION_UNSUPPORTED : MISSION_ACCEPTED;
    }
}

bool Mission::replace(const MissionItem* items, uint16_t n) {
    if (n > MAX_ITEMS) return false;
    for (uint16_t i = 0; i < n; ++i) _items[i] = items[i];
    _count = n;
    _current = 0;
    ++_version;
    return true;
}

void Mission::clear() {
    _count = 0;
    _current = 0;
    ++_version;
}

bool Mission::set_current(uint16_t seq) {
    if (seq >= _count) return false;
    _current = seq;
    return true;
}

} // namespace nav
} // namespace autopilot
