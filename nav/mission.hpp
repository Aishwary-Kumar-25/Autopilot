#pragma once
/**
 * The mission: a list of MAVLink mission items (waypoints, takeoff, land, RTL,
 * loiter, jump, speed change) as uploaded by a ground station.
 *
 * Protocol-agnostic storage only: comms/gcs_link (the MAVLink mission protocol)
 * fills it, nav::Navigator flies it. Items are kept exactly as the GCS sent them
 * (MISSION_ITEM_INT fields), so a download returns the same plan bit for bit.
 *
 * Vehicle-agnostic: the same mission runs a multicopter (3D waypoints) or a
 * rover / boat (altitude ignored, takeoff skipped, land = stop there).
 *
 * Kept in RAM: after a reboot the GCS uploads the plan again (QGroundControl
 * does this from its Plan view).
 */
#include <cstdint>

namespace autopilot {
namespace nav {

// MAV_FRAME values a mission item can use.
enum MissionFrame : uint8_t {
    FRAME_GLOBAL = 0,                   // altitude above mean sea level
    FRAME_MISSION = 2,                  // no position (DO_* commands)
    FRAME_GLOBAL_RELATIVE_ALT = 3,      // altitude above home
    FRAME_GLOBAL_INT = 5,
    FRAME_GLOBAL_RELATIVE_ALT_INT = 6,
};

// MAV_CMD values the navigator executes.
enum MissionCommand : uint16_t {
    CMD_NAV_WAYPOINT = 16,          // p1 hold s, p2 acceptance radius m, p4 yaw deg (NaN = face travel)
    CMD_NAV_LOITER_UNLIM = 17,      // fly there and hold until the mode changes
    CMD_NAV_LOITER_TIME = 19,       // p1 seconds to hold
    CMD_NAV_RETURN_TO_LAUNCH = 20,
    CMD_NAV_LAND = 21,              // land at lat/lon (0,0 = where the vehicle is)
    CMD_NAV_TAKEOFF = 22,           // climb to z above home, straight up
    CMD_NAV_DELAY = 93,             // p1 seconds to wait in place
    CMD_DO_JUMP = 177,              // p1 item index, p2 repeat count (-1 = forever)
    CMD_DO_CHANGE_SPEED = 178,      // p2 m/s (<= 0 = no change)
};

// MAV_MISSION_RESULT
enum MissionResult : uint8_t {
    MISSION_ACCEPTED = 0,
    MISSION_ERROR = 1,
    MISSION_UNSUPPORTED_FRAME = 2,
    MISSION_UNSUPPORTED = 3,
    MISSION_NO_SPACE = 4,
    MISSION_INVALID = 5,
    MISSION_INVALID_PARAM1 = 6,
    MISSION_INVALID_PARAM2 = 7,
    MISSION_INVALID_PARAM5_X = 10,
    MISSION_INVALID_PARAM6_Y = 11,
    MISSION_INVALID_PARAM7 = 12,
    MISSION_INVALID_SEQUENCE = 13,
    MISSION_DENIED = 14,
    MISSION_OPERATION_CANCELLED = 15,
};

/** One mission item, MISSION_ITEM_INT layout (lat/lon in degE7). */
struct MissionItem {
    uint16_t command{0};
    uint8_t frame{FRAME_GLOBAL_RELATIVE_ALT_INT};
    uint8_t autocontinue{1};
    float param1{0}, param2{0}, param3{0}, param4{0};
    int32_t x{0}, y{0};   // latitude / longitude, degE7 (0,0 = "here" for takeoff / land)
    float z{0};           // altitude, metres (frame says relative or MSL)
};

/** True for commands that move the vehicle (or make it wait); false for DO_* / CONDITION_*. */
bool is_nav_command(uint16_t command);
/** True when the item's lat/lon/alt are global (needs a GPS position to fly it). */
bool is_global_frame(uint8_t frame);
/** Short name for status messages ("WAYPOINT", "TAKEOFF", ...). */
const char* command_name(uint16_t command);

class Mission {
public:
    static constexpr uint16_t MAX_ITEMS = 128;

    /**
     * Check one item before accepting it into an upload. Nav commands we can't
     * fly and frames we don't understand are refused (MAV_MISSION_UNSUPPORTED /
     * _UNSUPPORTED_FRAME), so the GCS tells the user at upload time, not in the air.
     * DO_* / CONDITION_* commands we don't implement are accepted and skipped when
     * reached (they don't move the vehicle), like ArduPilot does.
     * `count` is the size of the mission being uploaded (for DO_JUMP targets).
     */
    static MissionResult validate(const MissionItem& item, uint16_t count);

    uint16_t count() const { return _count; }
    const MissionItem& item(uint16_t seq) const { return _items[seq < MAX_ITEMS ? seq : 0]; }

    /** Replace the whole mission (a completed upload). Returns false if n > MAX_ITEMS. */
    bool replace(const MissionItem* items, uint16_t n);
    void clear();

    /** The item the mission starts (or resumes) at. */
    uint16_t current() const { return _current; }
    bool set_current(uint16_t seq);

    /** Bumped on every change of the item list, so a running navigator notices a new plan. */
    uint32_t version() const { return _version; }

private:
    MissionItem _items[MAX_ITEMS]{};
    uint16_t _count{0};
    uint16_t _current{0};
    uint32_t _version{0};
};

} // namespace nav
} // namespace autopilot
