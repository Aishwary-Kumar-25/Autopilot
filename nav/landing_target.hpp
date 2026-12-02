#pragma once
/**
 * Landing target from a companion computer (MAVLink LANDING_TARGET), turned into
 * a point in the estimator's local NED frame.
 *
 * The autopilot itself has no camera: a companion computer (Raspberry Pi, Jetson,
 * or the simulator's vision node in ros2/autopilot_sim) looks at the ground with a
 * downward camera / depth sensor, picks a flat spot clear of obstacles and sends it.
 * The navigator (nav/navigator.hpp) then steers LAND to that spot.
 *
 * Accepted forms (the same ones ArduPilot and PX4 accept):
 *   position_valid = 1, frame
 *     MAV_FRAME_LOCAL_NED (1)         x, y = north, east in the estimator's local frame
 *     MAV_FRAME_LOCAL_OFFSET_NED (7)  x, y = north, east offset from the vehicle
 *     MAV_FRAME_BODY_FRD (12)         x, y, z = forward, right, down offset in the body
 *                                     frame (tilt and heading applied)
 *     MAV_FRAME_LOCAL_FRD (20)        x, y = forward, right offset, heading applied only
 *   position_valid = 0: angle_x / angle_y of the target in a downward camera
 *     (x = right, y = down in the image, rad; camera top = vehicle front), with
 *     `distance` (m along the line of sight) or, when 0, the height above home.
 */
#include "fusion/state_types.hpp"
#include <cstdint>

namespace autopilot {
namespace nav {

enum LandingTargetFrame : uint8_t {
    LT_FRAME_LOCAL_NED = 1,
    LT_FRAME_LOCAL_OFFSET_NED = 7,
    LT_FRAME_BODY_FRD = 12,
    LT_FRAME_LOCAL_FRD = 20,
};

struct LandingTargetMeas {
    bool position_valid{true};
    uint8_t frame{LT_FRAME_LOCAL_NED};
    float x{0.0f}, y{0.0f}, z{0.0f};
    float angle_x{0.0f}, angle_y{0.0f}, distance{0.0f};
};

/**
 * Where the target is, in the estimator's local frame (north, east, m).
 * height_agl_m: height above the landing surface, used for the angle form when
 * no distance is given. False if the message can't be used (unknown frame,
 * NaN, a line of sight above the horizon, no attitude / position).
 */
bool landing_target_to_local(const LandingTargetMeas& m, const fusion::VehicleState& st, float height_agl_m,
                             float& north, float& east);

} // namespace nav
} // namespace autopilot
