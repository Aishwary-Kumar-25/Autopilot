#pragma once

#include "math/vector3.hpp"
#include "math/quaternion.hpp"
#include <cstdint>

namespace autopilot {
namespace fusion {

struct VehicleState {
    // Attitude
    math::Quaternion attitude_q{1.0f, 0.0f, 0.0f, 0.0f};
    math::Vector3f euler_rad{0.0f, 0.0f, 0.0f};       // Roll, Pitch, Yaw (radians)
    math::Vector3f angular_velocity{0.0f, 0.0f, 0.0f}; // p, q, r (rad/s in body frame)

    // Acceleration
    math::Vector3f linear_accel_body{0.0f, 0.0f, 0.0f}; // Body frame (m/s^2)
    math::Vector3f linear_accel_ned{0.0f, 0.0f, 0.0f};  // Earth NED frame (m/s^2)

    // Altitude & Vertical Dynamics
    float altitude_m{0.0f};          // Relative to ground / reference
    float vertical_velocity_m_s{0.0f}; // Upwards positive (+), downwards negative (-)

    // Position & Velocity (NED)
    math::Vector3f position_ned{0.0f, 0.0f, 0.0f};  // North, East, Down (meters)
    math::Vector3f velocity_ned{0.0f, 0.0f, 0.0f};  // North, East, Down (m/s)

    // Heading
    float heading_rad{0.0f};

    // Quality flags
    bool attitude_valid{false};
    bool altitude_valid{false};
    bool position_valid{false};
    uint8_t attitude_source{0};   // 0 = primary (Madgwick + GPS/drag aiding), 1 = backup (Kalman filter)
    float att_disagree_deg{0.0f}; // tilt difference between the primary and the backup estimate
    float att_ref_err_deg[2]{0.0f, 0.0f}; // referee: tilt error of primary / backup vs. measured specific force
    float rate_ref_err[2]{0.0f, 0.0f};    // referee: body-rate error of primary / backup vs. magnetometer (rad/s)
    uint8_t tilt_aiding{0};       // primary tilt reference: 0 = accelerometer, 1 = rotor-drag model, 2 = GPS
    math::Vector3f gyro_bias{0.0f, 0.0f, 0.0f}; // online gyro bias estimate (rad/s), already removed
    uint8_t alt_source{0};        // height reference: 0 = barometer, 1 = GPS altitude (baro lost), 255 = none
    bool gps_rejected{false};     // GPS fix/velocity currently rejected as inconsistent with the IMU
    uint32_t gps_glitches{0};     // how many times GPS was rejected (glitch or spoofing), since boot
    bool gps_spoof_suspected{false}; // slow spoofing: drag model disagrees with the GPS-aided tilt; GPS ignored until landed
    float drag_tilt_disagree_deg{0.0f}; // tilt error the rotor-drag model sees in the current attitude (multirotor in air)
    bool mag_in_use{false};       // a compass sample was fused this tick (false: heading coasts on the gyro)
    uint8_t mag_inconsistent{0};  // bit i: compass i failed its cross-checks (fusion/compass_monitor.hpp)
    uint32_t mag_relearns{0};     // compass offset corrections learned in flight, since boot
    uint32_t last_update_ms{0};
};

} // namespace fusion
} // namespace autopilot
