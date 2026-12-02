#pragma once

#include "math/vector3.hpp"
#include "math/quaternion.hpp"

namespace autopilot {
namespace fusion {

/**
 * Backup attitude estimator: a 6-state error-state (multiplicative) Kalman filter.
 *
 * It is deliberately different from the primary in every way that matters for a
 * common-mode failure:
 *   - algorithm: Kalman filter with a covariance, vs. the primary's Madgwick
 *     gradient step plus GPS-window / rotor-drag tilt observers;
 *   - gyro bias: its own bias states, estimated from its own innovations, vs. the
 *     primary's Mahony-style learning from applied corrections;
 *   - tilt reference: the accelerometer, compensated with GPS acceleration it
 *     differentiates itself (no matched windows, no drag model);
 *   - sensor: SensorFusion feeds it a different IMU from the primary when the
 *     vehicle has one, so a gyro that slowly goes wrong on one chip leaves the
 *     other estimator untouched.
 * It shares no state with the primary. The only things it is told are facts about
 * its inputs: whether the GPS is believed and whether the vehicle is a flying
 * multirotor (whose accelerometer reads thrust + drag, not gravity).
 *
 * States: attitude error dtheta (body frame, rad) and gyro bias (rad/s).
 * Nominal attitude q: body -> NED. Accelerometer = specific force, FRD body.
 */
class BackupEkf {
public:
    // Noise model
    static constexpr float GYRO_NOISE = 0.01f;          // rad/sqrt(s): angle random walk (incl. vibration)
    static constexpr float BIAS_WALK = 0.004f;          // rad/s per sqrt(s): how fast the bias may wander
    static constexpr float BIAS_MAX = 0.6f;             // rad/s: bias states are clamped here
    static constexpr float ACC_NOISE_GPS = 3.0f;        // m/s^2: accel vs GPS-compensated gravity
    static constexpr float ACC_NOISE_STILL = 0.8f;      // m/s^2: on the ground / not a multirotor, no GPS
    static constexpr float ACC_NOISE_AIR = 4.0f;        // m/s^2: multirotor in the air, no GPS (thrust + drag)
    static constexpr float ACC_NOISE_PER_G_ERR = 4.0f;  // extra noise per m/s^2 of |f| - g
    static constexpr float ACC_NOISE_PER_RATE = 2.0f;   // extra noise per rad/s of body rate
    static constexpr float MAG_YAW_NOISE = 0.15f;       // rad
    static constexpr float INNOV_GATE = 5.0f;           // sigma: larger innovations are de-weighted to this
    static constexpr float INIT_ANGLE_SD = 0.1f;        // rad
    static constexpr float INIT_BIAS_SD = 0.05f;        // rad/s

    void reset();
    /** Start at an attitude (e.g. from accel + mag at rest). Keeps the bias unless reset_bias. */
    void init(const math::Quaternion& q, bool reset_bias);

    /**
     * One step.
     *   gyro, accel  : raw IMU sample (boot-calibrated gyro, specific force)
     *   mag          : magnetometer (gauss, body) or nullptr
     *   kin_accel_ned: vehicle acceleration in NED from GPS, or nullptr if not known
     *   mc_in_air    : flying multirotor (accel is a poor gravity reference without GPS)
     */
    void update(const math::Vector3f& gyro, const math::Vector3f& accel, const math::Vector3f* mag,
                const math::Vector3f* kin_accel_ned, bool mc_in_air, float dt);

    bool initialised() const { return _init; }
    bool healthy() const;
    const math::Quaternion& attitude() const { return _q; }
    const math::Vector3f& gyro_bias() const { return _bias; }
    /** Low-passed normalized accel innovation (1 = as expected, >> 1 = the filter doesn't fit its data). */
    float test_ratio() const { return _test_ratio; }
    /** 1-sigma tilt uncertainty (rad). */
    float tilt_sd() const;

private:
    math::Quaternion _q{1, 0, 0, 0};
    math::Vector3f _bias{0, 0, 0};
    float _cov[6][6]{};
    bool _init{false};
    float _test_ratio{0.0f};

    void predict(const math::Vector3f& w, float dt);
    // Scalar measurement y = H x + v, var r. Accumulates the correction into dx.
    // Returns the normalized innovation squared before gating.
    float scalar_update(const float H[6], float y, float r, float dx[6]);
    void inject(const float dx[6]);
};

} // namespace fusion
} // namespace autopilot
