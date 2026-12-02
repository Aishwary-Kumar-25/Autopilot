#pragma once

#include "math/quaternion.hpp"
#include "math/vector3.hpp"
#include "drivers/sensor_manager.hpp"
#include <cstdint>

namespace autopilot {
namespace fusion {

/**
 * Compass consistency checks and in-flight offset learning (any number of compasses
 * up to MAX_COMPASSES, typically two: one inside the flight controller, one on the
 * GPS mast).
 *
 * Why: a compass is the sensor most easily fooled. Power wires, motor current, a steel
 * roof or a payload change add a field that looks exactly like a different heading.
 * Fused blindly, a 0.3 G disturbance turns the heading estimate by up to 180 deg.
 *
 * 1. Checks, per compass, every sample (calibrated field m, body frame):
 *    - strength : |m| against the Earth field learned on the ground before arming
 *    - dip      : inclination of m (needs roll/pitch only) against the same reference
 *    - heading  : tilt-compensated heading of m against a gyro-held heading (armed only).
 *                 The gyro heading follows the fused heading (HEADING_REF_TAU_S), so gyro
 *                 drift does not trip it while a sudden disturbance stands out at once.
 *    - pair     : with two or more compasses, the angle between their field vectors.
 *                 When they disagree, the one that fits the checks above worse is blamed.
 *    A sample that fails a check is not fused (sample_ok() = false): the estimator
 *    coasts on the gyro for that tick. A compass that keeps failing for FAIL_TIME_S is
 *    declared inconsistent: SensorManager marks it DEGRADED and fails over to the other
 *    compass. It is accepted again after passing every check for RECOVER_TIME_S.
 *
 * 2. Offset learning (hard iron) in flight, for a compass that was declared
 *    inconsistent: a 6-state Kalman filter
 *        m = R^T B + o
 *    with R the estimated attitude, B the Earth field (NED, mean = ground reference) and
 *    o the error in the compass's offset calibration (body frame). A disturbance that
 *    moves with the vehicle (wiring, payload, a magnetised part) is an offset; one fixed
 *    to the ground (steel roof) is a change in B. The field prior is wide
 *    (LEARN_B_STD), so with one compass the offset only becomes known through rotation:
 *    hovering on one heading, the two look the same and nothing is applied. A yaw turn
 *    separates them (horizontal axes; the vertical axis needs tilt and is applied only
 *    once it is known as well).
 *    With two compasses it is quicker: both sit on the same vehicle, so a ground-fixed
 *    anomaly reaches both while a body-fixed offset is on one only. The difference to
 *    the compass in use measures the offset directly (a second filter measurement,
 *    m_i - m_ref = o_i), no turn needed.
 *    When the offset is known well enough (std < APPLY_STD) and is worth applying
 *    (> APPLY_MIN), it is added to the compass's calibration; the compass then passes
 *    its checks and is taken back after RECOVER_TIME_S.
 *    Only a compass that is left out is learned: its heading reference (the other
 *    compass, or the gyro) is then independent of it. Learning the compass that steers
 *    the heading feeds its own error back.
 */
class CompassMonitor {
public:
    static constexpr int MAX_COMPASSES = 3;

    // Checks
    static constexpr float FIELD_RATIO_TOL = 0.20f;      // |m| / |B_ref| outside 1 +- this
    static constexpr float DIP_TOL_DEG = 10.0f;
    static constexpr float HEADING_TOL_DEG = 15.0f;
    static constexpr float PAIR_TOL_DEG = 12.0f;         // angle between two compasses' fields
    static constexpr float FAIL_TIME_S = 0.5f;
    static constexpr float RECOVER_TIME_S = 3.0f;
    // Armed: the gyro heading follows the fused heading with this time constant. Short
    // enough that an unlearned gyro bias (0.02 rad/s -> 3.4 deg lag) can't trip the
    // check; a disturbance still stands out because a gated sample never reaches the
    // fused heading, so the reference has nothing bad to follow.
    static constexpr float HEADING_REF_TAU_S = 3.0f;
    static constexpr float HEADING_REF_TAU_GROUND_S = 1.0f;
    static constexpr float REF_TAU_S = 2.0f;             // Earth field reference low-pass (disarmed)
    static constexpr float FIELD_MIN_G = 0.15f, FIELD_MAX_G = 1.0f;   // plausible Earth field before a reference exists
    static constexpr float MAX_TILT_DEG = 60.0f;         // heading/dip checks are meaningless near vertical

    // Offset learning
    static constexpr float LEARN_RATE_HZ = 10.0f;        // filter updates per second (attitude errors are correlated)
    static constexpr float LEARN_MEAS_STD = 0.01f;       // gauss
    static constexpr float LEARN_PAIR_STD = 0.01f;       // gauss, difference to the reference compass
    static constexpr float LEARN_B_STD = 0.3f;           // gauss, prior on the Earth field (mean: ground reference)
    static constexpr float LEARN_O_STD = 0.3f;           // gauss, prior on the offset error
    static constexpr float LEARN_B_NOISE = 0.0005f;      // gauss/sqrt(s): field changes along the flight
    static constexpr float LEARN_O_NOISE = 0.0005f;      // gauss/sqrt(s): offset drift (temperature, current)
    static constexpr float LEARN_MAX_RATE = 3.0f;        // rad/s: no learning during violent rotation (a motor-failure spin)
    static constexpr float LEARN_SETTLE_S = 2.0f;        // ... nor this long after it (attitude still settling)
    static constexpr float LEARN_RESET_INNOV = 0.06f;    // gauss: residual this large for 1 s restarts the offset
    static constexpr float APPLY_STD = 0.015f;           // gauss: offset known this well (per axis)
    static constexpr float APPLY_MIN = 0.03f;            // gauss: and at least this large
    // After a correction, while the compass is still left out (so its learning is not
    // steered by itself): smaller, clearly non-zero remainders are applied too.
    static constexpr float APPLY_REFINE_MIN = 0.008f;    // gauss, and > 3 std
    static constexpr float APPLY_RESIDUAL = 0.02f;       // gauss: the filter explains the readings (rms)
    static constexpr float APPLY_MIN_TIME_S = 3.0f;      // learner running at least this long

    struct Status {
        const drivers::CompassSensor* sensor{nullptr};
        bool sample_ok{true};        // this tick's sample may be fused
        bool inconsistent{false};    // latched-ish: failed checks for FAIL_TIME_S
        float field_ratio{1.0f};
        float dip_err_deg{0.0f};
        float heading_innov_deg{0.0f};
        float pair_err_deg{0.0f};    // largest angle to another compass
        math::Vector3f learned_offset{0, 0, 0};   // filter's current estimate (not yet applied)
        math::Vector3f offset_std{0, 0, 0};
        uint32_t relearns{0};        // offset corrections applied in flight
    };

    /** Run once per estimator tick, before the compass is fused. */
    void update(drivers::SensorManager* sm, const math::Quaternion& q, const math::Vector3f& gyro, bool armed,
                bool learn_allowed, float dt);

    /** May this compass's current sample be fused? (unknown compasses: yes) */
    bool sample_ok(const drivers::CompassSensor* c) const;
    int count() const { return _n; }
    const Status& status(int i) const { return _st[i].pub; }
    /** Index of a compass in the order SensorManager registered them, -1 if unknown. */
    int index_of(const drivers::CompassSensor* c) const;
    /** Bit i set = compass i inconsistent. */
    uint32_t inconsistent_mask() const;
    uint32_t total_relearns() const;
    bool reference_valid() const { return _ref_valid; }
    const math::Vector3f& field_reference() const { return _b_ref; }

    void set_learning_enabled(bool on) { _learn_enabled = on; }
    bool learning_enabled() const { return _learn_enabled; }

    /**
     * Saved offset for compass i (from the settings). Applied to the driver now, or as
     * soon as the i-th compass appears. Pending offsets are applied on the next update().
     */
    void set_saved_offset(int i, const math::Vector3f& offset);
    /** One axis (0..2) of the saved offset, e.g. from a COMPASS_OFS_X parameter. */
    void set_saved_offset_axis(int i, int axis, float value);
    /** The calibration offset compass i uses now (driver value), false if absent. */
    bool current_offset(int i, math::Vector3f& out) const;

    void reset();

private:
    struct Learner {
        bool active{false};
        double x[6]{};       // B_n B_e B_d o_x o_y o_z
        double P[6][6]{};
        float time_s{0.0f};
        float since_update_s{0.0f};
        float resid_var{0.0f};    // low-passed squared residual (gauss^2)
        float big_resid_s{0.0f};
    };
    struct Slot {
        drivers::CompassSensor* sensor{nullptr};
        Status pub;
        float bad_s{0.0f}, good_s{0.0f};
        uint32_t last_count{0};
        Learner learn;
        bool pending_offset{false};
        math::Vector3f saved_offset{0, 0, 0};
    };
    Slot _st[MAX_COMPASSES];
    int _n{0};

    bool _ref_valid{false};
    float _ref_time_s{0.0f};
    math::Vector3f _b_ref{0, 0, 0};   // Earth field, NED, gauss (heading-free: north = estimator north)
    bool _heading_valid{false};
    float _heading_ref{0.0f};         // gyro-held heading, rad
    bool _was_armed{false};
    float _calm_s{0.0f};              // time since the last fast rotation
    bool _learn_enabled{true};

    void collect(drivers::SensorManager* sm);
    void check(Slot& s, const math::Quaternion& q, bool armed, float roll, float pitch);
    void start_learner(Learner& l) const;
    void learn(Slot& s, const math::Quaternion& q, const math::Vector3f* ref_field, float dt);
    void maybe_apply(Slot& s);
};

} // namespace fusion
} // namespace autopilot
