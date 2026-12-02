#pragma once

#include "vehicles/vehicle_base.hpp"
#include "uav_mixer.hpp"
#include "math/pid.hpp"
#include "control/gyro_filter.hpp"
#include "control/motor_failure_detector.hpp"
#include "control/gain_adapter.hpp"
#include <algorithm>

namespace autopilot {
namespace vehicles {

enum class UAVFlightMode {
    MANUAL,
    STABILIZE,
    ALT_HOLD,
    POS_HOLD,   // GPS position hold: sticks fly velocity, centred sticks hold position + altitude
    AUTO,       // fly the uploaded mission (nav::Navigator)
    RTL,        // return to home and land
    LAND        // land where it is
};

/** The UAV's PID loops, for tuning from a parameter system / ground station. */
enum class UAVPid : uint8_t {
    ROLL_ANGLE, PITCH_ANGLE, ROLL_RATE, PITCH_RATE, YAW_RATE, ALTITUDE, CLIMB_RATE
};

class UAVVehicle : public VehicleBase {
public:
    explicit UAVVehicle(hal::HAL* hal, uint8_t initial_rotors = 4);

    const char* get_type_name() const override;

    /**
     * Change flight mode. Entering ALT_HOLD captures the current altitude as the
     * target (and, when hovering in STABILIZE, seeds the hover throttle), so a
     * mid-air mode switch holds where the vehicle is instead of flying to a stale target.
     * POS_HOLD also captures the position. AUTO / RTL / LAND hand the vehicle to the
     * navigator (while armed the task starts at once; arming in AUTO starts the mission).
     * Returns false (with a reason) when the mode can't be used now, e.g. POS_HOLD
     * or AUTO without a GPS position, AUTO without a mission; the mode is unchanged then.
     */
    bool set_mode(UAVFlightMode mode, const char** why = nullptr);
    UAVFlightMode get_mode() const { return _mode; }
    bool rc_optional() const override {
        return _mode == UAVFlightMode::AUTO || _mode == UAVFlightMode::RTL || _mode == UAVFlightMode::LAND;
    }
    /** RC loss / low battery with a good GPS position: return home (true, default) or land in place. */
    void set_failsafe_rtl(bool on) { _failsafe_rtl = on; }
    bool failsafe_rtl() const { return _failsafe_rtl; }
    /** Navigation position / velocity loop gains (WPNAV_* parameters). */
    struct PosGains { float pos_p{1.0f}; float vel_p{2.0f}; float vel_i{0.5f}; };
    PosGains& pos_gains() { return _pos_gains; }
    /** Horizontal target the position controller is flying to (POS_HOLD / AUTO), NED m. */
    float pos_target_north() const { return _pos_n; }
    float pos_target_east() const { return _pos_e; }

    void set_target_altitude(float target_alt_m) { _target_altitude_m = target_alt_m; }

    /**
     * @brief Configure number of rotors (3 to 16, e.g. Quad, Hexa, Octa).
     */
    bool set_rotor_count(uint8_t count);
    uint8_t get_rotor_count() const { return _rotor_count; }

    control::ActuatorMatrixMixer* get_matrix_mixer() { return _matrix_mixer; }

    /** Controller step + motor failure monitoring (detection acts on the next step). */
    void step(float dt) override;

    // ---- Motor failure handling ----
    /**
     * After every step the motor failure detector watches the motor commands and
     * the body's angular acceleration (and ESC RPM, if reported). On a detected
     * failure the mixer re-allocates control to the remaining motors:
     *   - DEGRADED (hexa, octa, ...): keeps flying under pilot control, yaw
     *     authority reduced; a GCS warning recommends landing.
     *   - NO_YAW (quad on 3 motors), not enough thrust left, or UNCONTROLLABLE:
     *     failsafe LAND (committed), yaw abandoned, the vehicle spins down.
     * Failures stay latched until the next arm.
     */
    control::MotorFailureDetector& motor_failure_detector() { return _motor_fdi; }
    void set_motor_failure_detection(bool enabled) { _motor_fdi_enabled = enabled; }
    /** Declare a motor failed from outside (ESC fault flag, operator, test). */
    void declare_motor_failed(uint8_t channel, control::MotorFailureDetector::Cause cause);
    /** ESC telemetry in: forwarded to the detector. */
    void report_esc_rpm(uint8_t channel, float rpm) { _motor_fdi.report_esc_rpm(channel, rpm, now_ms()); }
    int8_t last_failed_motor() const { return _last_failed_motor; }
    uint32_t motor_failure_time_ms() const { return _motor_failure_ms; }
    bool motor_emergency() const { return _motor_emergency; }

    /** Learned hover throttle (starts at 0.5, adapts slowly while hovering in ALT_HOLD). */
    float get_hover_throttle() const { return _hover_throttle; }
    void set_hover_throttle(float t) { _hover_throttle = std::clamp(t, 0.15f, 0.85f); }
    float get_target_altitude() const { return _target_altitude_m; }
    bool is_landed() const { return _landed; }
    bool multirotor_in_air() const override { return is_armed() && !_landed; }
    bool compass_learning_ok() const override { return multirotor_in_air(); }   // not on the ground: motor current, steel pad

    bool failsafe_returns_home() const override { return _failsafe_rtl && !_motor_emergency; }
    bool predict_active() const override { return multirotor_in_air(); }
    float return_climb_rate() const override { return MAX_CLIMB_RATE; }

    /**
     * Optional rate-loop gyro filtering (both off by default):
     *  - lpf_hz   : 2-pole low-pass on the gyro used by the rate PIDs (0 = off)
     *  - notch_hz : notch at the motor/prop vibration frequency (0 = off)
     * sample_hz is the rate step() is called at (0 = take it from the loop dt).
     * Shortcut for gyro_filters().configure(); the phase-lag budget applies.
     */
    void set_gyro_filters(float lpf_hz, float notch_hz, float notch_bw_hz, float sample_hz);
    /**
     * The whole rate-loop gyro filter chain: static notch, RPM-tracking harmonic
     * notches and low-pass, held inside a phase-lag budget at the loop crossover
     * (control/gyro_filter.hpp). The harmonic notch follows ESC telemetry
     * (report_esc_rpm) or, without it, the throttle.
     */
    control::GyroFilterBank& gyro_filters() { return _gyro_filters; }
    const control::GyroFilterBank& gyro_filters() const { return _gyro_filters; }

    /** Access one PID loop (gains are read with config(), changed with set_gains()). */
    math::PID& pid(UAVPid which) {
        switch (which) {
            case UAVPid::ROLL_ANGLE:  return _roll_angle_pid;
            case UAVPid::PITCH_ANGLE: return _pitch_angle_pid;
            case UAVPid::ROLL_RATE:   return _roll_rate_pid;
            case UAVPid::PITCH_RATE:  return _pitch_rate_pid;
            case UAVPid::YAW_RATE:    return _yaw_rate_pid;
            case UAVPid::ALTITUDE:    return _altitude_pid;
            case UAVPid::CLIMB_RATE:
            default:                  return _velocity_z_pid;
        }
    }

    // ---- In-flight adaptive gain tuning (control/gain_adapter.hpp) ----
    /**
     * When on, the rate loops (roll, pitch, yaw) and the climb-rate loop adjust
     * their gains in flight around the saved ones (the MC_*RATE_* / MC_CLIMB_*
     * parameters, which are never changed by it):
     *  - rate axes: the control effectiveness (body acceleration per unit demand)
     *    is identified from the flight itself and the gains scaled so each loop
     *    keeps its target bandwidth (ATUNE_RP_BW, ATUNE_Y_BW);
     *  - climb rate: scaled with the learned hover throttle (thrust-to-weight)
     *    to keep ATUNE_Z_BW;
     *  - every scale is slewed and bounded to [ATUNE_MIN, ATUNE_MAX] x saved;
     *    yaw only ever comes down (see configure_tuning()).
     * Each arm starts again from the saved gains. Fallback to the saved gains
     * for the rest of the flight on a motor failure, or when an axis oscillates
     * after its gains were raised; an axis that oscillates on gains at or below
     * the saved ones is backed off instead (it was tuned too hot).
     * No learning on the ground, in MANUAL, during a failsafe, with a saturated
     * mixer or after a lost motor.
     */
    enum class TuneState : uint8_t { OFF = 0, LEARNING = 1, TUNED = 2, FALLBACK = 3 };
    struct TuneConfig {
        // Defaults: what the default gains give on the reference 450-class quad
        // (identified effectiveness ~190 rad/s^2 roll / pitch, ~20 yaw per unit demand).
        float rp_bw{28.0f};      // rad/s roll / pitch rate-loop bandwidth target
        float yaw_bw{4.0f};      // rad/s yaw rate loop
        float z_bw{6.0f};        // rad/s climb-rate loop (kp * g / hover throttle; 0.3 at 49 %)
        float min_scale{0.25f};
        float max_scale{4.0f};
    };
    void set_adaptive_tuning(bool on);
    bool adaptive_tuning() const { return _tune_enabled; }
    void set_tune_config(const TuneConfig& c);
    const TuneConfig& tune_config() const { return _tune_cfg; }
    TuneState tune_state() const;
    /** Current gain multiplier of a loop (1 = saved gains). */
    float tune_scale(UAVPid which) const;
    /** Rate axis adapter (0 roll, 1 pitch, 2 yaw), for telemetry and tests. */
    const control::GainAdapter& tune_axis(int i) const { return _tune[std::clamp(i, 0, 2)]; }
    /**
     * Gains the tuner ended the last flight with (saved x scale), for writing
     * back to the parameters (ATUNE_SAVE). False if there is nothing worth
     * keeping: tuning off, a fallback, or no axis learned anything.
     */
    bool learned_gains_available() const;
    /** Forget what the tuner learned (after it was saved): back to scale 1. */
    void clear_learned_tuning();
    /** Send a text to the ground station (STATUSTEXT, INFO). */
    void notify(const char* text) { post_event(6 /* INFO */, text); }

    // Tunables (exposed for the simulator / parameter system)
    static constexpr float MAX_ANGLE_RAD = 30.0f * 0.0174532925f;
    static constexpr float MAX_YAW_RATE = 3.0f;      // rad/s
    static constexpr float MAX_CLIMB_RATE = 2.0f;    // m/s
    static constexpr float LAND_SPEED = 0.6f;        // m/s failsafe descent
    static constexpr float STICK_DEADBAND = 0.1f;    // around mid stick in ALT_HOLD
    static constexpr float THROTTLE_GROUND = 0.05f;  // below this the pilot wants motors idle
    // Position control (POS_HOLD / AUTO / RTL / LAND)
    static constexpr float NAV_MAX_ANGLE_RAD = 25.0f * 0.0174532925f;  // tilt the position loop may ask for
    static constexpr float NAV_ACCEL_SLEW = 3.0f;    // m/s^2: how fast the velocity setpoint may change
    static constexpr float NAV_BRAKE_ACCEL = 2.0f;   // m/s^2: braking profile into a waypoint (below NAV_ACCEL_SLEW, so the lagging loop can follow it)
    static constexpr float NAV_VEL_IMAX = 2.5f;      // m/s^2: velocity integrator (wind) limit
    static constexpr float NAV_MAX_DESCENT = 1.5f;   // m/s
    static constexpr float NAV_YAW_P = 1.5f;         // 1/s
    static constexpr float NAV_MAX_YAW_RATE = 1.0f;  // rad/s
    static constexpr float POSHOLD_SPEED = 5.0f;     // m/s at full stick in POS_HOLD

protected:
    void update_controller(float dt) override;
    bool check_arming_inputs(std::string& failure_reason) const override;
    void on_arm() override;
    void on_disarm() override;
    bool apply_failsafe_land(float dt) override;
    bool actuator_failure_needs_land() const override { return _motor_emergency; }

private:
    UAVFlightMode _mode{UAVFlightMode::STABILIZE};
    float _target_altitude_m{1.0f};
    uint8_t _rotor_count{4};
    control::ActuatorMatrixMixer* _matrix_mixer{nullptr};

    // Cascaded Attitude Controllers
    math::PID _roll_angle_pid;
    math::PID _pitch_angle_pid;
    math::PID _roll_rate_pid;
    math::PID _pitch_rate_pid;
    math::PID _yaw_rate_pid;

    // Altitude Controller
    math::PID _altitude_pid;
    math::PID _velocity_z_pid;

    control::GyroFilterBank _gyro_filters;
    uint32_t _gyro_clamp_events_reported{0};
    uint32_t _gyro_clamp_warn_ms{0};
    math::Vector3f filtered_rates(float dt);

    control::MotorFailureDetector _motor_fdi;
    bool _motor_fdi_enabled{true};
    bool _motor_emergency{false};
    int8_t _last_failed_motor{-1};
    uint32_t _motor_failure_ms{0};
    /** Yaw can't be controlled (quad on 3 motors): no yaw loop, spin allowed. */
    bool yaw_abandoned() const;

    float _hover_throttle{0.5f};
    // Level-equivalent collective that was holding altitude over the last ~second
    // (ALT_HOLD with a valid altitude). If the altitude estimate is lost, mid stick
    // keeps this collective instead of a hover guess. 0 = not known yet.
    float _althold_thr_lp{0.0f};
    float _last_throttle{0.0f};
    bool _landed{true};
    float _landed_timer_s{0.0f};

    // Position controller state
    PosGains _pos_gains;
    float _pos_n{0.0f}, _pos_e{0.0f};          // horizontal position target (NED m)
    float _vel_sp_n{0.0f}, _vel_sp_e{0.0f};    // slewed velocity setpoint
    float _vel_int_n{0.0f}, _vel_int_e{0.0f};  // velocity integrator (m/s^2)
    float _target_yaw{0.0f};
    bool _pos_hold_engaged{false};             // POS_HOLD: sticks centred and braked: holding _pos_*
    bool _pos_lost_warned{false};
    bool _failsafe_rtl{true};
    bool _fs_nav_active{false};                // a failsafe is flying the navigator's RTL
    bool _auto_disarm{false};                  // a navigator landing finished: disarm after this step

    // Adaptive tuning
    bool _tune_enabled{false};
    TuneConfig _tune_cfg;
    control::GainAdapter _tune[3];   // roll, pitch, yaw rate
    float _tune_z{1.0f};             // climb-rate loop scale
    bool _tune_fallback{false};
    bool _att_ran{false};            // run_attitude() ran this step (rate loops active)
    bool _alt_ctl_ran{false};        // the climb-rate loop ran this step
    float _rate_sp[3]{0, 0, 0};      // rate setpoints of the last run_attitude()
    math::Vector3f _rate_fb{0, 0, 0}; // gyro rates (after the gyro filters) the rate loop used last
    float _airborne_s{0.0f};
    void configure_tuning();
    void update_tuning(float dt);
    void tune_fallback(const char* why);
    void apply_tune_scales();

    void setup_pids();
    void reset_pids();
    void reset_position_control();
    /** Capture position / altitude / heading targets for the current mode (mode entry, failsafe end). */
    void capture_targets();
    bool nav_mode() const { return rc_optional(); }
    /** Start the navigator task that belongs to the current AUTO / RTL / LAND mode. */
    bool start_nav_task(const char** why);
    /** ALT_HOLD altitude logic with the given attitude targets (also POS_HOLD's vertical axis). */
    void run_alt_hold(float target_roll, float target_pitch, float target_yaw_rate, float dt);
    /** Position + velocity loops toward (north, east) -> roll / pitch targets. */
    void run_position(float north, float east, float speed, float dt, float& roll, float& pitch);
    /** Velocity loop (NED setpoint already slewed) -> roll / pitch targets. */
    void run_velocity(float dt, float& roll, float& pitch) {
        run_velocity(get_state().velocity_ned, true, dt, roll, pitch);
    }
    /** Same with a given velocity measurement (e.g. the drag model's airspeed when GPS is gone). */
    void run_velocity(const math::Vector3f& vel, bool integrate, float dt, float& roll, float& pitch);
    void slew_velocity(float vn, float ve, float dt);
    float yaw_rate_to(float yaw, float dt) const;
    void update_pos_hold(float dt);
    void update_nav(float dt);
    /** Follow one navigator setpoint (shared by AUTO / RTL / LAND and the failsafe RTL). */
    void fly_setpoint(const nav::NavSetpoint& sp, float dt);
    /**
     * Descent without a position estimate; true once landed. Level, or with
     * `brake`, braking to zero airspeed on the rotor-drag velocity while the
     * estimator has it (so a GPS loss at 5 m/s doesn't coast 30 m on).
     */
    bool land_in_place(float dt, bool brake = false);
    /** Attitude cascade -> roll/pitch/yaw demands. */
    void run_attitude(float target_roll, float target_pitch, float target_yaw_rate, float dt, bool integrate);
    /** Climb-rate loop -> collective throttle (hover-relative, tilt compensated). */
    float run_climb_rate(float desired_climb_m_s, float dt, bool integrate);
    float tilt_compensate(float throttle) const;
    void update_land_detector(float desired_climb, float dt, bool require_low_thrust = true);
};

} // namespace vehicles
} // namespace autopilot
