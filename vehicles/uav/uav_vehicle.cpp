#include "uav_vehicle.hpp"
#include <cmath>
#include <cstdio>

namespace autopilot {
namespace vehicles {

UAVVehicle::UAVVehicle(hal::HAL* hal, uint8_t initial_rotors)
    : VehicleBase(hal, VehicleType::UAV_MULTICOPTER),
      _rotor_count(initial_rotors) {
    auto mixer = std::make_unique<UAVQuadMixer>(initial_rotors);
    _matrix_mixer = mixer.get();
    _mixer = std::move(mixer);
    setup_pids();
    configure_tuning();
}

const char* UAVVehicle::get_type_name() const {
    switch (_rotor_count) {
        case 3:  return "UAV Multicopter (Tricopter)";
        case 4:  return "UAV Multicopter (Quad-X)";
        case 6:  return "UAV Multicopter (Hexa-X)";
        case 8:  return "UAV Multicopter (Octa-X)";
        default: return "UAV Multicopter (Multi-Rotor)";
    }
}

bool UAVVehicle::set_rotor_count(uint8_t count) {
    if (count < 3 || count > hal::PWMOutput::MAX_CHANNELS || !_matrix_mixer) {
        return false;
    }
    _rotor_count = count;
    return _matrix_mixer->configure_uav(count);
}

void UAVVehicle::setup_pids() {
    // Angle Loop (P-only or PI)
    _roll_angle_pid.set_gains(4.5f, 0.0f, 0.0f);
    _roll_angle_pid.set_limits(-4.0f, 4.0f, 0.0f); // Max rate 4 rad/s (~230 deg/s)

    _pitch_angle_pid.set_gains(4.5f, 0.0f, 0.0f);
    _pitch_angle_pid.set_limits(-4.0f, 4.0f, 0.0f);

    // Rate Loop (PID)
    _roll_rate_pid.set_gains(0.15f, 0.10f, 0.004f);
    _roll_rate_pid.set_limits(-0.5f, 0.5f, 0.2f);

    _pitch_rate_pid.set_gains(0.15f, 0.10f, 0.004f);
    _pitch_rate_pid.set_limits(-0.5f, 0.5f, 0.2f);

    _yaw_rate_pid.set_gains(0.20f, 0.05f, 0.0f);
    _yaw_rate_pid.set_limits(-0.5f, 0.5f, 0.2f);

    // Altitude and Climb Rate Loop
    _altitude_pid.set_gains(1.0f, 0.0f, 0.0f);
    _altitude_pid.set_limits(-2.0f, 2.0f, 0.0f); // Max climb/descend speed: 2 m/s

    _velocity_z_pid.set_gains(0.3f, 0.1f, 0.02f);
    _velocity_z_pid.set_limits(-0.3f, 0.4f, 0.2f); // Throttle adjustment
}

void UAVVehicle::reset_pids() {
    _roll_angle_pid.reset();
    _pitch_angle_pid.reset();
    _roll_rate_pid.reset();
    _pitch_rate_pid.reset();
    _yaw_rate_pid.reset();
    _altitude_pid.reset();
    _velocity_z_pid.reset();
}

bool UAVVehicle::set_mode(UAVFlightMode mode, const char** why) {
    auto fail = [why](const char* w) { if (why) *why = w; return false; };
    if (mode == _mode) return true;
    const auto& st = get_state();
    const bool flying = is_armed() && !_landed;
    const bool to_nav = mode == UAVFlightMode::AUTO || mode == UAVFlightMode::RTL || mode == UAVFlightMode::LAND;
    if (to_nav && !_nav && mode != UAVFlightMode::LAND) return fail("no navigator");
    if (mode == UAVFlightMode::POS_HOLD && !st.position_valid) return fail("POS_HOLD needs a GPS position");
    if (mode == UAVFlightMode::AUTO && (!_nav->mission() || _nav->mission()->count() == 0)) return fail("no mission loaded");
    if (is_armed() && mode == UAVFlightMode::AUTO) {
        const char* w = nullptr;
        if (!_nav->ready_for_mission(st, _landed, &w)) return fail(w);
    }
    if (is_armed() && mode == UAVFlightMode::RTL && (!st.position_valid || !_nav->home_valid()))
        return fail("RTL needs a GPS position and home");

    // Entering ALT_HOLD / POS_HOLD while flying steadily on manual collective: that
    // collective is the best hover guess.
    if ((mode == UAVFlightMode::ALT_HOLD || mode == UAVFlightMode::POS_HOLD) && flying &&
        std::fabs(st.vertical_velocity_m_s) < 0.5f && _last_throttle > 0.0f &&
        (_mode == UAVFlightMode::STABILIZE || _mode == UAVFlightMode::MANUAL)) {
        const auto& e = st.euler_rad;
        set_hover_throttle(_last_throttle * std::max(std::cos(e.x) * std::cos(e.y), 0.7f));
    }
    const UAVFlightMode old = _mode;
    _mode = mode;
    if (_nav && !to_nav && (old == UAVFlightMode::AUTO || old == UAVFlightMode::RTL || old == UAVFlightMode::LAND)) {
        _nav->stop();
    }
    capture_targets();
    if (to_nav && is_armed()) {
        const char* w = nullptr;
        if (!start_nav_task(&w) && mode != UAVFlightMode::LAND) {
            _mode = old;   // couldn't start: stay in the old mode
            capture_targets();
            return fail(w);
        }
    }
    return true;
}

void UAVVehicle::capture_targets() {
    const auto& st = get_state();
    _target_altitude_m = st.altitude_valid ? st.altitude_m : _target_altitude_m;
    _altitude_pid.reset();
    _velocity_z_pid.reset();
    _pos_n = st.position_ned.x;
    _pos_e = st.position_ned.y;
    _target_yaw = st.euler_rad.z;
    reset_position_control();
    // Start the velocity setpoint at the current velocity: no jerk on entry.
    if (st.position_valid) {
        _vel_sp_n = st.velocity_ned.x;
        _vel_sp_e = st.velocity_ned.y;
    }
    _pos_hold_engaged = false;
    _pos_lost_warned = false;
}

void UAVVehicle::reset_position_control() {
    _vel_sp_n = _vel_sp_e = 0.0f;
    _vel_int_n = _vel_int_e = 0.0f;
}

bool UAVVehicle::start_nav_task(const char** why) {
    if (!_nav) { if (why) *why = "no navigator"; return false; }
    const auto& st = get_state();
    switch (_mode) {
        case UAVFlightMode::AUTO: return _nav->start(nav::Navigator::Task::MISSION, st, why);
        case UAVFlightMode::RTL: return _nav->start(nav::Navigator::Task::RTL, st, why);
        case UAVFlightMode::LAND: return _nav->start(nav::Navigator::Task::LAND, st, why);
        default: return false;
    }
}

bool UAVVehicle::check_arming_inputs(std::string& failure_reason) const {
    const float thr = _user_input.throttle;
    if (_mode == UAVFlightMode::AUTO) {
        // The sticks don't fly an AUTO takeoff; the mission must be flyable from here.
        const char* why = "no navigator";
        if (!_nav || !_nav->ready_for_mission(get_state(), true, &why)) {
            failure_reason = std::string("PreArm: AUTO: ") + why;
            return false;
        }
        return true;
    }
    if (_mode == UAVFlightMode::RTL || _mode == UAVFlightMode::LAND) {
        failure_reason = "PreArm: can't take off in RTL / LAND";
        return false;
    }
    if (_mode == UAVFlightMode::POS_HOLD && !get_state().position_valid) {
        failure_reason = "PreArm: POS_HOLD needs a GPS position";
        return false;
    }
    if (_mode == UAVFlightMode::ALT_HOLD || _mode == UAVFlightMode::POS_HOLD) {
        // Mid stick holds; only above the deadband would it climb.
        if (thr > 0.5f + STICK_DEADBAND) {
            failure_reason = "PreArm: throttle above mid stick (ALT_HOLD)";
            return false;
        }
    } else if (thr >= THROTTLE_GROUND) {
        failure_reason = "PreArm: throttle not low";
        return false;
    }
    return true;
}

void UAVVehicle::on_arm() {
    // Integrators from the last flight (or from sitting on the bench) must not
    // carry into a new takeoff.
    reset_pids();
    // A new flight starts with every motor trusted again (and re-checked in the air).
    if (_matrix_mixer) _matrix_mixer->clear_motor_failures();
    _motor_fdi.reset();
    _motor_emergency = false;
    _last_failed_motor = -1;
    _motor_failure_ms = 0;
    _landed = true;
    _landed_timer_s = 0.0f;
    _last_throttle = 0.0f;
    _althold_thr_lp = 0.0f;
    // Every flight starts on the saved gains; the tuner re-learns from there.
    for (auto& a : _tune) a.reset();
    _tune_z = 1.0f;
    _tune_fallback = false;
    _airborne_s = 0.0f;
    apply_tune_scales();
    const auto& st = get_state();
    _fs_nav_active = false;
    _auto_disarm = false;
    capture_targets();
    _target_altitude_m = st.altitude_valid ? st.altitude_m : 0.0f;
    if (_mode == UAVFlightMode::AUTO) start_nav_task(nullptr);   // checked at prearm
}

void UAVVehicle::on_disarm() {
    reset_pids();
    reset_position_control();
    _last_throttle = 0.0f;
    _fs_nav_active = false;
    _auto_disarm = false;
    if (_nav) _nav->stop();
}

void UAVVehicle::set_gyro_filters(float lpf_hz, float notch_hz, float notch_bw_hz, float sample_hz) {
    control::GyroFilterBank::Config c = _gyro_filters.config();
    c.lpf_hz = lpf_hz;
    c.notch_hz = notch_hz;
    c.notch_bw_hz = notch_bw_hz;
    c.sample_hz = sample_hz;
    _gyro_filters.configure(c);
}

math::Vector3f UAVVehicle::filtered_rates(float dt) {
    if (_gyro_filters.config().hnotch_enable) {
        const uint8_t n = _matrix_mixer ? _matrix_mixer->get_num_channels() : 0;
        _gyro_filters.update_motor_frequency(_motor_fdi.mean_esc_rpm(n, now_ms()), _last_throttle, _hover_throttle);
    }
    const math::Vector3f out = _gyro_filters.apply(get_state().angular_velocity, dt);
    const auto& st = _gyro_filters.status();
    // Tell the GCS when the budget forced a change (at most every 10 s: an RPM notch can
    // cross the limit back and forth while the throttle moves).
    if (st.clamp_events != _gyro_clamp_events_reported &&
        (_gyro_clamp_warn_ms == 0 || now_ms() - _gyro_clamp_warn_ms >= 10000)) {
        _gyro_clamp_events_reported = st.clamp_events;
        _gyro_clamp_warn_ms = now_ms() ? now_ms() : 1;
        char t[51];
        std::snprintf(t, sizeof(t), "Gyro filters limited: lag %.0f>%.0f deg", static_cast<double>(st.unclamped_lag_deg),
                      static_cast<double>(_gyro_filters.config().max_lag_deg));
        post_event(4 /* WARNING */, t);
    }
    return out;
}

void UAVVehicle::run_attitude(float target_roll, float target_pitch, float target_yaw_rate, float dt, bool integrate) {
    const auto& state = get_state();
    const math::Vector3f rates = filtered_rates(dt);
    _rate_fb = rates;
    // Angle error -> desired body rate (P only), rate error -> torque demand (PID)
    const float desired_roll_rate = _roll_angle_pid.update(target_roll, state.euler_rad.x, dt, integrate);
    const float desired_pitch_rate = _pitch_angle_pid.update(target_pitch, state.euler_rad.y, dt, integrate);
    _rate_sp[0] = desired_roll_rate;
    _rate_sp[1] = desired_pitch_rate;
    _rate_sp[2] = target_yaw_rate;
    _att_ran = true;
    _demands.roll = _roll_rate_pid.update(desired_roll_rate, rates.x, dt, integrate);
    _demands.pitch = _pitch_rate_pid.update(desired_pitch_rate, rates.y, dt, integrate);
    if (yaw_abandoned()) {
        // Nothing can produce yaw torque any more: no loop, no windup.
        _yaw_rate_pid.reset();
        _demands.yaw = 0.0f;
    } else {
        _demands.yaw = _yaw_rate_pid.update(target_yaw_rate, rates.z, dt, integrate);
    }
    _demands.forward = 0.0f;
    _demands.lateral = 0.0f;
}

float UAVVehicle::tilt_compensate(float throttle) const {
    // Keep vertical thrust constant when tilted ("angle boost"), capped at ~45 deg.
    const auto& e = get_state().euler_rad;
    const float c = std::max(std::cos(e.x) * std::cos(e.y), 0.7f);
    return throttle / c;
}

float UAVVehicle::run_climb_rate(float desired_climb_m_s, float dt, bool integrate) {
    const auto& state = get_state();
    const float delta = _velocity_z_pid.update(desired_climb_m_s, state.vertical_velocity_m_s, dt, integrate);
    _alt_ctl_ran = true;
    const float thr = std::clamp(tilt_compensate(_hover_throttle + delta), 0.0f, 0.95f);

    // Hover throttle learning (slow, only in steady hover): lets the vz integrator
    // stay near zero so ALT_HOLD behaves the same on light and heavy airframes.
    if (integrate && !_landed && std::fabs(state.vertical_velocity_m_s) < 0.3f &&
        std::fabs(desired_climb_m_s) < 0.2f) {
        constexpr float TAU_S = 5.0f;
        const float level_thr = _hover_throttle + delta;
        set_hover_throttle(_hover_throttle + (level_thr - _hover_throttle) * (dt / TAU_S));
    }
    return thr;
}

void UAVVehicle::update_land_detector(float desired_climb, float dt, bool require_low_thrust) {
    const auto& state = get_state();
    // Landed = we're asking to go down (or idle), the motors are near idle relative
    // to hover, and nothing is moving. Must hold for 1 s.
    const bool want_down = desired_climb <= 0.0f;
    const bool low_thrust = !require_low_thrust || _last_throttle < 0.6f * _hover_throttle;
    // With yaw abandoned the vehicle spins all the way down: only roll/pitch count.
    const auto& w = state.angular_velocity;
    const float rot = yaw_abandoned() ? std::sqrt(w.x * w.x + w.y * w.y) : w.length();
    const bool still = std::fabs(state.vertical_velocity_m_s) < 0.25f && rot < 0.5f;
    if (want_down && low_thrust && still) {
        _landed_timer_s += dt;
        if (_landed_timer_s >= (require_low_thrust ? 1.0f : 3.0f)) _landed = true;
    } else {
        _landed_timer_s = 0.0f;
        if (_last_throttle > 0.8f * _hover_throttle) _landed = false;
    }
}

void UAVVehicle::run_alt_hold(float target_roll, float target_pitch, float target_yaw_rate, float dt) {
    const auto& state = get_state();
    // Mid stick = hold altitude, outside the deadband = climb/descend rate.
    const float stick = std::clamp(_user_input.throttle, 0.0f, 1.0f) - 0.5f;
    float desired_climb;
    if (std::fabs(stick) > STICK_DEADBAND) {
        const float s = (std::fabs(stick) - STICK_DEADBAND) / (0.5f - STICK_DEADBAND);
        desired_climb = std::copysign(s * MAX_CLIMB_RATE, stick);
        _target_altitude_m = state.altitude_m;   // re-capture when the stick is released
    } else {
        desired_climb = _altitude_pid.update(_target_altitude_m, state.altitude_m, dt);
    }

    // On the ground, only a deliberate climb stick takes off (altitude noise
    // around the target must not lift the vehicle). No windup while waiting.
    if (_landed && stick <= STICK_DEADBAND) {
        _demands = control::ControlDemands{};
        reset_pids();
        reset_position_control();
        _target_altitude_m = state.altitude_m;
        _last_throttle = 0.0f;
        return;
    }
    const bool integrate = !_landed;
    run_attitude(target_roll, target_pitch, target_yaw_rate, dt, integrate);
    _demands.throttle = run_climb_rate(desired_climb, dt, integrate);
    _last_throttle = _demands.throttle;
    if (!_landed) {
        const auto& e = state.euler_rad;
        const float level = _demands.throttle * std::max(std::cos(e.x) * std::cos(e.y), 0.7f);
        _althold_thr_lp = _althold_thr_lp <= 0.0f ? level : _althold_thr_lp + (level - _althold_thr_lp) * (dt / (1.0f + dt));
    }
    update_land_detector(desired_climb, dt);
}

void UAVVehicle::update_controller(float dt) {
    const auto& state = get_state();

    // A failsafe RTL just ended (RC came back): the pilot's mode takes over again
    // from where the vehicle is now.
    if (_fs_nav_active) {
        _fs_nav_active = false;
        if (_nav) _nav->stop();
        capture_targets();
        if (nav_mode()) start_nav_task(nullptr);
    }

    if (_mode == UAVFlightMode::MANUAL) {
        _demands = _user_input;
        _last_throttle = _demands.throttle;
        return;
    }
    if (nav_mode()) {
        update_nav(dt);
        return;
    }

    const float target_roll = std::clamp(_user_input.roll, -1.0f, 1.0f) * MAX_ANGLE_RAD;
    const float target_pitch = std::clamp(_user_input.pitch, -1.0f, 1.0f) * MAX_ANGLE_RAD;
    const float target_yaw_rate = std::clamp(_user_input.yaw, -1.0f, 1.0f) * MAX_YAW_RATE;

    if (_mode == UAVFlightMode::POS_HOLD && state.altitude_valid) {
        update_pos_hold(dt);
        return;
    }
    if (_mode == UAVFlightMode::ALT_HOLD && state.altitude_valid) {
        run_alt_hold(target_roll, target_pitch, target_yaw_rate, dt);
        return;
    }

    // STABILIZE (or ALT_HOLD / POS_HOLD without an altitude estimate): pilot sets collective.
    float thr_in = std::clamp(_user_input.throttle, 0.0f, 1.0f);
    if (_mode == UAVFlightMode::ALT_HOLD || _mode == UAVFlightMode::POS_HOLD) {
        // Altitude estimate lost (e.g. the baro died): the pilot is still holding
        // the stick at mid for "hold", so mid stick must mean "the collective that was
        // just holding altitude", not 50 % collective (which climbs or sinks away).
        // Piecewise linear: 0 -> 0, 0.5 -> that collective, 1 -> 1.
        const float mid = _althold_thr_lp > 0.05f ? std::clamp(_althold_thr_lp, 0.15f, 0.85f) : _hover_throttle;
        thr_in = thr_in <= 0.5f ? thr_in * 2.0f * mid : mid + (thr_in - 0.5f) * 2.0f * (1.0f - mid);
    }
    if (thr_in < THROTTLE_GROUND) {
        // Throttle at zero = sitting on the ground: no torque demands (the mixer
        // would otherwise lift motors to make room for them) and no windup.
        _demands = control::ControlDemands{};
        reset_pids();
        _landed = true;
        _last_throttle = 0.0f;
        return;
    }
    // Integrate only once there's enough thrust to be flying.
    const bool integrate = thr_in > 0.5f * _hover_throttle;
    if (integrate) _landed = false;
    run_attitude(target_roll, target_pitch, target_yaw_rate, dt, integrate);
    _demands.throttle = std::clamp(tilt_compensate(thr_in), 0.0f, 1.0f);
    _last_throttle = _demands.throttle;
}

// ---------------------------------------------------------------- position control

void UAVVehicle::slew_velocity(float vn, float ve, float dt) {
    float dn = vn - _vel_sp_n, de = ve - _vel_sp_e;
    const float d = std::sqrt(dn * dn + de * de);
    const float max_step = NAV_ACCEL_SLEW * dt;
    if (d > max_step) {
        dn *= max_step / d;
        de *= max_step / d;
    }
    _vel_sp_n += dn;
    _vel_sp_e += de;
}

void UAVVehicle::run_velocity(const math::Vector3f& vel, bool integrate, float dt, float& roll, float& pitch) {
    const auto& st = get_state();
    constexpr float G = 9.80665f;
    const float en = _vel_sp_n - vel.x, ee = _vel_sp_e - vel.y;
    // PI on velocity -> horizontal acceleration. The integrator learns wind and trim.
    if (integrate) {
        _vel_int_n += en * _pos_gains.vel_i * dt;
        _vel_int_e += ee * _pos_gains.vel_i * dt;
    }
    const float im = std::sqrt(_vel_int_n * _vel_int_n + _vel_int_e * _vel_int_e);
    if (im > NAV_VEL_IMAX) {
        _vel_int_n *= NAV_VEL_IMAX / im;
        _vel_int_e *= NAV_VEL_IMAX / im;
    }
    float an = en * _pos_gains.vel_p + _vel_int_n, ae = ee * _pos_gains.vel_p + _vel_int_e;
    const float amax = G * std::tan(NAV_MAX_ANGLE_RAD);
    const float am = std::sqrt(an * an + ae * ae);
    if (am > amax) {
        an *= amax / am;
        ae *= amax / am;
    }
    // Earth-frame acceleration -> body forward / right -> pitch (nose down = forward) / roll.
    const float c = std::cos(st.euler_rad.z), s = std::sin(st.euler_rad.z);
    const float a_fwd = an * c + ae * s, a_right = -an * s + ae * c;
    pitch = std::clamp(-std::atan(a_fwd / G), -NAV_MAX_ANGLE_RAD, NAV_MAX_ANGLE_RAD);
    roll = std::clamp(std::atan(a_right * std::cos(pitch) / G), -NAV_MAX_ANGLE_RAD, NAV_MAX_ANGLE_RAD);
}

void UAVVehicle::run_position(float north, float east, float speed, float dt, float& roll, float& pitch) {
    const auto& st = get_state();
    const float en = north - st.position_ned.x, ee = east - st.position_ned.y;
    const float d = std::sqrt(en * en + ee * ee);
    // Speed toward the target: proportional close in, a braking profile further out,
    // never above the requested speed.
    const float v = std::min({std::max(speed, 0.0f), _pos_gains.pos_p * d, std::sqrt(2.0f * NAV_BRAKE_ACCEL * d)});
    const float vn = d > 1e-3f ? en / d * v : 0.0f, ve = d > 1e-3f ? ee / d * v : 0.0f;
    slew_velocity(vn, ve, dt);
    run_velocity(dt, roll, pitch);
}

float UAVVehicle::yaw_rate_to(float yaw, float dt) const {
    (void)dt;
    float err = yaw - get_state().euler_rad.z;
    while (err > static_cast<float>(M_PI)) err -= 2.0f * static_cast<float>(M_PI);
    while (err < -static_cast<float>(M_PI)) err += 2.0f * static_cast<float>(M_PI);
    return std::clamp(NAV_YAW_P * err, -NAV_MAX_YAW_RATE, NAV_MAX_YAW_RATE);
}

void UAVVehicle::update_pos_hold(float dt) {
    const auto& st = get_state();
    const float yaw_rate = std::clamp(_user_input.yaw, -1.0f, 1.0f) * MAX_YAW_RATE;
    if (!st.position_valid) {
        // GPS gone: altitude hold with the sticks flying the attitude, until it returns.
        if (!_pos_lost_warned) {
            post_event(4 /* WARNING */, "POS_HOLD: position lost, holding altitude only");
            _pos_lost_warned = true;
        }
        _pos_hold_engaged = false;
        reset_position_control();
        run_alt_hold(std::clamp(_user_input.roll, -1.0f, 1.0f) * MAX_ANGLE_RAD,
                     std::clamp(_user_input.pitch, -1.0f, 1.0f) * MAX_ANGLE_RAD, yaw_rate, dt);
        return;
    }
    if (_pos_lost_warned) {
        _pos_lost_warned = false;
        _pos_n = st.position_ned.x;
        _pos_e = st.position_ned.y;
    }
    float roll = 0.0f, pitch = 0.0f;
    if (_landed) {
        // Sitting on the ground: nothing to hold yet.
        reset_position_control();
        _pos_n = st.position_ned.x;
        _pos_e = st.position_ned.y;
        _pos_hold_engaged = false;
    } else {
        // Sticks: forward / right velocity in the body's heading frame.
        const float fwd = -std::clamp(_user_input.pitch, -1.0f, 1.0f);
        const float right = std::clamp(_user_input.roll, -1.0f, 1.0f);
        const bool sticks = std::fabs(fwd) > STICK_DEADBAND || std::fabs(right) > STICK_DEADBAND;
        if (sticks) {
            const float c = std::cos(st.euler_rad.z), s = std::sin(st.euler_rad.z);
            const float vf = fwd * POSHOLD_SPEED, vr = right * POSHOLD_SPEED;
            slew_velocity(vf * c - vr * s, vf * s + vr * c, dt);
            run_velocity(dt, roll, pitch);
            _pos_hold_engaged = false;
        } else if (!_pos_hold_engaged) {
            // Released: brake to a stop, then hold the point where it stopped.
            slew_velocity(0.0f, 0.0f, dt);
            run_velocity(dt, roll, pitch);
            const float v2 = st.velocity_ned.x * st.velocity_ned.x + st.velocity_ned.y * st.velocity_ned.y;
            if (v2 < 0.3f * 0.3f && std::fabs(_vel_sp_n) + std::fabs(_vel_sp_e) < 0.05f) {
                _pos_n = st.position_ned.x;
                _pos_e = st.position_ned.y;
                _pos_hold_engaged = true;
            }
        } else {
            run_position(_pos_n, _pos_e, POSHOLD_SPEED, dt, roll, pitch);
        }
    }
    run_alt_hold(roll, pitch, yaw_rate, dt);
}

void UAVVehicle::update_nav(float dt) {
    const auto& st = get_state();
    if (!st.position_valid || !st.altitude_valid || !_nav) {
        // No position (GPS lost) or no altitude: the mission can't be flown. Land here,
        // level, like the failsafe does; stay in LAND so the GCS sees why.
        if (_mode != UAVFlightMode::LAND) {
            post_event(2 /* CRITICAL */, "Position lost: landing");
            _mode = UAVFlightMode::LAND;
        }
        if (_nav && _nav->task() != nav::Navigator::Task::NONE) _nav->stop();
        if (land_in_place(dt, true)) _auto_disarm = true;
        return;
    }
    if (_nav->task() == nav::Navigator::Task::NONE) {
        const char* why = nullptr;
        if (!start_nav_task(&why)) {
            // Can't fly the task (e.g. mission cleared): hold here and say why once.
            char t[51];
            std::snprintf(t, sizeof(t), "%s refused: %s", _mode == UAVFlightMode::AUTO ? "AUTO" : "RTL",
                          why ? why : "?");
            post_event(4, t);
            _mode = UAVFlightMode::POS_HOLD;
            capture_targets();
            update_pos_hold(dt);
            return;
        }
    }
    const nav::NavSetpoint& sp = _nav->update(st, _landed, dt);
    fly_setpoint(sp, dt);
    if (_nav->done_on_ground() && _landed) _auto_disarm = true;
}

void UAVVehicle::fly_setpoint(const nav::NavSetpoint& sp, float dt) {
    using Kind = nav::NavSetpoint::Kind;
    const auto& st = get_state();
    if (sp.kind == Kind::IDLE) {
        _demands = control::ControlDemands{};
        reset_pids();
        reset_position_control();
        _last_throttle = 0.0f;
        _landed = true;
        return;
    }
    float n = _pos_n, e = _pos_e, alt = _target_altitude_m, speed = POSHOLD_SPEED;
    if (sp.kind != Kind::NONE) {
        n = sp.north;
        e = sp.east;
        alt = sp.alt;
        speed = sp.speed > 0.0f ? sp.speed : POSHOLD_SPEED;
    }
    _pos_n = n;
    _pos_e = e;
    _target_altitude_m = alt;

    float desired_climb;
    if (sp.kind == Kind::LAND) {
        desired_climb = -std::max(sp.descent_rate, 0.1f);
    } else {
        desired_climb = std::clamp(_altitude_pid.update(alt, st.altitude_m, dt), -NAV_MAX_DESCENT, MAX_CLIMB_RATE);
        if (_landed && alt <= st.altitude_m + 0.5f) {
            // On the ground with nothing to climb to: motors idle, nothing winds up.
            _demands = control::ControlDemands{};
            reset_pids();
            reset_position_control();
            _last_throttle = 0.0f;
            return;
        }
    }

    float roll = 0.0f, pitch = 0.0f, yaw_rate = 0.0f;
    if (_landed) {
        reset_position_control();   // spooling up / touching down: stay level
    } else {
        run_position(n, e, speed, dt, roll, pitch);
        if (std::isfinite(sp.yaw)) {
            _target_yaw = sp.yaw;
        } else if (sp.kind == Kind::POSITION && !sp.holding) {
            const float dn = n - st.position_ned.x, de = e - st.position_ned.y;
            if (dn * dn + de * de > 3.0f * 3.0f) _target_yaw = std::atan2(de, dn);   // face the way it flies
        }
        yaw_rate = yaw_rate_to(_target_yaw, dt);
    }
    const bool integrate = !_landed;
    run_attitude(roll, pitch, yaw_rate, dt, integrate);
    _demands.throttle = run_climb_rate(desired_climb, dt, integrate);
    _last_throttle = _demands.throttle;
    update_land_detector(desired_climb, dt);
}

bool UAVVehicle::land_in_place(float dt, bool brake) {
    const auto& state = get_state();
    if (_landed && _last_throttle <= 0.0f) {
        _demands = control::ControlDemands{};
        return true;   // already on the ground
    }
    // Level (or braking on the drag-model airspeed), no yaw, descend.
    float roll = 0.0f, pitch = 0.0f;
    if (brake && !_landed && _fusion && _fusion->tilt_aiding() == fusion::SensorFusion::TiltAiding::DRAG) {
        _vel_sp_n = _vel_sp_e = 0.0f;
        _vel_int_n = _vel_int_e = 0.0f;
        run_velocity(_fusion->air_velocity_ned(), false, dt, roll, pitch);
    } else {
        reset_position_control();
    }
    run_attitude(roll, pitch, 0.0f, dt, true);
    if (state.altitude_valid) {
        _demands.throttle = run_climb_rate(-LAND_SPEED, dt, true);
    } else {
        // No altitude estimate: open-loop gentle descent just below hover.
        _demands.throttle = std::clamp(tilt_compensate(0.85f * _hover_throttle), 0.0f, 1.0f);
    }
    _last_throttle = _demands.throttle;
    // Without altitude the throttle never drops, so "still for 3 s" alone means landed.
    update_land_detector(-LAND_SPEED, dt, state.altitude_valid);
    _target_altitude_m = state.altitude_m;
    return _landed;
}

bool UAVVehicle::apply_failsafe_land(float dt) {
    const auto& state = get_state();
    // RC loss / low battery / a predicted shortfall (energy, GPS) with a good position
    // and a home: fly home and land there (ArduPilot's default). Estimator, IMU or motor trouble: land right here.
    const uint8_t r = _failsafe.reasons();
    const bool rtl_ok = _failsafe_rtl && _nav && state.position_valid && state.altitude_valid &&
                        _nav->home_valid() && !_motor_emergency &&
                        !(r & (control::FS_ESTIMATOR | control::FS_NO_IMU | control::FS_MOTOR)) &&
                        (r & (control::FS_RC_LOSS | control::FS_BATTERY | control::FS_ENERGY | control::FS_GPS_TREND));
    if (rtl_ok) {
        if (!_fs_nav_active) {
            _fs_nav_active = true;
            // Already in RTL / LAND: let that task carry on; otherwise go home.
            const auto t = _nav->task();
            const bool keep = (_mode == UAVFlightMode::RTL && t == nav::Navigator::Task::RTL) ||
                              (_mode == UAVFlightMode::LAND && t == nav::Navigator::Task::LAND);
            if (!keep) {
                if (_landed && _last_throttle <= 0.0f) {
                    _demands = control::ControlDemands{};
                    return true;   // on the ground already: just disarm
                }
                _nav->start(nav::Navigator::Task::RTL, state, nullptr);
                post_event(2 /* CRITICAL */, "Failsafe: returning home");
            }
        }
        const nav::NavSetpoint& sp = _nav->update(state, _landed, dt);
        fly_setpoint(sp, dt);
        return _nav->done_on_ground() && _landed;
    }
    if (_fs_nav_active) {
        // Lost the position during the failsafe RTL: land where we are.
        _fs_nav_active = false;
        _nav->stop();
    }
    return land_in_place(dt);
}

bool UAVVehicle::yaw_abandoned() const {
    if (!_matrix_mixer) return false;
    const auto st = _matrix_mixer->allocation_status();
    return st == control::AllocationStatus::NO_YAW || st == control::AllocationStatus::UNCONTROLLABLE;
}

void UAVVehicle::step(float dt) {
    _att_ran = false;
    _alt_ctl_ran = false;
    VehicleBase::step(dt);
    update_tuning(dt);
    if (_auto_disarm) {
        // A navigator landing (AUTO / RTL / LAND) touched down: stop the motors.
        _auto_disarm = false;
        if (is_armed()) {
            disarm();
            post_event(6 /* INFO */, "Landed: disarmed");
        }
        return;
    }
    if (!_motor_fdi_enabled || !_matrix_mixer || !is_armed()) return;
    // After a failure that already costs yaw (or more), the vehicle spins and the
    // detector's assumptions no longer hold: don't stack further verdicts on it.
    const auto status = _matrix_mixer->allocation_status();
    if (status != control::AllocationStatus::NOMINAL && status != control::AllocationStatus::DEGRADED) return;
    // MANUAL doesn't run the land detector: there, flying = real collective.
    const bool flying = _mode == UAVFlightMode::MANUAL ? _last_throttle > 0.2f : !_landed;
    // The gyro rates after the notch / low-pass when the rate loop ran this tick: motor
    // vibration differentiated into angular acceleration would read as lost thrust.
    const math::Vector3f& w = _att_ran ? _rate_fb : get_state().angular_velocity;
    const int m = _motor_fdi.update(*_matrix_mixer, w, _demands.throttle, dt, flying,
                                    now_ms());
    if (m >= 0) declare_motor_failed(static_cast<uint8_t>(m), _motor_fdi.last_cause());
}

void UAVVehicle::declare_motor_failed(uint8_t channel, control::MotorFailureDetector::Cause cause) {
    if (!_matrix_mixer || _matrix_mixer->is_motor_failed(channel)) return;
    if (!_matrix_mixer->set_motor_failed(channel)) return;
    _last_failed_motor = static_cast<int8_t>(channel);
    _motor_failure_ms = now_ms();
    _motor_fdi.reset();

    // The airframe just changed under the tuner: back to the saved gains.
    if (_tune_enabled && !_tune_fallback) tune_fallback("motor failure");

    // The yaw integrator was fighting the failure: start clean. Roll/pitch keep
    // theirs (the re-allocated mixer gives the same torque per unit demand).
    _yaw_rate_pid.reset();

    const auto status = _matrix_mixer->allocation_status();
    // Enough collective left to hover with some margin for control?
    const bool thrust_ok = _matrix_mixer->collective_limit() >= 1.15f * _hover_throttle;
    const bool emergency = status != control::AllocationStatus::DEGRADED || !thrust_ok;
    if (emergency) _motor_emergency = true;

    char t[51];
    std::snprintf(t, sizeof(t), "Motor %u failed (%s)", static_cast<unsigned>(channel + 1),
                  control::motor_failure_cause_name(cause));
    post_event(2 /* MAV_SEVERITY_CRITICAL */, t);
    if (status == control::AllocationStatus::DEGRADED && thrust_ok) {
        post_event(4 /* WARNING */, "Flying on remaining motors, yaw degraded: land");
    } else if (status == control::AllocationStatus::NO_YAW) {
        post_event(1 /* ALERT */, "No yaw control left: spinning, landing now");
    } else if (status == control::AllocationStatus::UNCONTROLLABLE) {
        post_event(0 /* EMERGENCY */, "Not enough motors left: emergency descent");
    } else {
        post_event(1 /* ALERT */, "Not enough thrust left: landing now");
    }
}

// ---------------------------------------------------------------- adaptive tuning

void UAVVehicle::configure_tuning() {
    const math::PID* rate[3] = {&_roll_rate_pid, &_pitch_rate_pid, &_yaw_rate_pid};
    for (int i = 0; i < 3; ++i) {
        control::GainAdapter::Config c = _tune[i].config();
        c.target_bw = i < 2 ? _tune_cfg.rp_bw : _tune_cfg.yaw_bw;
        c.min_scale = _tune_cfg.min_scale;
        // Yaw may only come down (a hot yaw tune), never be raised above the saved gains:
        // yaw authority comes from the same motors as roll / pitch / thrust and is the
        // first thing given up in saturation or after a motor failure. Raising it took
        // headroom from the motor-failure re-allocation in testing.
        c.max_scale = i < 2 ? _tune_cfg.max_scale : 1.0f;
        _tune[i].configure(c, rate[i]->config().kp);
    }
    _tune_z = 1.0f;
    _tune_fallback = false;
    apply_tune_scales();
}

void UAVVehicle::set_tune_config(const TuneConfig& c) {
    _tune_cfg = c;
    _tune_cfg.min_scale = std::clamp(c.min_scale, 0.1f, 1.0f);
    _tune_cfg.max_scale = std::clamp(c.max_scale, 1.0f, 10.0f);
    configure_tuning();
}

void UAVVehicle::set_adaptive_tuning(bool on) {
    if (on == _tune_enabled) return;
    _tune_enabled = on;
    // Switching on or off mid-flight: start from the saved gains either way.
    for (auto& a : _tune) a.reset();
    _tune_z = 1.0f;
    _tune_fallback = false;
    apply_tune_scales();
}

UAVVehicle::TuneState UAVVehicle::tune_state() const {
    if (!_tune_enabled) return TuneState::OFF;
    if (_tune_fallback) return TuneState::FALLBACK;
    for (const auto& a : _tune) {
        if (a.converged()) return TuneState::TUNED;
    }
    return TuneState::LEARNING;
}

float UAVVehicle::tune_scale(UAVPid which) const {
    switch (which) {
        case UAVPid::ROLL_RATE: return _roll_rate_pid.gain_scale();
        case UAVPid::PITCH_RATE: return _pitch_rate_pid.gain_scale();
        case UAVPid::YAW_RATE: return _yaw_rate_pid.gain_scale();
        case UAVPid::CLIMB_RATE: return _velocity_z_pid.gain_scale();
        default: return 1.0f;
    }
}

bool UAVVehicle::learned_gains_available() const {
    if (!_tune_enabled || _tune_fallback) return false;
    for (const auto& a : _tune) {
        if (a.converged()) return true;
    }
    return false;
}

void UAVVehicle::clear_learned_tuning() {
    for (auto& a : _tune) a.reset();
    _tune_z = 1.0f;
    _tune_fallback = false;
    apply_tune_scales();
}

void UAVVehicle::apply_tune_scales() {
    const bool on = _tune_enabled && !_tune_fallback;
    _roll_rate_pid.set_gain_scale(on ? _tune[0].scale() : 1.0f);
    _pitch_rate_pid.set_gain_scale(on ? _tune[1].scale() : 1.0f);
    _yaw_rate_pid.set_gain_scale(on ? _tune[2].scale() : 1.0f);
    _velocity_z_pid.set_gain_scale(on ? _tune_z : 1.0f);
}

void UAVVehicle::tune_fallback(const char* why) {
    _tune_fallback = true;
    for (auto& a : _tune) a.lock_to_saved();
    _tune_z = 1.0f;
    apply_tune_scales();
    char t[51];
    std::snprintf(t, sizeof(t), "Tune: %.24s, saved gains", why);
    post_event(4 /* WARNING */, t);
}

void UAVVehicle::update_tuning(float dt) {
    if (!_tune_enabled) {
        apply_tune_scales();
        return;
    }
    const bool flying = is_armed() && !_landed;
    _airborne_s = flying ? _airborne_s + dt : 0.0f;
    // Parameter writes change the saved gains: keep the adapters anchored to them.
    _tune[0].set_saved_kp(_roll_rate_pid.config().kp);
    _tune[1].set_saved_kp(_pitch_rate_pid.config().kp);
    _tune[2].set_saved_kp(_yaw_rate_pid.config().kp);
    if (_tune_fallback || !_att_ran) {
        apply_tune_scales();
        return;
    }

    // Learn only from clean, closed-loop, unsaturated flight.
    bool saturated = false;
    bool nominal = true;
    if (_matrix_mixer) {
        nominal = _matrix_mixer->allocation_status() == control::AllocationStatus::NOMINAL;
        for (uint8_t i = 0; i < _rotor_count; ++i) {
            const float o = _matrix_mixer->last_output(i);
            if (o > 0.97f || o < 0.03f) saturated = true;
        }
    }
    const bool failsafe = _failsafe.action() != control::FailsafeAction::NONE;
    const bool learn = flying && _mode != UAVFlightMode::MANUAL && !failsafe && !saturated && nominal &&
                       _airborne_s > 1.0f;

    // The rates the rate loop itself sees (after the notch / low-pass): motor vibration
    // the filters take out must not look like an oscillation of the loop to the tuner.
    const math::Vector3f& w = _rate_fb;
    const float rate[3] = {w.x, w.y, w.z};
    const float u[3] = {_demands.roll, _demands.pitch, _demands.yaw};
    static const char* const AXIS[3] = {"roll", "pitch", "yaw"};
    for (int i = 0; i < 3; ++i) {
        const bool learn_i = learn && (i < 2 || !yaw_abandoned());
        _tune[i].update(u[i], rate[i], _rate_sp[i], dt, learn_i);
        if (_tune[i].take_oscillation_event() && flying) {
            if (_tune[i].scale() > 1.05f) {
                char why[40];
                std::snprintf(why, sizeof(why), "%s oscillating", AXIS[i]);
                tune_fallback(why);
                return;
            }
            // Oscillating on gains at or below the saved ones: the saved tune is too hot.
            _tune[i].cap_scale(0.6f * _tune[i].scale());
            char t[51];
            std::snprintf(t, sizeof(t), "Tune: %s oscillating, gains cut to %d%%", AXIS[i],
                          static_cast<int>(_tune[i].scale() * 100.0f + 0.5f));
            post_event(4 /* WARNING */, t);
        }
    }

    // Climb-rate loop: its plant gain is g / hover throttle (vertical acceleration
    // per unit of collective), and the hover throttle is learned in flight.
    if (learn && _alt_ctl_ran && _airborne_s > 3.0f) {
        const float kp = _velocity_z_pid.config().kp;
        if (kp > 1e-6f) {
            constexpr float G = 9.80665f;
            const float tgt = std::clamp(_tune_cfg.z_bw * _hover_throttle / G / kp, _tune_cfg.min_scale,
                                         _tune_cfg.max_scale);
            const float step = 0.3f * dt * _tune_z;
            _tune_z += std::clamp(tgt - _tune_z, -step, step);
        }
    }
    apply_tune_scales();
}

} // namespace vehicles
} // namespace autopilot
