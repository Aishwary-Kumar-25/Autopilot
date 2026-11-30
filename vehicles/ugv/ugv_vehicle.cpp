#include "ugv_vehicle.hpp"
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <string>

namespace autopilot {
namespace vehicles {

UGVVehicle::UGVVehicle(hal::HAL* hal, UGVSteeringType steering_type)
    : UGVVehicle(hal, steering_type, VehicleType::UGV_GROUND_ROVER) {}

UGVVehicle::UGVVehicle(hal::HAL* hal, UGVSteeringType steering_type, VehicleType type)
    : VehicleBase(hal, type) {
    _mixer = std::make_unique<UGVMixer>(steering_type);
    setup_pids();
}

void UGVVehicle::setup_pids() {
    // Heading PI: outputs yaw steering demand [-1.0, 1.0]. The damping (D) term
    // comes from the gyro yaw rate in update_controller(), not from differentiating
    // the wrapped heading error (which spikes at the +-180 deg wrap and on every
    // new target heading).
    _heading_pid.set_gains(1.2f, 0.05f, 0.0f);
    _heading_pid.set_limits(-1.0f, 1.0f, 0.3f);

    // Speed PID: outputs forward throttle demand [-1.0, 1.0]
    _speed_pid.set_gains(0.5f, 0.1f, 0.02f);
    _speed_pid.set_limits(-1.0f, 1.0f, 0.4f);
}

bool UGVVehicle::set_mode(UGVMode mode, const char** why) {
    auto fail = [why](const char* w) { if (why) *why = w; return false; };
    if (mode == _mode) return true;
    const bool to_nav = mode == UGVMode::AUTO || mode == UGVMode::RTL;
    const auto& st = get_state();
    if (to_nav && !_nav) return fail("no navigator");
    if (mode == UGVMode::AUTO && (!_nav->mission() || _nav->mission()->count() == 0)) return fail("no mission loaded");
    if (to_nav && is_armed() && !st.position_valid) return fail("no position (GPS)");
    const UGVMode old = _mode;
    if (_nav && !to_nav && (old == UGVMode::AUTO || old == UGVMode::RTL)) _nav->stop();
    if (mode != UGVMode::MANUAL && old == UGVMode::MANUAL) {
        _target_heading_rad = st.heading_rad;
        _heading_pid.reset();
        _speed_pid.reset();
    }
    if (mode == UGVMode::HEADING_HOLD || mode == UGVMode::SPEED_HOLD) _target_heading_rad = st.heading_rad;
    _mode = mode;
    if (to_nav && is_armed()) {
        const char* w = nullptr;
        if (!start_nav_task(&w)) {
            _mode = old;
            return fail(w);
        }
    }
    return true;
}

bool UGVVehicle::start_nav_task(const char** why) {
    if (!_nav) { if (why) *why = "no navigator"; return false; }
    _heading_pid.reset();
    _speed_pid.reset();
    if (_mode == UGVMode::AUTO) return _nav->start(nav::Navigator::Task::MISSION, get_state(), why);
    if (_mode == UGVMode::RTL) return _nav->start(nav::Navigator::Task::RTL, get_state(), why);
    return false;
}

bool UGVVehicle::check_arming_inputs(std::string& failure_reason) const {
    if (_mode == UGVMode::AUTO) {
        const char* why = "no navigator";
        if (!_nav || !_nav->ready_for_mission(get_state(), false, &why)) {
            failure_reason = std::string("PreArm: AUTO: ") + why;
            return false;
        }
        return true;   // the sticks don't drive in AUTO
    }
    if (_mode == UGVMode::RTL) {
        failure_reason = "PreArm: can't start in RTL";
        return false;
    }
    if (std::fabs(_user_input.forward) > 0.1f || std::fabs(_user_input.throttle) > 0.1f) {
        failure_reason = "PreArm: drive stick not neutral";
        return false;
    }
    return true;
}

void UGVVehicle::on_arm() {
    _heading_pid.reset();
    _speed_pid.reset();
    if (_mode == UGVMode::AUTO) start_nav_task(nullptr);   // checked at prearm
}

void UGVVehicle::on_disarm() {
    if (_nav) _nav->stop();
}

void UGVVehicle::stop_here(float dt) {
    // Brake actively (reverse drive against the speed) instead of coasting, then idle.
    _demands = control::ControlDemands{};
    _heading_pid.reset();
    const auto& st = get_state();
    if (dt > 0.0f && st.position_valid) {
        const float v = st.velocity_ned.x * std::cos(st.heading_rad) + st.velocity_ned.y * std::sin(st.heading_rad);
        if (std::fabs(v) > 0.1f) {
            _demands.forward = std::clamp(_speed_pid.update(0.0f, v, dt), -1.0f, 1.0f);
            _demands.throttle = _demands.forward;
            return;
        }
    }
    _speed_pid.reset();
}

float UGVVehicle::steer_to(float heading, float dt) {
    float err = heading - get_state().heading_rad;
    while (err > static_cast<float>(M_PI)) err -= 2.0f * static_cast<float>(M_PI);
    while (err < -static_cast<float>(M_PI)) err += 2.0f * static_cast<float>(M_PI);
    const float steer = _heading_pid.update(err, 0.0f, dt) - HEADING_KD * get_state().angular_velocity.z;
    return std::clamp(steer, -1.0f, 1.0f);
}

void UGVVehicle::update_nav(float dt) {
    const auto& st = get_state();
    if (!_nav || !st.position_valid) {
        post_event(2 /* CRITICAL */, "Position lost: stopping (HOLD)");
        if (_nav) _nav->stop();
        _mode = UGVMode::HOLD;
        stop_here(0.0f);
        return;
    }
    if (_nav->task() == nav::Navigator::Task::NONE) {
        const char* why = nullptr;
        if (!start_nav_task(&why)) {
            char t[51];
            std::snprintf(t, sizeof(t), "%s refused: %s", _mode == UGVMode::AUTO ? "AUTO" : "RTL", why ? why : "?");
            post_event(4, t);
            _mode = UGVMode::HOLD;
            stop_here(dt);
            return;
        }
    }
    const nav::NavSetpoint& sp = _nav->update(st, true, dt);
    using Kind = nav::NavSetpoint::Kind;
    if (sp.kind != Kind::POSITION || sp.holding) {
        stop_here(dt);   // arrived / done: a rover holds by stopping
        return;
    }
    const float dn = sp.north - st.position_ned.x, de = sp.east - st.position_ned.y;
    const float d = std::sqrt(dn * dn + de * de);
    const float bearing = std::atan2(de, dn);
    float err = bearing - st.heading_rad;
    while (err > static_cast<float>(M_PI)) err -= 2.0f * static_cast<float>(M_PI);
    while (err < -static_cast<float>(M_PI)) err += 2.0f * static_cast<float>(M_PI);
    _demands = control::ControlDemands{};
    _demands.yaw = steer_to(bearing, dt);
    // Slow down for sharp turns and on the approach to the point.
    const float turn = std::clamp(std::cos(err), NAV_MIN_TURN_SPEED, 1.0f);
    const float speed = std::min(sp.speed * turn, NAV_SLOWDOWN_GAIN * d + 0.2f);
    const float current_speed = st.velocity_ned.x * std::cos(st.heading_rad) + st.velocity_ned.y * std::sin(st.heading_rad);
    _demands.forward = std::clamp(_speed_pid.update(speed, current_speed, dt), -1.0f, 1.0f);
    _demands.throttle = _demands.forward;
}

void UGVVehicle::update_controller(float dt) {
    const auto& state = get_state();

    if (_mode == UGVMode::MANUAL) {
        _demands = _user_input;
        return;
    }
    if (_mode == UGVMode::HOLD) {
        stop_here(dt);
        return;
    }
    if (_mode == UGVMode::AUTO || _mode == UGVMode::RTL) {
        update_nav(dt);
        return;
    }

    _demands = _user_input;

    // Heading hold
    if (_mode == UGVMode::HEADING_HOLD || _mode == UGVMode::SPEED_HOLD) {
        float heading_err = _target_heading_rad - state.heading_rad;
        // Wrap heading error between -PI and +PI
        while (heading_err > static_cast<float>(M_PI)) heading_err -= 2.0f * static_cast<float>(M_PI);
        while (heading_err < -static_cast<float>(M_PI)) heading_err += 2.0f * static_cast<float>(M_PI);

        if (std::fabs(_user_input.yaw) > STEER_DEADBAND) {
            // The pilot is steering: the stick wins, and the heading reached when
            // it is released becomes the new heading to hold.
            _demands.yaw = std::clamp(_user_input.yaw, -1.0f, 1.0f);
            _target_heading_rad = state.heading_rad;
            _heading_pid.reset();
        } else {
            const float steer = _heading_pid.update(heading_err, 0.0f, dt) - HEADING_KD * state.angular_velocity.z;
            _demands.yaw = std::clamp(steer, -1.0f, 1.0f);
        }
    }

    // Speed hold
    if (_mode == UGVMode::SPEED_HOLD && state.position_valid) {
        // Signed speed along the heading, so reversing (negative target) works.
        const float current_speed = state.velocity_ned.x * std::cos(state.heading_rad) +
                                    state.velocity_ned.y * std::sin(state.heading_rad);
        _demands.forward = _speed_pid.update(_target_speed_m_s, current_speed, dt);
    }
}

} // namespace vehicles
} // namespace autopilot
