#include "vehicle_base.hpp"
#include <cmath>
#include <cstring>

namespace autopilot {
namespace vehicles {

VehicleBase::VehicleBase(hal::HAL* hal, VehicleType type)
    : _hal(hal),
      _type(type),
      _owned_sensors(std::make_unique<drivers::SensorManager>(hal)),
      _owned_fusion(std::make_unique<fusion::SensorFusion>(_owned_sensors.get())),
      _sensors(_owned_sensors.get()),
      _fusion(_owned_fusion.get()),
      _arming(_owned_sensors.get()) {}

void VehicleBase::attach_shared_stack(drivers::SensorManager* sensors, fusion::SensorFusion* fusion) {
    if (!sensors || !fusion) return;
    _sensors = sensors;
    _fusion = fusion;
    _arming = control::ArmingHandler(sensors);
    _owned_fusion.reset();   // fusion references the owned sensors: drop it first
    _owned_sensors.reset();
}

uint32_t VehicleBase::now_ms() const {
    auto* t = _hal ? _hal->get_time() : nullptr;
    return t ? t->millis() : 0;
}

void VehicleBase::post_event(uint8_t severity, const char* text) {
    const uint8_t slot = static_cast<uint8_t>((_event_head + _event_count) % EVENT_QUEUE);
    _events[slot].severity = severity;
    std::strncpy(_events[slot].text, text ? text : "", sizeof(_events[slot].text) - 1);
    _events[slot].text[sizeof(_events[slot].text) - 1] = '\0';
    if (_event_count < EVENT_QUEUE) {
        ++_event_count;
    } else {
        _event_head = static_cast<uint8_t>((_event_head + 1) % EVENT_QUEUE);   // drop the oldest
    }
}

bool VehicleBase::pop_event(Event& out) {
    if (_event_count == 0) return false;
    out = _events[_event_head];
    _event_head = static_cast<uint8_t>((_event_head + 1) % EVENT_QUEUE);
    --_event_count;
    return true;
}

bool VehicleBase::init() {
    if (!_hal) return false;

    if (!uses_shared_stack()) {
        // 1. Initialize HAL peripherals
        if (!_hal->init()) {
            return false;
        }

        // 2. Discover and initialize plug-and-play sensors on buses
        _sensors->auto_discover_sensors();

        // 3. Reset Sensor Fusion state estimator
        _fusion->reset();
    }

    // 4. Initialize PWM hardware to standard disarmed output
    if (auto* pwm = _hal->get_pwm()) {
        pwm->init(400); // 400Hz standard update rate
        pwm->enable_output(false);
    }

    return true;
}

void VehicleBase::set_user_inputs(float roll, float pitch, float yaw, float throttle, float forward, float lateral) {
    _user_input.roll = roll;
    _user_input.pitch = pitch;
    _user_input.yaw = yaw;
    _user_input.throttle = throttle;
    _user_input.forward = forward;
    _user_input.lateral = lateral;
    _last_rc_ms = now_ms();
    _rc_received = true;
}

bool VehicleBase::arm(std::string& failure_reason) {
    if (_arming.is_armed()) return true;
    if (!rc_optional() && (!_rc_received || now_ms() - _last_rc_ms > _failsafe.config().rc_timeout_ms)) {
        failure_reason = "PreArm: no RC input";
        return false;
    }
    if (!check_arming_inputs(failure_reason)) {
        return false;
    }
    if (_arming.arm(failure_reason)) {
        _failsafe.reset();
        if (_predict) _predict->reset();
        _predict_announced = 0;
        _sensors->set_armed(true);   // latch sensor failures while flying
        on_arm();
        if (auto* pwm = _hal->get_pwm()) {
            pwm->enable_output(true);
        }
        return true;
    }
    return false;
}

void VehicleBase::disarm() {
    _arming.disarm();
    _sensors->set_armed(false);
    _failsafe.reset();
    if (_predict) _predict->reset();
    _predict_announced = 0;
    on_disarm();
    _demands = control::ControlDemands{};
    if (auto* pwm = _hal->get_pwm()) {
        pwm->enable_output(false);
    }
}

uint8_t VehicleBase::run_predictor(float dt) {
    if (!_predict) return 0;
    const auto& st = get_state();
    control::PredictInputs p;
    p.now_ms = now_ms();
    p.dt = dt;
    p.flying = predict_active();
    p.battery = _battery;
    p.battery_low_v = _failsafe.config().battery_low_v;

    control::ReturnProfile& r = p.ret;
    r.can_return = failsafe_returns_home() && _nav != nullptr;
    r.position_valid = st.position_valid;
    r.climb_rate_m_s = return_climb_rate();
    if (_nav) {
        const auto& c = _nav->config();
        r.home_valid = _nav->home_valid();
        r.ground_vehicle = c.ground_vehicle;
        r.return_speed_m_s = c.ground_vehicle ? c.ground_speed_m_s : c.cruise_speed_m_s;
        r.rtl_alt_m = c.rtl_alt_m;
        r.home_radius_m = c.rtl_home_radius_m;
        r.land_speed_m_s = c.land_speed_m_s;
        r.land_speed_high_m_s = c.land_speed_high_m_s;
        r.land_slow_alt_m = c.land_slow_alt_m;
        r.brake_accel_m_s2 = c.brake_accel_m_s2;
        if (r.home_valid) {
            const float dn = st.position_ned.x - _nav->home_north(), de = st.position_ned.y - _nav->home_east();
            r.dist_home_m = std::sqrt(dn * dn + de * de);
            r.height_m = st.altitude_valid ? st.altitude_m - _nav->home_alt() : 0.0f;
        }
    }
    if (!r.home_valid) r.height_m = st.altitude_valid ? st.altitude_m : 0.0f;
    if (r.ground_vehicle) r.height_m = 0.0f;

    if (const drivers::GPSSensor* g = _sensors->get_active_gps()) {
        const auto& d = g->get_data();
        p.gps.present = true;
        p.gps.has_fix = d.has_fix && d.fix_type >= 3;
        p.gps.satellites = d.satellites;
        p.gps.hdop = d.hdop;
    }

    const uint8_t was = _predict->reasons();
    const uint8_t now = _predict->update(p);
    if (_predict->take_warning()) post_event(4 /* WARNING */, "Battery: time to head home soon");
    const uint8_t fresh = static_cast<uint8_t>(now & ~was & ~_predict_announced);
    if (fresh & control::FS_ENERGY) {
        const bool home = r.can_return && r.home_valid && r.position_valid;
        post_event(2 /* CRITICAL */, home ? "Battery only just enough to get home: RTL"
                                          : "Battery only just enough to land: landing");
    }
    if (fresh & control::FS_GPS_TREND) post_event(2 /* CRITICAL */, "GPS getting worse: returning home while it can");
    _predict_announced |= fresh;
    return now;
}

bool VehicleBase::apply_failsafe_land(float) {
    _demands = control::ControlDemands{};
    return false; // ground/sub vehicles just hold neutral until the pilot disarms
}

void VehicleBase::step(float dt) {
    if (!uses_shared_stack()) {
        // 1. Update sensors
        _sensors->update();

        // 2. Update universal sensor fusion engine
        _fusion->set_multirotor_in_air(multirotor_in_air());
        _fusion->set_compass_learning_allowed(compass_learning_ok());
        _fusion->update(dt);

        // 3. Periodic low-rate plug-and-play sensor recovery check
        _sensors->probe_and_recover_sensors();
    }

    // 4. Failsafe decides first; it overrides the pilot / controller
    control::FailsafeAction fs = control::FailsafeAction::NONE;
    if (_arming.is_armed()) {
        control::FailsafeInputs in;
        in.now_ms = now_ms();
        in.last_rc_ms = _last_rc_ms;
        in.rc_ever_received = _rc_received;
        in.battery_voltage = _battery.voltage_v;
        in.attitude_valid = get_state().attitude_valid;
        // Two IMUs that disagree are both DEGRADED; the estimators pick the right one.
        // Only an IMU that delivers nothing sane is a reason to cut the motors.
        in.imu_usable = _sensors->has_working_imu();
        in.actuator_failure = actuator_failure_needs_land();
        in.rc_optional = rc_optional();
        in.predicted = run_predictor(dt);
        fs = _failsafe.update(in);
    }

    // 5. Vehicle-specific control logic (exactly one controller update per step)
    switch (fs) {
        case control::FailsafeAction::TERMINATE:
            disarm();
            break;
        case control::FailsafeAction::LAND:
            if (apply_failsafe_land(dt)) {
                disarm();   // landed: stop the motors
            }
            break;
        case control::FailsafeAction::NONE:
            // Disarmed: no controller at all, so integrators can't wind up on the bench
            // and kick when the vehicle is armed.
            if (_arming.is_armed()) {
                update_controller(dt);
            } else {
                _demands = control::ControlDemands{};
            }
            break;
    }

    // 6. Output to actuators via vehicle mixer
    if (_mixer && _hal) {
        auto* pwm = _hal->get_pwm();
        bool armed = _arming.is_armed();
        _mixer->output_to_actuators(_demands, pwm, armed);
    }
}

} // namespace vehicles
} // namespace autopilot
