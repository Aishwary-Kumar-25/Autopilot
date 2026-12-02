#include "vehicle_base.hpp"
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
    on_disarm();
    _demands = control::ControlDemands{};
    if (auto* pwm = _hal->get_pwm()) {
        pwm->enable_output(false);
    }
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
        in.battery_voltage = _battery_voltage;
        in.attitude_valid = get_state().attitude_valid;
        // Two IMUs that disagree are both DEGRADED; the estimators pick the right one.
        // Only an IMU that delivers nothing sane is a reason to cut the motors.
        in.imu_usable = _sensors->has_working_imu();
        in.actuator_failure = actuator_failure_needs_land();
        in.rc_optional = rc_optional();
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
