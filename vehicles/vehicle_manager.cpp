#include "vehicle_manager.hpp"

namespace autopilot {
namespace vehicles {

VehicleManager::VehicleManager(hal::HAL* hal, VehicleType initial_type)
    : _hal(hal),
      _active_type(vehicle_compiled(initial_type) ? initial_type : default_vehicle_type()),
      _sensors(std::make_unique<drivers::SensorManager>(hal)),
      _fusion(std::make_unique<fusion::SensorFusion>(_sensors.get())),
      _controller_state_sub(_state_topic.subscribe()),
      _mixer_demands_sub(_demands_topic.subscribe()) {
    _topics.add(_state_topic);
    _topics.add(_demands_topic);
    instantiate_vehicle(_active_type);
}

void VehicleManager::instantiate_vehicle(VehicleType type) {
    std::unique_ptr<VehicleBase> previous = std::move(_active_vehicle);
    // Only the compiled-in types can be built (the others' code is not in the image).
    if (!vehicle_compiled(type)) type = default_vehicle_type();
    _active_type = type;
    switch (type) {
        case VehicleType::UGV_GROUND_ROVER:
            if constexpr (cfg::VEHICLE_UGV) _active_vehicle = std::make_unique<UGVVehicle>(_hal);
            break;
        case VehicleType::ROV_SUBMARINE:
            if constexpr (cfg::VEHICLE_ROV) _active_vehicle = std::make_unique<ROVVehicle>(_hal);
            break;
        case VehicleType::USV_SURFACE_BOAT:
            if constexpr (cfg::VEHICLE_USV) _active_vehicle = std::make_unique<USVVehicle>(_hal);
            break;
        case VehicleType::UAV_MULTICOPTER:
            if constexpr (cfg::VEHICLE_UAV) _active_vehicle = std::make_unique<UAVVehicle>(_hal);
            break;
    }
    _nav.stop();   // a mission in progress belongs to the old profile's mode
    _nav.config().ground_vehicle = type != VehicleType::UAV_MULTICOPTER;
    if (_active_vehicle) {
        _active_vehicle->attach_shared_stack(_sensors.get(), _fusion.get());
        _active_vehicle->attach_navigator(&_nav);
        _active_vehicle->attach_predictor(&_predict);
        _active_vehicle->set_battery(_battery);
        if (previous) _active_vehicle->inherit_rc_link(*previous);
        if (_initialized) {
            _active_vehicle->init();
        }
    }
}

void VehicleManager::set_battery_voltage(float v) {
    _battery.voltage_v = v;
    if (_active_vehicle) _active_vehicle->set_battery(_battery);
}

void VehicleManager::set_battery(const control::BatteryStatus& b) {
    _integrate_mah = b.consumed_mah < 0.0f && b.current_a >= 0.0f;
    _battery = b;
    if (_integrate_mah) _battery.consumed_mah = _integrated_mah;
    if (_active_vehicle) _active_vehicle->set_battery(_battery);
}

bool VehicleManager::init() {
    if (!_hal) return false;

    if (!_hal->init()) {
        return false;
    }

    _sensors->auto_discover_sensors();
    _fusion->reset();

    _initialized = true;
    // Vehicle init only sets up its PWM outputs (the stack is shared).
    return _active_vehicle ? _active_vehicle->init() : true;
}

bool VehicleManager::switch_vehicle(VehicleType new_type, std::string& reason) {
    if (new_type == _active_type) {
        reason = "Already running requested vehicle profile";
        return true;
    }
    if (!vehicle_compiled(new_type)) {
        reason = "Refused: that vehicle type is not compiled into this firmware";
        return false;
    }

    // Safety interlock: refuse while armed. Silently disarming here would cut the
    // motors of a flying multicopter (or a sub at depth) on a single bad command.
    if (is_armed()) {
        reason = "Refused: disarm before switching vehicle profile";
        return false;
    }

    instantiate_vehicle(new_type);
    return true;
}

const char* VehicleManager::get_active_type_name() const {
    if (_active_vehicle) {
        return _active_vehicle->get_type_name();
    }
    return "Unknown Vehicle";
}

void VehicleManager::set_user_inputs(float roll, float pitch, float yaw, float throttle, float forward, float lateral) {
    if (_active_vehicle) {
        _active_vehicle->set_user_inputs(roll, pitch, yaw, throttle, forward, lateral);
    }
}

bool VehicleManager::configure_rov_thrusters(uint8_t count, ROVLayout layout) {
    if (!vehicle_compiled(VehicleType::ROV_SUBMARINE)) return false;   // no ROV in this build
    if (is_armed()) return false; // changing the allocation matrix under running thrusters is unsafe
    if (_active_type != VehicleType::ROV_SUBMARINE) {
        std::string reason;
        if (!switch_vehicle(VehicleType::ROV_SUBMARINE, reason)) {
            return false;
        }
    }
    if constexpr (cfg::VEHICLE_ROV) {
        if (auto* rov = dynamic_cast<ROVVehicle*>(_active_vehicle.get())) {
            return rov->set_thruster_count(count, layout);
        }
    }
    return false;
}

bool VehicleManager::configure_uav_rotors(uint8_t count) {
    if (!vehicle_compiled(VehicleType::UAV_MULTICOPTER)) return false;   // no multicopter in this build
    if (is_armed()) return false; // changing the motor layout in flight is unsafe
    if (_active_type != VehicleType::UAV_MULTICOPTER) {
        std::string reason;
        if (!switch_vehicle(VehicleType::UAV_MULTICOPTER, reason)) {
            return false;
        }
    }
    if constexpr (cfg::VEHICLE_UAV) {
        if (auto* uav = dynamic_cast<UAVVehicle*>(_active_vehicle.get())) {
            return uav->set_rotor_count(count);
        }
    }
    return false;
}

uint8_t VehicleManager::get_active_actuator_count() const {
    if (_active_vehicle && _active_vehicle->get_mixer()) {
        return _active_vehicle->get_mixer()->get_num_channels();
    }
    return 0;
}

bool VehicleManager::arm(std::string& failure_reason) {
    // Single source of truth: the active vehicle's arming handler (one prearm
    // check, one armed flag, failsafe reset and PWM enable in one place).
    if (!_active_vehicle) {
        failure_reason = "No active vehicle";
        return false;
    }
    return _active_vehicle->arm(failure_reason);
}

void VehicleManager::disarm() {
    if (_active_vehicle) {
        _active_vehicle->disarm();
    }
}

bool VehicleManager::is_armed() const {
    return _active_vehicle && _active_vehicle->is_armed();
}

void VehicleManager::step(float dt) {
    // 1. Process sensor updates & dynamic DroneCAN packets
    _sensors->update();
    _sensors->probe_and_recover_sensors();

    // 2. Run universal sensor fusion engine
    _fusion->set_multirotor_in_air(_active_vehicle && _active_vehicle->multirotor_in_air());
    _fusion->set_compass_learning_allowed(_active_vehicle && _active_vehicle->compass_learning_ok());
    _fusion->update(dt);

    // 3. Publish fresh state to Pub/Sub middleware
    hal::Time* clock = _hal ? _hal->get_time() : nullptr;
    const uint64_t now_us = clock ? clock->micros() : 0;
    _state_topic.publish(_fusion->get_state(), now_us);

    // 4. Navigation inputs: estimator origin and home position
    update_navigation_inputs();

    // 5. Vehicle runs controller + failsafe + mixer on the shared state
    if (_integrate_mah && dt > 0.0f) {
        _integrated_mah += _battery.current_a * dt / 3.6f;   // A x s -> mAh
        _battery.consumed_mah = _integrated_mah;
        if (_active_vehicle) _active_vehicle->set_battery(_battery);
    }
    if (_active_vehicle) {
        _active_vehicle->step(dt);
        // 6. Publish the demands actually sent to the mixer (telemetry / logging)
        _demands_topic.publish(_active_vehicle->get_demands(), now_us);
    }
}

void VehicleManager::update_navigation_inputs() {
    nav::GeoOrigin o;
    o.valid = _fusion->get_origin(o.lat_deg, o.lon_deg);
    _nav.set_origin(o);
    if (_hal && _hal->get_time()) _nav.set_clock_ms(_hal->get_time()->millis());
    const drivers::GPSSensor* gps = _sensors->get_active_gps();
    const bool gps_alt = gps && gps->get_data().has_fix && gps->get_data().fix_type >= 3;
    _nav.update_home(_fusion->get_state(), gps_alt, gps_alt ? gps->get_data().altitude_msl_m : 0.0f, is_armed());
}

} // namespace vehicles
} // namespace autopilot

