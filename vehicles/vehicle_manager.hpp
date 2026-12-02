#pragma once

#include "hal/hal.hpp"
#include "drivers/sensor_manager.hpp"
#include "fusion/ahrs_interface.hpp"
#include "control/arming_handler.hpp"
#include "control/vehicle_mixer.hpp"
#include "system/build_config.hpp"
#include "system/pubsub.hpp"
#include "vehicles/vehicle_base.hpp"
#include "vehicles/uav/uav_vehicle.hpp"
#include "vehicles/ugv/ugv_vehicle.hpp"
#include "vehicles/rov/rov_vehicle.hpp"
#include "vehicles/usv/usv_vehicle.hpp"
#include <memory>
#include <string>

namespace autopilot {
namespace vehicles {

/** True if this vehicle type's code is compiled into the image (ENABLE_VEHICLE_*). */
constexpr bool vehicle_compiled(VehicleType type) {
    switch (type) {
        case VehicleType::UAV_MULTICOPTER: return cfg::VEHICLE_UAV;
        case VehicleType::UGV_GROUND_ROVER: return cfg::VEHICLE_UGV;
        case VehicleType::USV_SURFACE_BOAT: return cfg::VEHICLE_USV;
        case VehicleType::ROV_SUBMARINE: return cfg::VEHICLE_ROV;
    }
    return false;
}

/** The type a build boots as: multicopter, else rover, boat, ROV (first one compiled in). */
constexpr VehicleType default_vehicle_type() {
    return cfg::VEHICLE_UAV   ? VehicleType::UAV_MULTICOPTER
           : cfg::VEHICLE_UGV ? VehicleType::UGV_GROUND_ROVER
           : cfg::VEHICLE_USV ? VehicleType::USV_SURFACE_BOAT
                              : VehicleType::ROV_SUBMARINE;
}

/**
 * @brief Unified Dynamic Vehicle Manager powered by Publish/Subscribe Middleware.
 * Solves ArduPilot's flaw of requiring separate firmware binaries per vehicle.
 * Allows a single compiled binary to dynamically switch between UAV, UGV, and ROV
 * profiles at runtime without reflashing or rebooting the microcontroller.
 */
class VehicleManager {
public:
    /** A type that is not compiled into this build falls back to default_vehicle_type(). */
    VehicleManager(hal::HAL* hal, VehicleType initial_type = default_vehicle_type());
    ~VehicleManager() = default;

    bool init();

    /**
     * @brief Dynamically switch vehicle profile at runtime.
     * Refused (returns false) while armed: the vehicle must be disarmed first,
     * and for a type that is not compiled into this build (ENABLE_VEHICLE_*).
     */
    bool switch_vehicle(VehicleType new_type, std::string& reason);

    /**
     * @brief Periodic execution step (called at 100Hz - 400Hz).
     * 1. Updates sensors & SensorFusion
     * 2. Publishes VehicleState to state_topic
     * 3. Controller consumes state, computes & publishes ControlDemands
     * 4. Mixer consumes demands and writes PWM outputs to hardware pins
     */
    void step(float dt);

    // Actuator arming & safety
    bool arm(std::string& failure_reason);
    void disarm();
    bool is_armed() const;

    VehicleType get_active_type() const { return _active_type; }
    const char* get_active_type_name() const;

    void set_battery_voltage(float v);
    /**
     * Power-module reading. consumed_mah < 0 with a current reading: the manager
     * integrates the current itself (mAh since boot).
     */
    void set_battery(const control::BatteryStatus& b);
    const control::BatteryStatus& get_battery() const { return _battery; }

    /** Predictive failsafe (energy to get home, GPS trend); shared by every profile. */
    control::PredictiveFailsafe& get_predictor() { return _predict; }
    const control::PredictiveFailsafe& get_predictor() const { return _predict; }

    // User input command routing
    void set_user_inputs(float roll, float pitch, float yaw, float throttle, float forward = 0.0f, float lateral = 0.0f);

    /**
     * @brief Interface option to dynamically choose number of thrusters for ROV (2 to 16).
     * @param count Number of thrusters (3 = simple, 4 = basic, 6 = vectored BlueROV2, 8 = heavy AUV 6-DOF, up to 16).
     * @param layout Optional layout preset (defaults to AUTO).
     */
    bool configure_rov_thrusters(uint8_t count, ROVLayout layout = ROVLayout::AUTO);

    /**
     * @brief Interface option to dynamically choose number of rotors for UAV (3 to 16).
     * @param count Number of rotors (3 = Tricopter, 4 = Quad-X, 6 = Hexa-X, 8 = Octa-X, up to 16).
     */
    bool configure_uav_rotors(uint8_t count);

    /**
     * @brief Get active number of actuator channels in use.
     */
    uint8_t get_active_actuator_count() const;

    // Subsystem accessors
    hal::HAL* get_hal() { return _hal; }
    drivers::SensorManager* get_sensors() { return _sensors.get(); }
    fusion::SensorFusion* get_fusion() { return _fusion.get(); }
    control::ArmingHandler* get_arming() { return _active_vehicle ? _active_vehicle->get_arming() : nullptr; }
    VehicleBase* get_active_vehicle() { return _active_vehicle.get(); }
    const fusion::VehicleState& get_latest_state() const { return _fusion->get_state(); }

    /** The mission (uploaded by the GCS) and the navigator that flies it; shared by every profile. */
    nav::Mission& get_mission() { return _mission; }
    nav::Navigator& get_navigator() { return _nav; }
    const nav::Navigator& get_navigator() const { return _nav; }

    // Pub/Sub Topics for external subscribers (e.g. Telemetry, Loggers, GCS)
    system::Topic<fusion::VehicleState>& get_state_topic() { return _state_topic; }
    system::Topic<control::ControlDemands>& get_demands_topic() { return _demands_topic; }
    /**
     * Every topic of the flight stack with its priority tier and deadline. Both
     * topics here are CRITICAL (the flight loop); other subsystems (GCS link,
     * telemetry, loggers) can add theirs. Call topics().check(now) from a task
     * other than the flight loop to detect a starved or stalled publisher.
     */
    system::TopicRegistry& topics() { return _topics; }

    /** Deadline of the flight-loop topics: a few periods even at a 100 Hz loop. */
    static constexpr uint32_t FLIGHT_TOPIC_DEADLINE_US = 20000;

private:
    hal::HAL* _hal{nullptr};
    VehicleType _active_type;

    // Shared flight stack core: ONE sensor manager + estimator for every vehicle
    // profile (vehicles get it via attach_shared_stack; switching profile keeps
    // the estimator converged and the discovered sensors).
    std::unique_ptr<drivers::SensorManager> _sensors;
    std::unique_ptr<fusion::SensorFusion> _fusion;
    bool _initialized{false};

    // Pub/Sub Message Topics
    system::Topic<fusion::VehicleState> _state_topic{"vehicle_state", system::Priority::CRITICAL,
                                                     FLIGHT_TOPIC_DEADLINE_US};
    system::Topic<control::ControlDemands> _demands_topic{"control_demands", system::Priority::CRITICAL,
                                                          FLIGHT_TOPIC_DEADLINE_US};
    system::TopicRegistry _topics;

    // Subscriber handles
    typename system::Topic<fusion::VehicleState>::Subscriber _controller_state_sub;
    typename system::Topic<control::ControlDemands>::Subscriber _mixer_demands_sub;

    // Active vehicle (owns its controller, failsafe, arming and mixer)
    std::unique_ptr<VehicleBase> _active_vehicle;
    control::BatteryStatus _battery;
    bool _integrate_mah{false};
    float _integrated_mah{0.0f};
    control::PredictiveFailsafe _predict;

    nav::Mission _mission;
    nav::Navigator _nav{&_mission};
    void update_navigation_inputs();

    void instantiate_vehicle(VehicleType type);
};

} // namespace vehicles
} // namespace autopilot

