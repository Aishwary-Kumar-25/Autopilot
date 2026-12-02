#pragma once

#include "hal/hal.hpp"
#include "drivers/sensor_manager.hpp"
#include "fusion/ahrs_interface.hpp"
#include "control/arming_handler.hpp"
#include "control/vehicle_mixer.hpp"
#include "control/failsafe.hpp"
#include "control/predictive_failsafe.hpp"
#include "nav/navigator.hpp"
#include <string>

namespace autopilot {
namespace vehicles {

enum class VehicleType {
    UAV_MULTICOPTER,
    UGV_GROUND_ROVER,
    ROV_SUBMARINE,
    USV_SURFACE_BOAT   // runs the rover controller (heading/speed hold) on a hull
};

class VehicleBase {
public:
    VehicleBase(hal::HAL* hal, VehicleType type);
    virtual ~VehicleBase() = default;

    /**
     * Use an externally owned sensor + fusion stack (VehicleManager does this so
     * that one stack serves every vehicle profile). Must be called before init().
     * When attached, the owner is responsible for updating sensors and fusion;
     * the vehicle only runs its controller, failsafe and mixer.
     */
    void attach_shared_stack(drivers::SensorManager* sensors, fusion::SensorFusion* fusion);
    bool uses_shared_stack() const { return _owned_sensors == nullptr; }

    /**
     * The shared mission navigator (VehicleManager owns it). Vehicles that can
     * navigate use it in their AUTO / RTL / LAND / HOLD modes; without one those
     * modes are refused.
     */
    void attach_navigator(nav::Navigator* nav) { _nav = nav; }
    nav::Navigator* get_navigator() { return _nav; }

    /**
     * The shared predictive failsafe (VehicleManager owns it, so its settings
     * survive a profile switch). Without one, nothing is predicted.
     */
    void attach_predictor(control::PredictiveFailsafe* p) { _predict = p; }
    control::PredictiveFailsafe* get_predictor() { return _predict; }
    const control::PredictiveFailsafe* get_predictor() const { return _predict; }

    /**
     * True while the vehicle flies itself (AUTO / RTL / LAND): no pilot input is
     * needed, so it can be armed without RC (a ground station starts the mission)
     * and losing RC does not interrupt it.
     */
    virtual bool rc_optional() const { return false; }

    virtual bool init();

    /**
     * @brief Main periodic flight loop step (called at 100Hz - 400Hz).
     */
    virtual void step(float dt);

    // Vehicle control commands
    virtual bool arm(std::string& failure_reason);
    virtual void disarm();
    virtual bool is_armed() const { return _arming.is_armed(); }
    /** True for a multirotor that is flying: lets the fusion use its rotor-drag model. */
    virtual bool multirotor_in_air() const { return false; }
    /** May the compass offsets be learned now? Ground/sea vehicles: while armed (driving). */
    virtual bool compass_learning_ok() const { return is_armed(); }

    VehicleType get_type() const { return _type; }
    virtual const char* get_type_name() const = 0;

    // Subsystem accessors
    hal::HAL* get_hal() { return _hal; }
    drivers::SensorManager* get_sensors() { return _sensors; }
    fusion::SensorFusion* get_fusion() { return _fusion; }
    control::ArmingHandler* get_arming() { return &_arming; }
    control::VehicleMixer* get_mixer() { return _mixer.get(); }
    const control::VehicleMixer* get_mixer() const { return _mixer.get(); }
    const fusion::VehicleState& get_state() const { return _fusion->get_state(); }

    // User command inputs (Normalized [-1.0, 1.0]). Each call also counts as an
    // RC heartbeat for the failsafe.
    void set_user_inputs(float roll, float pitch, float yaw, float throttle, float forward = 0.0f, float lateral = 0.0f);

    /** Demands computed by the last step() (after failsafe overrides). */
    const control::ControlDemands& get_demands() const { return _demands; }

    // Failsafe
    control::Failsafe& get_failsafe() { return _failsafe; }
    const control::Failsafe& get_failsafe() const { return _failsafe; }
    /** Battery voltage from a power module / ADC; < 0 = no monitor. */
    void set_battery_voltage(float v) { _battery.voltage_v = v; }
    /** Full power-module reading (voltage, current, consumed mAh; < 0 = not measured). */
    void set_battery(const control::BatteryStatus& b) { _battery = b; }
    const control::BatteryStatus& get_battery() const { return _battery; }
    /**
     * Vehicle events for the ground station (e.g. "Motor 2 failed"): a small
     * queue the GCS link drains with pop_event(). Oldest events are dropped
     * when it is full.
     */
    struct Event {
        uint8_t severity{6};   // MAV_SEVERITY_* (0 = emergency ... 6 = info)
        char text[51]{};
    };
    bool pop_event(Event& out);

    /** Carry the RC link state over when VehicleManager swaps vehicle profiles. */
    void inherit_rc_link(const VehicleBase& other) {
        _last_rc_ms = other._last_rc_ms;
        _rc_received = other._rc_received;
        _user_input = other._user_input;
    }

protected:
    hal::HAL* _hal{nullptr};
    VehicleType _type;

    // Standalone vehicles own their stack; under VehicleManager these are null
    // and _sensors/_fusion point at the manager's shared instances.
    std::unique_ptr<drivers::SensorManager> _owned_sensors;
    std::unique_ptr<fusion::SensorFusion> _owned_fusion;
    drivers::SensorManager* _sensors{nullptr};
    fusion::SensorFusion* _fusion{nullptr};
    control::ArmingHandler _arming;
    std::unique_ptr<control::VehicleMixer> _mixer;

    control::ControlDemands _user_input;
    control::ControlDemands _demands;

    control::Failsafe _failsafe;
    nav::Navigator* _nav{nullptr};
    control::PredictiveFailsafe* _predict{nullptr};
    uint8_t _predict_announced{0};
    uint32_t _last_rc_ms{0};
    bool _rc_received{false};
    control::BatteryStatus _battery;

    uint32_t now_ms() const;
    void post_event(uint8_t severity, const char* text);

    static constexpr uint8_t EVENT_QUEUE = 4;
    Event _events[EVENT_QUEUE];
    uint8_t _event_head{0}, _event_count{0};

    /**
     * True when an actuator failure means the vehicle must land now (the
     * failsafe then commits to LAND). Default: never.
     */
    virtual bool actuator_failure_needs_land() const { return false; }

    /**
     * True when this vehicle's failsafe flies home (e.g. a multicopter with
     * FS_RTL = 1) rather than landing / stopping where it is. The predictive
     * failsafe then budgets for the trip home. Default: no.
     */
    virtual bool failsafe_returns_home() const { return false; }
    /** In the air / under way: the predictive failsafe only learns and acts then. */
    virtual bool predict_active() const { return is_armed(); }
    /** Climb rate the vehicle uses on the way to RTL_ALT (m/s). */
    virtual float return_climb_rate() const { return 2.0f; }
    /** Feed the predictive failsafe; returns its latched reasons. */
    uint8_t run_predictor(float dt);

    /**
     * Vehicle-specific "sticks are safe" arming check (e.g. throttle low on a
     * multicopter), so arming can never make the vehicle jump. Default: OK.
     */
    virtual bool check_arming_inputs(std::string& failure_reason) const {
        (void)failure_reason;
        return true;
    }

    /** Called when arming succeeds / on disarm: reset controller state. */
    virtual void on_arm() {}
    virtual void on_disarm() {}

    /**
     * Vehicle-specific reaction to a failsafe LAND. Default: neutral (stop).
     * Returns true when the vehicle has finished (landed) and should disarm.
     */
    virtual bool apply_failsafe_land(float dt);

    /**
     * @brief Vehicle-specific controller step.
     * Takes user input + vehicle state -> computes _demands.
     */
    virtual void update_controller(float dt) = 0;
};

} // namespace vehicles
} // namespace autopilot
