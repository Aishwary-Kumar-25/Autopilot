#pragma once

#include "vehicles/vehicle_base.hpp"
#include "ugv_mixer.hpp"
#include "math/pid.hpp"

namespace autopilot {
namespace vehicles {

enum class UGVMode {
    MANUAL,
    HEADING_HOLD,
    SPEED_HOLD,
    HOLD,       // stop and stay stopped (sticks ignored)
    AUTO,       // drive the uploaded mission (nav::Navigator)
    RTL         // drive back to home and stop
};

class UGVVehicle : public VehicleBase {
public:
    UGVVehicle(hal::HAL* hal, UGVSteeringType steering_type = UGVSteeringType::ACKERMANN);

    const char* get_type_name() const override { return "UGV Ground Vehicle (Rover)"; }

    /**
     * Entering HEADING_HOLD/SPEED_HOLD captures the current heading as the target.
     * AUTO / RTL need the navigator, a GPS position (and a mission / home); while
     * armed the task starts at once, and arming in AUTO starts the mission.
     * Returns false (with a reason) if the mode can't be used now.
     */
    bool set_mode(UGVMode mode, const char** why = nullptr);
    UGVMode get_mode() const { return _mode; }
    bool rc_optional() const override { return _mode == UGVMode::AUTO || _mode == UGVMode::RTL; }

    void set_target_heading(float heading_rad) { _target_heading_rad = heading_rad; }
    void set_target_speed(float speed_m_s) { _target_speed_m_s = speed_m_s; }

    /** Heading-rate damping gain (steering per rad/s of yaw rate). */
    static constexpr float HEADING_KD = 0.08f;
    static constexpr float STEER_DEADBAND = 0.05f; // yaw stick beyond this steers directly in HEADING/SPEED_HOLD
    static constexpr float NAV_SLOWDOWN_GAIN = 0.5f;  // 1/s: approach speed per metre to the waypoint
    static constexpr float NAV_MIN_TURN_SPEED = 0.25f; // fraction of cruise kept while turning hard (Ackermann can't pivot)

protected:
    /** For vehicles that reuse the rover controller (the boat). */
    UGVVehicle(hal::HAL* hal, UGVSteeringType steering_type, VehicleType type);

    void update_controller(float dt) override;
    bool check_arming_inputs(std::string& failure_reason) const override;
    void on_arm() override;
    void on_disarm() override;

private:
    UGVMode _mode{UGVMode::MANUAL};
    float _target_heading_rad{0.0f};
    float _target_speed_m_s{0.0f};

    math::PID _heading_pid;
    math::PID _speed_pid;

    void setup_pids();
    bool start_nav_task(const char** why);
    void update_nav(float dt);
    void stop_here(float dt);
    /** Heading PI (+ yaw-rate damping) toward `heading`, rad -> steering demand. */
    float steer_to(float heading, float dt);
};

} // namespace vehicles
} // namespace autopilot
