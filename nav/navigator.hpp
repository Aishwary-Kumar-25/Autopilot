#pragma once
/**
 * Navigator: flies a mission, a return-to-launch or a landing, for any vehicle.
 *
 * Shared by every vehicle type (one instance in VehicleManager, like the sensor
 * stack). It knows nothing about motors or steering: each step it turns the
 * mission + the estimated state into one NavSetpoint ("be here, at this
 * altitude, at most this fast" / "take off to" / "land here" / "stop"), and the
 * active vehicle's own position controller follows it:
 *   - multicopter: 3D position + velocity cascade into tilt angles (UAVVehicle)
 *   - rover / boat: steer toward the point, slow down near it (UGVVehicle)
 * so "vehicle-specific control, shared everything else" holds for navigation too.
 *
 * Mission semantics (MAVLink common / ArduPilot-compatible):
 *   TAKEOFF          climb straight up to z above home (skipped by ground vehicles)
 *   WAYPOINT         fly to lat/lon/alt; reached inside the acceptance radius
 *                    (param2, default WP_RADIUS) and within ALT_ACCEPT of the altitude;
 *                    then hold param1 seconds
 *   LOITER_TIME      fly there, hold param1 seconds;  LOITER_UNLIM: hold until told otherwise
 *   DELAY            hold where the vehicle is for param1 seconds
 *   LAND             fly to lat/lon (0,0 = here) at the current altitude, then descend
 *                    (faster above LAND_SLOW_ALT) until the vehicle detects touchdown
 *   RTL              climb to RTL_ALT (if lower), fly home, land (ground vehicles: drive
 *                    home and stop). Already within RTL_HOME_RADIUS of home: land at once.
 *   DO_CHANGE_SPEED  new horizontal speed for the rest of the mission
 *   DO_JUMP          go to item param1, param2 times (-1 = forever)
 *   other DO_* / CONDITION_*: skipped (reported once)
 * The mission ends after its last item: the vehicle holds there (multicopter
 * hovers, rover stops), or stays on the ground after a LAND / RTL.
 *
 * Altitudes: items in a *_RELATIVE_ALT frame are metres above home; GLOBAL items
 * are metres above sea level, converted with the GPS altitude home was taken at.
 * Home is where the vehicle was armed (it follows the vehicle while disarmed).
 */
#include "fusion/state_types.hpp"
#include "nav/geo.hpp"
#include "nav/mission.hpp"
#include <cmath>
#include <cstdint>

namespace autopilot {
namespace nav {

struct NavSetpoint {
    enum class Kind : uint8_t {
        NONE,       // no task: the vehicle does what its mode says
        POSITION,   // go to / hold (north, east, alt)
        TAKEOFF,    // climb to alt above (north, east)
        LAND,       // descend at (north, east) at descent_rate until touchdown
        IDLE,       // done: stop (motors idle, a multicopter on the ground disarms)
    };
    Kind kind{Kind::NONE};
    float north{0.0f}, east{0.0f};   // m from the estimator's origin (VehicleState::position_ned)
    float alt{0.0f};                 // estimator altitude frame (VehicleState::altitude_m)
    float speed{0.0f};               // horizontal speed limit, m/s
    float yaw{NAN};                  // heading to hold, rad; NaN = face the direction of travel
    float descent_rate{0.0f};        // LAND: m/s (positive = down)
    bool holding{false};             // POSITION: arrived, holding there
};

class Navigator {
public:
    struct Config {
        float wp_radius_m{2.0f};          // WP_RADIUS: default acceptance radius
        float alt_accept_m{1.0f};         // altitude within this counts as reached
        float cruise_speed_m_s{5.0f};     // WP_SPEED: horizontal speed between waypoints (aircraft)
        float ground_speed_m_s{2.0f};     // WP_SPEED_GND: the same for rovers and boats
        float rtl_alt_m{15.0f};           // RTL_ALT: return altitude above home
        float rtl_home_radius_m{5.0f};    // this close to home: RTL lands without climbing
        float land_speed_m_s{0.6f};       // LAND_SPEED: final descent
        float land_speed_high_m_s{1.5f};  // descent above land_slow_alt_m
        float land_slow_alt_m{5.0f};
        float brake_accel_m_s2{2.5f};     // for the stopping point (how far it coasts when told to stop)
        bool ground_vehicle{false};       // rover / boat: 2D, no takeoff, LAND / RTL end in a stop
    };
    enum class Task : uint8_t { NONE, MISSION, RTL, LAND };
    // MAVLink MISSION_STATE
    enum class MissionState : uint8_t { UNKNOWN = 0, NO_MISSION = 1, NOT_STARTED = 2, ACTIVE = 3, PAUSED = 4, COMPLETE = 5 };

    explicit Navigator(Mission* mission) : _mission(mission) {}

    Config& config() { return _cfg; }
    const Config& config() const { return _cfg; }
    Mission* mission() { return _mission; }
    const Mission* mission() const { return _mission; }

    // ---- origin and home ----
    /** The estimator's local origin (lat/lon of position_ned = 0,0). VehicleManager feeds it. */
    void set_origin(const GeoOrigin& o) { _origin = o; }
    const GeoOrigin& origin() const { return _origin; }
    /**
     * Called every loop. While disarmed, home follows the vehicle (so it is fresh
     * at arming); once armed it stays where the vehicle took off.
     */
    void update_home(const fusion::VehicleState& st, bool gps_alt_valid, float gps_alt_msl_m, bool armed);
    bool home_valid() const { return _home_valid; }
    float home_north() const { return _home_n; }
    float home_east() const { return _home_e; }
    float home_alt() const { return _home_alt; }          // estimator altitude frame
    float home_alt_msl() const { return _home_msl; }
    bool home_latlon(double& lat, double& lon) const;

    // ---- tasks ----
    /**
     * Start (or resume) a task. MISSION resumes at Mission::current() (set by the GCS
     * with MISSION_SET_CURRENT, or where it was interrupted), or restarts from the
     * first item once it has completed. Returns false with a reason if it can't run.
     */
    bool start(Task t, const fusion::VehicleState& st, const char** why = nullptr);
    /** Leave the task (mode change). A running mission becomes PAUSED and resumes later. */
    void stop();
    Task task() const { return _task; }

    /**
     * Prearm / mode-entry check for AUTO: a mission, a position, a home, and for an
     * aircraft sitting on the ground, a TAKEOFF before the first waypoint.
     */
    bool ready_for_mission(const fusion::VehicleState& st, bool on_ground, const char** why) const;

    /** One navigation step. `landed` comes from the vehicle's land detector. */
    const NavSetpoint& update(const fusion::VehicleState& st, bool landed, float dt);
    const NavSetpoint& setpoint() const { return _sp; }
    /** The task ended on the ground (LAND / RTL touched down): the vehicle should disarm. */
    bool done_on_ground() const { return _task != Task::NONE && _phase == Phase::DONE && _on_ground; }

    // ---- telemetry ----
    uint16_t current_seq() const { return _mission ? _mission->current() : 0; }
    MissionState mission_state() const;
    /** MISSION_ITEM_REACHED events, oldest first. */
    bool pop_reached(uint16_t& seq);
    struct Event { uint8_t severity{6}; char text[51]{}; };
    /** Status messages for the GCS ("Mission: WAYPOINT 3", "Mission complete", ...). */
    bool pop_event(Event& out);
    float distance_to_target() const { return _dist; }
    float bearing_to_target() const { return _bearing; }   // rad, from north
    float speed() const { return _speed; }

private:
    enum class Phase : uint8_t { GOTO, HOLD, CLIMB, RETURN, DESCEND, DONE };

    Mission* _mission{nullptr};
    Config _cfg;
    GeoOrigin _origin;

    bool _home_valid{false};
    float _home_n{0.0f}, _home_e{0.0f}, _home_alt{0.0f}, _home_msl{0.0f};
    bool _home_msl_valid{false};
    bool _was_armed{false};

    Task _task{Task::NONE};
    Phase _phase{Phase::DONE};
    bool _on_ground{false};
    bool _complete{false};        // mission ran to its end
    bool _paused{false};          // mission interrupted by a mode change
    bool _fresh{true};            // next MISSION start resets jump counters and speed
    uint32_t _mission_version{0};
    uint16_t _cmd{0};             // command of the item being flown (CMD_NAV_*)
    float _land_wait_s{0.0f};     // time spent over the landing point waiting to settle
    static constexpr float LAND_SETTLE_SPEED = 0.5f;   // m/s: start the descent below this ground speed
    static constexpr float LAND_SETTLE_MAX_S = 5.0f;   // ...or after this long over the landing point
    float _hold_s{0.0f};          // remaining hold / delay time
    bool _hold_forever{false};
    float _radius{2.0f};
    float _speed{5.0f};
    float _dist{0.0f}, _bearing{0.0f};
    NavSetpoint _sp;
    int16_t _jump_left[Mission::MAX_ITEMS]{};
    bool _jump_init[Mission::MAX_ITEMS]{};

    static constexpr int REACHED_QUEUE = 8;
    uint16_t _reached[REACHED_QUEUE]{};
    int _reached_head{0}, _reached_count{0};
    static constexpr int EVENT_QUEUE = 6;
    Event _events[EVENT_QUEUE];
    int _event_head{0}, _event_count{0};

    void post(uint8_t severity, const char* fmt, ...);
    void push_reached(uint16_t seq);
    /** Load item `seq` (running DO_* items on the way). */
    void enter_item(uint16_t seq, const fusion::VehicleState& st);
    void advance(const fusion::VehicleState& st);
    void finish_mission(const fusion::VehicleState& st);
    void begin_rtl(const fusion::VehicleState& st);
    void begin_land(float north, float east, const fusion::VehicleState& st);
    void hold_here(const fusion::VehicleState& st, float alt);
    /**
     * Where to stop: the current target if the vehicle has (almost) reached it,
     * otherwise where it comes to rest braking from its current velocity, so a
     * hold / climb / landing doesn't make it fly back to where the command came.
     */
    void stop_point(const fusion::VehicleState& st, float& n, float& e) const;
    float item_alt(const MissionItem& it) const;
    void item_ne(const MissionItem& it, const fusion::VehicleState& st, float& n, float& e) const;
    void set_position_sp(float n, float e, float alt, float yaw);
    float land_rate(const fusion::VehicleState& st) const;
    float default_speed() const { return _cfg.ground_vehicle ? _cfg.ground_speed_m_s : _cfg.cruise_speed_m_s; }
};

} // namespace nav
} // namespace autopilot
