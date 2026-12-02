# Missions: waypoints, AUTO, RTL and LAND

The autopilot flies waypoint missions on every vehicle that has a GPS position:
multicopters, rovers and boats. A mission is uploaded with the standard MAVLink
mission protocol, so QGroundControl's Plan view, Mission Planner, MAVProxy and
pymavlink all work. The ROV has no missions (no GPS under water).

## Fly a mission from QGroundControl (SITL)

```bash
cmake -S . -B build && cmake --build build -j
./build/autopilot_sitl --rc-neutral       # quad; --vehicle rover for a rover
```

1. **Plan** view: place a Takeoff, a few waypoints and a Return (or Land). Click
   **Upload**. QGC shows "Upload complete"; the vehicle answers with a
   STATUSTEXT "Mission received: N items".
2. **Start it.** QGC treats this firmware as a *generic* MAVLink autopilot
   (`MAV_AUTOPILOT_GENERIC`), and for generic autopilots QGC's own fly view has
   no mode menu entries for AUTO and no "Start Mission" slider. That is a QGC
   limitation, not ours. Any of these works:
   - **Parameters**: set `FLTMODE` to 4 (AUTO), then arm. The mission starts at
     arming. (RTL = 5, LAND = 6, POS_HOLD = 3.)
   - **MAVLink console / MAVProxy**: `mode auto` then `arm throttle`, or
     `MAV_CMD_MISSION_START` (300) while armed.
   - **pymavlink**: `master.set_mode(4)` or `command_long_send(... 300 ...)`;
     see `tools/sitl_mission_check.py`.
3. The map shows the active waypoint (MISSION_CURRENT), the reached ones
   (MISSION_ITEM_REACHED), the home position and the navigation target
   (NAV_CONTROLLER_OUTPUT). QGC 4.4+ shows the mode names from AVAILABLE_MODES.

AUTO, RTL and LAND need no RC: you can arm and fly a mission with no joystick,
and losing RC in those modes does nothing. In the other modes RC loss is a
failsafe (below).

## Supported mission items

| Command | ID | Multicopter | Rover / boat |
|---|---|---|---|
| NAV_WAYPOINT | 16 | fly to lat/lon/alt, hold param1 s, param2 = acceptance radius (0 = WP_RADIUS), param4 = yaw (NaN = face the direction of travel) | drive to lat/lon |
| NAV_LOITER_UNLIM | 17 | fly there and hold until the mode changes | drive there and stop |
| NAV_LOITER_TIME | 19 | fly there, hold param1 s | drive there, wait |
| NAV_RETURN_TO_LAUNCH | 20 | climb to RTL_ALT (if lower), fly home, land, disarm | drive home, stop |
| NAV_LAND | 21 | land at lat/lon (0,0 = where it is), disarm | stop |
| NAV_TAKEOFF | 22 | climb straight up to z above home | skipped |
| NAV_DELAY | 93 | wait param1 s in place | wait |
| DO_JUMP | 177 | go to item param1, param2 times (-1 = forever) | same |
| DO_CHANGE_SPEED | 178 | param2 m/s for the rest of the mission | same |

Frames: `GLOBAL_RELATIVE_ALT(_INT)` (altitude above home, what QGC uses),
`GLOBAL(_INT)` (MSL, converted with the GPS altitude at home) and
`GLOBAL_TERRAIN_ALT` is refused. Other DO_/CONDITION_ items are accepted and
skipped so that QGC plans with camera or servo items still upload. An unknown
NAV item, a waypoint at 0,0, a NaN altitude or a DO_JUMP past the end makes the
whole upload fail with the matching MAV_MISSION_* error and a STATUSTEXT naming
the item, and the old mission stays.

The mission holds up to 128 items in RAM. It is **not saved to flash yet**: after
a reboot, upload it again.

## How it flies

The navigator (`nav/navigator.*`) is shared by every vehicle and turns the
mission into a setpoint (position, takeoff, land or idle). Each vehicle follows
the setpoint with its own controller:

- **Multicopter** (`vehicles/uav/uav_vehicle.cpp`): position error → velocity
  (WPNAV_POS_P), limited by the speed and a braking curve so it slows down
  before each waypoint; velocity PI (WPNAV_VEL_P/I) → acceleration → tilt
  (max 25°); the altitude loop is the ALT_HOLD one. It yaws toward the direction
  of travel. Landing descends at 1.5 m/s down to 5 m, then LAND_SPEED; on
  touchdown it disarms ("Landed: disarmed").
- **Rover / boat** (`vehicles/ugv/ugv_vehicle.cpp`): steer to the waypoint,
  slow down in turns and near it, brake actively to a stop at the end.

With a companion computer running vision safe landing, every multicopter landing
(LAND, a mission LAND, RTL, a failsafe landing) moves to the flat, clear spot it
reports once the vehicle is over the planned point; see [VISION_LANDING.md](VISION_LANDING.md).

Home is where the vehicle armed. While disarmed it follows the vehicle, at
arming it freezes and is sent to the GCS (HOME_POSITION).

## Modes

| FLTMODE | Multicopter | Rover / boat |
|---|---|---|
| 0 | MANUAL | MANUAL |
| 1 | STABILIZE | HEADING_HOLD |
| 2 | ALT_HOLD | SPEED_HOLD |
| 3 | POS_HOLD: holds position, sticks move it (5 m/s max) | HOLD: stops and holds |
| 4 | AUTO: flies the mission | AUTO |
| 5 | RTL | RTL |
| 6 | LAND | — |

Switching out of AUTO pauses the mission. Switching back resumes it at the same
item. Uploading a new mission while flying AUTO restarts at item 0. Arming in
AUTO on the ground needs a mission whose first nav item is a TAKEOFF. RTL and
LAND can't be armed into; they are entered in flight.

## Failsafes

| Event | `FS_RTL` = 1 (default) | `FS_RTL` = 0 |
|---|---|---|
| RC lost (not in AUTO/RTL/LAND) | RTL if the position is good and home is known, else land | land in place |
| Battery low | RTL (same conditions) | land in place |
| Predicted: battery only just covers the trip home (`energy`) | RTL (same conditions), early | land in place |
| Predicted: GPS fading, gone before it could be home (`gps_trend`) | RTL while the position is still good | off |
| Estimator, IMU or motor failure | land in place | land in place |
| GPS lost during AUTO / RTL / LAND | brake (on the rotor-drag airspeed estimate) and land; a rover stops (HOLD) | same |

RTL lands straight away when it is already within 5 m of home.

The two "predicted" rows are the predictive failsafe, which acts before a limit is
hit; see [PREDICTIVE_FAILSAFE.md](PREDICTIVE_FAILSAFE.md).

## Parameters

| Name | Default | Meaning |
|---|---|---|
| FS_RTL | 1 | failsafe returns home instead of landing in place |
| WP_SPEED | 5 m/s | multicopter cruise speed |
| WP_SPEED_GND | 2 m/s | rover / boat cruise speed |
| WP_RADIUS | 2 m | waypoint acceptance radius |
| RTL_ALT | 15 m | RTL climbs to this height above home (if lower) before returning |
| LAND_SPEED | 0.6 m/s | final descent speed below 5 m |
| WPNAV_POS_P | 1.0 | position → velocity gain |
| WPNAV_VEL_P / _I | 2.0 / 0.5 | velocity loop |

## MAVLink

Received: MISSION_COUNT, MISSION_ITEM_INT, MISSION_ITEM (legacy float),
MISSION_REQUEST_LIST, MISSION_REQUEST_INT, MISSION_REQUEST, MISSION_ACK,
MISSION_CLEAR_ALL, MISSION_SET_CURRENT; commands MISSION_START (300),
NAV_RETURN_TO_LAUNCH (20), NAV_LAND (21), DO_SET_MISSION_CURRENT (224),
DO_PAUSE_CONTINUE (193), GET_HOME_POSITION (410), REQUEST_MESSAGE for
HOME_POSITION and AVAILABLE_MODES.

Sent: MISSION_REQUEST_INT (upload, 1.5 s timeout, 5 retries), MISSION_ITEM_INT,
MISSION_COUNT, MISSION_ACK, MISSION_CURRENT (1 Hz and on change),
MISSION_ITEM_REACHED, HOME_POSITION (on arming, every 5 s), NAV_CONTROLLER_OUTPUT
(2 Hz), AVAILABLE_MODES, CURRENT_MODE, AVAILABLE_MODES_MONITOR.

Geofence and rally lists answer with 0 items, and uploads of them are refused
(no fence support yet).

## Code map

```
nav/geo.hpp             lat/lon <-> local NED (same projection as the estimator)
nav/mission.*           mission storage + item validation
nav/navigator.*         mission sequencing, RTL, LAND, home, stopping point
comms/gcs_mission.cpp   MAVLink mission protocol + mission commands
vehicles/uav/*          POS_HOLD / AUTO / RTL / LAND position controller
vehicles/ugv/*          HOLD / AUTO / RTL pursuit steering
tests/test_missions.cpp validation, sequencing, protocol, flights in wind, failsafes, rover
tools/sitl_mission_check.py  pymavlink against the real SITL: upload, download, fly, RTL, land
```

## Testing

```bash
ctest --test-dir build -R missions           # 115 checks
python3 tools/sitl_mission_check.py          # needs pymavlink
cd ros2/autopilot_sim && python3 -m autopilot_sim.run_scenarios quad_mission quad_rc_loss_rtl rover_mission
```

Measured in SITL: a 20 m square in 4-5 m/s wind lands 0.04 m from home and
disarms, max tilt 24°; POS_HOLD drifts at most 0.33 m in a 6 m/s crosswind; an
RC-loss RTL from 25 m out lands within 0.2 m of home.

## Not done yet

- Saving the mission to flash.
- Geofence and rally points.
- GUIDED mode (SET_POSITION_TARGET, "Go to location" in QGC).
- Spline waypoints, terrain following, DO_SET_ROI, camera items.
- QGC mode menu / Start Mission slider: needs either a QGC firmware plugin or
  reporting as a known autopilot type, which would make QGC expect that
  autopilot's parameters.
