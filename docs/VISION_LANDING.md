# Vision safe landing

Arv's proposal: before touching down, look at the ground and land on a spot that
is flat and clear, not on a car, a rock, a crate or a tree that happens to be
under the planned landing point.

The flight controller has no camera and should not run image processing (an STM32
can't). The work is split the way PX4 and ArduPilot split precision landing:

```
 companion computer (Pi / Jetson; in SITL: ros2/autopilot_sim/safe_landing.py)
   downward depth camera ──> height map ──> "flat and clear" spot
        ▲                                         │
        │ ATTITUDE, LOCAL_POSITION_NED (20 Hz)    │ LANDING_TARGET (5 Hz, local NED)
        │                                         ▼
 flight controller (this firmware)   comms/companion_link.* ──> nav::Navigator
   every landing (LAND mode, mission LAND, RTL, failsafe) goes to the spot
```

Both halves are standard MAVLink, so either can be swapped: a real companion
running its own detector works with this firmware, and this companion's message
is the same one ArduPilot and PX4 accept.

## What the flight controller does

`nav/navigator.*` (shared by all vehicles; only multicopters use it):

1. Any landing first flies to its planned point as before (the LAND point, home
   for RTL, where it is for LAND mode).
2. Once over it, a spot from the companion replaces the planned point, if it is
   - fresh (younger than `VLAND_TIMEOUT`, 1.5 s),
   - sent after the vehicle got there (a spot picked on the way there was the
     nearest spot to somewhere else), and
   - within `VLAND_MAX_M` (10 m) of the planned point, so a confused or hostile
     companion can't lead the vehicle away. Farther spots are ignored, with a
     STATUSTEXT saying so.
3. A spot farther than the waypoint radius: the vehicle stops descending, flies
   over at its current height, settles, then descends. A closer spot is followed
   while descending.
4. The spot keeps updating during the descent down to `VLAND_LOCK_ALT` (1.5 m),
   then it is frozen. Close to the ground the camera sees little and sits in the
   downwash, so it isn't trusted any more.
5. If the companion was heard in the last 30 s but hasn't offered a spot yet, the
   vehicle hovers over the planned point for up to `VLAND_WAIT` (8 s), then lands
   as planned ("Vision: no safe spot seen, landing as planned"). With no
   companion at all, nothing changes: no waiting, same landing as before.

The GCS sees `Vision: looking for a landing spot`, `Vision: landing spot 4.7 m
from plan`, `Vision: spot 14 m from plan ignored`.

### LANDING_TARGET forms accepted (`nav/landing_target.*`)

| position_valid | frame | meaning |
|---|---|---|
| 1 | `MAV_FRAME_LOCAL_NED` (1) | x, y = north, east in the flight controller's local frame (what our companion sends) |
| 1 | `MAV_FRAME_LOCAL_OFFSET_NED` (7) | x, y = north, east offset from the vehicle |
| 1 | `MAV_FRAME_BODY_FRD` (12) | x, y, z = forward, right, down offset in the body frame (tilt and heading applied) |
| 1 | `MAV_FRAME_LOCAL_FRD` (20) | x, y = forward, right offset, heading only |
| 0 | (any) | `angle_x`, `angle_y` in a downward camera (image right, image down; top of the image = front), with `distance` along the line of sight, or the height above home when 0 |

The angle form is what a plain camera with a target detector produces (ArduPilot's
convention), so a simple companion doesn't need the vehicle's pose at all.

### Parameters

| Name | Default | Meaning |
|---|---|---|
| VLAND_ENABLE | 1 | use the companion's landing spots |
| VLAND_MAX_M | 10 m | farthest a spot may be from the planned landing point |
| VLAND_LOCK_ALT | 1.5 m | below this height the spot no longer moves |
| VLAND_WAIT | 8 s | hover this long for a first spot when a companion is running |
| VLAND_TIMEOUT | 1.5 s | a spot older than this is not used |

### Companion link

`comms/companion_link.*` is a second, small MAVLink link (TELEM2 on hardware;
`--companion PORT` in SITL). It sends HEARTBEAT, ATTITUDE and LOCAL_POSITION_NED and
takes LANDING_TARGET. It is separate from the GCS link on purpose: the companion
doesn't get the parameter list, missions or arming. LANDING_TARGET is also
accepted on the GCS link, for a companion that shares the radio through a MAVLink
router.

## What the companion does (`ros2/autopilot_sim/autopilot_sim/safe_landing.py`)

Plain Python, no ROS or numpy, about 5 ms per frame.

1. **Pose** from the flight controller (ATTITUDE + LOCAL_POSITION_NED), so its map
   is in the same frame the flight controller flies in.
2. **Depth frame** at 5 Hz: a 48 × 36 downward depth camera (75° × 60° field of
   view, 40 m range, 2 cm + 0.3 % range noise). In the simulator it is ray-cast
   against the obstacles from the true pose; a real ToF / stereo camera driver
   replaces this one class.
3. **Height map**: every depth point is projected with the pose into 0.5 m cells.
   The local ground is the 25th percentile of the lowest point per cell (most of
   the view is ground). A cell is a hazard if anything in it stands more than
   0.3 m above the ground, or it is rough (more than 0.25 m between its lowest and
   highest point: an edge, a rock). Cells are remembered for 10 s.
4. **Safe spot**: a cell whose every neighbour within 1.25 m was seen and is not a
   hazard (enough room for the frame plus position error). The one nearest to
   the vehicle wins. The chosen spot is kept while it stays safe, unless another
   one is more than 1.5 m closer, so it doesn't hop between equally good spots.
5. **LANDING_TARGET** (local NED) while a spot exists; nothing otherwise.

Unknown ground counts as unsafe: a spot is only offered once the camera has seen
the whole area around it.

## Simulator support

- `obstacle box N E SIZE_N SIZE_E HEIGHT`, `obstacle cyl N E RADIUS HEIGHT`,
  `obstacle clear` (bridge commands). The quad physics lands on top of them
  (touchdown at the top of whatever is under its 0.25 m landing gear) and counts a
  collision if it runs into a side.
- Scenario files take `world: {obstacles: [...]}` (an obstacle can appear later,
  `at: 12`) and `companion: vision_landing`, which runs the companion against
  `autopilot_sitl --companion PORT`, holding the SITL within 0.1 s of it.
- Telemetry: `ground_h` (obstacle height under the vehicle), `collisions`,
  `vland` (spots received, fresh, landing, active, shift from the plan, setpoint)
  and `companion` (its chosen spot, frames, spots sent).
- Checks: `landed_clear` (bare ground, at least `clearance` m from every obstacle;
  `expect: false` for the opposite), `vision_landing` (the landing went to a
  companion spot, optional `min_shift` / `max_shift`), `no_collisions`.

| Scenario | What happens | What must hold |
|---|---|---|
| `quad_land_car_blind` | Mission lands at (15, 0) where a car is parked; no companion | it ends up on the car's roof (the hazard is real) |
| `quad_vision_land_car` | Same, with the companion; car position and orientation random, a tree next to it | lands on bare ground ≥ 0.4 m from car and tree, within 9 m of the plan, disarms |
| `quad_vision_land_rocks` | LAND mode over a boulder field (random rocks) | finds a gap, lands clear |
| `quad_vision_rtl_car_at_home` | A car parks on the launch point while the quad is away; RTL | lands next to the car, not on it |

## Tested

- `test_vision_landing` (ctest): LANDING_TARGET and LOCAL_POSITION_NED byte for byte
  against pymavlink; every frame and the angle form (tilted and turned); the
  navigator rules (move once over the plan, spots from before arrival ignored,
  too far ignored, frozen under VLAND_LOCK_ALT, bounded wait, VLAND_ENABLE=0,
  unchanged with no companion); LANDING_TARGET over the GCS link; closed-loop
  SITL missions onto a car with no companion (lands on the roof), with a companion
  sending a local position, with one sending only camera angles (both land on
  the clear spot within 1 m), and with VLAND_ENABLE=0.
- `test/test_safe_landing.py` (pytest): ray casting, clearance, rotations, the spot
  finder (avoids car and tree; offers nothing when everything is cluttered),
  MAVLink frames against pymavlink.
- The four scenarios above, 30 randomized runs each: 120 / 120 passed.

## Limits and next steps

- The simulated obstacles are boxes and cylinders on flat ground. Slopes and
  water (flat to a depth camera, unsafe anyway) are not modelled; water needs a
  colour / semantic camera.
- On real hardware the camera driver replaces `DepthCamera`, and the companion
  needs `pymavlink` or this module's small codec on a serial port instead of UDP.
  A ROS 2 node wrapper (depth image topic in, MAVLink out) is the natural next
  step, as is a Gazebo depth camera on the iris.
- The firmware doesn't yet send its planned landing point to the companion; the
  companion searches around where the vehicle is, which is the planned point
  once the vehicle is there.
