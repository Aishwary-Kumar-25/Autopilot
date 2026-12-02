# Compasses: cross-checks, failover and in-flight recalibration

Suhas's proposal: support two compasses, notice when one is disturbed, and
recalibrate its offsets in flight instead of only on the ground.

Code: `fusion/compass_monitor.hpp/.cpp` (run by `SensorFusion` every estimator
tick, before the compass is fused). Tests: `tests/test_compass_monitor.cpp` and
four simulator scenarios.

## Why

A compass is the sensor that is easiest to fool. A power wire, motor current, a
steel roof or a new payload adds a field, and the compass reads that as a
different heading. Before this change the firmware fused the active compass
blindly. In the simulator a 0.2-0.4 G disturbance (the Earth field is about
0.45 G) turned the heading estimate by up to 180 degrees:

| Scenario, 20 randomized runs each | Before: worst heading error | After |
|---|---|---|
| `quad_compass_interference` (quad hovering) | median 39°, max 67° | median 0.5°, max 0.8° |
| `rover_compass_interference` (rover on a square mission) | median 180°, 1 of 20 missions finished | median 0.5°, 20 of 20 finished |

## What it does

### 1. Checks on every sample

For each compass (up to 3, usually 2: one in the flight controller and one on
the GPS mast) the calibrated field `m` is compared with:

| Check | Against | Limit |
|---|---|---|
| strength | Earth field learned on the ground before arming | ±20 % |
| dip (inclination) | the same reference; needs only roll and pitch | 10° |
| heading | a gyro-held heading (armed only) | 15° |
| pair | the other compass: angle between the two field vectors, and their lengths | 12°, 20 % |

When two compasses disagree, the one that fits the first three checks worse is
blamed. If that is a draw, the compass in use keeps priority.

- A sample that fails a check is **not fused**. The heading coasts on the gyro
  for that tick, so not even one bad sample reaches the estimate.
- A compass that keeps failing (0.5 s, counted leakily, so one that fails a
  third of its samples is caught too) is **inconsistent**: SensorManager marks
  it DEGRADED and fails over to the other compass. The ground station gets
  "Compass 1 inconsistent: not used".
- It comes back after passing every check for 3 s in a row ("Compass 1
  consistent again").
- **Pre-arm:** an inconsistent compass blocks arming ("PreArm: Compass
  inconsistent (name)"). Find out why first: steel nearby, or a bad calibration.

The gyro-held heading follows the fused heading with a 3 s time constant. A
gyro bias that has not been learned yet (0.02 rad/s) therefore lags it by only
about 3°. A disturbance still stands out, because a gated sample never reaches
the fused heading, so the reference has nothing bad to follow.

### 2. Learning the new offset in flight

Only a compass that was declared inconsistent is learned. The heading that
the filter relies on then comes from the other compass or from the gyro, never
from the compass being learned. An earlier version also learned the compass in
use. The gyro-bias test caught the problem: with an unlearned gyro bias the
vehicle creeps round, and the creep was read as an offset.

A 6-state Kalman filter per compass:

    m = Rᵀ B + o

`R` is the estimated attitude, `B` the Earth field (NED, centred on the ground
reference, wide uncertainty) and `o` the error in that compass's offset
(body frame, gauss). A disturbance that turns with the vehicle (wiring,
payload, a magnetised part) is an offset. One fixed to the ground (steel
structure, power line) is a change in `B`.

- **One compass:** hovering on one heading, the two kinds look the same, so
  nothing is applied. A yaw turn separates them. The horizontal axes are
  learned after about one turn. The vertical axis needs tilt and is applied only
  once it is known too.
- **Two compasses:** both sit on the same vehicle, so a ground-fixed anomaly
  reaches both, while a body-fixed offset is on one only. The difference to the
  compass in use measures the offset directly (a second filter measurement,
  `m_i − m_ref = o_i`). No turn is needed: the new offset is learned about 8 s
  after the disturbance starts.
- **Applied** when every applied axis is known to better than 0.015 G, the
  offset is at least 0.03 G, and the filter explains the readings (residual
  under 0.02 G). It is added to the driver's calibration offset, and the
  compass then passes its checks and is taken back. Remainders over 0.008 G
  (and over 3 sigma) are applied as well while the compass is still left out.
  The ground station gets "Compass offsets relearned in flight".
- **Not learned:** on the ground (UAV: only in the air; rover/boat: while
  armed), during violent rotation over 3 rad/s (a motor-failure spin) and for
  2 s after it.
- If the residual stays over 0.06 G for 1 s (the disturbance changed, or went
  away), the filter forgets the offset and starts again.

### 3. Saved offsets

| Parameter | Meaning |
|---|---|
| `COMPASS_OFS_X/Y/Z` | compass 1 hard-iron offset, gauss, body frame |
| `COMPASS2_OFS_X/Y/Z` | compass 2 |
| `COMPASS_LEARN` | 1 = learn offsets in flight (default), 0 = checks and failover only |

Compasses are numbered in the order they were found. An offset learned in flight
is written back to these parameters after disarming (`sync_learned_params`), so
it is saved with the other settings and used from the next boot. Setting a
parameter applies it to the driver at once, or as soon as that compass appears.

## Simulator

`autopilot_sitl` now simulates two compasses by default (`SIM_MAG` on the GPS
mast, `SIM_MAG2` in the flight controller), both through the driver's
calibration like a real driver. `--compasses 1` gives one.

Bridge commands:

| Command | Effect |
|---|---|
| `mag_interference x y z` | body-frame field on compass 1 (gauss): turns with the vehicle, i.e. a hard-iron offset |
| `mag2_interference x y z` | the same on compass 2 |
| `mag_anomaly n e d` | NED field every compass sees (gauss): fixed to the ground |
| `fault mag2 ...` | faults on compass 2 (`fault mag ...` is compass 1) |

Telemetry: `est.mag_used` (a sample was fused this tick), `est.mag_incons`
(bit i = compass i+1 inconsistent), `est.mag_relearns`, `mag2` (raw reading),
and per compass `compass[]`: `ok`, `incons`, `ratio`, `dip_err`, `hdg_innov`,
`pair_err`, `learned`, `learned_std`, `relearns`, `offset`, and the simulator's
truth `cal_err` (injected interference minus the offset the firmware applied).
Scenario check: `{check: compass, name: SIM_MAG, key: cal_err, max: 0.02, from: 20}`.

Scenarios:

| Scenario | What happens | What must hold |
|---|---|---|
| `quad_compass_interference` | 0.15-0.4 G on compass 1 mid-hover | heading error < 3°; switches to compass 2 within 1 s; compass 1's offset learned to 0.02 G and taken back; compass 2 untouched |
| `quad_compass_single` | one compass only, disturbed mid-hover, then the pilot yaws round | not fused while disturbed (heading on the gyro, error < 6°); offset learned after the turn; fused again, error < 3° |
| `quad_compass_anomaly` | ground-fixed field on both compasses for 13 s, with a turn inside it | both ignored, heading error < 6°; **no** offset learned; both trusted again afterwards |
| `rover_compass_interference` | compass 1 disturbed on the first leg of a 15 m square mission | heading error < 4°, failover, relearned, mission completed, stops at home |

Results: 60 randomized runs of each quad compass scenario pass, 40 of the rover
one, and 20 randomized runs of every scenario (420 flights) pass. No other
scenario shows a compass false alarm: no compass flagged, no offset learned, and
compass samples fused over 98 % of the time. The short gaps are in motor-failure
spins, where the compass reading lags a 6 rad/s spin and a few samples are gated.
The old note that a compass error over 150° also trips the GPS spoof check is
gone: 0 GPS alarms in 120 compass-scenario runs.

## Limits and next steps

- Hard iron only. Soft iron (scale) is still the ground calibration's job
  (`drivers/mag/compass_calibrator.*`); there is no MAVLink compass calibration
  command yet.
- A disturbance that grows slowly, under about 15° of heading error, is not
  caught on a single compass. With two compasses, the pair check catches it
  once the two disagree by 12°.
- Field from motor current, which changes with throttle (ArduPilot's
  COMPASS_MOT), is not modelled. A steady current looks like an offset and is
  learned, but a changing one is not.
- With one compass and no turn, the vehicle flies on the gyro heading until
  the pilot or the mission turns. Drift is the gyro bias, typically a few
  degrees per minute.
- Real hardware test: two compasses with a magnet taped near one, and the
  offsets checked after landing.
