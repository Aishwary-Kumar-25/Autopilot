# Backup attitude estimator and automatic switchover

Amay's proposal: run a second, differently designed attitude estimator next to
the main one, compare them all the time, and switch to the backup when the main
one goes wrong. This page says what was built, how it decides, and what the
simulator shows.

## Why it was needed

Before this change a quad with two IMUs crashed when one gyro went slightly wrong
in flight. We checked it on the old code (origin/darsh 6fc9ecd), 20 randomized
flights each:

| Fault on IMU0 in a hover | Old code | Now |
|---|---|---|
| gyro offset 9-17 °/s (below the 20 °/s IMU consistency limit), GPS | 18 of 20 crashed, median tilt 78° | 0 crashed, worst tilt 10° |
| same, GPS already lost | 11 of 20 crashed | 0 crashed, worst tilt 10° |
| gyro offset 46 °/s (`fault imu0 gyro_offset`) | 20 of 20 crashed | 0 crashed, worst tilt 13° |

Why the old code crashed:

- **Small offsets:** the sensor manager doesn't flag them (they are under its 0.35
  rad/s IMU consistency limit), the primary's online bias learning is capped at
  0.1 rad/s, and the old backup (a complementary filter) used the same IMU, so
  both estimates tilted together. The quad followed the bad estimate over.
- **Big offsets:** with two IMUs the consistency check can see that they disagree,
  but not which one is wrong, so it marks both DEGRADED. "No healthy IMU" then made
  the attitude invalid and the motors stopped.

## What runs now

**Primary (unchanged):** Madgwick, plus GPS-window tilt aiding, rotor-drag aiding
without GPS, and Mahony-style online gyro bias (`fusion/ahrs_interface.cpp`).

**Backup (new, `fusion/backup_ekf.*`):** a 6-state error-state Kalman filter
(attitude error plus its own gyro bias). It is different from the primary in each
way that matters for a shared failure:

| | Primary | Backup |
|---|---|---|
| Algorithm | Madgwick gradient step + observers | Kalman filter with a covariance |
| Gyro bias | learned from applied corrections, capped at 0.1 rad/s | its own bias states, up to 0.6 rad/s |
| Tilt reference with GPS | GPS velocity change vs. integrated accel over matched windows | accel minus its own GPS-differenced acceleration |
| Tilt reference without GPS (multirotor in the air) | rotor-drag model | accel with a large noise, so it mostly trusts its gyro |
| Compass | heading-only correction | heading-only Kalman update (kept out of roll/pitch) |
| IMU | the active IMU | **the other IMU** when there is one |

They share no state. The backup is told two facts about its inputs: whether the
GPS is believed (healthy and not caught spoofing) and whether the vehicle is a
flying multirotor.

## How it decides (the selector)

Two referees that belong to neither estimator score both, all the time:

1. **Attitude referee** (needs GPS, or a vehicle that isn't a flying multirotor):
   the active IMU's specific-force direction, compared with the direction each
   estimate predicts from GPS acceleration and gravity. The residual is low-passed
   as a vector, so GPS noise averages out.
2. **Rate referee** (needs the compass): the earth's magnetic field turns in the
   body exactly as the true body rate says. Each estimator's rate (its IMU's gyro
   minus its own bias) predicts the field over 0.2 s windows. The one that misses
   is using a bad gyro. A magnetic disturbance hits both predictions alike and
   cancels. This catches a gyro fault before the attitude has had time to drift,
   with or without GPS.

The backup takes over when:

- the rate referee says the primary's rate is worse by more than 0.1 rad/s for
  0.2 s, or
- the two disagree on tilt by more than 8° for 0.5 s and the attitude referee says
  the primary is worse by 3°, or
- the primary is NaN (it is then restarted from the backup).

While the IMUs are in dispute (both DEGRADED) the thresholds are much tighter
(4°, 0.1 s, and no wait on the rate referee).

While the backup flies, the rate loop also gets the backup's IMU's gyro minus the
backup's bias, so the controller stops using the suspect gyro. The primary comes
back after the two agree within 3° for 10 s with no worse referee scores.
A two-IMU vehicle whose IMUs disagree now keeps flying (DEGRADED IMUs still count
as working for the failsafe and the estimator). Arming still needs a HEALTHY IMU.

The ground station gets a STATUSTEXT on each switch
("Attitude: primary estimator failed its checks, backup in control"). In ROS 2,
`/diagnostics` → `autopilot/estimator` shows the backup IMU, the tilt
disagreement and both referee scores.

## Limits

- A flying multirotor with **no GPS and no compass** has no independent reference:
  its accelerometer reads thrust + drag, and the drag model belongs to the
  primary. There the primary keeps flying unless it goes NaN.
- With a single IMU, both estimators use the same gyro. The backup can still win
  with a better bias estimate, but a bad gyro hits both.
- A fault on the IMU's accelerometer (not the gyro) isn't arbitrated: the attitude
  referee uses the active IMU's accelerometer.
- When the backup takes over, altitude and position still use the active IMU's
  accelerometer. That is fine for gyro faults.

## Tests

- `tests/test_backup_estimator.cpp` (48 checks): the Kalman filter on its own
  (converges, learns a gyro bias, keeps the compass out of tilt, uses GPS
  acceleration); in the SITL, gyro faults with GPS, without GPS and at 46 °/s
  (switch in 0.3-0.9 s, the rate loop moves to IMU1, the quad keeps hovering); the
  primary coming back once the fault clears; and no switch while manoeuvring in
  4.5 m/s wind.
- New scenarios: `quad_gyro_drift`, `quad_gyro_drift_no_gps`,
  `quad_imu_gyro_offset`. Each passes 20 of 20 randomized runs. The scenarios that
  were already there had no switches in 270 randomized runs (15 each), and the
  pass rate didn't change (the only misses are the existing ~1 in 20 `quad_baro_failure`
  altitude margin, the same on the old code with the same seeds).
- Telemetry fields for datasets: `est.att_disagree`, `est.ref_err_primary`,
  `est.ref_err_backup`, `est.rate_err_primary`, `est.rate_err_backup`,
  `est.backup_q.*`, `est.backup_imu`, `est.att_switches`.

## With the other December features

- **Weak GPS:** the backup and the referee use GPS acceleration only with HDOP ≤ 2
  and 6+ satellites (`KIN_MAX_HDOP`, `KIN_MIN_SATS`). Past that, GPS velocity
  differences are mostly noise (in `quad_gps_fade` they tilted the backup 9° and
  caused a false switch), so both run as they do without GPS.
- **Compass monitor:** the magnetometer rate referee takes the active compass even
  when the compass monitor has set it aside, because the monitor judges compasses
  against the flown attitude, which a gyro fault makes wrong. The referee restarts
  its window on a compass failover or an offset relearn.
