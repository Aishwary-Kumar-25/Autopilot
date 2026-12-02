# In-flight adaptive PID tuning

Amay's proposal: "online adaptive PID tuning". The multicopter's rate loops (roll,
pitch, yaw) and its climb-rate loop adjust their gains in flight around the saved
gains, within bounds, and drop back to the saved gains when something looks wrong.
It is off by default and switched on with one parameter, `ATUNE_ENABLE = 1`.

Code: `control/gain_adapter.hpp/.cpp` (one axis, vehicle independent),
`vehicles/uav/uav_vehicle.cpp` (policy, "adaptive tuning" section),
`comms/vehicle_params.cpp` (`ATUNE_*`). Tests: `tests/test_adaptive_tuning.cpp`
and the `quad_tune_*` / `hexa_tune_motor_failure` simulator scenarios.

## Why gains go wrong

A rate loop drives a body rate through a torque demand: `rate' = b * demand`,
where `b` is the control effectiveness (how much angular acceleration one unit of
demand gives). The loop's speed (crossover) is about `kp * b`. The saved gains were
tuned for one `b`. A heavier payload (more inertia), other props or motors, a
bigger frame or simply a bad tune change it, and the loop becomes sluggish (too
low) or rings (too high, especially once there is some latency between the gyro
and the motors).

## How it works

Per rate axis, every control step (`GainAdapter::update`):

1. **Identify `b` from normal flight.** The demand the loop sent (passed through a
   30-40 ms motor-lag model) and the measured rate are both band-passed
   (0.5-6 Hz, which removes trim, slow wind and sensor noise), and a least-squares
   fit with a 2 s memory gives `b` from `d/dt(rate) = b * demand`. A batch is only
   trusted when it has enough excitation (pilot input, a gust, a mission turn), the
   fit explains most of the motion (r² ≥ 0.6) and `b` is within 8x of what the
   saved gains imply. In a still hover nothing is learned and nothing changes.
2. **Scale the saved gains** so the loop keeps its target bandwidth:
   `scale = (ATUNE_RP_BW / b) / saved_kp`. P, I and D are all multiplied by the
   same scale (`PID::set_gain_scale`), so the saved I/P and D/P ratios stay. The
   scale moves at most 60 % per second and stays inside
   `[ATUNE_MIN, ATUNE_MAX]` times the saved gains.
3. **Watch for oscillation**, independently of the identification: the rate,
   high-passed at 4 Hz, with an RMS above 0.12 rad/s that keeps reversing at 3 Hz
   or more for a second. A stick step or a gust gives one or two reversals and is
   not counted.

The climb-rate loop has no identification of its own: its effectiveness is
`g / hover throttle`, and the hover throttle is already learned in flight. Its
scale follows `ATUNE_Z_BW * hover_throttle / g / saved_kp`.

### Safety rules

| Situation | What happens |
|---|---|
| Arming | every flight starts on the saved gains (scale 1) |
| On the ground, MANUAL, any failsafe, a motor command at 0 % or 97 %+ (mixer saturated) | no learning, the gains stay where they are |
| An axis oscillates after the tuner **raised** its gains | **fallback:** all loops back to the saved gains for the rest of the flight (GCS: "Tune: roll oscillating, saved gains") |
| An axis oscillates on gains at or **below** the saved ones | that axis is cut to 60 % at once and can't go back up this flight (the saved tune was too hot) |
| A motor fails (detector or ESC) | **fallback** to the saved gains for the rest of the flight |
| Yaw | only ever comes down, never raised above the saved gains (see below) |
| Bad sensor data (NaN, inf) | ignored |

The saved gains (the `MC_*RATE_*` and `MC_CLIMB_*` parameters) are never changed
by the tuner. To keep what it learned, set `ATUNE_SAVE = 1` after landing
(disarmed): the gains the last flight ended with (saved x scale) are written into
the `MC_*` parameters and stored, and `ATUNE_SAVE` goes back to 0. Nothing is
written after a fallback or a flight where nothing was learned.

**Why yaw is never raised.** Yaw torque comes from the same motors as roll, pitch
and thrust, and it is the first thing the mixer gives up when they saturate or a
motor fails. In testing, a hexacopter whose yaw gain had been raised 1.6x lost a
motor right as the pilot released a yaw manoeuvre and crashed more often than with
the saved yaw gain. With yaw capped at 1x, tuning on is as good as or better than
tuning off in that test (see below).

## Parameters

| Name | Default | Meaning |
|---|---|---|
| `ATUNE_ENABLE` | 0 | 1 = adapt the rate and climb loops in flight |
| `ATUNE_RP_BW` | 28 rad/s | roll / pitch rate-loop bandwidth target (kp x b) |
| `ATUNE_Y_BW` | 4 rad/s | yaw rate-loop target (it can only lower the gains) |
| `ATUNE_Z_BW` | 6 rad/s | climb-rate loop target (kp x g / hover throttle) |
| `ATUNE_MIN`, `ATUNE_MAX` | 0.25, 4 | bounds, as multiples of the saved gains |
| `ATUNE_SAVE` | 0 | set to 1 while disarmed: store the learned gains (one-shot, not saved itself) |

The bandwidth defaults are what the default gains give on the reference 450-class
quad in the simulator (identified effectiveness about 190 rad/s² per unit roll or
pitch demand, about 20 for yaw), so on that quad the tuner stays at about 1x. The
bandwidth and bound parameters can only be changed while disarmed.

Simulator telemetry carries a `tune` object: `state` (0 off, 1 learning, 2 tuned,
3 fallback), the scales `roll`, `pitch`, `yaw`, `climb`, the identified
`b_roll`, `b_pitch`, `b_yaw`, and `osc` (largest oscillation RMS).

## Results

`tests/test_adaptive_tuning` (part of ctest, 141 checks, under a second):

| Case | Tuning off | Tuning on |
|---|---|---|
| Rate gains 3x too hot, 16 ms latency | rings at 0.5 rad/s (29 deg/s), climbs to 7.5 m in ALT_HOLD | scale 0.34, max hover rate 0.008 rad/s, holds 2.4 m |
| Rate gains 0.3x (soft) | sluggish | scale 3.3 (back to the right gains) |
| Payload: 1.7 kg, inertia x1.6 | unchanged gains | roll / pitch 1.0 -> 1.6, climb 1.4 (hover 0.49 -> 0.68) |
| Target bandwidth set far too high on a quad with latency | | rings once raised -> fallback to saved gains, settles |
| Hexa loses a motor | | fallback to saved gains, keeps flying on five |
| Hexa motor failure right as the pilot releases a roll/pitch/yaw manoeuvre (24 runs) | right motor 20/24, 8 hard touchdowns | right motor 20/24, 6 hard touchdowns |

The adapter is also checked on its own against a known plant: it finds `b` within
about 5 %, respects the bounds and the slew limit, learns nothing from noise
alone, ignores NaN, freezes with `learn = false` and flags an 8 Hz ring once while
ignoring large stick steps.

Simulator scenarios (`ros2/autopilot_sim/scenarios/`):

| Scenario | What happens | What must hold |
|---|---|---|
| `quad_tune_hot` | rate P 0.40-0.50 (3x), 14-18 ms latency | scale ≤ 0.7, no fallback, true roll/pitch rate < 10 deg/s in the hover from 25 s, altitude held. With `ATUNE_ENABLE 0` the same run rings at 30 deg/s and climbs to 24 m |
| `quad_tune_soft` | rate P 0.04-0.06 (1/3), gusty wind | scale ≥ 2, identified b 150-230 |
| `quad_tune_payload` | mass 1.6-1.8 kg and inertia x1.4-1.8 hooked on at 13 s | scale about 1 before, 1.25-2.2 after, climb ≥ 1.15, altitude held |
| `hexa_tune_motor_failure` | a hexa motor dies with tuning on | detected, state 3 (saved gains), keeps flying |

All four pass 200/200 randomized runs. Every existing test and scenario also
passes with tuning forced on by default (all 21 other ctest suites, 330/330
randomized scenario runs), so it doesn't disturb anything else; it stays off by
default so a first flight on real hardware is always on the gains you set.

New simulator commands: `param NAME [VALUE]` (read or set any parameter),
`latency SECONDS` (command-to-motor delay, 0-0.1) and `inertia_scale K`
(0.2-5). New scenario checks: `tune` (any `tune.<key>`, like `est`) and
`max_rate_below` (`deg_s`, window: true roll / pitch rate).

## Found along the way

A motor failure on a hexacopter at the same moment the pilot releases a combined
roll, pitch and yaw manoeuvre (yaw spinning at about 0.9 rad/s) is hard for the
motor-failure detector: in 24 such runs it picked the wrong motor 4 times and 8
runs ended in a hard touchdown, **with tuning off**. In a steady hover or in the
middle of a manoeuvre it is right every time. This is in the detector
(`control/motor_failure_detector.cpp`), not in the tuner; worth a look next.

## Limits and next steps

- **Multicopter only for now.** `GainAdapter` is vehicle independent, but its plant
  model (`rate' = b * demand`) fits rotor-driven rate loops. The rover's steering is
  kinematic (yaw rate set by speed and steering angle) and the ROV's loops are
  dominated by water drag; both need a two-parameter model (`b` and damping) before
  they can use it.
- Identification needs some motion. A vehicle that only ever hovers in still air
  keeps its saved gains (which is safe, but nothing is learned).
- The angle and position loops are not tuned: their behaviour follows from the
  rate loops once those are right.
- The bandwidth defaults come from the simulated quad. On a real airframe, fly with
  `ATUNE_ENABLE = 1`, check the scales in the log, and save them only if the flight
  felt right.

## With the gyro filters

The tuner watches the same rates the rate loop uses, after the gyro notch and
low-pass, and its oscillation detector only looks at 4-30 Hz (`osc_max_hz`). It
used to see motor vibration in the raw gyro as the loop ringing and cut the gains
to 60 %. With heavy vibration it may still not find a clean enough fit to raise
the gains; it then stays on the saved gains (`quad_combo_tune_vibration`).
