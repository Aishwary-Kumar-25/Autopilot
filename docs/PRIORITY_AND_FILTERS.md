# Priority tiers and gyro notch filters with a lag limit

These are Kapil's two proposals:

1. **Priority tiers for pub/sub.** Flight-critical data must never be starved by
   low-priority traffic.
2. **Notch filters with phase-lag clamping.** The gyro filters must never add
   enough delay to destabilise the rate loop.

Both are proven by tests and by simulator scenarios. All earlier tests and
scenarios still pass.

---

## 1. Priority tiers (`system/priority.hpp`, `system/pubsub.hpp`, `system/scheduler.hpp`)

### Where starvation really happens

`Topic<T>` is a lock-free "latest value" buffer, so a subscriber always gets the
newest sample. Data can't queue up behind other data. The real starvation risk
in a cooperative flight controller is **CPU time**. If the GCS link, the logger,
or a settings save (an STM32 flash sector erase blocks the CPU for a long time)
runs when the flight loop is due, the flight loop runs late. The IMU, the
estimate and the motor outputs then all go stale together.

The tiers therefore live in two places:

| Tier | Meant for |
|---|---|
| `CRITICAL` | IMU → estimator → attitude/rate control → mixer → outputs |
| `HIGH` | GCS link (commands, heartbeat), RC input, failsafe, navigation |
| `NORMAL` | telemetry streams, logging, sensor housekeeping |
| `LOW` | settings save, log download, diagnostics |

**Scheduler.** Each task now has a tier and an optional time budget:

```cpp
system::Scheduler s(hal.get_time());
s.add_task("flight",   [&] { vm.step(0.0025f); }, 400, Priority::CRITICAL, 400);
s.add_task("gcs",      [&] { link.update(); },     50, Priority::HIGH,     1000);
s.add_task("logger",   [&] { log.write(); },      100, Priority::NORMAL,    900);
s.add_task("settings", [&] { settings.save(); },    1, Priority::LOW,     30000);
```

- Every due `CRITICAL` task runs first and is never skipped.
- A lower-tier task runs only if its cost fits in the time left before the next
  `CRITICAL` deadline. Otherwise it stays due ("shed") and is tried again on the
  next pass. When the CPU is overloaded, the lowest tiers give way first.
- The cost is the declared budget. When no budget is declared, the scheduler
  uses the peak of the task's recent run times.
- Optional bounded starvation: a task with `max_wait_us` set runs anyway once it
  has waited that long. Each such run is counted in `forced`.
- Per-task statistics: `runs`, `shed`, `forced`, `overruns`, `max_late_micros`
  and `budget_exceeded`.
- Without any `CRITICAL` task, the scheduler behaves exactly like the old one.

**Topics.** A topic can now carry a name, a tier and a deadline (DDS DEADLINE
QoS). `publish(msg, now_us)` timestamps the sample, and `Subscriber::stale(now)`
reports data older than the deadline. `TopicRegistry` watches every registered
topic. It counts deadline misses per tier, and `critical_ok()` is false while any
`CRITICAL` topic is stale. `VehicleManager` registers its `vehicle_state` and
`control_demands` topics as `CRITICAL` with a 20 ms deadline, available as
`vm.topics()`. Run `check()` from a timer interrupt or a task other than the
flight loop. A monitor inside the stalled loop can't see the stall.

### Proof (`tests/test_priority.cpp`, 35 checks)

The CPU is simulated: each task advances the HAL clock by its cost, so the
results are exact and repeatable.

**Overload.** A 400 Hz flight loop runs alongside GCS (with 3 ms bursts), a
logger, and a 30 ms flash write. The test runs for 2 s.

| | flight-loop runs (want 800) | overruns | worst start delay | GCS / logger runs |
|---|---|---|---|---|
| single tier (old) | 745 | 12 | 29.5 ms | 100 / 189 |
| **tiered** | **800** | **0** | **0.95 ms** | 100 / 200 |

In the tiered run, the 30 ms write never fits in a 2.5 ms period, so it is shed.

**Closed loop.** The real flight stack flies the SITL quad on the simulated CPU,
alongside GCS parameter-download bursts, logging, and a 150 ms flash write once
a second. A 1 kHz timer-interrupt monitor watches the topics.

| | longest flight-loop gap | CRITICAL topic deadline misses |
|---|---|---|
| single tier (old) | 152 ms | 16 |
| **tiered** | **4.0 ms** (one 250 Hz period) | **0** |

In the tiered run, the GCS still ran 700 times.

Live telemetry: the simulator bridge sends `topics.critical_misses` and
`topics.critical_worst_gap_ms`.

---

## 2. Gyro notch filters with a lag limit (`control/gyro_filter.hpp`)

The gyro the rate PIDs see now passes through this chain:

```
gyro → static notch → harmonic notches (follow motor RPM) → 2-pole low-pass → rate PIDs
```

- **Static notch**: for a fixed frame resonance.
- **Harmonic notch**: follows the motors. With ESC telemetry it uses the mean
  RPM of the motors that are reporting. Without telemetry it uses the throttle:
  `f = GYRO_HNTCH_REF × sqrt(throttle / hover)`. It can cover the 1st, 2nd and
  3rd harmonics. A harmonic above half the gyro rate is placed at its alias,
  which is where the sampled gyro sees it. The notch is retuned while it runs,
  with no output transient.
- **Low-pass**: a 2-pole Butterworth filter.

### The clamp

The clamp computes the exact phase lag of the whole chain at the rate-loop
crossover `GYRO_XOVER_HZ`, using the frequency response of the discrete filters.
It never lets the lag exceed `GYRO_LAG_MAX`:

1. The low-pass may use at most 60 % of the budget. If it needs more, its
   cut-off is raised.
2. Each notch gets what is left (the static notch first, then harmonics 1 to 3).
   A notch that doesn't fit is first narrowed, then moved up, and only switched
   off if neither works.
3. A notch is never centred below 1.5 × the crossover, because there it would
   cut the loop's own gain.

The GCS gets a warning (`Gyro filters limited: lag X>Y deg`), sent at most once
every 10 s.

### Parameters

All of these are visible in QGC.

| Name | Default | Meaning |
|---|---|---|
| `GYRO_LPF_HZ` | 0 (off) | low-pass cut-off |
| `GYRO_NOTCH_HZ`, `GYRO_NOTCH_BW` | 0 (off) | static notch centre and bandwidth |
| `GYRO_HNTCH_EN` | 0 | 1 = harmonic notch on |
| `GYRO_HNTCH_REF` | 0 | fundamental at hover throttle, Hz (used only without ESC telemetry) |
| `GYRO_HNTCH_HMNC` | 1 | harmonics bitmask: 1 = 1st, 2 = 2nd, 4 = 3rd |
| `GYRO_HNTCH_BW` | 0.25 | notch bandwidth / centre |
| `GYRO_HNTCH_MIN` | 20 | lowest frequency the notch follows the motors down to |
| `GYRO_XOVER_HZ` | 5 | rate-loop crossover |
| `GYRO_LAG_MAX` | 30 | most lag the filters may add at the crossover, deg (0 = no clamp, not recommended) |

All filters stay off by default, so flight behaviour is unchanged until you
enable them.

`GYRO_XOVER_HZ = 5` fits the default gains on the 450-class SITL quad: its rate
loop has a crossover of about 4 Hz, and a 3 to 4 Hz low-pass makes it
oscillate. A well-tuned real quad is usually at 10 to 30 Hz. Raise the parameter
after tuning, because the clamp protects only the crossover you tell it about.

### Simulator vibration

`SimIMU` can now add motor vibration to the gyro. Each motor shakes the frame at
its own rotation rate, the amplitude grows with RPM², and there is an optional
2nd harmonic. The gyro is sampled at the loop rate, so aliasing happens exactly
as it would on a real IMU read at that rate. The bridge commands are
`vibration imu AMP [H2]`, `max_rpm RPM` (prop size) and `param NAME VALUE`.

### Proof (`tests/test_gyro_filter.cpp`, 44 checks)

- The analytic gain and phase match a sine run through the real filter, to
  within 0.01 in gain and 1°.
- A notch away from the control band is left exactly as configured, with more
  than 34 dB of rejection at its centre.
- The harmonic notch tracks ESC RPM and the throttle estimate, and aliases
  correctly. Sweeping it 50 to 100 Hz causes no transient (under 0.006 rad/s on
  a constant input).
- 3000 random filter setups (cut-offs, notches, harmonics, motor speeds, sample
  rates 250 Hz to 2 kHz, crossovers 2 to 30 Hz, budgets 10° to 60°): the lag is
  **never over budget**, and **no notch sits in the control band**. 1310 of the
  setups needed clamping.
- Closed loop, 10-inch props (~70 Hz at hover), 0.3 rad/s vibration, roll
  doublets:

| Setup | max tilt | vibration reaching the motors (PWM jitter) | filter lag at crossover |
|---|---|---|---|
| no vibration, no filter | 8.6° | 9.7 µs/loop | 0° |
| vibration, no filter | 12.6° | 224 µs/loop | 0° |
| vibration, RPM notch (ESC) | 8.6° | 44 µs/loop | 0.7° |
| vibration, RPM notch (throttle estimate) | 8.7° | 50 µs/loop | 0.7° |
| vibration, RPM notch + 40 Hz low-pass | 8.6° | 13 µs/loop | 10° |
| **3 Hz low-pass, no clamp** | **crashed** | n/a | 127° |
| **3 Hz low-pass, 30° clamp** | 8.5° | 15 µs/loop | 18° (cut-off raised to 22 Hz) |

### Scenarios

| Scenario | What it shows |
|---|---|
| `quad_vibration_notch` | Vibration with no filter, then `param GYRO_HNTCH_EN 1` in flight. Motor jitter drops from ~76 to ~14 µs/loop, and the notch tracks the ESCs at 55 to 90 Hz. |
| `quad_gyro_lag_clamp` | `GYRO_LPF_HZ` set to 1 to 6 Hz. The cut-off is raised above 15 Hz, the lag stays at or under 30°, and the quad flies roll doublets normally. |

Both pass 20 of 20 randomized runs. The new `value` check reads any telemetry
field by its dotted path, for example `filters.pwm_jitter` or
`filters.notch_hz.1`.

---

## Not done yet

- No flight-controller main loop uses the tiered scheduler yet. There is no
  STM32 main loop yet, and the SITL steps the stack in lock-step with physics.
  The example above is how to set one up.
- The motor-failure detector still differentiates the raw gyro. With heavy
  vibration it should use the notched gyro. It caused no false alarms in any run
  here.
- The harmonic notch uses the mean motor RPM. Per-motor notches would track
  better during hard manoeuvres.
