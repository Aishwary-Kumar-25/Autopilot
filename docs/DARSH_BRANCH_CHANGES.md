# What changed on the `darsh` branch

This branch starts from `AK` (commit d869699). It fixes the bugs found while reviewing that branch and adds the safety and test pieces that were missing. Everything builds with CMake. `ctest` runs 7 test programs and all of them pass.

```
mkdir build && cd build && cmake .. && make -j && ctest --output-on-failure
```

## 1. DroneCAN (commit 1)

| Problem on `AK` | Fix |
|---|---|
| Wrong message IDs. RawIMU used 1000 (that is ahrs.Solution), and StaticPressure/Temperature used 1020/1021 (1020 is TrueAirspeed). | Corrected all the IDs. Data type signatures are computed by `tools/dsdl_signature.py` and checked against ArduPilot's generated headers. |
| No multi-frame transfers, so RawIMU (47 B) and Fix2 (50 B) could never be received. | `dronecan_codec`: libcanard-compatible bit packing, a CRC-16 seeded with the signature, and reassembly that checks toggle and transfer-id. |
| Payload layouts were guessed. | Real encoders and decoders for NodeStatus, RawIMU, MagneticFieldStrength(2), StaticPressure/Temperature, Fix2 and ESC RawCommand. |
| ESC RawCommand was packed in the wrong bit order, so ESCs would read garbage. | Uses the DroneCAN bit order (tested against libcanard golden vectors). |
| A CAN node that was unplugged stayed "healthy" forever. | Per-sensor timeouts in the SensorManager. |
| CAN sensors were added to `_all_sensors` again on every loop, which leaked memory. | Registration is de-duplicated. |

## 2. Sensors and health monitoring (commit 1)

- Frame convention: body frame is FRD and earth frame is NED. The accelerometer reports specific force, so a level vehicle reads (0, 0, -g). I2C breakout chips get a board rotation. This fixed vertical acceleration, which was inverted.
- SensorManager checks every sensor for timeout, stuck readings, out-of-range values and gyro consistency (nearest-neighbour vote between IMUs).
  - Failover works for IMU, baro, compass and GPS.
  - A sensor that fails while armed stays failed for the rest of the flight.
  - A different chip model can be hot-swapped onto the same I2C address.
- NMEA sentences are checksum-checked, and the GPS now provides NED velocity.
- Tests use `CHECK` instead of `assert`, so they still run in Release builds.

## 3. Estimation (commits 1 and 2)

- Madgwick is the primary attitude estimator. A dissimilar backup runs alongside it, and a selector chooses between them. (The backup was a complementary filter on the same IMU; it is now a Kalman filter on the second IMU, see "Backup attitude estimator" at the end and docs/BACKUP_ESTIMATOR.md.)
- GPS-aided attitude (commit 3, details in section 10). With GPS velocity, the primary estimator stops using the accelerometer as a gravity reference. It compares the change in GPS velocity with the integrated accelerometer over the same window instead. The backup filter still subtracts the GPS-derived acceleration from the accelerometer.
- Without GPS, a flying multicopter now gets its tilt from a rotor-drag model, and the gyro bias is learned online (commit 8, at the end).
- Madgwick's gain is high during alignment and drops to 0.03 in flight. The backup filter has a 4 s time constant. Multirotor accelerometers barely see sustained tilt, so higher gains dragged the estimate toward level. The SITL test measured this.

## 4. Architecture (commit 2)

- There is now **one** SensorManager and SensorFusion, owned by `VehicleManager` and shared with the active vehicle through `VehicleBase::attach_shared_stack()`. Before this change, each vehicle built a second stack, and the two drained the same CAN RX queue between them. A vehicle created on its own (as in the unit tests) still owns its stack.
- `VehicleManager::arm` delegates to the vehicle, so there is one prearm check and one armed flag.
- `VehicleManager::step` publishes the demands that were actually sent to the mixer. Before, it always published zeros.
- When the vehicle profile is switched, the RC link state is carried over to the new vehicle.

## 5. Control (commit 2)

- PID changes:
  - The derivative is taken on the measurement, so a setpoint step causes no kick.
  - Anti-windup is conditional: the integrator does not grow while the output is saturated.
  - `imax = 0` now disables the I term. Before, it meant the integrator was unlimited.
  - A new `integrate=false` argument freezes the integrator.
- UAV controller changes:
  - The PIDs reset on arm and disarm, so integrators no longer carry over from a previous flight.
  - The integrators freeze on the ground.
  - Zero throttle gives zero torque demands. Before, the mixer spun motors up on the ground.
  - Tilt compensation keeps vertical thrust constant when the vehicle is tilted.
- ALT_HOLD changes:
  - The stick now commands climb rate, with a ±10% deadband. Before, the stick was ignored and the hover throttle was fixed at 0.5.
  - The hover throttle is learned in flight.
  - The vehicle takes off only on a deliberate climb stick.
  - A land detector was added.
- Arming now requires a live RC link.

## 6. Failsafe (new, `control/failsafe.*`)

| Trigger | Action |
|---|---|
| No RC input for 500 ms | LAND. Control returns to the pilot if RC comes back. |
| Battery below threshold for 2 s (`set_battery_voltage`) | LAND, latched. |
| No valid attitude estimate | LAND, latched. |
| No usable IMU | TERMINATE (disarm). |

The most severe active trigger decides the action. On LAND, a UAV levels, descends at 0.6 m/s and disarms once the land detector confirms it is on the ground. A UGV or ROV goes to neutral.

## 7. Software-in-the-loop flight test (new, `sim/quad_sim.hpp`, `tests/test_sitl_flight.cpp`)

The test flies a 6-DOF model of a 1.2 kg quad (motor lag, drag, ground contact). The real flight code runs it through `VehicleManager`: shared stack, controller, failsafe, mixer and PWM. The simulated IMUs, baro and compass support fault injection (stuck, dropout, gyro offset, NaN).

| Phase | Result |
|---|---|
| Arm at mid stick in ALT_HOLD | Stays on the ground. |
| Climb on stick, then hold | Holds 2.4 m within 0.05 m. Learned hover throttle is 0.493 (theory: 0.49). |
| 9° roll step | The estimate tracks 9°. The true angle is about 11.5°, because this test flies without GPS (see section 10 for the GPS-aided version). |
| IMU0 freezes in flight | Fails over to IMU1 and keeps flying level. |
| RC lost | Failsafe LAND, touchdown at 0.56 m/s, disarmed 7 s later. |

## 8. STM32 HAL (commit 2)

- On target, when CubeMX defines `USE_HAL_DRIVER`, the backend calls the ST HAL:
  - I2C, SPI and UART
  - bxCAN or FDCAN
  - PWM timers set to a 1 MHz tick
  - DWT microsecond timer
- CAN and UART receive into interrupt-fed ring buffers. Call `on_rx_isr` / `on_rx_byte_isr` from the HAL callbacks.
- Off target, every bus call returns failure. Before, the stubs returned `true`, which made the sensor manager believe hardware existed.
- Fixed an SPI register read that over-read a 1-byte buffer and returned data shifted by one byte.

## 9. Pub/sub

- The publish counter is now 32-bit. A 64-bit atomic is not lock-free on Cortex-M.
- Reads are tear-free: if the publisher lapped the reader during a copy, the read is retried.

## 10. GPS-aided attitude (commit 3)

**The problem.** A multirotor's accelerometer measures thrust plus drag, not gravity. While the quad holds a bank and keeps accelerating sideways, the reading stays along body Z and looks level. Madgwick then drifts toward level, the controller tilts further to hold the commanded angle, and the true bank grows. In SITL, a 15° bank stick held for 4 s ended at **26° true bank with an 11.7° estimate error**.

**Why the old compensation didn't help.**
- The previous code already subtracted GPS acceleration, but it never ran in SITL. A GPS with no fix stayed the active GPS forever, so a working GPS was never selected. The posix HAL auto-registers an NMEA GPS on the UART first, which triggered this. The sensor manager now marks a GPS without a 3D fix as DEGRADED, so a GPS with a fix takes over.
- Once GPS reached it, the old method cut the error to 2°, but its GPS acceleration lagged by ~250 ms because differentiating velocity adds lag on top of receiver latency. In a turn the acceleration vector rotates, so that lag points the correction the wrong way.

**The new method** (`fusion/ahrs_interface.cpp`, similar to ArduPilot DCM):
1. Integrate the gyro (Madgwick with no accelerometer feedback).
2. Every GPS sample, compare the change in GPS velocity over the last ~0.4 s with the integral of earth-frame specific force over the **same** window, shifted by the GPS latency (`set_gps_delay_ms`, default 100 ms). Rotate the estimate so the two agree, with a 1 s time constant. Specific force is kept in 10 ms buckets (1.6 s of history). Each correction rotates the stored buckets too, so overlapping windows don't count the same error twice.
3. Correct heading only from the tilt-compensated magnetometer, so magnetic disturbances can't tilt the estimate.
4. If GPS stops, coast on the gyro for 3 s, then fall back to plain Madgwick. This also covers 1 Hz receivers.

**Results** (`tests/test_sitl_gps_attitude.cpp`, worst estimate error during the manoeuvre):

| Manoeuvre | No GPS | GPS-aided |
|---|---|---|
| 15° bank held 4 s | 11.7° (truth 26.4°) | **0.46°** (truth 15.1°) |
| 12° pitch + 86°/s yaw, 6 s | 4.5° | **0.57°** |
| Same turn, real latency 0 / 200 ms (fusion assumes 100) | | 1.2° / 1.3° |
| Same turn, 5 Hz / 1 Hz GPS | | 0.42° / 1.45° |
| Bank with GPS lost after 2 s | | 0.38° at end of bank |

Other changes:
- The SITL rig moved into `tests/sitl_rig.hpp`.
- `sim::SimGPS` was added: NED velocity, configurable rate and latency, and dropout.
- Horizontal velocity is dead-reckoned for only 2 s after the last GPS sample. Before, it integrated accelerometer error forever on the bench.

## Still open / next steps

- Parameter storage (gains, battery threshold, board rotation) in flash.
- ~~A MAVLink telemetry link to the GCS.~~ Done in commit 5 (see below and docs/MAVLINK_QGC.md).
- An EKF that fuses GPS velocity and position. ~~It should also estimate gyro bias~~: done in commit 8 (online gyro bias).
- ~~Without GPS, the accelerometer still reads drag as tilt. A rotor-drag model would fix this.~~ Done in commit 8.
- A first build on real hardware: the STM32 code compiles only inside a CubeMX project, and nobody has built it there yet.

---

# Review round 2: bugs, STM32 optimizations, new features (commit 4)

Everything below was found and fixed without hardware. `ctest` now runs 12 test
programs (4 new here), all passing, also under AddressSanitizer + UBSan and with clang.

## Bugs fixed

| Area | Problem | Fix | Test |
|---|---|---|---|
| Mixer | When a demand saturated motors on both ends, the shift used the pre-shift minimum, so outputs were clipped and roll and yaw were distorted together. | Prioritised desaturation: roll/pitch first, then as much yaw as fits (bisection), then collective shifted (air-mode). | `test_mixer_saturation` (incl. 5000 random demands: always in range, roll/pitch never inverted) |
| Mixer | A NaN/Inf demand (diverged estimator) went straight to the PWM cast (undefined behaviour). | Non-finite demands become neutral. | same |
| DroneCAN ESC | Only the first 4 ESCs were ever commanded; a hexa/octa on CAN ESCs would lose motors 5+. | `send_dronecan_esc_commands` sends all channels as a multi-frame RawCommand. | same (8-motor transfer reassembled and decoded) |
| Arming | Arming with the throttle up spun the motors straight up (STABILIZE/MANUAL). Same for a rover/sub with drive sticks deflected. | `check_arming_inputs()` per vehicle: UAV throttle low (ALT_HOLD: not above mid stick), UGV/ROV sticks neutral. | `test_vehicle_safety` |
| Profile switch | `switch_vehicle()` while armed silently **disarmed** the vehicle: one bad command dropped a flying drone. `configure_uav_rotors()` / `configure_rov_thrusters()` changed the motor layout in flight. | All three are refused while armed. | `test_vehicle_controls` 3G |
| Controllers | Controllers ran while disarmed, so UGV/ROV integrators wound up on the bench and kicked on arming. | No controller step while disarmed; UGV/ROV PIDs reset on arm. | `test_vehicle_safety` |
| ALT_HOLD | Switching STABILIZE -> ALT_HOLD in flight held the altitude captured at **arming** (usually 0 m): the drone dived at 2 m/s toward the ground. | `set_mode()` captures the current altitude and seeds hover throttle from the manual collective. | `test_vehicle_safety` |
| Altitude | Baro failover stepped the altitude by the offset between the two baros (8.3 m in the test), making ALT_HOLD jump. | Re-reference the new baro to the current estimate. | `test_vehicle_safety` (old code: 8.35 m jump, new: 0) |
| UGV | Heading hold differentiated the wrapped heading error: a derivative kick on every new target and a spike at the +-180 deg wrap. Speed hold used unsigned speed, so reversing never worked. | D term from the gyro yaw rate; signed speed along the heading; heading captured on mode entry. | `test_vehicle_safety` |
| ROV | DEPTH_HOLD ignored the heave stick and held a stale target. | Stick commands sink/climb rate and re-captures depth; target captured on mode entry and arm. | |
| QMC5883L | Configured for the 8 G range but scaled as 2 G: every reading 4x too small. Status register (DRDY/overflow) never read. | 8 G scale; read status first, skip the data read when no new sample, reject overflow. | `test_drivers` |
| BMP280 | Blank calibration NVM silently replaced by the datasheet's example coefficients (plausible but wrong pressure). First altitude sample was taken against 101325 Pa, so the filter started tens of metres off. Signed left shifts in the Bosch formula are undefined behaviour in C++17 (UBSan caught it). | Fail init on blank NVM; restart the filter after setting the ground reference; multiply instead of shift. | `test_drivers` (incl. Bosch datasheet worked example: 25.08 C, 100653.27 Pa) |
| Gyro cal | Bias calibration accepted samples taken while the vehicle moved, baking the motion into the bias (attitude drifts all flight). | `GyroCalAccumulator`: mean/variance check, retries, init fails until still (re-probed every second while disarmed). | `test_drivers` |
| GPS | RMC status V didn't clear the fix. GGA couldn't tell 2D from 3D. | V clears the fix; GSA parsed for fix type and HDOP (a GPS without a 3D fix is DEGRADED, see section 10). | `test_drivers` |
| Scheduler | Re-arming each task from "now" made every task run slow (400 Hz task ran ~370 Hz); with simulated time starting at 0 a task ran on every call. | Phase-locked deadlines with overrun counter and max run time. | `test_drivers` |

## STM32 optimizations

- **No heap allocation in the flight loop:** `SensorManager::update_consistency()` built a `std::vector` every loop (400 Hz); now a fixed array, and one `sqrt` per IMU instead of one per pair.
- **NMEA parser rewritten** with a fixed buffer and in-place tokenizer. The old one allocated a `std::vector<std::string>` and a `std::stringstream` for every sentence, and pulled iostreams into the firmware image (tens of KB of flash on newlib).
- **Less I2C bus time:** the BMP280 is read at most every 20 ms (the chip makes ~26 samples/s; the loop read it 400 times/s), and the QMC5883L data is read only when DRDY is set. This also makes the baro's 50 Hz altitude filter actually run at 50 Hz.

## New features (hardware-free)

- `drivers/mag/compass_calibrator.*`: hard + soft iron (axis-aligned ellipsoid) least-squares fit with coverage, residual and plausibility checks. 64 bytes of state, no sample buffer, so it can run on the MCU. `CompassSensor::set_calibration()` applies it in the QMC5883L and DroneCAN compass drivers.
- `math/biquad_filter.hpp`: 2-pole Butterworth low-pass and notch filters. `UAVVehicle::set_gyro_filters()` adds them to the rate loop (off by default, so existing tuning is unchanged).
- `tests/fake_sensors.hpp`: scriptable IMU/baro for driving the real stack in unit tests.

## Still open

- MPU6050 and ICM20689 drivers are near-identical; a shared InvenSense base class would save flash.
- Compass calibration still needs a trigger (GCS command or stick gesture) and parameter storage for the result.

---

# Commit 5: MAVLink 2 link and QGroundControl SITL

The vehicle now talks MAVLink 2 to QGroundControl. Run `./build/autopilot_sitl`, open QGC, and the simulated quad connects on UDP 14550. Full details are in `docs/MAVLINK_QGC.md`.

What was added:
- A hand-written v2 codec, with no generated headers and no heap use. All 13 encoders match pymavlink byte for byte (`tests/mavlink_golden.hpp`). The parser accepts both v1 and v2.
- `GcsLink` streams heartbeat, system status, attitude, HUD, GPS/position and PWM outputs. It sends STATUSTEXT for arm/disarm, failsafe and its cause, sensor health and mode changes. It also handles the parameter protocol, arm/disarm, mode changes, message intervals and requests, and joystick input via MANUAL_CONTROL, which counts as RC input.
- 21 parameters can be tuned from the GCS: vehicle profile, frame, flight mode, failsafe settings and the multicopter PID gains. Tuning survives a profile switch.
- Safety rules: disarming in the air needs the force flag, and profile or frame changes are refused while armed.
- Tests: `test_mavlink` has 108 checks. `tools/sitl_gcs_check.py` uses pymavlink as the GCS and flies the SITL through params, arm, climb, ALT_HOLD, land and disarm.

Not done yet: verifying MAVLink signing (signed frames are parsed but not verified), missions and guided modes, and saving parameters across reboots.

---

# Commit 6: Saved settings and MAVLink 2 signing

Two things that need no board: tuning that survives a reboot, and a link that
only obeys a GCS holding the team's key (Arv's item). Details are in
`docs/MAVLINK_QGC.md`.

Saved settings:
- `hal::Storage` is a new HAL interface. SITL saves to a file
  (`autopilot_sitl.eeprom`). STM32 uses two flash sectors as alternate copies,
  with the header written last, so a power cut mid-save keeps the old copy.
  The test cuts the power at all 73 steps of a save and never gets a corrupt result.
- `comms::Settings` loads saved parameters at boot, through the same range
  checks as a GCS change. It saves a second after the last change and only
  while disarmed, because an STM32 flash erase stalls the CPU for 1-2 s. Only
  changed values are stored, by name, so firmware updates keep the tuning.
- `VEHICLE_TYPE` is saved too, so the board boots as the airframe it was set to.
- `MAV_CMD_PREFLIGHT_STORAGE` reloads, saves now, or resets to defaults
  (QGC's "Reset all to firmware's defaults").

MAVLink 2 signing:
- SHA-256 and the MAVLink 2 signature are written from the spec, and signed
  frames match pymavlink byte for byte.
- Once a key is set, unsigned, wrong-key, tampered and replayed frames are
  dropped before they are handled, and every frame the vehicle sends is signed.
- A key can only be installed while disarmed, and only over a trusted link
  (USB or SITL) or by a request signed with the current key. Someone in radio
  range therefore can't install a key or switch signing off. The key and the
  clock are saved.
- SITL: `--signing-passphrase P` uses the same key as MAVProxy's
  `signing setup P`.

Tests: `test_signing` (55 checks) and `test_storage` (81 checks) are new, and
all 15 ctests pass. `tools/sitl_signing_check.py` runs the real SITL with
pymavlink as the GCS. It covers params surviving a restart, an unsigned GCS
being ignored, a signed GCS working, a replay attack being ignored, the key
surviving a restart, and turning signing off. All checks pass.

Still open: GPS time into the signing clock, and running the flash driver on a
real STM32 (it compiles against the F4 and H7 HAL API, but has not run on hardware).

---

# Commit 7: one firmware, every vehicle, in the simulator

The simulator now runs a rover, a boat and a sub (ROV) as well as the quad, on the
same firmware build, and switches between them while it runs. Set `VEHICLE_TYPE`
in QGC (0 quad, 1 rover, 2 sub, 3 boat) or start with `--vehicle rover|boat|sub`.
This is the professor's "one firmware for every vehicle, with shared sensor fusion"
requirement, shown end to end.

What was added:
- `sim/sim_body.hpp`: a common base for every simulated vehicle. The simulated
  IMU, baro, compass and GPS read any body, so the same sensors and the same
  SensorManager and SensorFusion run on every vehicle.
- `sim/surface_sim.hpp`: an Ackermann rover (steering servo, tyre grip limit) and a
  twin-thruster boat (hull that skids sideways in turns, reverse thrust weaker
  than forward, optional water current).
- `sim/sub_sim.hpp`: a 6-DOF ROV with buoyancy, a self-righting moment, hull
  damping and the 3, 4, 6 and 8 thruster layouts at real positions. The geometry
  is physical and not copied from the mixer, so a wrong mixer sign shows up as
  the vehicle moving the wrong way. GPS drops out under water.
- `sim/sim_world.hpp`: swaps the physics body whenever the firmware switches
  vehicle type or frame, at the same spot and heading.
- A boat vehicle type (`vehicles/usv/usv_vehicle.hpp`, `VEHICLE_TYPE` 3,
  MAV_TYPE_SURFACE_BOAT in QGC). It runs the rover controller with twin-thruster
  steering, which is how ArduPilot Rover handles boats.
- `autopilot_sitl --vehicle`, `--current`, and a status line for every vehicle.
- Tests: `test_sitl_vehicles` (88 checks) drives one VehicleManager through
  rover, boat, sub (6 and 4 thrusters) and back to the quad. It also checks every
  thruster layout against the physical geometry. `tools/sitl_vehicles_check.py`
  does the same switching over MAVLink from a pymavlink ground station.

Bugs the new simulator found and fixed:
- Skid steering turned the wrong way (positive yaw slowed the left side). Heading
  hold on a skid-steer rover or a twin-thruster boat steered away from the target.
- 6- and 8-thruster ROV mixer: thrusters 3 and 4 were exact negatives of 1 and 2,
  so surge, sway and yaw couldn't be controlled independently and a yaw command
  also pushed the vehicle sideways. The rows now come from the real thruster
  geometry.
- 6-thruster ROV: the vertical thrusters had a pitch factor, but they sit level
  with the centre of mass and can't pitch. Pitch stabilisation drove heave
  instead. The controller now only stabilises axes the layout can push on.
- 4-thruster ROV: roll signs were inverted, so STABILIZE capsized the vehicle
  (it rolled to -175 degrees in the test).
- ROV STABILIZE added the raw stick on top of the angle PID, so it held 18 degrees
  when asked for 11. The stick now only sets the target angle.

Seen but left for the tilt-without-GPS work: when the rover pulls away hard
(2.5 m/s^2), the estimate briefly reads about 4 degrees nose-up until GPS-aided
attitude takes over about half a second later. In steady turns the error stays
under 1 degree.

---

# Commit 8: tilt without GPS (rotor-drag model) and online gyro bias

**The problem.** Without GPS, attitude came from Madgwick, which treats the
accelerometer as a gravity sensor. On a multirotor it isn't one: thrust is
always along body Z, so in a held bank, a turn or while braking the
accelerometer "looks level". In SITL a 15° bank held 4 s ended with a 13.6° error,
and a dash followed by hard braking gave 16°. Separately, the GPS tilt correction
had no integral term, so any gyro drift after the boot calibration stayed as a
permanent tilt/heading error.

**Rotor-drag aiding** (`fusion/ahrs_interface.cpp`, the idea PX4 and ArduPilot
use in their EKFs as "drag fusion"). Because thrust is along body Z, the body X/Y
specific force of a multirotor is only drag, and drag is a known function of
airspeed: `f_xy = -mcoef*v - rho*|v|*v / (2*bcoef)`. So the accelerometer
measures body X/Y airspeed. A velocity observer integrates the earth-frame
specific force plus gravity and compares it, in the body frame, with that drag
airspeed (vertical speed comes from the baro). A tilt error makes the integrated
velocity drift sideways at g per radian, so the mismatch is turned into a tilt
correction (`phi = K * (F x e) / |F|^2`, ~1 rad/s, damping 0.8). Heading stays
with the magnetometer.
- Used only for a multicopter in the air (`VehicleBase::multirotor_in_air()`, the
  UAV says armed and not landed). On the ground, and for rover/boat/sub, Madgwick
  runs as before. With GPS, GPS aiding has priority; the drag observer keeps
  running in the background, so it takes over at once if GPS drops out (the
  gyro-only coast is cut from 3 s to 1.5 s when drag aiding is available).
- A constant wind cancels out (the model works on air-relative velocity).
- At lift-off the airspeed jumps (the wind the ground was holding back), so for
  the first 1.5 s the observer only corrects its velocity, not the tilt. Drag
  aiding starts at lift-off, not 3 s after boot, because Madgwick reads the drag of
  a wind-blown take-off as tilt (that alone gave 10° errors at take-off in 5 m/s wind).
- Vibration: the drag airspeed is the accelerometer divided by mcoef (about 5x
  the noise), so the fusion measures the accelerometer noise (sample-to-sample
  differences) and slows the observer down on a vibrating frame.
- The backup estimator and the selector's reference subtract an
  attitude-independent manoeuvre acceleration from the drag model
  (`d(v_drag)/dt + w x v_drag`), so they stay dissimilar from the primary and the
  selector doesn't pick the backup just because the primary is now right.

**In-flight drag calibration.** A wrong mcoef matters (2x off gave 6-9° errors), so
the fusion learns it. Over a 2 s window the gyro alone keeps the attitude
accurate, so integrating the specific force with a gyro-only copy of the attitude
gives the true change in airspeed; the change in drag airspeed over the same
window is (true / assumed mcoef) times that. Four staggered windows; only windows
with a real speed change (> 3 m/s, i.e. pilot manoeuvres, not gusts) are used; the
lag of the low-pass is compensated; and when the coefficient changes, the observer
is shifted so the change doesn't kick the tilt. After landing,
`comms::sync_learned_params()` writes the learned value to `EKF_DRAG_MCOEF`, which
the saved settings (commit 6) keep for the next boot.

**Online gyro bias.** Every correction the primary applies (accelerometer, mag,
drag or GPS) is measured as the difference between the filter output and a
gyro-only propagation, rotated into the body frame, and 0.1x of it goes into the
bias, like the integral term of a Mahony filter. The bias is clamped to 0.1 rad/s,
reset on IMU failover, and not learned during fast rotation, during the
drag-observer settle time or while its innovation is large (a transient, not
drift). The rate controller gets the corrected rate; the backup estimator keeps
the raw gyro so a bad bias estimate can't take both estimators with it.

**New parameters** (saved): `EKF_DRAG_MCOEF` (1/s, default 0.2, learned),
`EKF_DRAG_BCOEF` (kg/m^2, default 100, 0 = off), `EKF_DRAG_AID`, `EKF_DRAG_CAL`,
`EKF_GBIAS_LEARN` (0/1). `VehicleState` gains `tilt_aiding` (0 accel, 1 drag,
2 GPS) and `gyro_bias`.

**Simulator.** `QuadModel` gets wind, quadratic body drag (`drag_cda`); `SimIMU`
gets a residual `gyro_bias` and adjustable `accel_noise`.

**Results** (`tests/test_sitl_drag_bias.cpp`, no GPS, ALT_HOLD; worst tilt error):

| Manoeuvre | accelerometer only | drag model |
|---|---|---|
| A. 15° bank held 4 s | 13.6° | 0.3° |
| B. 12° pitch + yaw turn, 6 s | 4.8° | 0.2° |
| E. 18° dash 4 s, then hard braking | 16.2° | 0.3° |

| Condition (drag model, worst over A/B/E) | Result |
|---|---|
| 5.4 m/s steady wind | 0.3° (hover 0.03°) |
| quadratic body drag in the sim | 0.4° |
| gusts 3 ± 1 m/s | 4.2° (accelerometer only: 13.2°) |
| white accel noise 1.5 m/s^2 rms (pessimistic vibration) | 1.0° (accelerometer only: 10.6°) |
| mcoef 2x too low / too high, first flight | 8.8° / 6.0° (never worse than accel only) |
| ... after one calibration flight (learned 0.210 / 0.200, true 0.208) | 0.3° / 0.7° |
| 5.4 m/s wind + bluff drag + mcoef 1.5x, after calibration | 1.3° |

Gyro bias (0.03, -0.025, 0.02 rad/s injected after the boot calibration): learned
to (0.029, -0.024, 0.021) in 25 s of hover without GPS; worst tilt error in the
following turn 0.2° (3.4° without learning), worst yaw error 0.9° (7.3°). With
GPS the end-of-turn tilt error drops from 2.1° to 0.2°. On the ground, disarmed,
it converges in 40 s.

`test_sitl_gps_attitude` still runs its "no GPS" baseline with the drag model off
(that test is about GPS aiding); with drag on, its no-GPS numbers drop from
13.6°/4.8° to the table above, and its "GPS lost after 2 s" case from 6.7° to 1.0°.

**Not covered / next.** Gusts are still the weak case (unmodelled airspeed
changes); the coefficient needs one manoeuvring flight to learn (or set
`EKF_DRAG_MCOEF` from a log). Rovers and boats don't get this (their sideways
force isn't drag); for them a "no sideways / vertical velocity" constraint would
fix the ~4° nose-up at hard launch seen in commit 7. On real hardware the
accelerometer noise and mcoef should be checked from a log of the first flights.


# Commit 9: survive a motor failure in flight (Amay's idea)

A multirotor now notices a dead motor (dead ESC/motor, lost propeller) in about
70 ms, re-allocates control to the motors that are left, and either keeps flying
(hexa, octa) or gives up yaw and lands (quad). Details: `docs/MOTOR_FAILURE.md`.

**Detection** (`control/motor_failure_detector.*`, any frame, no airframe model):
motor i's healthy mixer row says which way it tips the vehicle. When the motor
commands (delayed by the motor spin-up lag) push along that direction but the
body angular-accelerates the other way for 30 ms, motor i is not delivering.
Comparing with the *lagged* command is what keeps hard stick reversals from
looking like a failure. A slower rule catches a motor pinned near full while the
others sit far below it in steady flight, and when ESCs report RPM, "commanded
but not turning" for 50 ms is a third, conclusive rule.

**Re-allocation** (`ActuatorMatrixMixer::set_motor_failed()`): the remaining
motors' rows are re-solved as `E^T (E E^T)^-1 G` (E = their healthy rows, G =
the healthy frame's `R^T R`), so a unit demand still gives the healthy torque and
thrust and no gain needs re-tuning. Roll/pitch/yaw come from the 4-axis solve,
the collective from a roll/pitch/thrust-only solve so that hovering never depends
on yaw; if the 4-axis problem is singular (quad on 3) yaw is dropped. The
priority desaturation was generalised to uneven collective columns (on a healthy
frame it gives exactly the old outputs; the old mixer tests pass unchanged), and
yaw may now move the collective by at most 0.1, so a yaw demand the frame can't
meet doesn't climb or sink the vehicle.

**Reaction** (`UAVVehicle`): hexa/octa (`DEGRADED`) stay under pilot control with
a GCS warning to land; a quad (`NO_YAW`), not enough thrust left, or
`UNCONTROLLABLE` triggers failsafe LAND (new reason `FS_MOTOR`, committed). With
yaw abandoned the yaw loop is off and the land detector ignores the spin. A dead
motor is commanded to idle. STATUSTEXT tells the GCS (`Motor 3 failed (lost
thrust)` + what happens next, `Failsafe LAND: MOTOR`), through a small event
queue on `VehicleBase` the GCS link drains. Failures stay latched until the next
arm. Parameter `MOT_FAIL_DETECT` (0/1, saved) turns detection off.

**Simulator.** `QuadModel` takes any rotor layout from the mixer
(`configure_frame()`, used by the test rig and `SimWorld`, so `--frame 6` /
`UAV_ROTORS=6` really flies a hexa), has per-motor `motor_health[]` fault
injection, simulated ESC RPM, and yaw aero drag (a spinning quad settles at
~20 rad/s instead of spinning up without limit). `autopilot_sitl` gets
`--frame N`, `--fail-motor M@S` and `--esc-telemetry`.

**Results** (`tests/test_motor_failure.cpp`, ALT_HOLD hover at ~2.5 m):

| Frame, failure | detected | then | without detection |
|---|---|---|---|
| hexa, any of 6 motors | 72-76 ms | holds altitude ±0.15 m, tilt < 4°, yaw drifts ~0.5 rad/s, pilot flies and lands it (1.1 m/s) | crashes, 3.0 m/s, 23° |
| octa, any of 8 | 72-76 ms | tilt < 3°, keeps flying | flies, but uncorrected |
| quad, any of 4 | 64-68 ms | spins at ~20 rad/s, stays upright (max 32-36°), lands itself at 0.6-0.8 m/s, disarms | tumbles, 5.9 m/s, 69° |
| hexa with ESC telemetry | 52 ms (ESC rule) | as above | |

No false alarm in the air in 72 hard-flying runs (quad/hexa/octa, ALT_HOLD and
STABILIZE, full-stick bangs in all axes every 0.25-0.75 s, 30-40 s each); the
test keeps two of them. `tools/sitl_motor_failure_check.py --frame 6|4|8` checks
the same over MAVLink against the real-time SITL (all three pass).

**Limits / next.** The quad case is a controlled crash-landing, not hover: two
motors on one diagonal give only ~1.0x the weight. A dedicated spinning-quad
controller (Mueller & D'Andrea's "relaxed hover") could hold altitude. Detection
assumes the rotor plane is flat (no tilted motors) and is not done for ROV
thrusters. A lost propeller makes an ESC report HIGHER RPM; only the lost-thrust
rule catches that. Thresholds (`alpha_min` 5 rad/s²) were tuned on the simulated
frames; check them against logs of real flights.

## ROS 2 simulator, scenarios and datasets (testing without hardware)

There is no flight hardware yet, so testing moved into simulation. Full guide:
[ROS2_SIMULATOR.md](ROS2_SIMULATOR.md).

- **Simulator bridge in `autopilot_sitl`** (`sim/sim_bridge.*`, `--bridge PORT`):
  JSON telemetry (true state, firmware estimate, raw sensors, PWM, failsafe,
  active faults) and text commands with `at <t>` scheduling in simulated time:
  sensor faults (dropout, stuck, NaN, offsets, spoofing, interference, noise),
  motor health, wind, water current, mass, RC loss, sticks, arm, mode, vehicle.
  `--speedup` runs faster than real time and `--seed` makes runs repeatable.
- **External physics** (`--physics json`): the ArduPilot JSON SITL protocol,
  so the firmware flies Gazebo Harmonic through the ardupilot_gazebo plugin.
  `sim/external_body.hpp`, `sim/json_physics.hpp`.
- **Scenario engine and datasets** (`ros2/autopilot_sim`, works without ROS):
  15 YAML scenarios with PASS/FAIL checks; randomized repeat runs write labelled
  CSV + JSON for data augmentation.
- **ROS 2 Jazzy package**: odometry (truth and estimate), IMU, GPS, baro, mag,
  battery, PWM, TF, diagnostics, `/clock`, RViz config, rosbag recording, command
  topic, joystick input and an arm service. Launch files for the built-in physics
  and for Gazebo.
- **Firmware bugs the scenarios found, fixed** (`tests/test_sim_found_bugs.cpp`):
  a NaN IMU and a stale (dropped-out) IMU could each make the gyro consistency
  check mark the good IMU DEGRADED, so the failsafe cut the motors in flight;
  ALT_HOLD climbed away when the baro died; rover HEADING_HOLD ignored steering.
- **GPS glitch / spoofing rejection** (commit after the simulator): each GPS fix
  is checked against the IMU dead-reckoned velocity (1.5 m/s gate, grows with
  acceleration) and position (10 m). A jump the IMU didn't feel is rejected, not
  used for tilt aiding, counted (`VehicleState::gps_glitches`) and reported to
  the GCS. A spoofed 3 m/s + 36 m jump: tilt error 12° before, 0.4° after.
  Persistently inconsistent for 5 s: re-reference to GPS. Slow drag-off
  spoofing is caught by the next item.
- **GPS altitude backs up the baro**: the GPS-to-baro offset is learned in
  flight; on baro loss GPS altitude is the height reference (`alt_source` 1), so
  ALT_HOLD keeps holding (±0.8 m over 30 s in SITL). Scenario
  `quad_baro_failure` 10/10 randomized, was 3/10. Later: GPS vertical velocity
  is fused firmly and GPS altitude only slowly (20 s), so GPS height wander no
  longer makes ALT_HOLD overshoot: 200/200 randomized, worst error 1.2 m (was
  2.6 m and 1 run in 20 out of the 2-7 m band).
- Tests: `tests/test_gps_consistency.cpp`; scenarios `quad_gps_spoof` (no longer
  a known issue) and `quad_baro_failure` check both, and `quad_hover`,
  `quad_wind_gust`, `quad_motor_failure` check for false GPS alarms.
- **Slow GPS spoofing detection** (multirotors): a spoofer that drags the
  solution at 0.5-1 m/s² passes the per-fix gates but tilts the GPS-aided
  attitude. The rotor-drag model (no GPS in it) measures that tilt error
  (`VehicleState::drag_tilt_disagree_deg`); above 1.8° for 1 s with the drag
  model trusted, the GPS is ignored until landed (`gps_spoof_suspected`, GCS
  text "GPS vs drag tilt mismatch: GPS ignored (spoof?)"). Air-mass jumps
  (gusts) void the evidence for 3 s. 30/30 randomized slow spoofs caught in
  3.2-4.2 s; no false alarms in 300 randomized runs of all scenarios. Bridge
  command `gps_drag`, scenario `quad_gps_drag`, cases in
  `tests/test_gps_consistency.cpp`, `/diagnostics` shows it (checked live in
  ROS 2 Jazzy).
- **Simulator flow control**: the client reports `seen <t>`; at `--speedup 0`
  the SITL stays within 1 s of it, so busy machines no longer lose telemetry.
- **Teammate quickstart and demo**: `docs/TEAM_QUICKSTART.md`, `tools/sim_demo.sh`.

# Missions: waypoints, AUTO, RTL, LAND and failsafe RTL

Full guide: [MISSIONS.md](MISSIONS.md). The change is self-contained: the only
estimator change is a read-only getter (`AHRSInterface::get_origin()`).

- **Mission protocol** (`comms/gcs_mission.cpp`): upload, download, clear and set
  current with MISSION_ITEM_INT and the legacy float MISSION_ITEM, 128 items,
  retries and timeouts, every item validated before the old mission is replaced.
  QGC's Plan view uploads and downloads plans. Fence and rally answer 0 items.
- **Navigator** (`nav/`): one vehicle-agnostic sequencer for TAKEOFF, WAYPOINT
  (hold, acceptance radius, yaw), LOITER_UNLIM / LOITER_TIME, DELAY, DO_JUMP,
  DO_CHANGE_SPEED, RTL and LAND. Home is frozen at arming. Missions pause when
  you leave AUTO and resume on return.
- **Multicopter modes POS_HOLD, AUTO, RTL, LAND** (FLTMODE 3-6): a cascaded
  position → velocity → tilt controller with a braking curve, on top of the
  existing altitude loop. Lands and disarms by itself.
- **Rover / boat modes HOLD, AUTO, RTL** (FLTMODE 3-5): pursuit steering, slows
  in turns, brakes actively at the end.
- **Failsafe RTL** (`FS_RTL`, default on): RC loss and low battery fly home when
  the position is good, instead of landing where the vehicle is. Sensor and
  motor failures still land in place. Position loss in AUTO/RTL/LAND brakes on
  the rotor-drag airspeed and lands. AUTO, RTL and LAND need no RC.
- **QGC**: MISSION_CURRENT, MISSION_ITEM_REACHED, HOME_POSITION,
  NAV_CONTROLLER_OUTPUT, AVAILABLE_MODES / CURRENT_MODE (mode names in QGC
  4.4+). QGC has no AUTO button for generic autopilots: set FLTMODE = 4 and arm,
  or send MISSION_START.
- **Tests**: `tests/test_missions.cpp` (115 checks: validation, sequencing,
  protocol, missions in wind, POS_HOLD, failsafe RTL on/off, RC then GPS loss,
  rover square), `tools/sitl_mission_check.py` (pymavlink against the SITL), and
  ROS 2 scenarios `quad_mission`, `quad_rc_loss_rtl`, `rover_mission` with a new
  bridge `mission` command. The scenario runner now uses one process per SITL:
  with threads, a reader starved by the GIL dropped telemetry on long runs.
- Not done: saving the mission to flash, geofence, rally points, GUIDED mode.

---

# Priority tiers and gyro notch filters with a lag limit (Kapil's ideas)

Full write-up: [PRIORITY_AND_FILTERS.md](PRIORITY_AND_FILTERS.md).

- **Priority tiers** (`system/priority.hpp`): CRITICAL / HIGH / NORMAL / LOW
  for both scheduler tasks and pub/sub topics. The scheduler runs CRITICAL
  tasks first, and lower tiers only in the slack before the next CRITICAL
  deadline. Topics carry a deadline, and `TopicRegistry` counts misses per tier.
  Under load (GCS bursts, logging, 150 ms flash writes), the flight-loop gap
  drops from 152 ms to 4 ms and CRITICAL deadline misses drop from 16 to 0.
- **Gyro filter bank** (`control/gyro_filter.hpp`): a static notch,
  RPM-tracking harmonic notches (ESC telemetry or throttle) and a low-pass, with
  the chain's phase lag at the rate-loop crossover clamped to `GYRO_LAG_MAX`.
  It removes about 80 % of motor vibration from the motor outputs. A 3 Hz
  low-pass that crashes the quad unclamped flies normally with the clamp.
  `GYRO_*` parameters, all off by default.
- Simulator: gyro vibration from the motors (`vibration`, `max_rpm`),
  `param NAME VALUE`, filter and topic telemetry, a generic `value` check, and
  scenarios `quad_vibration_notch` and `quad_gyro_lag_clamp`.
- Tests: `test_gyro_filter` (44 checks) and `test_priority` (35 checks). ctest
  passes 23/23, and the 20 scenarios pass 20/20.

---

# Backup attitude estimator (Amay's idea)

Details, numbers and limits: [BACKUP_ESTIMATOR.md](BACKUP_ESTIMATOR.md).

- **Why:** a gyro offset of 9-17 °/s on one of two IMUs (under the IMU consistency
  limit) crashed 18 of 20 simulated hovers, and a 46 °/s offset crashed all 20: the
  consistency check marked both IMUs DEGRADED, "no healthy IMU" made the attitude
  invalid and the motors stopped. The old backup (complementary filter) used the
  same IMU, so it went wrong together with the primary.
- **Backup** (`fusion/backup_ekf.*`): 6-state error-state Kalman filter (attitude +
  own gyro bias), on the second IMU, with its own GPS-differenced acceleration and
  a heading-only compass update. Shares nothing with the primary.
- **Selector** (`SensorFusion::select_estimator`): a specific-force referee (GPS
  acceleration + gravity vs. the accelerometer) for the attitude, and a magnetometer
  rate referee for each estimator's gyro. The backup takes over on a bad rate, on a
  tilt disagreement > 8° that the referee blames on the primary, or on NaN; the
  rate loop then uses the backup's IMU too. The primary returns after 10 s of
  agreement. GCS STATUSTEXT on each switch.
- **Sensor manager:** DEGRADED IMUs (disagreeing with another IMU) still count as
  working for the failsafe and the estimator (`has_working_imu()`); arming still
  needs a HEALTHY one.
- **Tests:** `tests/test_backup_estimator.cpp` (48 checks), scenarios
  `quad_gyro_drift`, `quad_gyro_drift_no_gps`, `quad_imu_gyro_offset`
  (20/20 randomized each). No switches in 270 randomized runs of the scenarios that
  were already there.

---

# Two compasses: cross-checks, failover, in-flight recalibration (Suhas's idea)

Suhas's proposal. Full guide: [COMPASS.md](COMPASS.md).

- **`fusion/compass_monitor.*`** (new, run by the estimator before it fuses the
  compass): every sample of every compass is checked against the Earth field
  learned on the ground (strength, dip), a gyro-held heading, and the other
  compass. A failing sample is not fused; a compass that keeps failing is
  DEGRADED in SensorManager, which fails over to the other one. It comes back
  after 3 s of clean samples.
- **In-flight offset learning** for a compass that was left out: a 6-state Kalman
  filter (`m = Rᵀ B + o`) separates an offset that turns with the vehicle from a
  ground-fixed anomaly. With two compasses, the difference to the good one gives
  the offset at once; with one, a yaw turn does. The learned offset goes into the
  driver calibration and, after disarming, into `COMPASS_OFS_*` /
  `COMPASS2_OFS_*` (saved). `COMPASS_LEARN` turns learning off.
- Pre-arm check "Compass inconsistent"; STATUSTEXT on compass inconsistent /
  consistent again / offsets relearned.
- Simulator: two compasses by default (`--compasses 1` for one), both through the
  driver calibration; `mag2_interference`, `mag_anomaly`, `fault mag2`; per-compass
  telemetry and a `compass` scenario check. Four scenarios:
  `quad_compass_interference` (now with heading, failover and relearn checks),
  `quad_compass_single`, `quad_compass_anomaly`, `rover_compass_interference`.
- Before / after, 20 randomized runs: quad heading error median 39° → 0.5°;
  rover mission with a disturbed compass finished 1/20 → 20/20.
- Tests: `tests/test_compass_monitor.cpp` (48 checks: unit + closed-loop SITL
  with the saved parameters and the pre-arm check).

---

# In-flight adaptive PID tuning (Amay's idea)

Full guide: [ADAPTIVE_TUNING.md](ADAPTIVE_TUNING.md). Off by default
(`ATUNE_ENABLE = 1` turns it on).

- **`control/gain_adapter.hpp/.cpp`**: one control axis. Identifies the control
  effectiveness `b` (body acceleration per unit demand) online from band-passed
  demand vs rate, only from well-excited, well-fitting data; scales the saved PID
  gains so the loop keeps its target bandwidth, slewed and bounded; detects
  oscillation (large high-passed rate that keeps reversing).
- **Multicopter** (`UAVVehicle`): roll / pitch / yaw rate loops and the climb-rate
  loop (scaled with the learned hover throttle). `PID::set_gain_scale` applies the
  result at run time, so the saved gains (`MC_*` parameters) never change. Every
  flight starts on the saved gains; fallback to them on a motor failure or when
  raised gains oscillate; a hot saved tune that oscillates is cut to 60 %. No
  learning on the ground, in MANUAL, in a failsafe or with a saturated mixer. Yaw
  can only come down.
- **Parameters**: `ATUNE_ENABLE`, `ATUNE_RP_BW`, `ATUNE_Y_BW`, `ATUNE_Z_BW`,
  `ATUNE_MIN`, `ATUNE_MAX`, `ATUNE_SAVE` (after landing: store the learned gains).
- **Simulator**: `latency` and `inertia_scale` airframe knobs, `param` command,
  `tune` telemetry, `tune` / `max_rate_below` checks, scenarios `quad_tune_hot`,
  `quad_tune_soft`, `quad_tune_payload`, `hexa_tune_motor_failure`.
- **Tests**: `tests/test_adaptive_tuning.cpp` (141 checks). Gains 3x too hot with
  16 ms latency: rings at 29 deg/s and climbs away without tuning; scale 0.34 and
  quiet with it. Gains 0.3x: raised 3.3x. Payload with inertia x1.6: raised 1.6x.
- Found: a hexa motor failure exactly as the pilot releases a yaw manoeuvre trips
  up the motor-failure detector (wrong motor 4/24, 8 hard touchdowns, tuning off).

---

# Predictive failsafe (Arv's idea)

Full write-up: [PREDICTIVE_FAILSAFE.md](PREDICTIVE_FAILSAFE.md).

- **Energy to get home** (`control/predictive_failsafe.*`, reason `energy`): each
  loop it compares the energy the RTL from here would need (average current x the
  navigator's climb + cruise + descent time) with what is left above
  `FS_PRED_RESERVE` of `BATT_CAPACITY`, and turns home when it is only just enough
  (`FS_PRED_MARGIN`). Without a capacity it uses a load-compensated voltage trend
  to predict reaching `FS_BATT_LOW_V`.
- **GPS trend** (reason `gps_trend`): satellites and HDOP falling over 20 s means
  the fix will be gone before the vehicle could be home, so it returns while the
  position is still good.
- Both are committed like the battery failsafe; a multicopter flies home (FS_RTL),
  others land or stop. New parameters `BATT_CAPACITY`, `FS_PREDICT`,
  `FS_PRED_RESERVE`, `FS_PRED_MARGIN`; GCS messages; telemetry `predict` block.
- Simulator: `gps_degrade`, `gps_quality` and `param` bridge commands, simulated
  GPS now reports HDOP, scenarios `quad_energy_rtl`, `quad_battery_trend`,
  `quad_gps_fade` (each fails with `FS_PREDICT 0`), new checks `value` and
  `no_failsafe_reason`. The bridge's `vehicle` command now re-applies parameters
  after a switch, as the GCS link already did.
- Tests: `tests/test_predictive_failsafe.cpp` (time model, energy, voltage trend
  with load steps, GPS trend incl. no false alarm on a steady or mediocre fix, and
  two closed-loop SITL flights).

---

# Vision safe landing (Arv's idea)

Full description: [VISION_LANDING.md](VISION_LANDING.md).

- **Firmware**: every multicopter landing (LAND, mission LAND, RTL, failsafe)
  goes to a flat, clear spot sent by a companion computer (MAVLink
  LANDING_TARGET, local / offset / body frames or camera angles), once the
  vehicle is over the planned point. Guarded: spots older than 1.5 s, sent
  before arrival, or more than `VLAND_MAX_M` from the plan are ignored; the spot
  freezes below 1.5 m; at most `VLAND_WAIT` s of hovering for a first spot, then
  it lands as planned. No companion: unchanged. New `comms/companion_link.*`
  (TELEM2: pose out, LANDING_TARGET in), `nav/landing_target.*`, params `VLAND_*`.
- **Companion (simulated)**: `ros2/autopilot_sim/autopilot_sim/safe_landing.py`:
  downward depth camera ray-cast against obstacles, height map in the flight
  controller's frame, nearest spot with 1.25 m of seen, flat ground around it.
- **Simulator**: `obstacle` bridge command (the quad lands on top of obstacles),
  `--companion PORT`, `max_ahead`, scenario `world:` / `companion:` keys, checks
  `landed_clear`, `vision_landing`, `no_collisions`; four scenarios.
- **Tests**: `test_vision_landing` (492 checks), `test/test_safe_landing.py`,
  scenarios 22/22, the four landing scenarios 120/120 randomized.

---

# Build only what a board needs (compile-time drivers and vehicle types)

Full guide: [BUILD_CONFIG.md](BUILD_CONFIG.md). The team-proposed ArduPilot gap
"compile only needed drivers", extended to vehicle types.

- **Board files** (`boards/*.cmake`, `-DAP_BOARD=<name>`): each lists the vehicle
  types and drivers that board needs, its core flags and its flash/RAM size.
  Five boards: `f405_all`, `f405_multicopter`, `f401_quad`, `f411_rover`,
  `g474_rov`. No board means everything, so SITL and the tests are unchanged.
- **Options** `ENABLE_VEHICLE_UAV/UGV/USV/ROV` (new), and the existing
  `ENABLE_DRIVER_*` / `ENABLE_CAN_DRONECAN`, override single modules. Modules
  that are off are not compiled. Before, `ENABLE_CAN_DRONECAN=OFF` did not link,
  and the vehicle types could not be left out at all.
- **Generated config header** + `if constexpr` in shared code: switched-off code
  is still type-checked in every build but never linked. A build refuses (at
  runtime) to switch to a vehicle type it does not contain, and only registers
  the parameters of the vehicles it contains.
- **STM32 firmware target** `autopilot_fw` (`system/main_stm32.cpp`, toolchain
  file `cmake/arm-none-eabi.cmake`): prints flash/RAM use after linking and fails
  if the image is too big for the board. `tools/firmware_sizes.py` prints the
  size table and what each module costs.
- **Sizes** (Cortex-M4F, -Os): everything 142.9 KB before → 128.9 KB now;
  multicopter board 122.7 KB, small F401 quad 110.3 KB, ROV board 102.0 KB,
  rover/boat board 91.8 KB.
- **NMEA GPS without strtod**: the driver's number parsing pulled in 14 KB of C
  library float parsing; it now has its own decimal parser (tested in
  `test_drivers`).
- **Demo fix**: `autopilot_app` tried to switch vehicle type while armed, which
  is refused, so its "rover" and "ROV" sections really ran the quad. It now
  disarms first.
- **Tests**: `tests/test_build_config.cpp` runs in every configuration. Each test
  declares the modules it needs (`ap_add_test(... REQUIRES ...)`), so `ctest`
  passes in reduced builds too. Checked: the default build (22/22), the f405
  multicopter, f411 rover, g474 ROV, boat-only, no-DroneCAN and a minimal
  multicopter configuration on the desktop, plus all five boards for STM32.

---

# Putting the December features together

The eight pieces above (baro fix, priority tiers and gyro notch, backup
estimator, compasses, adaptive tuning, predictive failsafe, vision landing,
build options) were written side by side on the same starting point. Stacked
into one history, each still passed on its own, but flying them together found
five bugs where one feature broke another:

| Found | Why | Fix |
|---|---|---|
| A gyro fault on the main IMU (0.8 rad/s, both IMUs DEGRADED) tipped the quad to 29° before the backup took over (14° before). | The compass monitor checks each compass against the flown attitude. A bad gyro makes that attitude wrong, so within 0.5 s both good compasses were set aside, and with them went the magnetometer rate referee that catches exactly this fault. | The referee takes the compass whenever its sensor works, whatever the monitor says (it only uses field changes over a short window, compared alike for both estimators). It also restarts its window when the compass fails over or an offset is relearned, so the step isn't blamed on a gyro. |
| `quad_gps_fade` landed 2.8 m from home, and the motor-failure detector fired on the ground. | As the GPS faded (HDOP 5.6, noise 7x), the backup estimator and the referee used GPS velocity differences that were mostly noise. The backup drifted 9°, the referee blamed the (good) primary and switched; the compasses then looked wrong against the bad attitude and the heading wandered 40°. | GPS acceleration for the backup and the referee is only used with HDOP ≤ 2 and 6+ satellites (a receiver that doesn't report them, like DroneCAN Fix2, still counts). Above that both run as they do without GPS. 20/20 randomized now, median 0.4 m from home. |
| With motor vibration and the RPM notch on, adaptive tuning cut the roll and pitch gains to 60 % ("oscillating"). | The tuner watched the raw gyro, before the notch, and took the vibration for the loop ringing. | The tuner watches the same notch-filtered rates as the rate loop, and its oscillation detector is band-limited to 4-30 Hz. |
| With vibration and stick doublets, 1-2 runs in 40 declared a healthy motor dead and landed. | The motor-failure detector differentiated the raw gyro: vibration became angular acceleration. | It uses the filtered rates too (the same as before when the filters are off). 0 in 40 now. |
| The STM32 firmware didn't compile with the backup estimator. | Its covariance was called `_P`, which newlib's `<ctype.h>` defines as a macro. | Renamed. |

Build options: the new UAV-only code (gyro filters, gain adapter) is compiled
only with `ENABLE_VEHICLE_UAV`, its parameters and simulator telemetry are under
`if constexpr (cfg::VEHICLE_UAV)`, and every new test declares what it needs, so
the rover and ROV boards build and pass their tests. The compass monitor, backup
estimator, predictive failsafe and vision landing are shared by every vehicle and
stay in every image.

Three scenarios fly the features together: `quad_combo_gyro_drift_compass`,
`quad_combo_energy_rtl_car_at_home` and `quad_combo_tune_vibration`.
