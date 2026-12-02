# Modular Plug-and-Play Autopilot Flight Stack

A high-reliability, modular autopilot designed from scratch for **UAVs (Multirotors)**, **UGVs (Ground Vehicles)**, and **ROVs (Underwater Submarines)** running on the **STM32** processor family.

> **`darsh` branch:** bug fixes, failsafe and a closed-loop SITL flight test on top of `AK`.
> See [docs/DARSH_BRANCH_CHANGES.md](docs/DARSH_BRANCH_CHANGES.md).

---

## Key Features

1. **CAN Bus (DroneCAN) & Swappable Sensors**:
   - Replaces noisy, lockup-prone I2C with **DroneCAN (CAN 2.0B differential signaling)** as the primary external sensor bus, eliminating I2C bus lockup vulnerabilities.
   - Dynamic auto-discovery detects connected CAN sensor nodes (`RawIMU`, `StaticPressure`, `MagneticFieldStrength`, `Fix2`) and I2C/SPI sensors on boot or during runtime.
   - Continuous health monitoring detects sensor failures and supports **live field hot-swapping** without rebooting the flight controller.

2. **Zero-Allocation Pub/Sub Middleware**:
   - High-throughput, lock-free `Topic<T>` message broker inspired by PX4 uORB.
   - Decouples sensor estimators from flight controllers, allowing a **single firmware binary** to switch dynamically between UAV, UGV, and ROV vehicle profiles at runtime without reflashing.

3. **Modular Driver Compilation**:
   - One board file (`-DAP_BOARD=f411_rover`) or single options (`ENABLE_VEHICLE_ROV`, `ENABLE_DRIVER_BMP280`, `ENABLE_CAN_DRONECAN`, ...) pick the vehicle types and drivers that are compiled in; the rest is not built at all. A rover/boat STM32 image is 92 KB instead of 143 KB, and the build fails if an image does not fit its board. See [docs/BUILD_CONFIG.md](docs/BUILD_CONFIG.md).

4. **Universal Sensor Fusion Engine**:
   - The exact same state estimation pipeline runs across all vehicles.
   - 6-DOF / 9-DOF Quaternion **Madgwick Filter** provides fast, drift-compensated attitude (Roll, Pitch, Yaw).
   - 3rd-order **Baro-Inertial Complementary Filter** computes lag-free vertical velocity ($v_z$) and altitude ($z$).
   - Outputs a unified `VehicleState` struct (quaternion, Euler angles, body angular rates, NED accelerations, NED velocities, and positions).

5. **Multi-Vehicle Abstraction & Generalized Actuator Matrix Mixer**:
   - **ActuatorMatrixMixer (2 to 16 Channels)**: Dynamic control allocation matrix ($u = B \cdot \tau$) replacing hardcoded mixers. Features dynamic desaturation and scaling to preserve attitude authority without clipping.
   - **Interface Option for Thruster Selection**: Select thruster/motor count dynamically at runtime:
     - **ROV Submarine / AUV**: Supports 3 thrusters (simple budget 2-horiz/1-vert), 4 thrusters (basic 2-horiz/2-vert), 6 thrusters (standard vectored BlueROV2 6-DOF), 8 thrusters (decoupled 6-DOF BlueROV2 Heavy & RoboSub AUV with independent pitch and roll moments), and custom configurations up to 16 thrusters.
     - **UAV Multicopter**: Scales dynamically from Tricopters (3), Quad-X (4), Hexa-X (6), Octa-X (8), up to 16-rotor heavy-lift platforms.
     - **DroneCAN ESC Integration**: Generates native `uavcan.equipment.esc.RawCommand` (DSDL 1030) packets for direct CAN bus motor control alongside standard 16-channel PWM.
   - **UGV (Ground Rover)**: Heading hold and speed hold controllers with selectable Ackermann steering or Skid-Steer differential mixing.

6. **STM32 Hardware Abstraction Layer (HAL)**:
   - Targets the standard class of high-performance 32-bit ARM Cortex-M processors (STM32F405, STM32F745/765, STM32H743/753).
   - Hardware PWM output driver with configurable timer mapping (`TIM1`, `TIM4`, `TIM3`, `TIM8`) delivering standard 50 Hz to 400 Hz microsecond pulses (1000–2000 µs).
   - Dual-target design: runs natively on STM32 hardware and includes a POSIX emulation HAL for 100% test coverage and software-in-the-loop (SIL) testing on Linux host machines.

---

## Directory Structure

```
Autopilot_eclub/
├── CMakeLists.txt              # Unified build system (Host simulation + STM32)
├── README.md                   # Project overview & quickstart
├── docs/                       # Technical specifications
│   ├── ARCHITECTURE.md         # System architecture & dataflow diagrams
│   ├── SENSOR_PLUG_AND_PLAY.md # PnP sensor pinouts, DroneCAN, & hot-swap
│   ├── HARDWARE_STM32_HAL.md   # STM32 class pinouts, timers, & cross-compile
│   ├── MAVLINK_QGC.md          # MAVLink 2 link, QGroundControl SITL, parameters
│   ├── ROS2_SIMULATOR.md       # Test without hardware: scenarios, datasets, ROS 2, Gazebo
│   ├── TEAM_QUICKSTART.md      # Run the simulator yourself in 30 minutes
│   └── ACTUATOR_MATRIX_MIXING.md # 2-16 channel matrix mixer & geometry presets
├── hal/                        # Hardware Abstraction Layer
│   ├── hal.hpp                 # Bus, Timer, PWM, & Peripheral interfaces
│   ├── posix/                  # Linux/POSIX host simulation & mock hardware
│   └── stm32/                  # STM32 hardware timers, PWM channels, bxCAN, I2C
├── comms/                      # MAVLink 2 ground-station link + parameter store
├── drivers/                    # Modular Plug-and-Play Sensor Drivers
│   ├── can/                    # DroneCAN node dispatcher, parser, and CAN drivers
│   ├── sensor_interface.hpp    # IMU, Barometer, Magnetometer, GPS interfaces
│   ├── sensor_manager.hpp/cpp  # Dynamic discovery, failover, & health supervisor
│   ├── imu/                    # MPU6050 and ICM-20689 drivers
│   ├── baro/                   # BMP280 / BME280 barometer driver
│   ├── mag/                    # QMC5883L 3-axis digital compass driver
│   └── gps/                    # NMEA GPS serial stream driver
├── fusion/                     # Universal Vehicle-Agnostic Sensor Fusion
│   ├── ahrs_interface.hpp/cpp  # Unified AHRS state estimator
│   ├── madgwick.hpp/cpp        # 6-DOF / 9-DOF Quaternion Madgwick filter
│   ├── complementary.hpp/cpp   # 3rd-order baro-inertial altitude/climb filter
│   └── state_types.hpp         # VehicleState definition
├── math/                       # Embedded 3D math & controllers
│   ├── vector3.hpp             # Vector3f
│   ├── quaternion.hpp          # Quaternion math & Euler conversions
│   ├── matrix3x3.hpp           # Matrix3f
│   ├── low_pass_filter.hpp     # 1st-order Butterworth low-pass filter
│   └── pid.hpp                 # Anti-windup, filtered derivative PID
├── control/                    # Control & Actuator Interfaces
│   ├── arming_handler.hpp/cpp  # Pre-arm validators & safety interlock
│   └── vehicle_mixer.hpp       # Actuator PWM mapper
├── vehicles/                   # Vehicle-Specific Dynamic Models
│   ├── vehicle_base.hpp/cpp    # Base vehicle class
│   ├── uav/                    # Quad-X Multicopter & altitude hold
│   ├── ugv/                    # Ground Rover (Ackermann / Skid-Steer)
│   └── rov/                    # ArduSub-inspired 6-DOF Submarine
├── system/                     # Real-Time Scheduling & Telemetry
│   ├── pubsub.hpp              # Zero-allocation Pub/Sub messaging middleware
│   ├── scheduler.hpp/cpp       # AP_Scheduler-style multi-rate cyclic executor
│   ├── telemetry.hpp/cpp       # Plain-text serial status lines (debug console)
│   └── main.cpp                # Main system entrypoint & flight loop
└── tests/                      # Automated Test Suite
    ├── test_pnp_sensors.cpp    # PnP discovery, fault injection, & hot-swap
    ├── test_sensor_fusion.cpp  # Level & 30-deg tilt convergence & climb
    ├── test_vehicle_controls.cpp # UAV, UGV, & ROV PWM actuator validation
    ├── test_pubsub.cpp         # Zero-allocation Pub/Sub verification
    └── test_dronecan.cpp       # DroneCAN protocol, sensors, & node dispatcher
```

---

## Quickstart: Building and Running

### 1. Build the Project
```bash
cd Autopilot_eclub
mkdir -p build && cd build
cmake ..
make -j$(nproc)
```

### 2. Run the Automated Test Suite
```bash
ctest --output-on-failure
```
All five automated test suites will execute:
- `test_pnp_sensors`: Validates auto-discovery of I2C/SPI sensors and dynamic recovery when a sensor is hot-plugged.
- `test_sensor_fusion`: Validates that the universal Madgwick & baro-inertial filters converge to level orientation, track roll tilt up to 30°, and estimate altitude accurately.
- `test_vehicle_controls`: Validates that UAV (Quad-X), UGV (Rover), and ROV (ArduSub 6-DOF) compute correct PWM outputs across all actuator channels while using the same state estimator.
- `test_pubsub`: Validates the lock-free, zero-allocation Publish/Subscribe message broker and dynamic vehicle profile routing.
- `test_dronecan`: Validates the 29-bit DroneCAN protocol, float16 conversions, dynamic node status discovery, and high-reliability CAN sensor reception.

### 3. Run the Flight Loop Simulation
```bash
# Run UAV Multicopter
./autopilot_app uav

# Run UGV Ground Rover
./autopilot_app ugv

# Run ROV Underwater Submarine
./autopilot_app rov
```

### 4. Fly the SITL quad from QGroundControl (MAVLink 2 over UDP)
```bash
./autopilot_sitl            # then open QGroundControl: the vehicle connects on UDP 14550
```
Enable QGC's virtual joystick (or plug in a gamepad), arm, and fly. Parameters,
flight modes, arm/disarm, failsafe messages and PWM outputs all show in QGC.
See [docs/MAVLINK_QGC.md](docs/MAVLINK_QGC.md).

The same binary simulates a rover, a boat and a sub as well:
`./autopilot_sitl --vehicle rover` (or `boat`, `sub`), or switch while it runs by
setting the `VEHICLE_TYPE` parameter in QGC (0 quad, 1 rover, 2 sub, 3 boat).

Waypoint missions: plan and upload them in QGC's Plan view, set `FLTMODE` to 4
(AUTO) and arm. Quads, rovers and boats fly takeoff, waypoints, RTL and land, and
RC loss or a low battery returns home. See [docs/MISSIONS.md](docs/MISSIONS.md).

Compasses: two are cross-checked against each other, the Earth field and the gyro;
a disturbed one is dropped at once, the other takes over, and its new offset is
learned in flight and saved to `COMPASS_OFS_*`. See [docs/COMPASS.md](docs/COMPASS.md).

In-flight adaptive tuning: set `ATUNE_ENABLE` to 1 and the rate and climb loops
adjust their gains in flight (bounded, back to the saved gains on any trouble) for
a payload, other props or a bad tune; `ATUNE_SAVE` keeps the result. See
[docs/ADAPTIVE_TUNING.md](docs/ADAPTIVE_TUNING.md).

Vision safe landing: a companion computer with a downward depth camera picks a
flat spot clear of obstacles and sends it (MAVLink LANDING_TARGET); every landing
(LAND, mission, RTL, failsafe) goes there instead of onto a car or a rock. The
companion is simulated in `ros2/autopilot_sim`. See [docs/VISION_LANDING.md](docs/VISION_LANDING.md).

### 5. Test without hardware: scenarios, datasets, ROS 2 and Gazebo
```bash
pip install pyyaml
cd ros2/autopilot_sim && python3 -m autopilot_sim.run_scenarios            # 20 scripted tests, ~6 s
python3 -m autopilot_sim.run_scenarios --runs 50 --jobs 4 --out ~/datasets  # randomized flight data
```
Sensor failures, motor failure, GPS loss/spoofing, RC loss, wind, missions, rover,
boat and ROV scenarios run against the real flight code with PASS/FAIL checks. The ROS 2
package (`ros2/autopilot_sim`) publishes everything as ROS topics, shows it in
RViz, records rosbags and can fly the firmware in Gazebo Harmonic. Windows setup
(WSL2) is included. See [docs/ROS2_SIMULATOR.md](docs/ROS2_SIMULATOR.md).
New to it? [docs/TEAM_QUICKSTART.md](docs/TEAM_QUICKSTART.md) gets you running, and
`tools/sim_demo.sh` builds, tests and flies a demo in one command.
