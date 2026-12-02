# Build only what a board needs

ArduPilot builds a separate firmware for each vehicle, and its images carry
drivers for many sensors a given board will never have. Here the same source
tree builds:

- **everything** (the default): all four vehicle types switchable at runtime
  and every driver. This is what SITL, the simulator scenarios and the tests use;
- **one board's firmware**: only the vehicle types and sensor drivers listed in
  that board's file. Everything else is **not compiled at all**, so it costs no
  flash and no RAM.

A firmware built for a rover still switches between rover and boat at runtime
(both are in it), but it refuses to become a multicopter, because that code is
not in the image.

## Quick use

```bash
# Desktop / SITL / tests: everything, as before
cmake -S . -B build && cmake --build build -j && ctest --test-dir build

# STM32 image for one board (needs the GNU Arm toolchain, see below)
cmake -S . -B build-f411 -DCMAKE_TOOLCHAIN_FILE=cmake/arm-none-eabi.cmake \
      -DSTM32_TARGET=ON -DAP_BOARD=f411_rover -DCMAKE_BUILD_TYPE=MinSizeRel
cmake --build build-f411
#  -- autopilot_fw [f411_rover]: flash 94009 B (91.8 KB) of 512 KB (17%), static RAM 18556 B (18.1 KB) of 128 KB (14%)
```

The STM32 build produces `autopilot_fw.elf` (and a `.map` file next to it). After
the link it prints how much flash and RAM the image uses, and **the build fails
if the image does not fit the board's flash or RAM**.

You can also build a board's configuration on the desktop, to run its tests and
SITL:

```bash
cmake -S . -B build-rover -DAP_BOARD=f411_rover && cmake --build build-rover -j
ctest --test-dir build-rover                      # only the tests this config can run
./build-rover/autopilot_sitl --vehicle boat       # works
./build-rover/autopilot_sitl --vehicle quad       # "not compiled into this build"
```

## Boards

A board file is a few lines in `boards/<name>.cmake`:

```cmake
set(AP_BOARD_DESCRIPTION "STM32F411 rover / boat (512 KB flash, 128 KB RAM)")
set(AP_BOARD_MCU_FLAGS "-mcpu=cortex-m4 -mthumb -mfpu=fpv4-sp-d16 -mfloat-abi=hard")
set(AP_BOARD_FLASH_KB 512)      # the build fails if the image is bigger
set(AP_BOARD_RAM_KB 128)
set(AP_BOARD_VEHICLES UGV USV)  # UAV UGV USV ROV
set(AP_BOARD_DRIVERS MPU6050 QMC5883L NMEA_GPS)   # MPU6050 ICM20689 BMP280 QMC5883L NMEA_GPS DRONECAN
```

| Board | Chip | Vehicles | Drivers | Flash | Static RAM |
|---|---|---|---|---:|---:|
| `f405_all` | F405, 1 MB / 128 KB | all four | all | 165.1 KB | 19.7 KB |
| `f405_multicopter` | F405, 1 MB / 128 KB | multicopter | all | 158.6 KB | 19.7 KB |
| `f401_quad` | F401CC, 256 KB / 64 KB | multicopter | MPU6050, BMP280, QMC5883L, GPS | 146.2 KB | 19.7 KB |
| `g474_rov` | G474, 512 KB / 128 KB | ROV | ICM-20689, DroneCAN | 125.1 KB | 19.7 KB |
| `f411_rover` | F411, 512 KB / 128 KB | rover + boat | MPU6050, QMC5883L, GPS | 115.4 KB | 19.7 KB |

Measured with arm-none-eabi-gcc 13.2, `-Os` (MinSizeRel), newlib-nano,
`--gc-sections`, no exceptions. "Static RAM" is `.data` + `.bss`; the heap used at
start-up (the vehicle object, sensor lists) comes on top. The image includes
our code, the C/C++ runtime and the stub STM32 HAL, but not ST's startup file and
HAL library, which add a few KB on a real board.

Before this change there was no firmware target, and the only way to build was
with everything in: **142.9 KB** (same entry point, old GPS driver); the rover
board came to 91.8 KB. The sizes above include the December features: the compass
monitor, backup estimator, predictive failsafe and vision landing are in every
image (about 14 KB), the gyro filters and adaptive tuning only with the
multicopter (about 6 KB). Every board still fits with room to spare.

### What each module costs

`python3 tools/firmware_sizes.py --modules` builds every board, then the full
build minus one module at a time:

| Module | Flash |
|---|---:|
| Multicopter (UAV controller, motor-failure detection, gyro filters, adaptive tuning, their parameters) | 27.0 KB |
| DroneCAN (node, sensors, ESC output) | 10.6 KB |
| Rover + boat (shared UGV controller) | 3.3 KB |
| ROV | 3.1 KB |
| NMEA GPS | 2.6 KB |
| BMP280 | 2.3 KB |
| MPU6050 | 1.8 KB |
| ICM-20689 | 1.8 KB |
| QMC5883L | 0.9 KB |

The rest, about 88 KB, is shared by every vehicle: sensor manager, estimator,
mixer, failsafe, navigator and missions, MAVLink with signing, parameters and
saved settings, and the C/C++ runtime.

The NMEA GPS driver used to cost 17 KB: `strtod` pulled in the C library's whole
float parser (exponents, hex floats, locales). It now parses the plain decimals
NMEA uses itself (`NMEAGPS::parse_decimal`), which saves 14 KB on every board
with a GPS.

## Turning single modules on or off

Every module is a CMake option. The board sets the defaults and `-D` overrides
them:

```bash
cmake -S . -B build-f405 ... -DAP_BOARD=f405_multicopter -DENABLE_CAN_DRONECAN=OFF
```

| Option | Module |
|---|---|
| `ENABLE_VEHICLE_UAV` | multicopter (`vehicles/uav`, `control/motor_failure_detector`) |
| `ENABLE_VEHICLE_UGV` | rover (`vehicles/ugv`) |
| `ENABLE_VEHICLE_USV` | boat (also compiles `vehicles/ugv`, the boat uses the rover controller) |
| `ENABLE_VEHICLE_ROV` | ROV / sub (`vehicles/rov`) |
| `ENABLE_DRIVER_MPU6050`, `_ICM20689`, `_BMP280`, `_QMC5883L`, `_NMEA_GPS` | I2C / UART sensor drivers |
| `ENABLE_CAN_DRONECAN` | DroneCAN node, CAN sensors and ESC output |

- With no `AP_BOARD`, everything is on.
- On the first configure, a `-D` option wins over the board. If you change
  `AP_BOARD` in an existing build directory, every option is reset to the new
  board's defaults, and the MCU flags stay as they were. Use one build directory
  per board.
- The configuration is checked: at least one vehicle type and one IMU source
  (MPU6050, ICM-20689 or DroneCAN) must be on, or CMake stops with an error.
- Configure prints what is compiled in, and which tests are left out because
  they need a module this configuration does not have.

## How it works in the code

CMake writes the choices to `<build>/generated/autopilot_build_config.h`.
`system/build_config.hpp` turns them into `constexpr bool` flags
(`cfg::VEHICLE_UAV`, `cfg::DRONECAN`, ...), and only the enabled modules'
`.cpp` files are added to the build.

Code shared by all vehicles that touches one vehicle type checks the flag with
`if constexpr`:

```cpp
if constexpr (cfg::VEHICLE_UAV) {
    if (auto* uav = dynamic_cast<vehicles::UAVVehicle*>(vm.get_active_vehicle())) rotors = uav->get_rotor_count();
}
```

The headers are always there, so this code is still compiled and type-checked in
every configuration. In C++17, a discarded `if constexpr` branch does not need the
functions it calls to exist at link time, so the multicopter's `.cpp` can be left
out without `#ifdef` blocks and without link errors, even in a `-O0` debug build.
The sensor manager keeps its `#if ENABLE_DRIVER_*` blocks around driver probing
as before.

Runtime behaviour in a reduced build:

- `VehicleManager` boots as the requested type if it is compiled in, otherwise
  as the first compiled-in type (multicopter, then rover, boat, ROV):
  `vehicles::default_vehicle_type()`.
- `switch_vehicle()` and the `VEHICLE_TYPE` parameter refuse a type that is not
  compiled in. The reason is "not compiled into this firmware", and the current
  vehicle keeps running.
- Parameters that belong to one vehicle type (`MC_*`, `WPNAV_*`, `UAV_ROTORS`,
  `MOT_FAIL_DETECT`, `FS_RTL`, `ROV_THRUSTERS`) only exist when that vehicle is
  in the build, so QGroundControl does not show settings that do nothing.
- A sensor on the bus whose driver is not compiled in is ignored.
- Without DroneCAN, the DroneCAN ESC output functions return `false`.

`tests/test_build_config.cpp` checks all of this, and it runs in every
configuration.

## Adding a driver or a vehicle type

1. Add its name to `AP_ALL_DRIVERS` or `AP_ALL_VEHICLES` in
   `cmake/build_config.cmake`. That creates the `ENABLE_*` option.
2. Add its `.cpp` files to `CORE_SOURCES` under `if(ENABLE_...)` in
   `CMakeLists.txt`.
3. Add `#cmakedefine01 ENABLE_...` to `system/build_config.h.in` and a
   `cfg::` flag to `system/build_config.hpp`.
4. Wrap the shared code that uses it in `if constexpr (cfg::...)`.
5. Give its tests `REQUIRES ENABLE_...` in `CMakeLists.txt` (`ap_add_test`).
6. Add it to the boards that have it.

## The GNU Arm toolchain

Ubuntu / WSL:

```bash
sudo apt install gcc-arm-none-eabi libnewlib-arm-none-eabi libstdc++-arm-none-eabi-newlib
```

`cmake/arm-none-eabi.cmake` takes the core flags from the board file. The STM32
entry point is `system/main_stm32.cpp`, a 400 Hz loop with the vehicle manager,
parameters, saved settings, signing and the MAVLink link on UART 0. With
`USE_HAL_DRIVER` undefined, the STM32 HAL is a stub, which is enough to build and
measure the image. On a real board, CubeMX's startup code and HAL are added and
`USE_HAL_DRIVER` is defined (see `docs/HARDWARE_STM32_HAL.md`).
