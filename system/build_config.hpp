#pragma once
/**
 * What this firmware image was built with: which vehicle types and which sensor
 * drivers are compiled in. Generated per build directory from the board file and
 * the ENABLE_* CMake options (see docs/BUILD_CONFIG.md).
 *
 * Code that touches one vehicle type or driver checks these flags with
 * `if constexpr`, not #ifdef, so a switched-off module is still type-checked in
 * every build but never compiled into the image (C++17: a discarded `if constexpr`
 * branch does not need the functions it calls to exist at link time).
 */
#include "autopilot_build_config.h"

namespace autopilot {
namespace cfg {

constexpr bool VEHICLE_UAV = ENABLE_VEHICLE_UAV;
constexpr bool VEHICLE_UGV = ENABLE_VEHICLE_UGV;
constexpr bool VEHICLE_USV = ENABLE_VEHICLE_USV;   // the boat runs the UGV controller
constexpr bool VEHICLE_ROV = ENABLE_VEHICLE_ROV;
/** UGVVehicle code is in the image (a rover or a boat is enabled). */
constexpr bool UGV_CODE = VEHICLE_UGV || VEHICLE_USV;

constexpr bool DRIVER_MPU6050 = ENABLE_DRIVER_MPU6050;
constexpr bool DRIVER_ICM20689 = ENABLE_DRIVER_ICM20689;
constexpr bool DRIVER_BMP280 = ENABLE_DRIVER_BMP280;
constexpr bool DRIVER_QMC5883L = ENABLE_DRIVER_QMC5883L;
constexpr bool DRIVER_NMEA_GPS = ENABLE_DRIVER_NMEA_GPS;
constexpr bool DRONECAN = ENABLE_CAN_DRONECAN;

constexpr const char* BOARD = AP_BOARD_NAME;

static_assert(VEHICLE_UAV || VEHICLE_UGV || VEHICLE_USV || VEHICLE_ROV,
              "build config: enable at least one vehicle type (ENABLE_VEHICLE_*)");
static_assert(DRIVER_MPU6050 || DRIVER_ICM20689 || DRONECAN,
              "build config: no IMU driver; enable ENABLE_DRIVER_MPU6050/ICM20689 or ENABLE_CAN_DRONECAN");

} // namespace cfg
} // namespace autopilot
