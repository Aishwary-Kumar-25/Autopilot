cmake_minimum_required(VERSION 3.16)
project(Autopilot_EClub VERSION 1.0.0 LANGUAGES C CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

option(BUILD_TESTS "Build test suite" ON)
option(STM32_TARGET "Target STM32 microcontroller (ARM Cortex-M)" OFF)

# Which vehicle types and sensor drivers are compiled in: -DAP_BOARD=<name>
# (boards/<name>.cmake) and/or single ENABLE_VEHICLE_* / ENABLE_DRIVER_* /
# ENABLE_CAN_DRONECAN options. Default: everything. See docs/BUILD_CONFIG.md.
include(cmake/build_config.cmake)

include_directories(
    ${CMAKE_CURRENT_SOURCE_DIR}
    ${CMAKE_CURRENT_SOURCE_DIR}/hal
    ${CMAKE_CURRENT_SOURCE_DIR}/drivers
    ${CMAKE_CURRENT_SOURCE_DIR}/fusion
    ${CMAKE_CURRENT_SOURCE_DIR}/math
    ${CMAKE_CURRENT_SOURCE_DIR}/control
    ${CMAKE_CURRENT_SOURCE_DIR}/vehicles
    ${CMAKE_CURRENT_SOURCE_DIR}/system
    ${CMAKE_BINARY_DIR}/generated
)

# Core sources (Architecture and algorithms)
set(CORE_SOURCES
    math/vector3.hpp
    math/quaternion.hpp
    math/matrix3x3.hpp
    math/low_pass_filter.hpp
    math/pid.hpp
    hal/stm32/stm32_hal.cpp
    hal/stm32/stm32_pwm.cpp
    hal/stm32/stm32_flash.cpp
    hal/flash_storage.cpp
    drivers/sensor_manager.cpp
    drivers/mag/compass_calibrator.cpp
    fusion/madgwick.cpp
    fusion/complementary.cpp
    fusion/compass_monitor.cpp
    fusion/ahrs_interface.cpp
    fusion/backup_ekf.cpp
    control/arming_handler.cpp
    control/failsafe.cpp
    control/predictive_failsafe.cpp
    control/actuator_matrix_mixer.cpp
    vehicles/vehicle_base.cpp
    vehicles/vehicle_manager.cpp
    nav/mission.cpp
    nav/navigator.cpp
    nav/landing_target.cpp
    system/scheduler.cpp
    system/telemetry.cpp
    system/pubsub.hpp
    comms/mavlink/mavlink_protocol.cpp
    comms/mavlink/sha256.cpp
    comms/mavlink/mavlink_signing.cpp
    comms/settings.cpp
    comms/params.cpp
    comms/vehicle_params.cpp
    comms/gcs_link.cpp
    comms/gcs_mission.cpp
    comms/companion_link.cpp
)

# Desktop HAL (simulated buses) + MAVLink over UDP for SITL / desktop builds (POSIX sockets)
if(NOT STM32_TARGET)
    list(APPEND CORE_SOURCES hal/posix/posix_hal.cpp hal/posix/udp_link.cpp hal/posix/file_storage.cpp)
endif()

# ---- vehicle types (only the enabled ones are compiled) ----
if(ENABLE_VEHICLE_UAV)
    list(APPEND CORE_SOURCES vehicles/uav/uav_vehicle.cpp control/motor_failure_detector.cpp
                             control/gyro_filter.cpp control/gain_adapter.cpp)
endif()
if(ENABLE_VEHICLE_UGV OR ENABLE_VEHICLE_USV)   # the boat runs the rover controller
    list(APPEND CORE_SOURCES vehicles/ugv/ugv_vehicle.cpp)
endif()
if(ENABLE_VEHICLE_ROV)
    list(APPEND CORE_SOURCES vehicles/rov/rov_vehicle.cpp)
endif()

# ---- sensor drivers ----

if(ENABLE_DRIVER_MPU6050)
    list(APPEND CORE_SOURCES drivers/imu/mpu6050.cpp)
endif()

if(ENABLE_DRIVER_ICM20689)
    list(APPEND CORE_SOURCES drivers/imu/icm20689.cpp)
endif()

if(ENABLE_DRIVER_BMP280)
    list(APPEND CORE_SOURCES drivers/baro/bmp280.cpp)
endif()

if(ENABLE_DRIVER_QMC5883L)
    list(APPEND CORE_SOURCES drivers/mag/qmc5883l.cpp)
endif()

if(ENABLE_DRIVER_NMEA_GPS)
    list(APPEND CORE_SOURCES drivers/gps/nmea.cpp)
endif()

if(ENABLE_CAN_DRONECAN)
    list(APPEND CORE_SOURCES
        drivers/can/dronecan_sensors.cpp
        drivers/can/dronecan_node.cpp
        drivers/can/dronecan_codec.cpp
    )
endif()

add_library(autopilot_core STATIC ${CORE_SOURCES})

if(STM32_TARGET)
    # Flight-controller image for the board (system/main_stm32.cpp). After the link
    # it prints the flash / RAM use and fails the build if the image does not fit
    # the board's AP_BOARD_FLASH_KB / AP_BOARD_RAM_KB.
    add_executable(autopilot_fw system/main_stm32.cpp)
    target_link_libraries(autopilot_fw PRIVATE autopilot_core)
    target_link_options(autopilot_fw PRIVATE -Wl,-Map=$<TARGET_FILE:autopilot_fw>.map)
    set_target_properties(autopilot_fw PROPERTIES SUFFIX ".elf")
    add_custom_command(TARGET autopilot_fw POST_BUILD
        COMMAND ${CMAKE_COMMAND} -DELF=$<TARGET_FILE:autopilot_fw> -DSIZE_TOOL=${CMAKE_SIZE}
                -DBOARD=${AP_BOARD_NAME} -DFLASH_KB=${AP_BOARD_FLASH_KB} -DRAM_KB=${AP_BOARD_RAM_KB}
                -P ${CMAKE_CURRENT_SOURCE_DIR}/cmake/check_size.cmake
        VERBATIM)
else()
    # Desktop demo: switches between the compiled-in vehicle types
    add_executable(autopilot_app system/main.cpp)
    target_link_libraries(autopilot_app PRIVATE autopilot_core pthread)

    # Real-time SITL: simulated vehicle + the full flight stack, talking MAVLink over
    # UDP to QGroundControl (127.0.0.1:14550). See docs/MAVLINK_QGC.md.
    add_executable(autopilot_sitl sim/sitl_main.cpp sim/sim_bridge.cpp)
    target_link_libraries(autopilot_sitl PRIVATE autopilot_core pthread)
endif()

# ap_add_test(<name> [REQUIRES <option>...]): the test is only built when every
# module it exercises is compiled in, so `ctest` passes in any configuration.
set(AP_SKIPPED_TESTS "")
function(ap_add_test name)
    cmake_parse_arguments(T "" "" "REQUIRES" ${ARGN})
    ap_modules_enabled(ok ${T_REQUIRES})
    if(NOT ok)
        set(AP_SKIPPED_TESTS ${AP_SKIPPED_TESTS} ${name} PARENT_SCOPE)
        return()
    endif()
    add_executable(${name} tests/${name}.cpp)
    target_link_libraries(${name} PRIVATE autopilot_core pthread)
    add_test(NAME ${name} COMMAND ${name})
endfunction()

if(BUILD_TESTS AND NOT STM32_TARGET)
    enable_testing()
    set(ALL_VEHICLES ENABLE_VEHICLE_UAV ENABLE_VEHICLE_UGV ENABLE_VEHICLE_USV ENABLE_VEHICLE_ROV)
    set(UAV ENABLE_VEHICLE_UAV)

    ap_add_test(test_pnp_sensors      REQUIRES ENABLE_DRIVER_MPU6050 ENABLE_DRIVER_ICM20689 ENABLE_DRIVER_BMP280)
    ap_add_test(test_sensor_fusion)
    ap_add_test(test_vehicle_controls REQUIRES ${ALL_VEHICLES} ENABLE_DRIVER_MPU6050 ENABLE_DRIVER_BMP280 ENABLE_CAN_DRONECAN)
    ap_add_test(test_pubsub)
    ap_add_test(test_dronecan         REQUIRES ENABLE_CAN_DRONECAN)
    ap_add_test(test_failsafe)

    # Review fixes (darsh branch): vehicle safety, mixer, sensors/drivers, filters
    ap_add_test(test_vehicle_safety   REQUIRES ${UAV} ENABLE_VEHICLE_UGV ENABLE_VEHICLE_ROV)
    ap_add_test(test_mixer_saturation REQUIRES ENABLE_CAN_DRONECAN)
    ap_add_test(test_drivers          REQUIRES ENABLE_DRIVER_BMP280 ENABLE_DRIVER_QMC5883L ENABLE_DRIVER_NMEA_GPS)
    ap_add_test(test_filters_and_cal)
    # Gyro notch / low-pass bank with the phase-lag limit; priority tiers (scheduler + topics)
    ap_add_test(test_gyro_filter      REQUIRES ${UAV})
    ap_add_test(test_priority         REQUIRES ${UAV})

    # Closed-loop software-in-the-loop flight (sim/quad_sim.hpp)
    ap_add_test(test_sitl_flight      REQUIRES ${UAV})
    # Rover, boat and ROV on the same firmware, switched at runtime (sim/sim_world.hpp)
    ap_add_test(test_sitl_vehicles    REQUIRES ${ALL_VEHICLES})
    # Motor failure: re-allocation, detection, hexa/quad SITL survival
    ap_add_test(test_motor_failure    REQUIRES ${UAV})
    ap_add_test(test_sitl_gps_attitude REQUIRES ${UAV})
    # Attitude without GPS: rotor-drag aiding and online gyro bias
    ap_add_test(test_sitl_drag_bias   REQUIRES ${UAV})
    # Dissimilar backup attitude estimator and the primary/backup selector
    ap_add_test(test_backup_estimator REQUIRES ${UAV})
    # Compass cross-checks, failover and in-flight offset learning
    ap_add_test(test_compass_monitor  REQUIRES ${UAV})
    # Flight-code bugs found by the ROS 2 simulator scenarios (ros2/autopilot_sim)
    ap_add_test(test_sim_found_bugs   REQUIRES ${UAV} ENABLE_VEHICLE_UGV)
    # GPS glitch / spoofing rejection, GPS altitude as the baro backup
    ap_add_test(test_gps_consistency  REQUIRES ${UAV})
    # Missions: navigator, position control (POS_HOLD / AUTO / RTL / LAND), mission protocol
    ap_add_test(test_missions         REQUIRES ${UAV} ENABLE_VEHICLE_UGV)
    # Vision safe landing: companion LANDING_TARGET moves every landing
    ap_add_test(test_vision_landing   REQUIRES ${UAV})
    # Predictive failsafe: energy to get home, voltage trend, GPS trend (+ closed loop in SITL)
    ap_add_test(test_predictive_failsafe REQUIRES ${UAV})
    # In-flight adaptive gain tuning (control/gain_adapter.hpp, ATUNE_* parameters)
    ap_add_test(test_adaptive_tuning  REQUIRES ${UAV})
    # MAVLink codec (golden frames from pymavlink) + GCS link behaviour
    ap_add_test(test_mavlink          REQUIRES ${UAV} ENABLE_VEHICLE_UGV)
    # Saved settings (file + A/B flash storage, parameters) and MAVLink signing
    ap_add_test(test_storage          REQUIRES ${UAV} ENABLE_VEHICLE_UGV)
    ap_add_test(test_signing          REQUIRES ${UAV})
    # The build configuration itself: what is compiled in, and that switched-off
    # vehicle types are refused at runtime
    ap_add_test(test_build_config)

    if(AP_SKIPPED_TESTS)
        message(STATUS "  tests not built (need modules this config leaves out): ${AP_SKIPPED_TESTS}")
    endif()
endif()
