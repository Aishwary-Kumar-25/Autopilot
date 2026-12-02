# Build configuration: which vehicle types and sensor drivers go into the image.
#
#   -DAP_BOARD=<name>   load boards/<name>.cmake, which lists the vehicles and
#                       drivers that board needs (empty = everything: SITL, tests)
#   -DENABLE_VEHICLE_ROV=OFF, -DENABLE_DRIVER_BMP280=ON, ...
#                       override single modules on top of the board
#
# A module that is OFF is not compiled at all. The choices end up in the
# generated autopilot_build_config.h (system/build_config.hpp), which the code
# checks with `if constexpr`. See docs/BUILD_CONFIG.md.

set(AP_ALL_VEHICLES UAV UGV USV ROV)
set(AP_ALL_DRIVERS MPU6050 ICM20689 BMP280 QMC5883L NMEA_GPS DRONECAN)

set(AP_BOARD "" CACHE STRING "Board file boards/<AP_BOARD>.cmake (empty = all vehicles and drivers)")

# Board defaults: everything, unless a board file narrows it.
set(AP_BOARD_DESCRIPTION "all vehicles and drivers (desktop / SITL)")
set(AP_BOARD_VEHICLES ${AP_ALL_VEHICLES})
set(AP_BOARD_DRIVERS ${AP_ALL_DRIVERS})
set(AP_BOARD_FLASH_KB 0)
set(AP_BOARD_RAM_KB 0)
set(AP_BOARD_NAME "all")
if(AP_BOARD)
    set(_ap_board_file ${CMAKE_CURRENT_LIST_DIR}/../boards/${AP_BOARD}.cmake)
    if(NOT EXISTS ${_ap_board_file})
        file(GLOB _ap_boards RELATIVE ${CMAKE_CURRENT_LIST_DIR}/../boards ${CMAKE_CURRENT_LIST_DIR}/../boards/*.cmake)
        string(REPLACE ".cmake" "" _ap_boards "${_ap_boards}")
        message(FATAL_ERROR "AP_BOARD=${AP_BOARD}: no boards/${AP_BOARD}.cmake. Boards: ${_ap_boards}")
    endif()
    include(${_ap_board_file})
    set(AP_BOARD_NAME ${AP_BOARD})
endif()

# Map module names to option names (DroneCAN keeps its original option name).
function(_ap_option_name kind module out)
    if(module STREQUAL "DRONECAN")
        set(${out} ENABLE_CAN_DRONECAN PARENT_SCOPE)
    else()
        set(${out} ENABLE_${kind}_${module} PARENT_SCOPE)
    endif()
endfunction()

# Apply the board's defaults. On the first configure an option given with -D
# wins over the board; when AP_BOARD changes in an existing build directory,
# every option is reset to the new board's defaults.
set(_ap_board_changed FALSE)
if(DEFINED CACHE{_AP_BOARD_APPLIED} AND NOT "${_AP_BOARD_APPLIED}" STREQUAL "${AP_BOARD_NAME}")
    set(_ap_board_changed TRUE)
    message(STATUS "AP_BOARD changed (${_AP_BOARD_APPLIED} -> ${AP_BOARD_NAME}): options reset to the board's defaults")
endif()
set(AP_ENABLED_MODULES "")
foreach(kind VEHICLE DRIVER)
    if(kind STREQUAL "VEHICLE")
        set(_all ${AP_ALL_VEHICLES})
        set(_want ${AP_BOARD_VEHICLES})
    else()
        set(_all ${AP_ALL_DRIVERS})
        set(_want ${AP_BOARD_DRIVERS})
    endif()
    foreach(m ${_want})
        if(NOT m IN_LIST _all)
            message(FATAL_ERROR "boards/${AP_BOARD}.cmake: unknown ${kind} '${m}' (known: ${_all})")
        endif()
    endforeach()
    foreach(m ${_all})
        _ap_option_name(${kind} ${m} opt)
        if(m IN_LIST _want)
            set(def ON)
        else()
            set(def OFF)
        endif()
        if(_ap_board_changed OR NOT DEFINED CACHE{${opt}})
            set(${opt} ${def} CACHE BOOL "Compile the ${m} ${kind} module" FORCE)
        endif()
        if(${opt})
            list(APPEND AP_ENABLED_MODULES ${opt})
        endif()
    endforeach()
endforeach()
set(_AP_BOARD_APPLIED "${AP_BOARD_NAME}" CACHE INTERNAL "")

if(NOT (ENABLE_VEHICLE_UAV OR ENABLE_VEHICLE_UGV OR ENABLE_VEHICLE_USV OR ENABLE_VEHICLE_ROV))
    message(FATAL_ERROR "No vehicle type enabled: turn on at least one ENABLE_VEHICLE_*")
endif()
if(NOT (ENABLE_DRIVER_MPU6050 OR ENABLE_DRIVER_ICM20689 OR ENABLE_CAN_DRONECAN))
    message(FATAL_ERROR "No IMU driver enabled: turn on ENABLE_DRIVER_MPU6050, ENABLE_DRIVER_ICM20689 or ENABLE_CAN_DRONECAN")
endif()

# True if every module named is enabled (used to pick tests and tools).
function(ap_modules_enabled out)
    set(ok TRUE)
    foreach(opt ${ARGN})
        if(NOT ${opt})
            set(ok FALSE)
        endif()
    endforeach()
    set(${out} ${ok} PARENT_SCOPE)
endfunction()

configure_file(${CMAKE_CURRENT_LIST_DIR}/../system/build_config.h.in
               ${CMAKE_BINARY_DIR}/generated/autopilot_build_config.h)

string(REPLACE "ENABLE_" "" _ap_summary "${AP_ENABLED_MODULES}")
message(STATUS "Autopilot build: board '${AP_BOARD_NAME}' - ${AP_BOARD_DESCRIPTION}")
message(STATUS "  compiled in: ${_ap_summary}")
