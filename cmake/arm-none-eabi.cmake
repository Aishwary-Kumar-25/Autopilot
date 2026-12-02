# Cross-compile toolchain for STM32 (ARM Cortex-M) with the GNU Arm Embedded toolchain.
#
#   cmake -S . -B build-f405 -DCMAKE_TOOLCHAIN_FILE=cmake/arm-none-eabi.cmake \
#         -DSTM32_TARGET=ON -DAP_BOARD=f405_multicopter -DCMAKE_BUILD_TYPE=MinSizeRel
#
# The core flags come from the board file (AP_BOARD_MCU_FLAGS); without a board,
# Cortex-M4F (F405/F411/F427/G4). Override with -DAP_MCU_FLAGS="...".
set(CMAKE_SYSTEM_NAME Generic)
set(CMAKE_SYSTEM_PROCESSOR arm)
set(CMAKE_C_COMPILER   arm-none-eabi-gcc)
set(CMAKE_CXX_COMPILER arm-none-eabi-g++)
set(CMAKE_ASM_COMPILER arm-none-eabi-gcc)
set(CMAKE_OBJCOPY      arm-none-eabi-objcopy CACHE FILEPATH "")
set(CMAKE_SIZE         arm-none-eabi-size CACHE FILEPATH "")
# try_compile builds a library: there is no startup code to link a test program.
set(CMAKE_TRY_COMPILE_TARGET_TYPE STATIC_LIBRARY)

set(_ap_mcu "-mcpu=cortex-m4 -mthumb -mfpu=fpv4-sp-d16 -mfloat-abi=hard")
if(AP_BOARD AND EXISTS ${CMAKE_CURRENT_LIST_DIR}/../boards/${AP_BOARD}.cmake)
    include(${CMAKE_CURRENT_LIST_DIR}/../boards/${AP_BOARD}.cmake)
    if(AP_BOARD_MCU_FLAGS)
        set(_ap_mcu "${AP_BOARD_MCU_FLAGS}")
    endif()
endif()
set(AP_MCU_FLAGS "${_ap_mcu}" CACHE STRING "ARM core / FPU flags")

set(CMAKE_C_FLAGS_INIT   "${AP_MCU_FLAGS} -ffunction-sections -fdata-sections")
# No exceptions on the flight controller (the code doesn't throw; out-of-memory is fatal).
set(CMAKE_CXX_FLAGS_INIT "${AP_MCU_FLAGS} -ffunction-sections -fdata-sections -fno-exceptions -fno-threadsafe-statics")
set(CMAKE_EXE_LINKER_FLAGS_INIT "${AP_MCU_FLAGS} -Wl,--gc-sections --specs=nano.specs --specs=nosys.specs")

set(CMAKE_FIND_ROOT_PATH_MODE_PROGRAM NEVER)
set(CMAKE_FIND_ROOT_PATH_MODE_LIBRARY ONLY)
set(CMAKE_FIND_ROOT_PATH_MODE_INCLUDE ONLY)
