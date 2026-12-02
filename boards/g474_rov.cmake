# STM32G474 (Cortex-M4F 170 MHz, 512 KB flash, 128 KB RAM, FDCAN) in an ROV.
# Sensors and thrusters on DroneCAN (depth/pressure sensor, compass, ESCs) plus
# an on-board ICM-20689; no GPS under water, no I2C barometer.
set(AP_BOARD_DESCRIPTION "STM32G474 ROV, DroneCAN sensors (512 KB flash, 128 KB RAM)")
set(AP_BOARD_MCU_FLAGS "-mcpu=cortex-m4 -mthumb -mfpu=fpv4-sp-d16 -mfloat-abi=hard")
set(AP_BOARD_FLASH_KB 512)
set(AP_BOARD_RAM_KB 128)
set(AP_BOARD_VEHICLES ROV)
set(AP_BOARD_DRIVERS ICM20689 DRONECAN)
