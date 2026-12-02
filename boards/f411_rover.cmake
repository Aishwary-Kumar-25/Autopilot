# STM32F411 "Black Pill" (Cortex-M4F 100 MHz, 512 KB flash, 128 KB RAM) driving
# a rover or a boat. No barometer (ground and surface vehicles don't use one),
# MPU6050 + QMC5883L on I2C and a serial NMEA GPS; no CAN peripheral on the F411.
set(AP_BOARD_DESCRIPTION "STM32F411 rover / boat (512 KB flash, 128 KB RAM)")
set(AP_BOARD_MCU_FLAGS "-mcpu=cortex-m4 -mthumb -mfpu=fpv4-sp-d16 -mfloat-abi=hard")
set(AP_BOARD_FLASH_KB 512)
set(AP_BOARD_RAM_KB 128)
set(AP_BOARD_VEHICLES UGV USV)
set(AP_BOARD_DRIVERS MPU6050 QMC5883L NMEA_GPS)
