# STM32F401CC "Black Pill" (Cortex-M4F 84 MHz, 256 KB flash, 64 KB RAM): the
# smallest board here. A basic multicopter: MPU6050 + BMP280 + QMC5883L on I2C
# and a serial GPS; no CAN peripheral, so no DroneCAN.
set(AP_BOARD_DESCRIPTION "STM32F401CC small multicopter (256 KB flash, 64 KB RAM)")
set(AP_BOARD_MCU_FLAGS "-mcpu=cortex-m4 -mthumb -mfpu=fpv4-sp-d16 -mfloat-abi=hard")
set(AP_BOARD_FLASH_KB 256)
set(AP_BOARD_RAM_KB 64)
set(AP_BOARD_VEHICLES UAV)
set(AP_BOARD_DRIVERS MPU6050 BMP280 QMC5883L NMEA_GPS)
