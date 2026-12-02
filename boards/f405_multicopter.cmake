# STM32F405 flight controller (Matek/Omnibus F405 class): Cortex-M4F 168 MHz,
# 1 MB flash, 128 KB RAM + 64 KB CCM. Multicopter only, I2C sensors, serial GPS
# and DroneCAN (GPS/compass/ESCs on CAN).
set(AP_BOARD_DESCRIPTION "STM32F405 multicopter (1 MB flash, 128 KB RAM)")
set(AP_BOARD_MCU_FLAGS "-mcpu=cortex-m4 -mthumb -mfpu=fpv4-sp-d16 -mfloat-abi=hard")
set(AP_BOARD_FLASH_KB 1024)
set(AP_BOARD_RAM_KB 128)
set(AP_BOARD_VEHICLES UAV)
set(AP_BOARD_DRIVERS MPU6050 ICM20689 BMP280 QMC5883L NMEA_GPS DRONECAN)
