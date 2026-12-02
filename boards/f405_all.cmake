# The same STM32F405 board with everything compiled in: all four vehicle types
# switchable at runtime (VEHICLE_TYPE) and every driver. The reference point for
# the size table in docs/BUILD_CONFIG.md.
set(AP_BOARD_DESCRIPTION "STM32F405, every vehicle type and driver")
set(AP_BOARD_MCU_FLAGS "-mcpu=cortex-m4 -mthumb -mfpu=fpv4-sp-d16 -mfloat-abi=hard")
set(AP_BOARD_FLASH_KB 1024)
set(AP_BOARD_RAM_KB 128)
set(AP_BOARD_VEHICLES UAV UGV USV ROV)
set(AP_BOARD_DRIVERS MPU6050 ICM20689 BMP280 QMC5883L NMEA_GPS DRONECAN)
