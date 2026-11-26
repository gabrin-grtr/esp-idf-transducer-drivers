# CMakeLists.txt
idf_component_register(
    SRCS
        "src/imu_mpu9250_raw.c"
        "src/imu_mpu9250_calib.c"
        "src/imu_mpu9250_diag.c"
    INCLUDE_DIRS "include"
    REQUIRES
        esp_driver_i2c
    PRIV_REQUIRES
        esp_timer
        log
)
