# test/test_mcu/CMakeLists.txt
idf_component_register(
    SRCS "test_imu_mpu9250_mcu.c"
    PRIV_REQUIRES 
        unity 
        imu_mpu9250 
        att_madgwick 
        esp_driver_gpio
        esp_driver_i2c 
        esp_timer 
        freertos 
        log
)
