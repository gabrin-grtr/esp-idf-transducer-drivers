# test/CMakeLists.txt
idf_component_register(
    SRCS "test_mcu/test_servo_mcu.c"
    PRIV_REQUIRES 
        unity 
        servo_motor 
        esp_driver_ledc 
        esp_driver_gpio 
        log
)