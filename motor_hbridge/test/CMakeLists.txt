# test/CMakeLists.txt
idf_component_register(
    SRCS "test_mcu/test_hbridge_mcu.c"
    PRIV_REQUIRES 
        unity 
        motor_hbridge 
        esp_driver_ledc 
        esp_driver_gpio 
        log
)