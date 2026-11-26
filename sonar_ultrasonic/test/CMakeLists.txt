# test/CMakeLists.txt
idf_component_register(
    SRCS "test_mcu/test_sonar_mcu.c"
    PRIV_REQUIRES 
        unity 
        sonar_ultrasonic 
        esp_driver_gpio 
        esp_timer 
        log
)