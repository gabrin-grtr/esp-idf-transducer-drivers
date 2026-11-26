# test/CMakeLists.txt
idf_component_register(
    SRCS "test_mcu/test_bldc_mcu.c"
    PRIV_REQUIRES 
        unity 
        bldc_nidec24h 
        esp_driver_ledc 
        esp_driver_pcnt 
        esp_driver_gpio 
        esp_timer 
        log
)