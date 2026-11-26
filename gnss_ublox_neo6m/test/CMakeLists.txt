# test/CMakeLists.txt
idf_component_register(
    SRCS "test_mcu/test_gnss_mcu.c"
    PRIV_REQUIRES 
        unity 
        gnss_ublox_neo6m 
        esp_driver_uart 
        esp_driver_gpio
        esp_timer 
        freertos 
        log
)

