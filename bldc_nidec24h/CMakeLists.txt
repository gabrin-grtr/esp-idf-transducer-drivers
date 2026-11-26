# CMakeLists.txt
idf_component_register(
    SRCS 
        "src/bldc_nidec24h.c"
        "src/bldc_nidec24h_pcnt.c"
    INCLUDE_DIRS "include"
    REQUIRES
        esp_driver_gpio
        esp_driver_ledc
        esp_driver_pcnt
        esp_timer
        log
)

