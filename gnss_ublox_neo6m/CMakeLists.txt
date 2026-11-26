# CMakeLists.txt
idf_component_register(
    SRCS 
        "src/gnss_parser.c"
        "src/gnss_fsm.c"
        "src/gnss_transport_i2c.c"
        "src/gnss_ublox_neo6m.c"
    INCLUDE_DIRS "include"
    REQUIRES
        esp_driver_i2c
    PRIV_REQUIRES 
        esp_timer
        log
)
