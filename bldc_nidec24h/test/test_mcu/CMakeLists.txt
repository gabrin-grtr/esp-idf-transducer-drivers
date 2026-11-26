# test/test_mcu/CMakeLists.txt
idf_component_register(
    SRCS "test_bldc_mcu.c"
    PRIV_REQUIRES unity bldc_nidec24h
)

