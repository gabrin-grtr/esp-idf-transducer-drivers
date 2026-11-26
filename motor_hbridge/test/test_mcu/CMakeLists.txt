# test/test_mcu/CMakeLists.txt
idf_component_register(
    SRCS "test_hbridge_mcu.c"
    PRIV_REQUIRES unity motor_hbridge
)

