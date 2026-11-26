# test/test_mcu/CMakeLists.txt
idf_component_register(
    SRCS "test_servo_mcu.c"
    PRIV_REQUIRES unity servo_motor
)

