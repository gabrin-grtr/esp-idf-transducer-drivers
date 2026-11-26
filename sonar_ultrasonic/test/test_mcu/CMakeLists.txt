# test/test_mcu/CMakeLists.txt
idf_component_register(
    SRCS "test_sonar_mcu.c"
    PRIV_REQUIRES unity sonar_ultrasonic
)
