# test/test_host/CMakeLists.txt
cmake_minimum_required(VERSION 3.16)
project(test_servo_host C)

set(CMAKE_C_STANDARD 99)
set(CMAKE_C_FLAGS "${CMAKE_C_FLAGS} -Wall -Wextra -Werror -pedantic")

add_executable(test_servo_host
    test_servo_host.c
    ../../src/servo_motor.c
)

target_include_directories(test_servo_host PRIVATE
    ../../include
)

target_link_libraries(test_servo_host PRIVATE m)

enable_testing()
add_test(NAME test_servo_host COMMAND test_servo_host)

