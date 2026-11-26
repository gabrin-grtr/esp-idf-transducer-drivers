# test/test_host/CMakeLists.txt
cmake_minimum_required(VERSION 3.16)
project(test_hbridge_host C)

set(CMAKE_C_STANDARD 99)
set(CMAKE_C_FLAGS "${CMAKE_C_FLAGS} -Wall -Wextra -Werror -pedantic")

add_executable(test_hbridge_host
    test_hbridge_host.c
    ../../src/motor_hbridge.c
)

target_include_directories(test_hbridge_host PRIVATE
    ../../include
)

target_link_libraries(test_hbridge_host PRIVATE m)

enable_testing()
add_test(NAME test_hbridge_host COMMAND test_hbridge_host)

