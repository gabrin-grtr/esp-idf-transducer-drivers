# test/test_host/CMakeLists.txt
cmake_minimum_required(VERSION 3.16)
project(test_sonar_host C)

set(CMAKE_C_STANDARD 99)
set(CMAKE_C_FLAGS "${CMAKE_C_FLAGS} -Wall -Wextra -Werror -pedantic")

add_executable(test_sonar_host
    test_sonar_host.c
    ../../src/sonar_ultrasonic.c
)

target_include_directories(test_sonar_host PRIVATE
    ../../include
)

target_link_libraries(test_sonar_host PRIVATE m)

enable_testing()
add_test(NAME test_sonar_host COMMAND test_sonar_host)

