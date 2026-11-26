# test/test_host/CMakeLists.txt
cmake_minimum_required(VERSION 3.16)
project(test_gnss_host C)

set(CMAKE_C_STANDARD 99)
set(CMAKE_C_FLAGS "${CMAKE_C_FLAGS} -Wall -Wextra -Werror -pedantic")

add_executable(test_gnss_host
    test_gnss_host.c
    ../../src/gnss_parser.c
    ../../src/gnss_fsm.c
    ../../src/gnss_ublox_neo6m.c
)

target_include_directories(test_gnss_host PRIVATE
    ../../include
)

target_link_libraries(test_gnss_host PRIVATE m)

enable_testing()
add_test(NAME test_gnss_host COMMAND test_gnss_host)

