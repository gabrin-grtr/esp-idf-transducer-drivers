# test/test_host/CMakeLists.txt
cmake_minimum_required(VERSION 3.16)
project(test_bldc_host C)

set(CMAKE_C_STANDARD 11)
set(CMAKE_C_FLAGS "${CMAKE_C_FLAGS} -Wall -Wextra")

add_executable(test_bldc_host
    test_bldc_host.c
    ../../src/bldc_nidec24h.c
    ../../src/bldc_nidec24h_pcnt.c
)

target_include_directories(test_bldc_host PRIVATE
    ../../include
)

target_link_libraries(test_bldc_host PRIVATE m)

enable_testing()
add_test(NAME test_bldc_host COMMAND test_bldc_host)

