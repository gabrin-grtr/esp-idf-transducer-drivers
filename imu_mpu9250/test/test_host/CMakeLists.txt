# test/test_host/CMakeLists.txt
cmake_minimum_required(VERSION 3.16)
project(test_imu_mpu9250_host C)

set(CMAKE_C_STANDARD 99)
set(CMAKE_C_FLAGS "${CMAKE_C_FLAGS} -Wall -Wextra")

add_executable(test_imu_mpu9250_host
    test_imu_mpu9250_host.c
    ../../src/imu_mpu9250_raw.c
    ../../src/imu_mpu9250_calib.c
    ../../src/imu_mpu9250_diag.c
)

target_include_directories(test_imu_mpu9250_host PRIVATE
    ../../include
    ../../src
)

target_link_libraries(test_imu_mpu9250_host PRIVATE m)

enable_testing()
add_test(NAME test_imu_mpu9250_host COMMAND test_imu_mpu9250_host)

