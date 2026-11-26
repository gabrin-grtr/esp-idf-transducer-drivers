# MPU-9250 IMU Driver

Reads acceleration, angular velocity, magnetic field, and die temperature over I2C in SI units.

## Features

* Separates raw register reads from calibrated SI unit reads.
* Compensates gyroscope thermal drift using internal die temperature.
* Includes automatic I2C bus timeout detection and recovery.

## Specifications

* Header: `include/imu_mpu9250.h`
* ESP-IDF dependencies: `esp_driver_i2c`, `esp_timer`, `log`
* I2C address: `0x68` or `0x69`

## Quick Start

```c
#include "imu_mpu9250.h"

imu_mpu9250_config_t cfg = {
    .i2c_bus = i2c_bus_handle, .mpu_i2c_addr = 0x68,
    .accel_fs = IMU_ACCEL_FS_4G, .gyro_fs = IMU_GYRO_FS_500DPS,
    .timeout_ms = 50,
};
imu_mpu9250_handle_t imu = NULL;
imu_mpu9250_init(&cfg, &imu);

imu_mpu9250_data_t si = {0};
imu_mpu9250_read_calibrated(imu, &si);
```

Host unit tests:

```bash
cmake -S test/test_host -B build_host
cmake --build build_host
ctest --test-dir build_host --output-on-failure
```
