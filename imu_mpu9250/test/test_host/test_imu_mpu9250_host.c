/**
 * @file test_imu_mpu9250_host.c
 * @brief Host unit tests for MPU9250 calibration and mathematical conversion.
 */

#include <stdio.h>
#include <assert.h>
#include <math.h>
#include "imu_mpu9250.h"



static void test_initialization(void)
{
    imu_mpu9250_handle_t dev = NULL;
    imu_mpu9250_config_t config = {
        .i2c_bus = NULL,
        .mpu_i2c_addr = 0x68,
        .accel_fs = IMU_MPU9250_ACCEL_FS_2G,
        .gyro_fs = IMU_MPU9250_GYRO_FS_250DPS,
        .timeout_ms = 50
    };

    assert(imu_mpu9250_init(NULL, &dev) == ESP_ERR_INVALID_ARG);
    assert(imu_mpu9250_init(&config, NULL) == ESP_ERR_INVALID_ARG);
    assert(imu_mpu9250_init(&config, &dev) == ESP_OK);
    assert(dev != NULL);
    assert(imu_mpu9250_deinit(dev) == ESP_OK);
    printf("[PASS] test_initialization\n");
}

static void test_raw_to_calibrated_conversion(void)
{
    imu_mpu9250_calib_params_t params = {
        .accel_bias_mps2 = { 0.0f, 0.0f, 0.0f },
        .accel_scale = { 1.0f, 1.0f, 1.0f },
        .gyro_bias_radps = { 0.05f, -0.02f, 0.01f },
        .gyro_thermal_coeff = { 0.001f, 0.001f, 0.001f }, /* 0.001 rad/s per degC */
        .temp_ref_deg_c = 25.0f,
        .mag_hard_iron_bias_ut = { 10.0f, -5.0f, 2.0f },
        .mag_soft_iron_scale = { 1.0f, 1.0f, 1.0f }
    };

    /* Construct raw reading:
     * Temp = 35 degC: raw_temp = (35 - 21) * 333.87 = 4674
     * Gyro X raw = 0 -> at 35 degC (delta T = +10 degC), thermal bias = 0.05 + 0.001 * 10 = 0.06 rad/s.
     * So calibrated gyro X should be 0 - 0.06 = -0.06 rad/s.
     */
    imu_mpu9250_raw_data_t raw = {
        .accel_raw = { 0, 0, 1671 }, /* ~1g on +/-2g scale (16384 LSB / 9.80665 m/s^2 * 1 m/s^2 = 1671) */
        .gyro_raw = { 0, 0, 0 },
        .mag_raw = { 100, 50, 20 },  /* 100 * 0.15 = 15 uT -> minus hard-iron bias 10 = 5.0 uT */
        .temp_raw = 4674,
        .timestamp_us = 12345678ULL
    };

    imu_mpu9250_calib_data_t calib;
    assert(imu_mpu9250_raw_to_calibrated(&params, &raw, &calib, IMU_MPU9250_ACCEL_FS_2G, IMU_MPU9250_GYRO_FS_250DPS) == ESP_OK);

    /* Temperature verification */
    assert(fabsf(calib.temperature_deg_c - 35.0f) < 0.1f);

    /* Gyro thermal compensation verification */
    assert(fabsf(calib.gyro_radps[0] - (-0.06f)) < 0.005f);

    /* Magnetometer hard-iron removal verification */
    assert(fabsf(calib.mag_ut[0] - 5.0f) < 0.1f);

    /* Timestamp verification */
    assert(calib.timestamp_us == 12345678ULL);

    printf("[PASS] test_raw_to_calibrated_conversion (temp=%.1f C, gyro_x=%.3f rad/s, mag_x=%.1f uT)\n",
           calib.temperature_deg_c, calib.gyro_radps[0], calib.mag_ut[0]);
}

static void test_ak8963_die_alignment(void)
{
    /* Test AK8963 silicon die alignment per InvenSense MPU-9250 Specification Section 9.1:
     *   X_pkg = +Y_ak
     *   Y_pkg = +X_ak
     *   Z_pkg = -Z_ak
     */
    const float ak_raw[3] = { 12.5f, 25.0f, -40.0f }; /* [X_ak, Y_ak, Z_ak] */
    float pkg_aligned[3] = { 0 };

    imu_mpu9250_align_ak8963_to_package(ak_raw, pkg_aligned);

    assert(fabsf(pkg_aligned[0] - 25.0f) < 1e-5f);  /* X_pkg = Y_ak (25.0) */
    assert(fabsf(pkg_aligned[1] - 12.5f) < 1e-5f);  /* Y_pkg = X_ak (12.5) */
    assert(fabsf(pkg_aligned[2] - 40.0f) < 1e-5f);  /* Z_pkg = -Z_ak (-(-40) = +40) */

    /* In-place remapping check */
    float in_place[3] = { 10.0f, 20.0f, 30.0f };
    imu_mpu9250_align_ak8963_to_package(in_place, in_place);
    assert(fabsf(in_place[0] - 20.0f) < 1e-5f);
    assert(fabsf(in_place[1] - 10.0f) < 1e-5f);
    assert(fabsf(in_place[2] - (-30.0f)) < 1e-5f);

    printf("[PASS] test_ak8963_die_alignment (X_pkg=+Y_ak, Y_pkg=+X_ak, Z_pkg=-Z_ak)\n");
}

int main(void)
{
    printf("--- Running Host Tests for imu_mpu9250 ---\n");
    test_initialization();
    test_raw_to_calibrated_conversion();
    test_ak8963_die_alignment();
    printf("--- All imu_mpu9250 host tests passed successfully! ---\n");
    return 0;
}
