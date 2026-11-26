/**
 * @file test_imu_mpu9250_mcu.c
 * @brief ESP-IDF Unity-compliant MCU tests for MPU9250 IMU Driver with I2C Diagnostics.
 *
 * Implements:
 *   0. "imu_i2c_bus_scan": Diagnostic I2C address scanner (probes 0x01 to 0x7F).
 *   1. "imu_mpu9250_raw_stream": Raw ADC register reads and terminal prints.
 *   2. "imu_mpu9250_calib_protocol": Bidirectional serial protocol listener for Python calibration tool.
 *   3. "imu_mpu9250_calibrated_ahrs": Coupling of IMU Tier 2 calibration with Madgwick AHRS.
 */

#include <stdio.h>
#include <string.h>
#include <fcntl.h>
#include <unistd.h>
#include <math.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "driver/gpio.h"
#include "driver/i2c_master.h"
#include "soc/gpio_num.h"
#include "unity.h"

#include "imu_mpu9250.h"
#include "att_madgwick.h"

static const char *TAG = "TEST_IMU_MCU";

#define I2C_PORT_NUM            I2C_NUM_0
#define I2C_MASTER_SDA_IO       GPIO_NUM_15
#define I2C_MASTER_SCL_IO       GPIO_NUM_16
#define I2C_MASTER_FREQ_HZ      400000

static i2c_master_bus_handle_t s_test_i2c_bus = NULL;

static esp_err_t test_init_i2c(void)
{
    if (s_test_i2c_bus != NULL) {
        return ESP_OK;
    }

    ESP_LOGI(TAG, "Initializing I2C Master Bus: SDA=GPIO%d, SCL=GPIO%d, Freq=%d Hz",
             I2C_MASTER_SDA_IO, I2C_MASTER_SCL_IO, I2C_MASTER_FREQ_HZ);

    i2c_master_bus_config_t bus_cfg = {
        .i2c_port = I2C_PORT_NUM,
        .sda_io_num = I2C_MASTER_SDA_IO,
        .scl_io_num = I2C_MASTER_SCL_IO,
        .clk_source = I2C_CLK_SRC_DEFAULT,
        .glitch_ignore_cnt = 7,
        .flags.enable_internal_pullup = true,
    };

    esp_err_t err = i2c_new_master_bus(&bus_cfg, &s_test_i2c_bus);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Failed to create I2C master bus: %s (0x%x)", esp_err_to_name(err), err);
    }
    return err;
}

/**
 * @brief Scans the entire 7-bit I2C address space and logs all responsive devices.
 * @return Number of devices found.
 */
static int scan_i2c_bus(i2c_master_bus_handle_t bus)
{
    ESP_LOGI(TAG, "==================================================");
    ESP_LOGI(TAG, "--- I2C BUS SCAN (SDA=GPIO%d, SCL=GPIO%d) ---",
             I2C_MASTER_SDA_IO, I2C_MASTER_SCL_IO);
    ESP_LOGI(TAG, "==================================================");

    int count = 0;
    for (uint16_t addr = 0x01; addr < 0x7F; addr++) {
        esp_err_t probe_err = i2c_master_probe(bus, addr, 20);
        if (probe_err == ESP_OK) {
            count++;
            const char *desc = "Unknown I2C Device";
            if (addr == 0x68) desc = "MPU9250 / MPU6050 (AD0=GND)";
            else if (addr == 0x69) desc = "MPU9250 / MPU6050 (AD0=VCC)";
            else if (addr == 0x0C) desc = "AK8963 Magnetometer";
            else if (addr == 0x76 || addr == 0x77) desc = "BMP280 / BME280";

            ESP_LOGI(TAG, "  [+] Device found at address: 0x%02X (%s)", addr, desc);
        }
    }

    if (count == 0) {
        ESP_LOGE(TAG, "  [!] NO I2C DEVICES FOUND! Possible causes:");
        ESP_LOGE(TAG, "      1. SDA (GPIO%d) or SCL (GPIO%d) pins are incorrect or swapped.",
                 I2C_MASTER_SDA_IO, I2C_MASTER_SCL_IO);
        ESP_LOGE(TAG, "      2. Sensor is not powered (check VCC 3.3V and GND).");
        ESP_LOGE(TAG, "      3. Missing external pull-up resistors on SDA/SCL lines.");
    } else {
        ESP_LOGI(TAG, "--- Scan complete. Total devices detected: %d ---", count);
    }
    ESP_LOGI(TAG, "==================================================");
    return count;
}

/**
 * @brief Diagnostic Test 0: Run an I2C bus scan from Unity menu.
 */
TEST_CASE("imu_i2c_bus_scan", "[sensors][imu][scan]")
{
    TEST_ASSERT_EQUAL(ESP_OK, test_init_i2c());
    int devices = scan_i2c_bus(s_test_i2c_bus);
    TEST_ASSERT_GREATER_THAN_MESSAGE(0, devices, "No I2C devices detected on bus!");
}

/**
 * @brief Test 1: Raw 16-bit register reading and formatted monitor stream.
 */
TEST_CASE("imu_mpu9250_raw_stream", "[sensors][imu][raw]")
{
    TEST_ASSERT_EQUAL(ESP_OK, test_init_i2c());

    /* Pre-scan bus to assist diagnostic */
    scan_i2c_bus(s_test_i2c_bus);

    uint8_t target_addr = 0x68;
    if (i2c_master_probe(s_test_i2c_bus, 0x68, 50) != ESP_OK) {
        if (i2c_master_probe(s_test_i2c_bus, 0x69, 50) == ESP_OK) {
            ESP_LOGW(TAG, "MPU9250 detected at 0x69 (AD0 is HIGH). Automatically selecting 0x69.");
            target_addr = 0x69;
        }
    }

    imu_mpu9250_handle_t imu = NULL;
    imu_mpu9250_config_t cfg = {
        .i2c_bus = s_test_i2c_bus,
        .mpu_i2c_addr = target_addr,
        .accel_fs = IMU_MPU9250_ACCEL_FS_4G,
        .gyro_fs = IMU_MPU9250_GYRO_FS_500DPS,
        .timeout_ms = 100,
        .calib = {
            .accel_scale = {1.0f, 1.0f, 1.0f},
            .mag_soft_iron_scale = {1.0f, 1.0f, 1.0f}
        }
    };

    esp_err_t init_err = imu_mpu9250_init(&cfg, &imu);
    TEST_ASSERT_EQUAL_MESSAGE(ESP_OK, init_err, "imu_mpu9250_init failed! See log output above for root cause.");

    ESP_LOGI(TAG, "Starting Raw Stream for 50 samples...");

    for (int i = 0; i < 50; i++) {
        imu_mpu9250_raw_data_t raw;
        esp_err_t err = imu_mpu9250_read_raw(imu, &raw);
        TEST_ASSERT_EQUAL(ESP_OK, err);

        printf("$IMU_RAW,ax:%d,ay:%d,az:%d,gx:%d,gy:%d,gz:%d,mx:%d,my:%d,mz:%d,temp:%d\n",
               raw.accel_raw[0], raw.accel_raw[1], raw.accel_raw[2],
               raw.gyro_raw[0], raw.gyro_raw[1], raw.gyro_raw[2],
               raw.mag_raw[0], raw.mag_raw[1], raw.mag_raw[2],
               raw.temp_raw);
        vTaskDelay(pdMS_TO_TICKS(20));
    }

    imu_mpu9250_deinit(imu);
}

/**
 * @brief Helper to read a line from stdin non-blockingly.
 */
static bool read_line_nonblocking(char *buffer, size_t max_len, size_t *index)
{
    int c = fgetc(stdin);
    while (c != EOF) {
        if (c == '\n' || c == '\r') {
            if (*index > 0) {
                buffer[*index] = '\0';
                *index = 0;
                return true;
            }
        } else {
            if (*index < (max_len - 1)) {
                buffer[(*index)++] = (char)c;
            }
        }
        c = fgetc(stdin);
    }
    return false;
}

/**
 * @brief Test 2: Bidirectional serial communication protocol for Python calibration suite.
 */
TEST_CASE("imu_mpu9250_calib_protocol", "[sensors][imu][calib][protocol]")
{
    TEST_ASSERT_EQUAL(ESP_OK, test_init_i2c());

    uint8_t target_addr = 0x68;
    if (i2c_master_probe(s_test_i2c_bus, 0x68, 50) != ESP_OK) {
        if (i2c_master_probe(s_test_i2c_bus, 0x69, 50) == ESP_OK) {
            target_addr = 0x69;
        }
    }

    imu_mpu9250_handle_t imu = NULL;
    imu_mpu9250_config_t cfg = {
        .i2c_bus = s_test_i2c_bus,
        .mpu_i2c_addr = target_addr,
        .accel_fs = IMU_MPU9250_ACCEL_FS_4G,
        .gyro_fs = IMU_MPU9250_GYRO_FS_500DPS,
        .timeout_ms = 100,
        .calib = {
            .accel_scale = {1.0f, 1.0f, 1.0f},
            .mag_soft_iron_scale = {1.0f, 1.0f, 1.0f}
        }
    };

    TEST_ASSERT_EQUAL(ESP_OK, imu_mpu9250_init(&cfg, &imu));

    /* Set stdin to non-blocking */
    int flags = fcntl(fileno(stdin), F_GETFL, 0);
    fcntl(fileno(stdin), F_SETFL, flags | O_NONBLOCK);

    printf("[READY] IMU Calibration Protocol ready. Awaiting commands...\n");
    fflush(stdout);

    char line_buf[128];
    size_t line_idx = 0;
    bool streaming_active = false;
    TickType_t last_stream_time = xTaskGetTickCount();
    const TickType_t stream_period = pdMS_TO_TICKS(20); /* 50 Hz default */

    bool keep_running = true;
    while (keep_running) {
        if (read_line_nonblocking(line_buf, sizeof(line_buf), &line_idx)) {
            if (strcmp(line_buf, "CALIB:PING") == 0) {
                printf("CALIB:PONG\n");
                fflush(stdout);
            } else if (strncmp(line_buf, "CALIB:STREAM:RAW:START", 22) == 0) {
                streaming_active = true;
                printf("CALIB:STREAM:STARTED\n");
                fflush(stdout);
            } else if (strcmp(line_buf, "CALIB:STOP") == 0) {
                streaming_active = false;
                printf("CALIB:STOPPED\n");
                fflush(stdout);
            } else if (strcmp(line_buf, "CALIB:EXIT") == 0) {
                printf("CALIB:EXITED\n");
                fflush(stdout);
                keep_running = false;
            }
        }

        if (streaming_active && (xTaskGetTickCount() - last_stream_time >= stream_period)) {
            last_stream_time = xTaskGetTickCount();
            imu_mpu9250_raw_data_t raw;
            if (imu_mpu9250_read_raw(imu, &raw) == ESP_OK) {
                printf("$CALIB,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d\n",
                       raw.accel_raw[0], raw.accel_raw[1], raw.accel_raw[2],
                       raw.gyro_raw[0], raw.gyro_raw[1], raw.gyro_raw[2],
                       raw.mag_raw[0], raw.mag_raw[1], raw.mag_raw[2],
                       raw.temp_raw);
                fflush(stdout);
            }
        }

        vTaskDelay(pdMS_TO_TICKS(5));
    }

    /* Restore blocking stdin */
    fcntl(fileno(stdin), F_SETFL, flags);
    imu_mpu9250_deinit(imu);
}

/**
 * @brief Test 3: Coupling of IMU Tier 2 calibration layer with Madgwick AHRS.
 */
TEST_CASE("imu_mpu9250_calibrated_ahrs", "[sensors][imu][ahrs]")
{
    TEST_ASSERT_EQUAL(ESP_OK, test_init_i2c());

    uint8_t target_addr = 0x68;
    if (i2c_master_probe(s_test_i2c_bus, 0x68, 50) != ESP_OK) {
        if (i2c_master_probe(s_test_i2c_bus, 0x69, 50) == ESP_OK) {
            target_addr = 0x69;
        }
    }

    imu_mpu9250_handle_t imu = NULL;
    imu_mpu9250_config_t imu_cfg = {
        .i2c_bus = s_test_i2c_bus,
        .mpu_i2c_addr = target_addr,
        .accel_fs = IMU_MPU9250_ACCEL_FS_4G,
        .gyro_fs = IMU_MPU9250_GYRO_FS_500DPS,
        .timeout_ms = 100,
        .calib = {
            .accel_bias_mps2 = {0.0f, 0.0f, 0.0f},
            .accel_scale = {1.0f, 1.0f, 1.0f},
            .gyro_bias_radps = {0.0f, 0.0f, 0.0f},
            .gyro_thermal_coeff = {0.0f, 0.0f, 0.0f},
            .temp_ref_deg_c = 25.0f,
            .mag_hard_iron_bias_ut = {0.0f, 0.0f, 0.0f},
            .mag_soft_iron_scale = {1.0f, 1.0f, 1.0f}
        }
    };

    TEST_ASSERT_EQUAL(ESP_OK, imu_mpu9250_init(&imu_cfg, &imu));

    att_madgwick_handle_t ahrs = NULL;
    att_madgwick_config_t ahrs_cfg = {
        .sample_period_s = 0.02f, /* 50 Hz */
        .beta = 0.05f,
        .remap = {
            .x_axis = { .source_axis = ATT_MADGWICK_AXIS_X, .sign = 1 },
            .y_axis = { .source_axis = ATT_MADGWICK_AXIS_Y, .sign = 1 },
            .z_axis = { .source_axis = ATT_MADGWICK_AXIS_Z, .sign = 1 },
        }
    };
    TEST_ASSERT_EQUAL(ATT_MADGWICK_OK, att_madgwick_init(&ahrs_cfg, &ahrs));

    ESP_LOGI(TAG, "Starting Calibrated AHRS Stream for 100 samples (50 Hz)...");
    ESP_LOGI(TAG, "Format: $ATT,q0,q1,q2,q3,roll,pitch,yaw,ax,ay,az,gx,gy,gz,temp");

    for (int i = 0; i < 100; i++) {
        imu_mpu9250_calib_data_t calib;
        TEST_ASSERT_EQUAL(ESP_OK, imu_mpu9250_read_calibrated(imu, &calib));

        /* Invert acceleration vector to align reaction force with downward gravity */
        float a_in[3] = { -calib.accel_mps2[0], -calib.accel_mps2[1], -calib.accel_mps2[2] };
        float g_in[3] = {  calib.gyro_radps[0],  calib.gyro_radps[1],  calib.gyro_radps[2] };
        float m_in[3] = {  calib.mag_ut[0],      calib.mag_ut[1],      calib.mag_ut[2] };

        att_madgwick_update_9dof(ahrs, g_in[0], g_in[1], g_in[2],
                                       a_in[0], a_in[1], a_in[2],
                                       m_in[0], m_in[1], m_in[2]);

        att_madgwick_euler_t euler;
        att_madgwick_get_euler_deg(ahrs, &euler);

        att_madgwick_quaternion_t q;
        att_madgwick_get_quaternion(ahrs, &q);

        printf("$ATT,%.4f,%.4f,%.4f,%.4f,%.2f,%.2f,%.2f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.1f\n",
               q.q0, q.q1, q.q2, q.q3,
               euler.roll, euler.pitch, euler.yaw,
               calib.accel_mps2[0], calib.accel_mps2[1], calib.accel_mps2[2],
               calib.gyro_radps[0], calib.gyro_radps[1], calib.gyro_radps[2],
               calib.temperature_deg_c);

        vTaskDelay(pdMS_TO_TICKS(20));
    }

    att_madgwick_deinit(ahrs);
    imu_mpu9250_deinit(imu);
}
