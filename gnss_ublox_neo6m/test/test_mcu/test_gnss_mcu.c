/**
 * @file test_gnss_mcu.c
 * @brief ESP-IDF Unity-compliant MCU tests for GNSS u-blox NEO-6M Receiver via I2C (DDC).
 *
 * Implements:
 *   0. "gnss_i2c_probe": Hardware diagnostic probing I2C address 0x42 on GPIO 15 (SDA) & 16 (SCL).
 *   1. "gnss_ublox_raw_stream": Raw byte stream ingestion from registers 0xFD/0xFF.
 *   2. "gnss_ublox_telemetry_protocol": Formatted telemetry stream for map visualization ($GPS,...).
 *   3. "gnss_ublox_dashboard": Real-time diagnostic terminal monitor.
 */

#include <stdio.h>
#include <string.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "driver/gpio.h"
#include "driver/i2c_master.h"
#include "soc/gpio_num.h"
#include "unity.h"

#include <fcntl.h>

#include "gnss_ublox_neo6m.h"

static const char *TAG = "TEST_GNSS_MCU";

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

#define I2C_PORT_NUM            I2C_NUM_0
#define I2C_MASTER_SDA_IO       GPIO_NUM_15
#define I2C_MASTER_SCL_IO       GPIO_NUM_16
#define I2C_MASTER_FREQ_HZ      100000
#define GNSS_I2C_ADDR           0x42

static i2c_master_bus_handle_t s_gnss_i2c_bus = NULL;

static esp_err_t test_init_gnss_i2c(void)
{
    if (s_gnss_i2c_bus != NULL) {
        return ESP_OK;
    }

    ESP_LOGI(TAG, "Initializing I2C Master Bus for GNSS: SDA=GPIO%d, SCL=GPIO%d, Freq=%d Hz",
             I2C_MASTER_SDA_IO, I2C_MASTER_SCL_IO, I2C_MASTER_FREQ_HZ);

    i2c_master_bus_config_t bus_cfg = {
        .i2c_port = I2C_PORT_NUM,
        .sda_io_num = I2C_MASTER_SDA_IO,
        .scl_io_num = I2C_MASTER_SCL_IO,
        .clk_source = I2C_CLK_SRC_DEFAULT,
        .glitch_ignore_cnt = 7,
        .flags.enable_internal_pullup = true,
    };

    esp_err_t err = i2c_new_master_bus(&bus_cfg, &s_gnss_i2c_bus);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Failed creating I2C master bus: %s (0x%x)", esp_err_to_name(err), err);
    }
    return err;
}

/**
 * @brief Diagnostic Test 0: Probe u-blox NEO-6M at I2C address 0x42.
 */
TEST_CASE("gnss_i2c_probe", "[sensors][gnss][i2c][probe]")
{
    TEST_ASSERT_EQUAL(ESP_OK, test_init_gnss_i2c());

    ESP_LOGI(TAG, "Probing u-blox NEO-6M at I2C address 0x%02X...", GNSS_I2C_ADDR);
    esp_err_t err = i2c_master_probe(s_gnss_i2c_bus, GNSS_I2C_ADDR, 200);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "u-blox GNSS not responding at address 0x%02X! Check SDA (GPIO%d), SCL (GPIO%d), and VCC/GND.",
                 GNSS_I2C_ADDR, I2C_MASTER_SDA_IO, I2C_MASTER_SCL_IO);
    }
    TEST_ASSERT_EQUAL_MESSAGE(ESP_OK, err, "u-blox NEO-6M not detected on I2C bus!");
    ESP_LOGI(TAG, "u-blox NEO-6M successfully acknowledged probe at address 0x%02X!", GNSS_I2C_ADDR);
}

/**
 * @brief Test 1: Raw byte stream reading from register 0xFD/0xFF over I2C.
 */
TEST_CASE("gnss_ublox_raw_stream", "[sensors][gnss][raw][i2c]")
{
    TEST_ASSERT_EQUAL(ESP_OK, test_init_gnss_i2c());

    gnss_ublox_handle_t dev = NULL;
    gnss_ublox_config_t config = {
        .i2c_bus = s_gnss_i2c_bus,
        .device_address = GNSS_I2C_ADDR,
        .scl_speed_hz = I2C_MASTER_FREQ_HZ,
        .min_cn0_threshold_dbhz = 25.0f,
        .min_satellites_threshold = 4,
        .disconnect_timeout_ms = 3000
    };

    TEST_ASSERT_EQUAL(ESP_OK, gnss_ublox_init(&config, &dev));

    ESP_LOGI(TAG, "Streaming and polling GNSS I2C packets for 5 seconds...");
    TickType_t start = xTaskGetTickCount();

    while ((xTaskGetTickCount() - start) < pdMS_TO_TICKS(5000)) {
        gnss_ublox_poll(dev, 50);
        vTaskDelay(pdMS_TO_TICKS(50));
    }

    gnss_ublox_deinit(dev);
}

/**
 * @brief Test 2: Formatted telemetry stream for Python map visualization ($GPS,...).
 */
TEST_CASE("gnss_ublox_telemetry_protocol", "[sensors][gnss][telemetry][i2c]")
{
    TEST_ASSERT_EQUAL(ESP_OK, test_init_gnss_i2c());

    gnss_ublox_handle_t dev = NULL;
    gnss_ublox_config_t config = {
        .i2c_bus = s_gnss_i2c_bus,
        .device_address = GNSS_I2C_ADDR,
        .scl_speed_hz = I2C_MASTER_FREQ_HZ,
        .min_cn0_threshold_dbhz = 25.0f,
        .min_satellites_threshold = 4,
        .disconnect_timeout_ms = 3000
    };

    TEST_ASSERT_EQUAL(ESP_OK, gnss_ublox_init(&config, &dev));

    /* Set stdin to non-blocking */
    int flags = fcntl(fileno(stdin), F_GETFL, 0);
    fcntl(fileno(stdin), F_SETFL, flags | O_NONBLOCK);

    printf("[READY] GNSS Telemetry Protocol ready. Awaiting commands...\n");
    printf("[INFO] Format: $GPS,lat,lon,alt,speed,heading,sats,cn0,fix_type,quality,pos_valid,fsm_state\n");
    fflush(stdout);

    char line_buf[128];
    size_t line_idx = 0;
    bool streaming_active = true;
    TickType_t last_stream_time = xTaskGetTickCount();
    const TickType_t stream_period = pdMS_TO_TICKS(100); /* 10 Hz */

    bool keep_running = true;
    while (keep_running) {
        if (read_line_nonblocking(line_buf, sizeof(line_buf), &line_idx)) {
            if (strcmp(line_buf, "GNSS:PING") == 0) {
                printf("GNSS:PONG\n");
                fflush(stdout);
            } else if (strncmp(line_buf, "GNSS:STREAM:START", 17) == 0) {
                streaming_active = true;
                printf("GNSS:STREAM:STARTED\n");
                fflush(stdout);
            } else if (strcmp(line_buf, "GNSS:STOP") == 0) {
                streaming_active = false;
                printf("GNSS:STOPPED\n");
                fflush(stdout);
            } else if (strcmp(line_buf, "GNSS:EXIT") == 0) {
                printf("GNSS:EXITED\n");
                fflush(stdout);
                keep_running = false;
            }
        }

        /* Continuously poll hardware receiver */
        gnss_ublox_poll(dev, 20);

        if (streaming_active && (xTaskGetTickCount() - last_stream_time >= stream_period)) {
            last_stream_time = xTaskGetTickCount();
            gnss_telemetry_t telem;
            gnss_ublox_get_telemetry(dev, &telem);

            /* Format: $GPS,lat,lon,alt,speed,heading,sats,cn0,fix_type,quality,pos_valid,fsm_state */
            printf("$GPS,%.7f,%.7f,%.2f,%.2f,%.1f,%d,%.1f,%d,%d,%d,%d\n",
                   telem.latitude_deg,
                   telem.longitude_deg,
                   telem.altitude_m,
                   telem.speed_mps,
                   telem.heading_deg,
                   telem.satellites_used,
                   telem.avg_cn0_dbhz,
                   (int)telem.fix_type,
                   (int)telem.quality,
                   telem.position_valid ? 1 : 0,
                   (int)telem.state);
            fflush(stdout);
        }

        vTaskDelay(pdMS_TO_TICKS(10));
    }

    /* Restore blocking stdin */
    fcntl(fileno(stdin), F_SETFL, flags);
    gnss_ublox_deinit(dev);
}

/**
 * @brief Test 3: Real-time diagnostic terminal monitor (like original test).
 */
TEST_CASE("gnss_ublox_dashboard", "[sensors][gnss][dashboard][i2c]")
{
    TEST_ASSERT_EQUAL(ESP_OK, test_init_gnss_i2c());

    gnss_ublox_handle_t dev = NULL;
    gnss_ublox_config_t config = {
        .i2c_bus = s_gnss_i2c_bus,
        .device_address = GNSS_I2C_ADDR,
        .scl_speed_hz = I2C_MASTER_FREQ_HZ,
        .min_cn0_threshold_dbhz = 25.0f,
        .min_satellites_threshold = 4,
        .disconnect_timeout_ms = 3000
    };

    TEST_ASSERT_EQUAL(ESP_OK, gnss_ublox_init(&config, &dev));

    printf("================================================\n");
    printf("        DIAGNOSTICO COMPLETO GNSS NEO-6M (I2C)  \n");
    printf("================================================\n\n");

    for (int i = 0; i < 60; i++) {
        gnss_ublox_poll(dev, 50);

        gnss_telemetry_t t;
        gnss_ublox_get_telemetry(dev, &t);

        const char *fix_str = (t.fix_type == GNSS_FIX_3D) ? "3D FIX [LOCKED]" :
                              (t.fix_type == GNSS_FIX_2D) ? "2D FIX [LOCKED]" : "NO FIX [WAITING]";

        const char *fsm_str = (t.state == GNSS_STATE_SCANNING_SATELLITES) ? "SCANNING" :
                              (t.state == GNSS_STATE_CONNECTING) ? "CONNECTING" :
                              (t.state == GNSS_STATE_STREAMING) ? "STREAMING" : "DISCONNECT";

        printf("Estado Fix : %s (FSM: %s)\n", fix_str, fsm_str);
        printf("Satellites : Used: %d | In View: %d\n", t.satellites_used, t.satellites_in_view);
        printf("RF Signal  : C/N0: %.1f dBHz\n", t.avg_cn0_dbhz);
        printf("Position   : Lat: % 11.7f deg | Lon: % 11.7f deg\n", t.latitude_deg, t.longitude_deg);
        printf("Kinematics : Alt: %.1f m | Vel: %.2f m/s | Course: %.1f deg\n",
               t.altitude_m, t.speed_mps, t.heading_deg);
        printf("------------------------------------------------\n");
        fflush(stdout);

        vTaskDelay(pdMS_TO_TICKS(500));
    }

    gnss_ublox_deinit(dev);
}
