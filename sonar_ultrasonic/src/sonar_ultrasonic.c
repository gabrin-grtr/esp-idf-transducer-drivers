/**
 * @file sonar_ultrasonic.c
 * @brief Implementation of Ultrasonic Distance Sensor Driver.
 */

#include "sonar_ultrasonic.h"
#include <string.h>
#include <stdlib.h>

#if defined(ESP_PLATFORM)
#include "esp_timer.h"
#include "esp_rom_sys.h"
#include "driver/gpio.h"
#endif

struct sonar_ultrasonic_t {
    gpio_num_t trigger_gpio;
    gpio_num_t echo_gpio;
    float min_range_m;
    float max_range_m;
    float speed_of_sound_mps;
    uint32_t echo_timeout_us;

    sonar_ultrasonic_telemetry_t telemetry;
    bool is_initialized;
};

float sonar_ultrasonic_echo_to_distance_m(uint32_t echo_us, float speed_of_sound_mps)
{
    /* Distance = (time_in_seconds * speed) / 2 */
    return ((float)echo_us * 1e-6f * speed_of_sound_mps) * 0.5f;
}

esp_err_t sonar_ultrasonic_init(const sonar_ultrasonic_config_t *config, sonar_ultrasonic_handle_t *ret_handle)
{
    if (config == NULL || ret_handle == NULL) {
        return ESP_ERR_INVALID_ARG;
    }

    if (config->min_range_m <= 0.0f || config->max_range_m <= config->min_range_m) {
        return ESP_ERR_INVALID_ARG;
    }

    struct sonar_ultrasonic_t *dev = (struct sonar_ultrasonic_t *)calloc(1, sizeof(struct sonar_ultrasonic_t));
    if (dev == NULL) {
        return ESP_ERR_NO_MEM;
    }

    dev->trigger_gpio = config->trigger_gpio;
    dev->echo_gpio = config->echo_gpio;
    dev->min_range_m = config->min_range_m;
    dev->max_range_m = config->max_range_m;
    dev->echo_timeout_us = (config->echo_timeout_us > 0) ? config->echo_timeout_us : 25000; /* 25 ms (~4.3m) */

    /* Speed of sound at ambient temperature: v = 331.3 + 0.606 * T [m/s] */
    const float temp = (config->ambient_temp_c >= -40.0f && config->ambient_temp_c <= 85.0f) ? config->ambient_temp_c : 20.0f;
    dev->speed_of_sound_mps = 331.3f + (0.606f * temp);

#if defined(ESP_PLATFORM)
    gpio_config_t trig_cfg = {
        .pin_bit_mask = (1ULL << dev->trigger_gpio),
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_ENABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    gpio_config(&trig_cfg);
    gpio_set_level(dev->trigger_gpio, 0);

    gpio_config_t echo_cfg = {
        .pin_bit_mask = (1ULL << dev->echo_gpio),
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_ENABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    gpio_config(&echo_cfg);
#endif

    dev->is_initialized = true;
    *ret_handle = dev;
    return ESP_OK;
}

esp_err_t sonar_ultrasonic_deinit(sonar_ultrasonic_handle_t dev)
{
    if (dev == NULL) {
        return ESP_ERR_INVALID_ARG;
    }

    dev->is_initialized = false;
    free(dev);
    return ESP_OK;
}

esp_err_t sonar_ultrasonic_measure(sonar_ultrasonic_handle_t dev, sonar_ultrasonic_data_t *data)
{
    if (dev == NULL || data == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    if (!dev->is_initialized) {
        return ESP_ERR_INVALID_STATE;
    }

    dev->telemetry.total_pings++;

#if defined(ESP_PLATFORM)
    /* 1. Generate 10 microsecond trigger pulse */
    gpio_set_level(dev->trigger_gpio, 0);
    esp_rom_delay_us(4);
    gpio_set_level(dev->trigger_gpio, 1);
    esp_rom_delay_us(10);
    gpio_set_level(dev->trigger_gpio, 0);

    /* 2. Wait for echo pin to go HIGH */
    int64_t start_wait = esp_timer_get_time();
    while (gpio_get_level(dev->echo_gpio) == 0) {
        if ((esp_timer_get_time() - start_wait) > (int64_t)dev->echo_timeout_us) {
            dev->telemetry.timeout_count++;
            data->is_valid = false;
            return ESP_ERR_TIMEOUT;
        }
    }

    /* 3. Measure duration while echo pin stays HIGH */
    int64_t pulse_start = esp_timer_get_time();
    while (gpio_get_level(dev->echo_gpio) == 1) {
        if ((esp_timer_get_time() - pulse_start) > (int64_t)dev->echo_timeout_us) {
            dev->telemetry.timeout_count++;
            data->is_valid = false;
            return ESP_ERR_TIMEOUT;
        }
    }
    int64_t pulse_end = esp_timer_get_time();

    uint32_t echo_duration_us = (uint32_t)(pulse_end - pulse_start);
    float dist = sonar_ultrasonic_echo_to_distance_m(echo_duration_us, dev->speed_of_sound_mps);

    data->echo_time_us = echo_duration_us;
    data->distance_m = dist;
    data->timestamp_us = (uint64_t)pulse_end;

    if (dist >= dev->min_range_m && dist <= dev->max_range_m) {
        data->is_valid = true;
    } else {
        data->is_valid = false;
        dev->telemetry.out_of_range_count++;
    }
#else
    memset(data, 0, sizeof(sonar_ultrasonic_data_t));
#endif

    return ESP_OK;
}

esp_err_t sonar_ultrasonic_get_telemetry(sonar_ultrasonic_handle_t dev, sonar_ultrasonic_telemetry_t *telemetry)
{
    if (dev == NULL || telemetry == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    if (!dev->is_initialized) {
        return ESP_ERR_INVALID_STATE;
    }

    *telemetry = dev->telemetry;
    return ESP_OK;
}
