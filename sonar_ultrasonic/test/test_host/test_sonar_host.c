/**
 * @file test_sonar_host.c
 * @brief Host unit tests for ultrasonic distance calculation.
 */

#include <stdio.h>
#include <assert.h>
#include <math.h>
#include "sonar_ultrasonic.h"

static void test_echo_to_distance(void)
{
    /* At 20 degC, v = 331.3 + 0.606 * 20 = 343.42 m/s */
    const float speed = 343.42f;

    /* 1000 us echo: (1000e-6 * 343.42) / 2 = 0.17171 m (~17.17 cm) */
    float dist = sonar_ultrasonic_echo_to_distance_m(1000, speed);
    assert(fabsf(dist - 0.17171f) < 1e-4f);

    /* 5830 us echo (~1 meter) */
    dist = sonar_ultrasonic_echo_to_distance_m(5824, speed);
    assert(fabsf(dist - 1.0f) < 0.01f);

    printf("[PASS] test_echo_to_distance (1000us -> %.4f m, 5824us -> %.4f m)\n",
           sonar_ultrasonic_echo_to_distance_m(1000, speed), dist);
}

static void test_initialization_bounds(void)
{
    sonar_ultrasonic_handle_t dev = NULL;
    sonar_ultrasonic_config_t config = {
        .trigger_gpio = 5,
        .echo_gpio = 18,
        .min_range_m = 0.02f,
        .max_range_m = 4.0f,
        .ambient_temp_c = 20.0f,
        .echo_timeout_us = 25000
    };

    assert(sonar_ultrasonic_init(NULL, &dev) == ESP_ERR_INVALID_ARG);
    assert(sonar_ultrasonic_init(&config, NULL) == ESP_ERR_INVALID_ARG);

    config.min_range_m = 0.0f;
    assert(sonar_ultrasonic_init(&config, &dev) == ESP_ERR_INVALID_ARG);
    config.min_range_m = 0.02f;

    config.max_range_m = 0.01f; /* max < min */
    assert(sonar_ultrasonic_init(&config, &dev) == ESP_ERR_INVALID_ARG);

    config.max_range_m = 4.0f;
    assert(sonar_ultrasonic_init(&config, &dev) == ESP_OK);
    assert(dev != NULL);
    assert(sonar_ultrasonic_deinit(dev) == ESP_OK);

    printf("[PASS] test_initialization_bounds\n");
}

int main(void)
{
    printf("--- Running Host Tests for sonar_ultrasonic ---\n");
    test_echo_to_distance();
    test_initialization_bounds();
    printf("--- All sonar_ultrasonic host tests passed successfully! ---\n");
    return 0;
}
