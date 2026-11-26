/**
 * @file sonar_ultrasonic_types.h
 * @brief Local isolated payload types for Ultrasonic Distance Sensor.
 */

#pragma once

#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief Ultrasonic measurement payload.
 */
typedef struct {
    float distance_m;       /**< Measured distance [m] */
    uint32_t echo_time_us;  /**< Measured round-trip echo pulse duration [us] */
    uint64_t timestamp_us;  /**< Timestamp of reading [us] */
    bool is_valid;          /**< True if measurement is within [min_range_m, max_range_m] */
} sonar_ultrasonic_data_t;

/**
 * @brief Ultrasonic sensor health telemetry.
 */
typedef struct {
    uint32_t total_pings;         /**< Total trigger pings dispatched */
    uint32_t timeout_count;       /**< Number of echo timeouts */
    uint32_t out_of_range_count;  /**< Number of out-of-range echoes */
} sonar_ultrasonic_telemetry_t;

#ifdef __cplusplus
}
#endif

