/**
 * @file servo_motor_types.h
 * @brief Local isolated payload types for Precision Servomotor Driver.
 */

#pragma once

#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief Operational telemetry for servomotor.
 */
typedef struct {
    float commanded_angle_rad;      /**< Commanded angle [rad] */
    float commanded_angle_deg;      /**< Commanded angle [deg] */
    uint32_t active_pulse_width_us; /**< Current pulse width in microseconds */
    bool was_clamped;               /**< True if last command was clamped to bounds */
} servo_motor_telemetry_t;

#ifdef __cplusplus
}
#endif

