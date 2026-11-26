/**
 * @file motor_hbridge_types.h
 * @brief Local isolated payload types for Generic H-Bridge DC Motor Driver.
 */

#pragma once

#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief Operational telemetry for H-Bridge DC motor.
 */
typedef struct {
    float commanded_duty;           /**< Commanded duty cycle [-1.0, +1.0] */
    bool is_braking;                /**< Active brake state */
    uint32_t slew_limit_events;     /**< Rate limiter activation counter */
} motor_hbridge_telemetry_t;

#ifdef __cplusplus
}
#endif

