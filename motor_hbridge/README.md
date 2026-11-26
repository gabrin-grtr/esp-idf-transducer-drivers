# H-Bridge DC Motor Driver

Controls dual-input DC motors using normalized commands between -1.0 and +1.0.

## Features

* Compensates for initial static friction deadband.
* Smooths sudden duty-cycle changes with a slew-rate limiter.
* Provides active braking and passive coasting modes.

## Specifications

* Header: `include/motor_hbridge.h`
* ESP-IDF dependencies: `esp_driver_ledc`, `esp_driver_gpio`, `esp_timer`, `log`
* Input range: `[-1.0, +1.0]`

## Quick Start

```c
#include "motor_hbridge.h"

motor_hbridge_config_t cfg = {
    .in1_gpio = 10, .in2_gpio = 11,
    .timer_num = LEDC_TIMER_0, .in1_channel = LEDC_CHANNEL_0,
    .in2_channel = LEDC_CHANNEL_1, .speed_mode = LEDC_LOW_SPEED_MODE,
    .deadband = 0.08f, .max_duty_slew_rate = 4.0f, .pwm_freq_hz = 20000,
};
motor_hbridge_handle_t motor = NULL;
motor_hbridge_init(&cfg, &motor);
motor_hbridge_set_effort(motor, 0.50f);
```

### Multi-Instance Example (Two Motors Sharing a Timer)

```c
motor_hbridge_config_t cfg_a = {
    .in1_gpio = 10, .in2_gpio = 11,
    .timer_num = LEDC_TIMER_0, .in1_channel = LEDC_CHANNEL_0,
    .in2_channel = LEDC_CHANNEL_1, .speed_mode = LEDC_LOW_SPEED_MODE,
    .deadband = 0.08f, .max_duty_slew_rate = 4.0f, .pwm_freq_hz = 20000,
};
motor_hbridge_config_t cfg_b = cfg_a;
cfg_b.in1_gpio = 12; cfg_b.in2_gpio = 13;
cfg_b.in1_channel = LEDC_CHANNEL_2; cfg_b.in2_channel = LEDC_CHANNEL_3;

motor_hbridge_handle_t motor_a = NULL, motor_b = NULL;
motor_hbridge_init(&cfg_a, &motor_a);
motor_hbridge_init(&cfg_b, &motor_b);
motor_hbridge_set_effort(motor_a, 0.50f);
motor_hbridge_set_effort(motor_b, -0.50f);
```

Host unit tests:

```bash
cmake -S test/test_host -B build_host
cmake --build build_host
ctest --test-dir build_host --output-on-failure
```
