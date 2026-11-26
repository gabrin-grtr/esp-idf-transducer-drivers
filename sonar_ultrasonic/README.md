# Ultrasonic Distance Sensor Driver

Measures frontal distance in meters from ultrasonic echo pulse timing.

## Features

* Adjusts the speed of sound using configured ambient temperature.
* Clamps out-of-range readings and guards against blocking timeouts.
* Reports sensor health status to detect hardware disconnections.

## Specifications

* Header: `include/sonar_ultrasonic.h`
* ESP-IDF dependencies: `esp_driver_gpio`, `esp_timer`, `log`
* Output: distance in meters

## Quick Start

```c
#include "sonar_ultrasonic.h"

sonar_ultrasonic_config_t cfg = {
    .trigger_gpio = 8, .echo_gpio = 9,
    .min_range_m = 0.02f, .max_range_m = 4.0f,
    .ambient_temp_c = 22.0f, .echo_timeout_us = 25000,
};
sonar_ultrasonic_handle_t sonar = NULL;
sonar_ultrasonic_init(&cfg, &sonar);

sonar_ultrasonic_data_t reading = {0};
sonar_ultrasonic_measure(sonar, &reading);
```

### Multi-Instance Example (Two Independent Sensors)

```c
sonar_ultrasonic_config_t cfg_left = {
    .trigger_gpio = 8, .echo_gpio = 9,
    .min_range_m = 0.02f, .max_range_m = 4.0f,
    .ambient_temp_c = 22.0f, .echo_timeout_us = 25000,
};
sonar_ultrasonic_config_t cfg_right = cfg_left;
cfg_right.trigger_gpio = 10; cfg_right.echo_gpio = 11;

sonar_ultrasonic_handle_t sonar_l = NULL, sonar_r = NULL;
sonar_ultrasonic_init(&cfg_left, &sonar_l);
sonar_ultrasonic_init(&cfg_right, &sonar_r);

sonar_ultrasonic_data_t d_l = {0}, d_r = {0};
sonar_ultrasonic_measure(sonar_l, &d_l);
sonar_ultrasonic_measure(sonar_r, &d_r);
```

Host unit tests:

```bash
cmake -S test/test_host -B build_host
cmake --build build_host
ctest --test-dir build_host --output-on-failure
```
