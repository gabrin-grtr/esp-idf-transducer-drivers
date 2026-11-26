# ESP-IDF Transducer Drivers

Collection of ESP-IDF drivers for physical sensors and actuators used in embedded systems and robotics.

**Tags:** `esp-idf`, `esp32`, `transducers`, `sensors`, `actuators`, `bldc`, `h-bridge`, `servo`, `imu`, `mpu9250`, `gnss`, `ublox`, `ultrasonic`

## Included Components

| Component | Category | Description |
| :--- | :--- | :--- |
| `bldc_nidec24h` | Actuator | Controls Nidec 24H BLDC motor speed (requires hardware encoder tap; see its README) |
| `motor_hbridge` | Actuator | Controls direction and speed of DC motors via an H-bridge |
| `servo_motor` | Actuator | Positions RC servomotors at physical angles |
| `imu_mpu9250` | Sensor | Reads acceleration, angular rate, magnetic field, and temperature over I2C |
| `gnss_ublox_neo6m` | Sensor | Reads position and satellite status from u-blox NEO-6M receivers over I2C |
| `sonar_ultrasonic` | Sensor | Measures frontal distance in meters with ultrasonic sensors |

## Specifications

* Framework: ESP-IDF 5.2 or higher
* Units: International System (m, m/s², rad, rad/s, uT, °C, RPM)

## Quick Start

Add the repository path to `EXTRA_COMPONENT_DIRS` in your ESP-IDF project's root `CMakeLists.txt`:

```cmake
list(APPEND EXTRA_COMPONENT_DIRS "path/to/esp-idf-transducer-drivers")
```

### Host Unit Tests

Each component includes decoupled logic tests in `test/test_host`:

```bash
for d in */test/test_host; do
  b="build_$(basename $(dirname $(dirname "$d")))"
  cmake -S "$d" -B "$b"
  cmake --build "$b"
  ctest --test-dir "$b" --output-on-failure
done
```

## License and Contact

Distributed under the Apache-2.0 license (see `LICENSE`).

* Author: Gabriel Rincon (Gartur)
* Email: `gabrin.grtr@gmail.com`
* GitHub: https://github.com/gabrin-grtr
