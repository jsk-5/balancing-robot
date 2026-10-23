# Balancing robot

ESP32 balancing-robot prototype with Arduino firmware and a 3D-printed chassis.

## Continue on another computer

1. Clone `https://github.com/jsk-5/balancing-robot.git` using Git or GitHub Desktop. Authenticate with a GitHub account that has repository access.
2. Open the cloned folder in Codex or VS Code. Install PlatformIO Core or the recommended PlatformIO IDE extension for VS Code.
3. Run `pio run -e denky32` from the repository root. PlatformIO installs the configured ESP32 platform and MPU9250 library.
4. For mechanical work, install Blender and open the sources in `models/blender/`. Printable exports are in `models/stl/`; model generation scripts are in `models/scripts/`.
5. Pull changes before starting work, then commit and push before switching computers.

## Firmware and wiring

`src/main.cpp` is the active firmware. It calibrates the MPU9250 while stationary, filters and integrates gyro Z readings, and drives a stepper to follow the measured rotation. Balancing control is still under development.

| Signal | ESP32 GPIO |
|---|---|
| Stepper STEP | 23 |
| Stepper DIR | 5 |
| MPU9250 SDA | 21 |
| MPU9250 SCL | 22 |

The MPU9250 uses I2C address `0x68`. Serial telemetry runs at 115200 baud. Keep the sensor still during startup calibration. Secure the prototype and verify wiring before motor tests.

Build: `pio run -e denky32`. Upload to a connected board: `pio run -e denky32 -t upload`. Monitor: `pio device monitor -b 115200`.

`main_stepper.cpp` is a separate motor experiment, outside the default build. It uses GPIO 21 for direction, unlike the active firmware.

## Design status

See `docs/v0-0-1/` for component choices, prototype notes, the successful 2.0 mm perfboard pin fit, and wheel rubber-band groove models. Perfboard mount integration into the chassis and physical testing of the grooved wheel remain pending.

Build output, temporary modeling work, and generated computer-specific editor settings are excluded from Git. No automated test suites are implemented yet; hardware checks cover sensor startup, stationary calibration, rotation response, and motor direction.
