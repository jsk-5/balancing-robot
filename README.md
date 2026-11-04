# Balancing robot

ESP32 balancing-robot prototype with Arduino firmware and a 3D-printed chassis.

## Continue on another computer

1. Clone `https://github.com/jsk-5/balancing-robot.git` using Git or GitHub Desktop. Authenticate with a GitHub account that has repository access.
2. Open the cloned folder in Codex or VS Code. Install PlatformIO Core or the recommended PlatformIO IDE extension for VS Code.
3. Run `pio run -e denky32` from the repository root. PlatformIO installs the configured ESP32 platform and MPU9250 library.
4. For mechanical work, install Blender and open the sources in `models/blender/`. Printable exports are in `models/stl/`; model generation scripts are in `models/scripts/`.
5. Pull changes before starting work, then commit and push before switching computers.

## Firmware and wiring

`src/main.cpp` implements a nominal 200 Hz balance PID with filtered X-axis tilt estimation. All three accelerometer and gyro axes estimate gravity and tilt rate; the magnetometer provides separate filtered heading so motor magnetic interference cannot directly affect balance tilt. Hardware-timed motor steps, speed/acceleration limits, integral anti-windup, fall detection and sensor/watchdog stops are included. Gains require tuning on the assembled robot.

| Signal | ESP32 GPIO |
|---|---|
| Motor 1 STEP | 4 |
| Motor 1 DIR | 16 |
| Motor 2 STEP | 5 |
| Motor 2 DIR | 18 |
| MPU9250 SDA | 21 |
| MPU9250 SCL | 23 |

The MPU9250 uses I2C address `0x68`. Motors start **disarmed**. Hold the robot upright and stationary for startup gyro calibration, send `zero` to capture the supported balance pose, hold upright/still for 0.5 s, then `arm` to enable control. Send `stop` to stop motor steps. Motor 1 remains inverted and motor 2 non-inverted. Support the chassis with wheels clear for initial direction checks: both wheels must drive towards the lean. Hardware operation and PID gains remain unverified.

The physical wheel-speed cap has been removed. `limit 0` (the default) disables the optional speed cap; `limit N` sets a maximum of N STEP pulses/second per motor while disarmed. The 20 kHz step generator retains its 10000 pulses/s implementation ceiling. With 100 mm direct-drive wheels and 200 full steps/revolution, `limit 127` corresponds to about 0.1995 m/s; pulse counts describe commanded wheel speed, not measured robot motion. Default PID gains are Kp 50, Ki 0, Kd 12. Falls immediately cut all STEP pulses and latch the controller off until a manual upright rearm. Optional `MOTOR_ENABLE_PIN` control can also release holding torque when enable inputs are wired; it defaults to unwired (`-1`).

Build: `pio run -e denky32`. Upload to a connected board: `pio run -e denky32 -t upload`. Quiet recorder: `/home/joel/.platformio/penv/bin/python scripts/robot_monitor.py`. It saves timestamped sessions under `outputs/logs/` and shows only events and command replies. On this computer, use `/home/joel/.platformio/penv/bin/pio` if `pio` is not on PATH.

Measurement streaming is off by default. The PC recorder enables it at 115200 baud and saves filtered/raw tilt, angular rate, sensor readings, P/I/D acceleration terms, speed commands, limiting flags, loop timing and faults. Live commands such as `kp 50`, `ki 0`, `kd 12`, `target 0` and `status` support tuning. See [PID implementation, commands and tuning notes](docs/v0-0-1/10-pid-balancing-and-tuning.md) for gain units, filter settings, safety behavior and validation. Settings are not persisted across resets. The recorder accepts the same commands, including `stop`; `quit` or Ctrl+C requests a stop, disables streaming and closes the file. An ordinary serial monitor stays quiet unless `log 1` is explicitly enabled. Close any other serial monitor before starting the recorder.

`main_stepper.cpp` is a separate motor experiment, outside the default build. Its STEP/DIR pins (23/21) now conflict with the sensor wiring; do not run it with this wiring.

## Design status

See `docs/v0-0-1/` for component choices, prototype notes, the successful 2.0 mm perfboard pin fit, and wheel rubber-band groove models. The modular chassis has [M2 perfboard mounts](docs/v0-0-1/08-bolted-middle-plate.md) and a [zip-tie battery mounting and an underside MPU9250 mount](docs/v0-0-1/09-protected-battery-top.md). Physical testing of these revised parts and the grooved wheel remains pending.

Build output, temporary modeling work, and generated computer-specific editor settings are excluded from Git. Host C++ tests cover filter behavior and PID limiting/anti-windup; see the tuning notes for the test command. Hardware checks remain pending.
