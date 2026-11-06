# Balancing robot

ESP32 balancing-robot prototype with Arduino firmware and a 3D-printed chassis.

## Continue on another computer

1. Clone `https://github.com/jsk-5/balancing-robot.git` using Git or GitHub Desktop. Authenticate with a GitHub account that has repository access.
2. Open the cloned folder in Codex or VS Code. Install PlatformIO Core or the recommended PlatformIO IDE extension for VS Code.
3. Run `pio run -e denky32` from the repository root. PlatformIO installs the configured ESP32 platform and MPU9250 library.
4. For mechanical work, install Blender and open the sources in `models/blender/`. Printable exports are in `models/stl/`; model generation scripts are in `models/scripts/`.
5. Pull changes before starting work, then commit and push before switching computers.

## Python environment

With uv installed, run `make` (or `make setup`) from the repository root. This creates `.venv` and installs the recorder and plotting dependencies declared in `pyproject.toml` using `uv sync`. Dependency versions are recorded in `uv.lock`. Qt support is included so Matplotlib can open a plot window on the desktop. Run `make setup` again after dependencies change. You can also run `uv sync` directly with the default environment. To create only the environment, use `make venv`. You can override the interpreter or location, for example `make setup PYTHON=python3.12 VENV=outputs/python-env`.

Use `.venv/bin/python scripts/robot_monitor.py --plot` to record a session with live graphs and `.venv/bin/python scripts/plot_telemetry.py` to plot the latest saved log. Alternatively, activate the environment with `source .venv/bin/activate` and use `python` normally. The default `.venv/` directory is ignored by Git.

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

The MPU9250 uses I2C address `0x68`. Motors start **disarmed**. Lay the robot still on its front or back for startup gyro calibration. Once calibration completes, stand it upright and hold still for 0.5 s: it automatically starts balancing once at target **0°**. Send `stop` to cancel the pending start or stop balancing. After a fall or an IMU range/freefall stop from active balancing, returning it upright and still for 0.5 s automatically rearms at the current target. Explicit `stop`, other faults and Bluetooth-owner loss keep it stopped until manual `arm` or a fresh calibration. A new successful `calibrate` creates a new one-time automatic start. `zero` is not needed for this flow. See [lying calibration and automatic starting](docs/v0-0-1/12-lying-calibration-auto-arm.md), including Bluetooth connection ownership. Motor 1 remains inverted and motor 2 non-inverted. Support the chassis with wheels clear for initial direction checks: both wheels must drive towards the lean. Hardware operation and PID gains remain unverified.

The physical wheel-speed cap has been removed. `limit 0` (the default) disables the optional speed cap; `limit N` sets a maximum of N STEP pulses/second per motor while disarmed. The 20 kHz step generator retains its 10000 pulses/s implementation ceiling. With 100 mm direct-drive wheels, 200 full steps/revolution and 1/8 microstepping, `limit 1000` corresponds to about 0.1963 m/s; pulse counts describe commanded wheel speed, not measured robot motion. Current source defaults are Kp 1400, Ki 0, Kd 70; these are experimental gains, not a validated stable tune. Falls immediately cut all STEP pulses and latch the controller off until a manual upright rearm. Optional `MOTOR_ENABLE_PIN` control can also release holding torque when enable inputs are wired; it defaults to unwired (`-1`).

Build: `pio run -e denky32`. Upload to a connected board: `pio run -e denky32 -t upload`. On this computer, use `/home/joel/.platformio/penv/bin/pio` if `pio` is not on PATH.

## Live telemetry

After uploading the firmware, start the laptop monitor with live graphs:

```sh
.venv/bin/python scripts/robot_monitor.py --plot
```

It subscribes to 10 Hz CSV telemetry over USB, writes measurements and events continuously to a timestamped `outputs/logs/*.log`, and opens a scrolling 30-second graph of tilt/target, angular rate, PID terms and wheel-speed command/estimate/target. Graphing runs separately from communication so drawing cannot delay Bluetooth heartbeats. Closing the graph leaves the monitor running; type `quit` in the terminal or press Ctrl+C to request motor stop and close the session. Duration expiry and keyboard EOF also request stop. Use `--no-input` for unattended recording, and omit `--plot` for logging without a window.

Type tuning commands such as `kp 50`, `ki 0`, `kd 12`, `target 0` and `status` in the monitor. Settings are not persisted across resets. The monitor enables streaming with `log 1`; `log 0` pauses it. There is no on-robot RAM capture or download step; balance control still runs at 200 Hz. The 10 Hz graphs may miss short transients, and congested output can drop telemetry (`dropped_logs`). Recordings retain only samples received by the laptop.

Plot a saved log with `.venv/bin/python scripts/plot_telemetry.py`, optionally passing a log filename. Add `--output outputs/plots/pid.png` to save a figure without a window. `scripts/plot_capture.py` remains available only for historical `.capture.csv` recordings from older firmware. See [live telemetry notes](docs/v0-0-1/15-live-telemetry.md) and [PID commands and tuning](docs/v0-0-1/10-pid-balancing-and-tuning.md).

`main_stepper.cpp` is a separate motor experiment, outside the default build. Its STEP/DIR pins (23/21) now conflict with the sensor wiring; do not run it with this wiring.

## Zero-velocity control

Velocity control is enabled by default with a target of **0 m/s**. A slower controller estimates wheel speed from emitted motor pulses and adjusts the balance target by up to ±5° to reduce drifting. `target` remains the neutral balance angle; it can differ slightly from sensor 0° on the assembled robot. This is an estimate without encoders, so missed steps or slipping cannot be detected. Use `status` to inspect velocity and the effective angle, or `stop`, `velocity 0`, `arm` to compare angle-only balancing. See [velocity tuning and recording fields](docs/v0-0-1/13-estimated-velocity-control.md). See the [push-recovery tuning journal and graphs](docs/v0-0-1/14-velocity-push-recovery-tuning.md) for the hardware trials behind the current gains. The new 5° lean cap still requires hardware validation.

## Bluetooth tuning

The ESP32 now advertises as **BalanceRobot** using Bluetooth Classic serial. Pair it with your laptop, then run `.venv/bin/python scripts/robot_monitor.py --bluetooth AA:BB:CC:DD:EE:FF` with its actual Bluetooth address. Alternatively, use `--bluetooth-port /dev/rfcomm0` or a paired Windows COM port. The USB monitor command is unchanged.

Sensor/PID control runs in a dedicated 200 Hz task on core 1; Bluetooth IO runs on core 0 through bounded queues. The monitor maintains a heartbeat: a Bluetooth-armed session stops if the link closes or heartbeats expire after 1.5 seconds, and reconnecting never automatically rearms. `status` includes timing and heap diagnostics. Add `--plot` to either Bluetooth monitor command for live graphs. Measurements are streamed directly to the laptop at 10 Hz. See [Bluetooth setup, timing checks and validation](docs/v0-0-1/11-bluetooth-tuning.md). Firmware compilation and host tests pass; radio operation and timing on the assembled robot still need hardware validation.

## Design status

See `docs/v0-0-1/` for component choices, prototype notes, the successful 2.0 mm perfboard pin fit, and wheel rubber-band groove models. The modular chassis has [M2 perfboard mounts](docs/v0-0-1/08-bolted-middle-plate.md) and a [zip-tie battery mounting and an underside MPU9250 mount](docs/v0-0-1/09-protected-battery-top.md). Physical testing of these revised parts and the grooved wheel remains pending.

Build output, temporary modeling work, and generated computer-specific editor settings are excluded from Git. Host C++ tests cover filter behavior and PID limiting/anti-windup; see the tuning notes for the test command. Hardware checks remain pending.
