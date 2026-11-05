# PID balancing and tuning — 3 November 2026

Bluetooth tuning, dedicated control-task scheduling, link-loss stops and added timing diagnostics are described in [Bluetooth PID tuning](11-bluetooth-tuning.md). Startup now uses [lying-down calibration and a one-time automatic upright start at target 0°](12-lying-calibration-auto-arm.md). The USB commands remain available. [Estimated velocity control](13-estimated-velocity-control.md) now adds a default 0 m/s target and extends the capture format to version 2; the PC tools also accept old recordings.

## Wiring and implementation

`src/main.cpp` controls both STEP/DIR drivers. Motor 1 uses STEP GPIO 4 and DIR GPIO 16, with its direction inverted; motor 2 uses STEP GPIO 5 and DIR GPIO 18, without inversion. The MPU9250 uses SDA GPIO 21, SCL GPIO 23 and address `0x68`. Sensor X acceleration changes with forward/backward lean. The existing wiring does not connect driver ENABLE pins. Every disarm immediately gates the timer output and forces both STEP pins low, bypassing acceleration limits; the drivers may still hold torque. Optional `MOTOR_ENABLE_PIN` control is described below.

The firmware uses Arduino-ESP32 3.x timer APIs (built with 3.3.12). A 20 kHz hardware timer generates synchronized steps for both motors independently of sensor reads and logging. STEP stays high for 50 µs, and direction changes have at least 50 µs setup before a step. A separate ISR watchdog stops steps if no command arrives for 50 ms. The PID requests wheel acceleration in steps/second², which is integrated into a signed wheel-speed command; microstepping changes the physical speed corresponding to these numbers.

The IMU samples at 500 Hz. Control runs nominally at 200 Hz using measured elapsed time. Hardware low-pass filters are set to 41 Hz for the gyro and 45 Hz for acceleration. Raw I2C frames are checked for completeness and sensor scale/filter registers are verified at startup.

All three gyro axes propagate a normalized gravity vector. All three accelerometer axes provide a slow correction, with a default 0.5 s time constant. Accelerometer trust falls from 1 at 1 g to 0 when the magnitude differs from 1 g by 0.2 g, reducing corrections during wheel acceleration or vibration. Gyro rates also pass through a 30 Hz low-pass filter. The balance angle is `asin(gravity.x)`, preserving the X-acceleration sign from the tilt test. Its angular rate includes cross-axis motion and automatically accounts for the sensor's upright Z direction, including an underside mount.

All three magnetometer axes provide tilt-compensated heading, blended with gyro rotation about gravity. Factory sensitivity corrections and axis alignment are applied. Field strengths outside 15–85 µT or changing by more than 20% from the initial accepted field are rejected. Magnetic corrections affect heading only: motor magnetic fields must not directly change the gravity estimate or balance PID. Heading is diagnostic, not a steering controller. No installed hard/soft-iron calibration or magnetic-declination correction is available, so heading is approximate and not guaranteed to be true north. Temperature is logged to help spot gyro drift as the sensor warms; there is no temperature compensation model.

## PID behavior

`error = tilt - target`, and `acceleration = Kp * error + Ki * integral(error) + Kd * tiltRate`. Acceleration is limited, integrated into wheel speed, and speed-limited. This matches a stepper velocity interface: wheel acceleration supplies the restoring action. Positive acceleration must move both wheels **towards a positive lean**, so wheel motion reduces that lean. This sign convention preserves the tilt-test direction mapping. `sign -1` reverses the overall corrective direction; individual motor inversion remains in the source.

The derivative uses measured, filtered angular rate rather than differencing angle or error. Setpoint changes therefore do not produce a derivative kick. Integral accumulation stops when it would drive further into either speed or acceleration saturation; unwinding remains allowed. Its contribution is capped at 30% of the maximum acceleration. Disarming resets all PID terms. There is no ±5° dead zone during balancing.

Current source defaults are **Kp 1400, Ki 100, Kd 70**, reflecting the latest experimental settings. The optional speed cap defaults off (`limit 0`); the pulse generator supports commands up to 10000 pulses/s. The acceleration limit remains 30000 steps/s². These are unverified starting points, not tuned gains. Integral control starts enabled with these defaults; explicitly send `ki 0` when establishing P/D and direction. There is no wheel encoder feedback, position holding, or battery-voltage sensing; balancing alone can still allow the robot to travel across the floor, and missed motor steps cannot be detected.

## Starting a session

Build and upload from the repository root:

```sh
pio run -e denky32
pio run -e denky32 -t upload
```

Run `make setup` once with uv installed to create `.venv` and install the recorder and plotting requirements. Start the quiet PC recorder after uploading. Close any other serial monitor first, because the recorder needs the serial port:

```sh
.venv/bin/python scripts/robot_monitor.py
```

It auto-detects a single USB serial device and prints the absolute path of a new timestamped `outputs/logs/balance_robot_*.log` file. Firmware events and transmitted tuning commands are saved immediately; high-rate measurements are retained in ESP32 RAM and downloaded on exit. Only events and replies are displayed, so measurements do not scroll through the terminal. Log files are flushed as they are received and existing files are never overwritten. Generated logs remain outside Git via the existing `outputs/` ignore rule.

The script uses pyserial, installed in `.venv` by `make setup`. List devices or choose an explicit port when necessary:

```sh
.venv/bin/python scripts/robot_monitor.py --list
.venv/bin/python scripts/robot_monitor.py --port /dev/ttyUSB0
```

Optional `--output outputs/logs/my-session.log` chooses a new file; `--duration 60 --no-input` records for 60 seconds without interactive input. Only the latest approximately 10 seconds of measurements are retained, even for a longer session. On exit the capture travels over USB serial and the PC script writes a matching `.capture.csv` beside the event log. USB opening may reset some boards, so keep the robot lying still when connecting for calibration. The recorder subscribes again when firmware startup completes and never automatically arms the robot.

Type tuning commands and press Enter inside the recorder. `quit`, `exit` or Ctrl+C requests `stop`, `log 0` and `dump`, then waits for the entire RAM capture and verifies its row count and CRC32 checksum before closing the port. Duration expiry and input EOF use the same shutdown path. A full text download takes tens of seconds at 115200 baud; leave the recorder connected until verification finishes. Interrupted or corrupt downloads are reported as incomplete, and existing capture files are never overwritten. If communication is lost, a motor stop cannot be confirmed; the robot's existing sensor, fall and control-loop watchdog protections still operate. End of piped keyboard input also closes the session; use `--no-input` for unattended recording.

For a plain quiet serial monitor, `pio device monitor -b 115200 --echo --filter send_on_enter` remains available. Measurements are disabled by default. Closing that ordinary monitor alone does not stop the robot, so send `stop` first.

On boot, lay the robot on its front or back and keep it completely still for approximately three seconds. Motors remain disarmed while 400 samples estimate all three gyro biases. Excess gyro mean/variation, acceleration-magnitude variation, or implausible gravity rejects calibration; the former upright-pose requirement is removed. Rejection thresholds remain: gyro mean magnitude above 5°/s, variation above 0.5°/s on any gyro axis, acceleration-magnitude variation above 0.02 g, or mean magnitude outside 0.85–1.15 g. Retry `calibrate` while disarmed and stationary. Calibration is not persisted across reboot.

A successful calibration sets target **0°** and authorizes one automatic start after raw and fused gravity remain within 5° of the configured upright direction, acceleration is 0.85–1.15 g, and gyro magnitude is at most 10°/s for 0.5 seconds continuously. Upright Z sign is configured as +1 from previous successful logs, rather than inferred from the lying pose. `stop`, `dump`, faults, Bluetooth-owner loss, or an explicit target/zero override cancel pending automatic starting. Falls from active balancing authorize another automatic start once the robot is returned upright and still for 0.5 seconds at the current target. Explicit stop/download, faults and Bluetooth-owner loss keep it stopped until manual `arm` or fresh calibration. `zero` remains available as an explicit target override with manual arming. `stop` immediately gates pulses, forces STEP low and resets PID state. Falls beyond 35° from the target or 45° total tilt from the upright Z direction disarm the controller. A separate unfiltered check trips at 60° total tilt when acceleration magnitude is 0.75–1.25 g, catching an obvious fall without waiting for filter convergence. IMU range/freefall faults, I2C failures, sensor timeouts and timing gaps also disarm it. A fall latches off while the robot is down; returning it upright and still for 0.5 seconds automatically clears the latch and rearms after all arming checks pass. `stop` cancels this automatic recovery. A normal fall retains the gyro calibration, target and tuning gains. To recover from a fall, return the robot to its existing balance pose and hold upright/still for at least 0.5 s; no command is needed. If `stop` or a fault canceled recovery, send `arm` explicitly after resolving it. There is no need to send `calibrate` or `zero` after each ordinary fall. Rejected arming reports the specific blocker: missing calibration, stale/unhealthy data, raw/fused pose or acceleration outside the upright window, movement, or an incomplete stillness interval. Only the missing-calibration message asks for `calibrate`; other rejections retain the gyro biases. A reboot or an invalid-attitude fault can genuinely require calibration again.

## Wheel speed, optional rate limit and driver shutdown

The model uses 100 mm diameter direct-drive wheels. The motors use 200 full steps/revolution (1.8°). Both DRV8825 drivers use 1/8 stepping: M0 and M1 connect to 3V3, and M2 connects to GND. Firmware sets `MOTOR_MICROSTEPS` to **8**. The conversion is:

```text
pulses_per_metre = full_steps_per_rev × microsteps × motor_revs_per_wheel_rev / (π × wheel_diameter_m)
wheel_speed_m_s = pulses_per_second / pulses_per_metre
```

Circumference is approximately 314.16 mm and each pulse represents approximately 0.19635 mm of wheel travel. These constants near the top of `src/main.cpp` describe the hardware:

```cpp
constexpr float WHEEL_DIAMETER_MM = 100.0f;
constexpr int MOTOR_FULL_STEPS_PER_REV = 200;
constexpr int MOTOR_MICROSTEPS = 8;
constexpr float MOTOR_REVS_PER_WHEEL_REV = 1.0f;
```

The previous 0.20 m/s physical cap has been removed. The `limit` setting is now an **optional maximum pulse rate per motor**, in pulses/second. It applies equally to forward and reverse. Set it while disarmed:

```text
stop
limit 0
```

`limit 0` disables the optional user speed cap; it does not stop the motors or change Kp/Ki/Kd. For an optional restriction, `limit 127` allows at most 127 pulses/s, equivalent to about 0.02494 m/s, and `limit 1000` allows about 0.19635 m/s of theoretical wheel-surface speed. The controller limits its integrated speed command and the motor-output boundary enforces the same setting. `accel` is separate: it limits how quickly that speed command can change, in pulses/s².

The 20 kHz timer needs one 50 µs high tick and one 50 µs low tick per pulse, so a **10000 pulses/s implementation ceiling** remains even with `limit 0`. Commands above the generator's capacity are rejected rather than producing an incorrectly timed waveform. This ceiling is not a rated motor speed or a guarantee that the motors can reach it under load. `status` prints `limit=0` and `speed_cap=off` when the optional cap is disabled, along with the pulse ceiling and effective limit. The setting resets to off after reboot.

`cmd_m_s` logs theoretical signed wheel-surface speed from pulse commands. Recheck the hardware constants if motor step angle, microstep wiring, gearing, loaded tyre diameter or wheel size changes. Pulse counts assume no skipped steps or slip and do not measure actual robot speed.

To de-energize the coils as well as stop steps, the ESP32 must control both DRV8825 `nENBL` inputs. Optional `MOTOR_ENABLE_PIN` defaults to `-1` because no enable wire has been confirmed. With power removed, connect both drivers' enable inputs to an otherwise unused ESP32 output (for example GPIO 19), replacing any fixed connection to ground, then set `MOTOR_ENABLE_PIN` to that GPIO. Firmware drives it HIGH while disarmed and LOW while armed. Keep the common ground. Confirm this wiring and test that both drivers release holding torque on `stop` before relying on it. See the [TI DRV8825 data sheet](https://www.ti.com/lit/ds/symlink/drv8825.pdf) for active-low enable and mode inputs.

## Commands

Commands and values are separated by a space and terminated by Enter. Values must be finite numbers. Tuning changes take effect in RAM immediately. Send `status` to see current settings.

| Command | Meaning / allowed values |
|---|---|
| `help`, `status`, `header` | Command summary, current settings, or CSV column header |
| `arm`, `stop` | Manually start balancing near upright, or stop steps and cancel pending automatic starting |
| `calibrate` | Re-estimate gyro biases while disarmed and stationary, set target 0°, authorize one automatic upright start |
| `zero` | Capture current tilt as target while disarmed, stationary and within ±10° upright |
| `kp 50` | Proportional gain, 0–50000 steps/s²/deg |
| `ki 0` | Integral gain, 0–20000 steps/s²/(deg·s); changing it clears accumulated I |
| `kd 12` | Derivative gain, 0–5000 steps/s²/(deg/s) |
| `target 0` | Balance target, ±10° |
| `limit 0` | Disable the optional speed cap (default). Positive integers 1–10000 set a maximum pulse rate per motor; disarmed only |
| `accel 30000` | Maximum wheel acceleration, 1000–200000 steps/s² |
| `sign 1` | Overall drive sign, `1` or `-1`; disarmed only |
| `tau 0.5` | Gravity/accelerometer fusion time constant, 0.05–5 s |
| `rate_hz 30` | Gyro software low-pass cutoff, 5–80 Hz |
| `log 0`, `log 1` | Disable or enable 10 Hz CSV streaming (off at boot); enabling also emits the column header. The recorder leaves this off by default |
| `capture 0`, `capture 1` | Disable or enable RAM sampling; disarmed only. Re-enabling preserves an existing frozen capture |
| `capture clear` | Discard retained samples and unfreeze; disarmed only |
| `dump` | Stop motors, freeze and download the retained capture. The recorder saves and verifies it; each download gets a new CSV file |

## Tuning and telemetry

1. Calibrate lying still, then send `stop` to cancel the automatic start before doing diagnostic tilt tests. Start supported with wheels clear, then tilt gently while disarmed. `tilt_deg` and `acc_tilt_deg` should have the same sign when held still; `rate_dps` should be positive while tilt increases and return near zero when stationary. Rapid acceleration may temporarily separate the two angle readings.
2. Briefly arm while supporting the chassis and check that both wheels drive towards the lean. If both drive away, send `stop`, then `sign -1`, and retest. If the wheels oppose each other, correct the individual motor inversion constants. Verify this before an on-floor test.
3. Keep `ki 0`. Increase Kp in small increments until correction is strong enough. Add or increase Kd to damp oscillation. High-frequency chatter suggests too much gain, noisy rate readings or mechanical vibration; inspect filtering and the mount. Weak motors, excessive microstepping or an undersized supply can also prevent balancing.
4. Once P/D works, add Ki gradually only if a persistent angle error remains. Adjust `target` for the actual center-of-mass balance angle rather than relying on a large integral term. Large I can cause slow hunting or runaway travel.
5. Watch `saturated` and `accel_limited`. Frequent saturation indicates insufficient speed headroom, excessive gains, or a lean the robot cannot recover from. A continuously active acceleration limit means the acceleration requested by the PID cannot be applied. Do not simply raise both limits without checking motor torque and skipped steps.

The recorder enables RAM capture and disables live measurement streaming. The ring stores up to 2,000 fixed 60-byte records (120,000 bytes, including velocity fields), one after each valid control update at nominal 200 Hz. Bluetooth now starts before capture memory is allocated; the actual capacity is chosen from available internal RAM with a heap reserve and is shown at startup and in `status`. The retained duration may therefore be shorter than 10 seconds. A successful `arm` clears the previous attempt. When the robot disarms from an armed state, the firmware immediately cuts STEP output, appends a terminal record before resetting the PID, and freezes the capture. Subsequent disarmed updates, calibration, tuning and download do not overwrite that frozen attempt. A new successful `arm` replaces it; download first to keep multiple attempts. `capture clear` starts a new disarmed recording without arming.

On quit, motors stop first. Firmware sends the frozen capture in chronological order, waiting for transmit-buffer space rather than dropping rows; sensor polling continues while downloads run, and arming/settings changes are rejected until the transfer completes. The PC checks the declared sample count and CRC32 over the exact CSV sample lines before reporting success. The session `.log` includes commands, events and downloaded data; a matching `.capture.csv` contains the capture header, rows and `# CAPTURE_BEGIN`/`# CAPTURE_END` metadata. Ignore `#` lines when loading it as CSV. Repeated manual downloads use numbered CSV names. The buffer remains frozen after download so it can be retried. Reset/power loss erases it.

| RAM capture field | Meaning |
|---|---|
| `capture_us` | ESP32 microsecond timestamp at capture; wraps modulo 2³² (about 71.6 minutes), so unwrap across rollover when plotting |
| `dt_us` | Actual interval between successful sensor reads; inspect every row for timing gaps |
| `tilt_deg,rate_dps,target_deg` | Fused tilt, filtered angular rate and effective target, including velocity correction; error is tilt minus target |
| `base_target_deg,velocity_est_m_s,velocity_target_m_s` | Version 2: neutral angle, filtered pulse-based speed estimate and velocity target |
| `P,I,D` | Individual controller acceleration terms in pulses/s² |
| `raw_accel_steps_s2,applied_accel_steps_s2` | Requested sum and actual controller acceleration after speed/acceleration limiting, before drive-sign mapping |
| `cmd_steps_s` | Requested motor pulse rate after drive-sign mapping; not encoder feedback |
| `flags` | Bit mask: 1 armed, 2 speed limited, 4 acceleration limited, 8 fall latched, 16 terminal record |

The terminal row has the armed flag cleared and retains the **pre-stop requested** speed/PID terms; physical STEP outputs have already been cut. For a sensor fault it can contain the last valid sensor values, not a fresh reading; the begin marker's `reason` identifies why capture froze. `overwritten` counts old samples replaced before freezing and is normal for runs longer than the buffer. Gains and filter settings are recorded in status/event replies rather than repeated in every RAM row. No accelerometer, individual gyro axes, magnetometer or temperature fields are stored in the compact capture.

For broader sensor diagnostics, `log 1` retains the original 10 Hz live CSV stream with the fields below. Comment/event lines begin with `#`; PC metadata and commands use `# PC` with UTC timestamps. Robot `ms` restarts on reboot. Optional live messages may be skipped if the transmit buffer is full (`dropped_logs`); RAM download rows are never intentionally skipped. Send `status` to inspect settings and capture state. A plain serial monitor can use `capture 1` and `dump`, but only the PC recorder verifies and creates the separate CSV automatically.

| Fields | Meaning |
|---|---|
| `ms,state` | Uptime and armed/disarmed reason |
| `tilt_deg,acc_tilt_deg,rate_dps` | Fused tilt, accelerometer-only tilt, filtered tilt angular rate |
| `ax_g,ay_g,az_g,gx_dps,gy_dps,gz_dps` | Acceleration and bias-corrected gyro measurements before the software filter |
| `acc_norm_g,acc_trust` | Acceleration magnitude and gravity-correction confidence (0–1) |
| `heading_deg,mag_uT,mag_ok,temp_C` | Fused approximate heading, field magnitude, accepted/recent magnetic reading, chip temperature |
| `target_deg,error_deg,P,I,D` | Setpoint, signed error and individual terms in steps/s² |
| `raw_accel_steps_s2,applied_accel_steps_s2,cmd_steps_s` | PID acceleration sum, applied acceleration after both limits (before drive-sign mapping), and signed motor step rate after drive-sign mapping |
| `saturated,accel_limited` | Speed and acceleration limiting flags |
| `dt_us,missed` | Most recent sample interval and cumulative missed control polling periods |
| `i2c_errors,dropped_logs` | Cumulative incomplete/failed bus transactions and skipped serial messages |
| `kp,ki,kd` | Gains used for the current tuning session |
| `cmd_m_s,fall_latched` | Theoretical signed wheel-surface speed from the pulse command, and fall latch (0/1); this is not measured ground speed |

## Plotting a capture

Create or update the project Python environment with uv:

```sh
make setup
```

The environment includes PySide6 Essentials for Matplotlib Qt windows. On Linux, the plotter defaults to Qt's generic theme and Fusion style to avoid GTK/GNOME settings-schema crashes; explicit Qt theme/style environment settings take precedence. Plot the newest downloaded `.capture.csv` with Matplotlib, or choose a file explicitly:

```sh
.venv/bin/python scripts/plot_capture.py
.venv/bin/python scripts/plot_capture.py outputs/logs/my-session.capture.csv
.venv/bin/python scripts/plot_capture.py --last 3
.venv/bin/python scripts/plot_capture.py --no-show --output outputs/plots/pid.png
```

The shared-time panels show tilt/target, angular rate, P/I/D terms, requested/applied acceleration, requested motor pulse rate, sample timing and state flags. Red dotted lines mark terminal records; the final speed value is the pre-stop request, not continuing motor motion. Timestamp rollover is unwrapped automatically. Files with transfer metadata are checked for count and CRC32 integrity before plotting; incomplete or corrupt downloads are rejected. `--last` zooms into the end while retaining time relative to the first stored sample. If no GUI backend is available, the script automatically saves a PNG beside the CSV instead of calling `show()` on a non-interactive canvas. `--no-show` saves a PNG beside the CSV if `--output` is omitted; explicit output also supports formats such as PDF and SVG.

## Validation

The ESP32 firmware compiles with `pio run -e denky32`. Host tests cover stationary/vibration filtering, tilt direction for either Z mounting, cross-axis gyro propagation, acceleration rejection, magnetic rejection and isolation from tilt, PID terms, derivative setpoint behavior, speed/acceleration limits, integral anti-windup, speed conversion/rounding for full-step and microstepping, latched forward/back/side/inverted falls, rejection of arming while fallen, the raw fall path during filter lag, and the corrective direction in an illustrative ideal pendulum model.

Run the host tests from the repository root (these are standard C++ assertions, not an on-board PlatformIO test suite):

```sh
g++ -std=c++17 -Wall -Wextra -Werror -Iinclude test/test_balance_control/test_balance_control.cpp -o /tmp/balance-controller-tests
/tmp/balance-controller-tests
```

RAM capture tests cover chronological ordering through ring-buffer wrap, retention of terminal PID values, freezing, clearing and a standard CRC32 reference vector:

```sh
g++ -std=c++17 -Wall -Wextra -Werror -Iinclude test/test_ram_capture/test_ram_capture.cpp -o /tmp/ram-capture-tests
/tmp/ram-capture-tests
```

The PC recorder also has host tests for partial serial lines, quiet measurements, command validation, avoiding file overwrite, complete/empty/repeated capture transfers, corruption and missing-row rejection, interrupted-download reporting, and a real pseudo-terminal session that verifies recording, command forwarding, restart subscription and stop-before-download on exit:

```sh
.venv/bin/python -m unittest discover -s test/test_robot_monitor -v
```

Hardware validation is still required: stationary calibration and warm-up drift, tilt/rate sign, both motor directions, stable control timing with RAM capture enabled, freeze-on-fall retention and a complete 2,000-row hardware download, STEP timing on a logic analyzer, sensor disconnect stop, immediate fall stop without ramp-down, refusal to restart while fallen, manual rearming after recovery, optional speed-limit enforcement and rejection of rates above the pulse-generator ceiling, optional driver-disable wiring and PID tuning on the assembled robot. The illustrative plant test assumes ideal no-slip wheels and chosen physical dimensions; it does not model the assembled robot or prove its stability.
