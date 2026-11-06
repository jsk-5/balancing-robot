# Lying-down calibration and automatic upright start — 5 November 2026

> Updated 6 November 2026: RAM capture and `capture`/`dump` commands have been removed. The monitor now saves 10 Hz live telemetry directly on the laptop; use `robot_monitor.py --plot` for live graphs. See [the current workflow](15-live-telemetry.md). Capture/download details below describe the earlier implementation. Balance control remains at 200 Hz.


## Startup workflow

1. Lay the robot on its front or back on a flat, stable surface before powering it on or resetting it. Keep it completely still while the firmware takes 400 gyro samples (approximately three seconds after sensor startup). Motors stay disarmed.
2. Wait for `Calibration complete`. Failed calibration leaves the motors disarmed; keep it still and retry `calibrate`.
3. Stand it upright. Successful calibration sets the PID target to **0°**. Both raw acceleration and fused gravity must be within **5°** of the configured upright direction, acceleration must be 0.85–1.15 g, and filtered gyro magnitude must remain at or below 10°/s for **0.5 seconds continuously**. The firmware then prints `ARMED automatically: upright at target 0.00 deg` and starts balancing.
4. After a fall or an `imu_range_or_freefall` stop from active balancing, stand it back upright and hold still for 0.5 seconds: it automatically rearms at the existing target. The full raw/fused pose, acceleration, gyro, fresh-sensor and Bluetooth-owner checks apply on every restart. Calibration is retained; it need not be repeated after each fall.
5. `stop` cancels pending automatic arming or stops active balancing and keeps it stopped. `dump`, sensor communication/control faults and Bluetooth-owner loss also cancel automatic recovery. Use explicit `arm` after resolving these conditions, or a fresh `calibrate` to restart the calibration/start sequence.

`zero` is no longer needed for this startup flow. Successful calibration always restores target 0°. An explicit `target` or successful `zero` cancels pending automatic arming and switches to manual `arm` behavior. `dump` also cancels pending automatic arming. Commands that change gains do not cancel it. Calibration estimates gyro bias and can accept any stationary orientation; if performed while already upright, it can automatically arm after the same 0.5-second checks without first being laid down. Start lying down for the intended workflow.

Capture is enabled at startup, so an automatic start records its attempt even without a monitor. Every successful start/restart clears the previous capture. A fall freezes the attempt while disarmed; use `stop`/`dump` before standing it up again if you want to retain that attempt instead of replacing it. A repeated recorder `capture 1` subscription is accepted while armed if capture is already enabled; it does not clear the recording. Actual capture capacity still depends on available memory after Bluetooth startup.

## Front versus back

Either face is suitable. Gyro calibration averages the three zero-motion gyro readings; gravity direction is not subtracted from the gyro and the lying pose is not treated as zero tilt. The attitude filter starts from the measured gravity vector, then follows the lift to upright using all gyro/accelerometer axes. Existing checks for gyro variation, excessive gyro mean, gravity magnitude and acceleration-magnitude variation remain unchanged. The former requirement to have sensor Z near vertical during calibration has been removed.

Upright is defined separately from calibration by `UPRIGHT_Z_SIGN = 1` in `src/main.cpp`, taken from multiple earlier successful upright calibration logs. Target 0° corresponds to gravity along positive sensor Z with zero sensor X tilt. The same pose checks reject the inverted robot, sideways poses and a lying robot. If the sensor is physically remounted, verify the upright Z sign again before using automatic starting. A flat calibration cannot establish mounting direction by itself, and it does not perform an accelerometer scale/offset calibration or learn a center-of-mass target.

## Wireless ownership and cancellation

A successful Bluetooth `calibrate` binds the pending start to that connection. A startup or USB calibration initially allows standalone use; if a Bluetooth connection is seen while waiting, it becomes the owning connection. Losing that connection or its heartbeat cancels the pending start and cannot be repaired by simply reconnecting. Once automatically armed, the owning connection has the same 1.5-second heartbeat stop as manual Bluetooth arming. If no Bluetooth client is connected while waiting/starting, the robot can start standalone, with `armed_session=0`; an unrelated later observer does not retroactively supervise that session.

`status` reports `auto_arm_pending`, `auto_arm_session` and `upright_z_sign`. Sensor errors, stale samples and control timing faults revoke pending automatic arming. Invalid/moving calibration never enables it. An emergency stop received during calibration is processed before the automatic-start check.

## Validation

Host tests simulate starting on both faces, lifting through 90° to upright for either Z mounting, and rejection of the inverted pose. They also verify continuous hold duration, a reset hold, unhealthy/moving conditions, repeated fall/rearm cycles, stop/fault cancellation, fresh calibration authorization, preservation of Bluetooth ownership, timeout/reconnect cancellation, standalone starting and timer wrap. Existing PID/fall, capture and protocol tests remain applicable.

Build with `pio run -e denky32`. Run control tests with:

```sh
g++ -std=c++17 -Wall -Wextra -Werror -Iinclude test/test_balance_control/test_balance_control.cpp -o /tmp/balance-controller-tests
/tmp/balance-controller-tests
```

No firmware was flashed or hardware motion tested during this change. After uploading, validate supported front/back calibration, tilt signs during lifting, no steps while lying or moving, the automatic upright start, stop-before-start cancellation, automatic recovery after repeated falls, stop/fault hold-off, Bluetooth loss before/after starting and STEP timing under traffic. Keep the prototype secured during these checks.

## Automatic fall recovery update

Returning the robot upright after a fall now authorizes another automatic start. This applies to a `fallen` or `imu_range_or_freefall` disarm from active balancing; lying down before calibration cannot authorize motion. Recovery uses the current PID target (0° after calibration, or a later manual adjustment), resets PID state and starts with zero motor command. Sensor communication/timing/PID faults and explicit stops continue to require manual intervention. The fall latch remains set while disarmed and is cleared only after the same upright/still checks pass. This behavior is compiled and covered by host tests; it still requires supported hardware validation and a new firmware upload.

## Fall followed by range/freefall samples

A hardware trace exposed a recovery bug: `fallen` enabled pending automatic rearming, but a subsequent `imu_range_or_freefall` sample while the robot was already disarmed canceled it. Pending recovery now survives repeated range/freefall samples while disarmed and retains its original Bluetooth owner. The samples still stop motor output, mark the IMU unhealthy and reset the upright hold. Automatic rearming can happen only after valid sensor data returns and all upright/still checks pass for a fresh 0.5 seconds. A range/freefall stop directly from active balancing also authorizes recovery, so restart no longer depends on whether `fallen` or `imu_range_or_freefall` was detected first. Range/freefall samples in an unrelated disarmed state never authorize a start. Recovery cannot bypass `stop`, sensor communication/timing faults or Bluetooth loss. A host regression test reproduces the logged sequence and cancellation cases.
