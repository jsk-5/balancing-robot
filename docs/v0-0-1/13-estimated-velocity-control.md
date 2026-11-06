# Estimated velocity control — 5 November 2026

> Updated 6 November 2026: RAM capture and `capture`/`dump` commands have been removed. The monitor now saves 10 Hz live telemetry directly on the laptop; use `robot_monitor.py --plot` for live graphs. See [the current workflow](15-live-telemetry.md). Capture/download details below describe the earlier implementation. Balance control remains at 200 Hz.


The firmware now aims for both the neutral balance angle and **0 m/s estimated wheel velocity** by default. A 20 Hz outer PI controller adds a small lean offset to the 200 Hz angle controller. It does not force STEP rate to zero: the robot must keep moving its wheels to catch itself and brake.

## Speed estimate and control direction

The existing 20 kHz motor interrupt increments separate unsigned forward/reverse counters on each actual rising STEP edge shared by the two motors. Counter snapshots are copied under the existing short motor critical section. Every approximately 50 ms, signed pulse count divided by actual elapsed time is converted using the wheel diameter, motor steps and microstepping. Counts wrap safely. The estimate is normalized by the configured `sign` so positive velocity is in the positive-lean control direction, and filtered with a nominal 0.15 s time constant.

This estimates wheel movement from the pulse train. It is not encoder feedback or measured chassis/ground speed. Missed steps, stalls, slipping, externally pushing the chassis and body rocking can make the estimate differ from actual movement; body pitch rotation is not compensated. With the current 100 mm / 200-step / 1/8-microstep hardware, one pulse is approximately 0.19635 mm, giving a 50 ms window resolution of approximately 0.00393 m/s before filtering. Physical stillness cannot be guaranteed without independent motion feedback.

The outer loop calculates:

```text
velocity_error = target_velocity - estimated_velocity
lean_offset = velocity_Kp * velocity_error + velocity_integral
angle_target = neutral_angle + limited_and_slewed_lean_offset
```

A forward speed error requests a backward lean. Because the existing inner controller commands wheel acceleration, it can initially move the wheels farther forward to establish that backward lean, then brake. The sign is covered by an illustrative pendulum simulation in both travel directions. These model checks do not prove stability on the assembled robot.

The offset defaults to at most ±20°, changing at at most 100°/s. `vmax` and `vslew` have no upper command limits. The combined angle target stays within ±34° of upright and within 34° of the neutral target, leaving 1° below the 35° fall cutoff. The velocity controller uses these same bounds when limiting its correction and integral. The neutral `target` remains separate and is used for arming, upright detection and fall thresholds, so the velocity correction cannot move the safety reference. The existing inner PID gains are Kp 1400, Ki 0, Kd 70; no automatic retuning is performed. Optional velocity integral control starts at zero. Its contribution is bounded, and growth is inhibited during angle/slew or inner speed/acceleration saturation; unwinding is allowed when the inner controller is saturated.

## Tuning commands

Commands work through the existing USB and Bluetooth monitor. Settings are RAM only.

| Command | Meaning / allowed range | Default |
|---|---|---|
| `velocity 1` / `velocity 0` | Enable/disable the outer controller; disarmed only | Enabled |
| `vtarget 0` | Requested signed estimated velocity, −0.3 to +0.3 m/s | 0 m/s |
| `vkp 4.5` | Velocity proportional gain, 0–30 degrees per (m/s) | 4.5 |
| `vki 0` | Velocity integral gain, 0–10 degrees per ((m/s)·s); changing it clears velocity integral | 0 |
| `vmax 20` | Maximum absolute lean correction, ≥0 degrees; no upper limit | 20° |
| `vslew 100` | Maximum rate of lean-correction change, ≥0.1 degrees/s; no upper limit | 100°/s |
| `target 0.8` | Neutral balance-angle setting, ±10 degrees; retained through calibration and rearming | 0.8° at startup |

`vtarget` is a requested speed, not a hard motor-speed limit. Balancing can temporarily require speeds above the request. Keep `vtarget 0` for upright/still operation. Successful calibration resets the velocity target to zero. Disarming and each subsequent arm reset pulse-estimator history, filtered velocity, lean correction and velocity integral, while retaining velocity gains and the requested speed. Explicit nonzero speed requests therefore survive ordinary falls/rearming, just like the neutral angle setting; they reset on calibration or reboot.

Use `status` to inspect `velocity_est_m_s`, `velocity_offset_deg`, `effective_target_deg` and `velocity_limited`, along with all velocity settings. The regular 10 Hz `log 1` telemetry includes estimated/target velocity, neutral/effective angle, lean offset, velocity P/I terms and limiting state. `target_deg` in telemetry is now the effective angle actually used by the inner PID; `base_target_deg` is the user's neutral angle.

Start by checking a supported run at the defaults. Use small `vkp` changes if stopping is too weak or slow; increasing it too far can introduce slow oscillation. Leave `vki 0` while establishing behavior. Tune the neutral angle for the actual center of mass if there is a persistent bias. To compare against the previous angle-only controller:

```text
stop
velocity 0
arm
```

Re-enable with `stop`, `velocity 1`, then `arm`. The existing automatic upright recovery after falls is retained. Explicit stops, downloads, communication/timing faults and Bluetooth-owner loss still hold the robot off as documented in the startup notes.

## Recording and plotting

Firmware now emits capture protocol **version 2**. Each sample is 60 bytes (previously 48), so the buffer may hold fewer samples under the unchanged heap-reservation policy; check the startup capacity report. Up to 2,000 samples require 120,000 bytes. The first 12 CSV column names are retained, with `target_deg` holding the effective angle. Three columns are appended:

- `base_target_deg`: neutral angle, excluding velocity correction.
- `velocity_est_m_s`: filtered pulse-based wheel-speed estimate, held between outer updates.
- `velocity_target_m_s`: requested velocity.

The recorder and plotter accept both the previous version 1 and version 2. Row count, column count and CRC verification continue to apply. The plotter adds a velocity estimate/target panel and distinguishes the neutral and effective angle targets for new recordings. The final terminal record retains the pre-stop controller/velocity state; motor pulses have already been cut. Velocity P/I settings are retained in status/event logs rather than expanding every RAM sample further.

## Validation

The velocity host suite checks forward/reverse sign, `sign -1` normalization, pulse and timestamp wrap, the 20 Hz update interval, filtering, configured correction/slew bounds and the 34° target bounds with larger `vmax` settings, disabling and resetting, integral saturation handling, and idealized forward/backward braking with both the current inner Ki 0 and the previous Ki 100. With velocity disabled, the same ideal model retains its initial speed while upright; with velocity enabled, a ±0.15 m/s initial speed falls below 0.02 m/s after 20 seconds. This test assumes ideal pulse-following wheels and an illustrative 18 cm center-of-mass height.

```sh
g++ -std=c++17 -Wall -Wextra -Werror -Iinclude test/test_velocity_control/test_velocity_control.cpp -o /tmp/velocity-tests
/tmp/velocity-tests
.venv/bin/python -m unittest discover -s test/test_robot_monitor -v
pio run -e denky32
```

Recorder regression tests cover both capture versions and the new fields; old and new plot layouts were rendered. Existing balance, capture-memory and tuning-protocol host tests also pass. Hardware validation is still required: secure the prototype, verify corrective direction and speed estimate signs, compare velocity on/off, assess stopping in each direction, inspect timing/heap with Bluetooth active, confirm stop/fall/rearm resets and terminal captures, and tune gains on the actual floor and battery supply. No firmware upload or hardware motion test was performed during implementation.

## Hardware tuning record

See [Velocity push-recovery tuning — 5 November 2026](14-velocity-push-recovery-tuning.md) for the session graphs, gain comparisons, rejected hypotheses, logging lessons, and proposed position-holding extension. The best documented recovery used a 2° lean cap; the subsequent 5° default has build and host-test coverage but has not yet been validated in the recorded hardware trials.
