# Velocity push-recovery tuning — 5 November 2026

This records the hardware observations, graphs, and reasoning from the Bluetooth tuning session. The objective was to catch a push, brake, and return to approximately zero speed without continuing back towards the direction the push came from. The later tests improved recovery substantially, particularly after increasing the allowed rate of change of the lean target.

## How to read the evidence

The speed trace is estimated from emitted motor pulses, not measured chassis speed. Missed steps, wheel slip, or movement imposed without corresponding wheel rotation are not observable. Positive and negative describe firmware coordinates, not an independently verified room direction.

The outer speed controller requests a lean offset; the inner angle controller uses the offset plus the neutral angle as its target. In the later plots, orange is this **applied angle target**, while green is the speed controller's request **before the lean cap and slew limit**. Their separation reveals when these limits delay or constrain the correction. The neutral angle and target speed were zero throughout these comparisons.

The user applied multiple pushes in some recordings. Do not interpret every direction change as a self-generated oscillation. Likewise, the user explicitly identified the fall at the end of the 19:49 recording as deliberate; it was excluded from the push-recovery diagnosis. Other final disturbances are plotted for completeness but are not used to judge the preceding recovery.

These were hand-applied pushes of different strengths, with occasional recalibration. Peak speed comparisons are indicative, not controlled measurements of the effect of a single setting. Times below are relative to the first logged armed sample, approximately the arm time, unless a graph states otherwise.

The graph images are preserved under this document's assets directory. Raw `.log` and `.capture.csv` files remain local under `outputs/logs/` and are intentionally excluded from Git. Full source filenames are recorded below for traceability.

## Settings and progression

Angle Kp = 1400 and Kd = 70 throughout; velocity Ki = 0. The lean cap remained 2° in all plotted trials.

| Local session start | Angle Ki | Velocity Kp | Lean slew (°/s) | Main observation |
|---|---:|---:|---:|---|
| 19:33:46 | 100 | 10 | 1 | Only the final 1.87 s captured; inadequate to diagnose the whole push |
| 19:40:21 | 100 | 3 | 1 | Multiple pushes; clear reverse buildup after the push near 21.7 s |
| 19:49:25 | 100 | 1.5 | 1 | Lower speed gain did not eliminate reversal |
| 19:53:29 | 0 | 1.5 | 1 | Reversal persisted with both integral terms disabled |
| 20:00:35 | 0 | 3 | 1 | Reverse speed remained around −0.20 m/s for several seconds |
| 20:08:49 | 0 | 4.5 | 1 | Eventually returned near zero, but slew delay increased reverse overshoot |
| 20:12:02 | 100 | 3 | 1 | Restart restored old defaults; no live logging, so not the intended comparison |
| 20:13:48 | 0 | 4.5 | 2 | Smaller reverse peak and sustained near-zero speed after recovery |

### 19:33 — the short capture was insufficient

Source: `balance_robot_20261105_193346_179603.log`.

The user reported that a strong push was caught, followed by continuous travel back towards where the push came from. The saved RAM capture contained only 376 samples, about 1.87 seconds. Within that tail, estimated speed decreased from a positive peak near +0.10 m/s to −0.025 m/s. It showed braking and reversal, but could not establish what happened immediately after the push or how long the subsequent motion lasted.

At this point, a high velocity gain, filter/slew delay, angle integral, and neutral-angle bias were possibilities rather than established causes. The next step was to return velocity Kp to 3 and enable continuous live logging so the whole recovery could be examined.

![Short captured tail of the first reported reverse-motion event](assets/velocity-tuning-2026-11-05/balance_robot_20261105_193346_velocity.png)

### 19:40 — isolate a push rather than treating all motion as oscillation

Source: `balance_robot_20261105_194021_524842.log`.

The user clarified that there were multiple pushes and requested analysis from 20 seconds onwards. The robot was almost stationary at 20–21.5 s. The push near 21.7 s produced about 5.6° of tilt and +0.31 m/s peak estimated speed. The wheel command reversed around 23.6 s; estimated speed reached approximately −0.22 m/s by 26.2 s, before another push near 26.6 s.

The correction had the expected sign, but the coupled response overshot through zero speed. Slew limiting affected the early response, but it was not active through most of this reverse buildup. The live records showed no new missed control cycles during the armed interval. The data did not support Bluetooth scheduling as the explanation.

![Complete multi-push session; focus on 20 to 26.6 seconds](assets/velocity-tuning-2026-11-05/balance_robot_20261105_194021_session.png)

### 19:49 — reducing velocity Kp did not solve the reverse swing

Source: `balance_robot_20261105_194925_553549.log`.

Velocity Kp was reduced from 3 to 1.5 as a diagnostic test: a gentler correction might have reduced an overly aggressive recovery. The user asked to focus on 21–27 s and confirmed the later fall was intentional.

The push near 21.2 s produced +0.39 m/s. Speed crossed zero around 23.8 s, then reached −0.31 m/s around 25.8 s and was still roughly −0.26 m/s at 27 s. At the zero crossing, measured tilt remained about −0.7°, so zero speed was only a transient state, not a settled balance.

Neither motor limits nor lean slew limiting was active during most of the reverse buildup. Lowering Kp had not removed the problem. The angle integral changed considerably during recovery, so the next diagnostic was to disable angle Ki while retaining velocity Kp 1.5.

![Final portion of the lower-gain run, including the deliberately induced fall](assets/velocity-tuning-2026-11-05/balance_robot_20261105_194925_last_push.png)

### 19:53 — integral disabled; inspect the actual lean request

Source: `balance_robot_20261105_195329_904952.log`.

With angle Ki = 0 and velocity Ki = 0, the push near 12.3 s still produced a large reversal. Speed peaked at +0.39 m/s, crossed zero near 15.2 s, and reached −0.43 m/s near 18.8 s. Integral accumulation was therefore **not necessary for the failure**; removing it had not solved the problem.

The user requested a plot of the corrective lean. At 16.3 s the controller requested +0.24°, while measured tilt was −0.53°. As reverse speed increased, the request grew to +0.65° near 18.8 s. The plot showed delayed tracking but did not distinguish physical angle lag from error in the fused IMU estimate under acceleration.

The user observed that the requested lean itself was growing too slowly. At Kp 1.5, −0.20 m/s requests only +0.30°; Kp 3 would request +0.60°. Because slew limiting was inactive during this buildup, the next experiment restored Kp 3 with angle Ki still zero.

![Requested corrective lean versus measured tilt, with an enlarged angle panel](assets/velocity-tuning-2026-11-05/balance_robot_20261105_195329_corrective_lean.png)

### 20:00 — stronger gain reduced reverse buildup but left sustained drift

Source: `balance_robot_20261105_200035_451714.log`.

With velocity Kp 3 and angle Ki 0, the push near 2.8 s produced approximately +0.73 m/s. Speed crossed zero near 6.9 s, then remained around −0.20 m/s from 8–17 s, requesting approximately +0.60° of lean. The reverse minimum in that interval was −0.24 m/s.

The reverse excursion was smaller than the preceding trial despite a larger initial peak, suggesting that stronger correction was useful. It was not a matched-push experiment. During sustained reverse travel neither the motor limits nor the outer lean limits were active. Measured tilt oscillated around the requested angle while estimated speed stayed below zero.

The next test increased Kp to 4.5, keeping both integral gains zero and the slew limit at 1°/s.

![Kp 3 response showing a prolonged reverse-speed plateau](assets/velocity-tuning-2026-11-05/balance_robot_20261105_200035_response.png)

### 20:08 — the stronger request exposed the slew bottleneck

Source: `balance_robot_20261105_200849_218204.log`.

With Kp 4.5, the robot eventually returned near zero speed around 13.3 s, though some reverse drift remained afterwards. The reverse peak was still about −0.44 m/s.

This recording provided direct evidence of slew-induced delay. At 7.18 s, estimated velocity was already −0.146 m/s and the controller requested **+0.659°**, but the applied target was still **−0.415°**. The 1°/s limit prevented the target from reversing promptly. The green/orange separation in the bottom panel shows the request arriving late.

The next change was `vslew 2`, leaving Kp 4.5 and the ±2° cap unchanged. Increasing Kp again would not have directly removed this delay.

![Kp 4.5 with 1 degree per second slew: requested and applied lean separate during reversal](assets/velocity-tuning-2026-11-05/balance_robot_20261105_200849_response.png)

### 20:12 — a restart invalidated the intended comparison

Source: `balance_robot_20261105_201202_042500.log`.

The user reported good response, but the log showed the flashed firmware's old defaults: velocity Kp 3, slew 1°/s, and angle Ki 100. Live logging was off. Only the final 1.87 s of RAM capture were available, so stopping time and the full push response could not be assessed.

Settings were RAM-only and had reset at startup. The next trial explicitly sent `ki 0`, `vkp 4.5`, `vslew 2`, `log 1`, and checked settings. This run is not evidence for the faster slew setting.

### 20:13 — faster slew produced a more complete recovery

Source: `balance_robot_20261105_201348_897220.log`.

The intended settings were verified: velocity Kp 4.5, slew 2°/s, and both integral gains zero. The push near 4.3 s produced a peak estimated speed of +0.874 m/s. Reverse overshoot reached −0.222 m/s around 9.3 s, compared with about −0.44 m/s in the previous 1°/s trial. From 14 s until the later disturbance, estimated speed stayed within approximately ±0.012 m/s.

The applied lean followed the requested correction much more closely during reversal. The initial correction still reached the ±2° cap. The user reported good response; the recording supports improved recovery and an interval of approximately stationary operation. Repeat pushes in both directions were recommended before further tuning. It does not establish stability under all pushes or confirm ground speed independently.

![Kp 4.5 and 2 degrees per second slew: recovery to near-zero estimated speed](assets/velocity-tuning-2026-11-05/balance_robot_20261105_201348_response.png)

## Subsequent change: 5° lean cap

After the last plotted trial, the user requested a 5° lean cap. The source default and `vmax` command range were raised to 5°. Current source defaults are angle Kp/Ki/Kd = 1400/0/70, velocity Kp/Ki = 4.5/0, velocity target 0 m/s, and slew 2°/s.

**None of the plots above validates the new 5° cap.** All used a 2° cap. The firmware build and host velocity tests passed, including the lean bound and idealized braking tests. Hardware verification of the wider cap remains outstanding. The combined effective target remains constrained to ±10°, and the neutral angle remains the arming/fall reference.

## Ideas discussed but not implemented

### Velocity derivative control

The user asked whether `vkd` would help. A filtered derivative of velocity error could react to developing acceleration before a large speed error accumulates, but differentiating the pulse-based estimate can amplify noise and interact with the balance loop. Early discussion suggested it as a possibility; subsequent tests first isolated integral effects, increased velocity Kp, and removed the slew bottleneck. There is no implemented or validated velocity derivative term in this work.

### Approximate position holding by counting steps

The user asked whether signed step counts could help the robot remain near its initial position. A proposed position loop would use integrated signed travel to request a bounded return speed, feeding the existing velocity and angle loops:

```text
estimated position error -> target velocity -> target lean -> wheel acceleration
```

At the configured 100 mm wheel diameter and 1,600 pulses/revolution, 1,000 pulses represent approximately 19.6 cm. Suggested initial behavior was a position deadband, return-speed cap of 0.1 m/s, position reset on arm, and an enable/disable command. This remains a proposal, not an implemented feature. Slip, missed steps, and externally imposed sliding would cause unobservable position drift.

## Recording lessons for subsequent tests

`log 1` streams live diagnostics at 10 Hz over Bluetooth or USB. The computer monitor writes and flushes them to its timestamped `.log` file while running; quitting is not required to read that file. `log 0` is the recorder's startup default.

The independent RAM capture samples at 200 Hz. On this hardware during these trials it held 376 records, about 1.87 s. A stop or fault freezes it; a subsequent arm starts a fresh capture. Normal monitor exit downloads it to a matching `.capture.csv`. The RAM tail is useful for detailed events but cannot establish an entire multi-second recovery.

For a comparable next test, confirm the active gains with `status`, enable `log 1`, apply one push, and leave time for it to settle before another push. Record whether final handling or falls were deliberate. Source defaults and settings of a previously flashed board can differ; a restart restores the defaults in the firmware actually on the board.
