# Live laptop telemetry — 6 November 2026

The ESP32 now streams telemetry directly to the laptop at 10 Hz. The 200 Hz RAM ring, dynamic storage allocation, freeze/clear logic, capture checksum protocol and `capture`/`dump` commands have been removed. Sensor filtering, 200 Hz balance control, motor stepping, startup/recovery and Bluetooth heartbeat protection retain their existing behavior.

## Use

Build/upload the revised firmware, then run `make setup` once for the laptop dependencies. For USB:

```sh
.venv/bin/python scripts/robot_monitor.py --plot
```

For Bluetooth, pair BalanceRobot and provide its actual address or paired serial port:

```sh
.venv/bin/python scripts/robot_monitor.py --bluetooth AA:BB:CC:DD:EE:FF --plot
.venv/bin/python scripts/robot_monitor.py --bluetooth-port /dev/rfcomm0 --plot
```

The monitor sends `log 1` and `status`, subscribes again after firmware startup, and writes events, commands and measurements continuously to `outputs/logs/*.log`. `--output` chooses a new log path; existing files are never overwritten. `--plot` starts a separate graph process that follows that log, keeping GUI drawing outside the connection/heartbeat loop. Graphs show a rolling 30 seconds of tilt/target, angular rate, P/I/D, and commanded/estimated/target wheel speed. Estimated velocity is pulse based, without encoder feedback. Timestamps unwrap through the ESP32 millisecond rollover; a reboot starts a new graph segment. Graph history is bounded; the disk log retains the session.

Type tuning commands in the terminal. `quit`, Ctrl+C, duration expiry or keyboard EOF requests `stop` then `log 0`, briefly reads replies and closes. Use `--no-input` to record unattended. Closing just the graph leaves recording and control active; stop through the monitor. The monitor does not reconnect or send `arm` automatically. Firmware's existing automatic upright start/recovery still applies. Firmware streaming is off at boot until a client sends `log 1`.

For saved logs:

```sh
.venv/bin/python scripts/plot_telemetry.py
.venv/bin/python scripts/plot_telemetry.py outputs/logs/session.log
.venv/bin/python scripts/plot_telemetry.py outputs/logs/session.log --output outputs/plots/pid.png
```

The old `plot_capture.py` remains solely for archived `.capture.csv` files; new sessions do not create them.

## Limits and validation

Gyro calibration preserves the configured neutral `target` angle. Startup uses the firmware default (currently 0.8°); recalibration and automatic rearming retain the current setting. Automatic arming checks the upright window around that target and starts balancing with the same target. Runtime settings remain RAM only and revert to firmware defaults on reboot.

The angle graph separates **Base target** (`target` setting), **Velocity correction** (the velocity controller's angle offset), and **Combined target** (the angle used by the balance controller), alongside **Measured tilt**. Combined target is base target plus velocity correction, bounded to ±34° of upright and within 34° of the base target, below the 35° fall cutoff. The velocity correction respects these bounds as well as the configured `vmax` and `vslew`. Older logs without the component columns still plot, with those curves left empty. Restart the graph process to pick up plotting changes; no firmware upload is needed when these columns are already logged.

A 10 Hz stream shows broad movement and tuning trends; brief events between samples can be missed. There is no retained full-rate history or pre-stop terminal sample. Firmware drops optional telemetry instead of waiting for output; inspect `dropped_logs`, `missed` and timing diagnostics. Lost connections leave only the data already saved on the laptop. Bluetooth control retains the 1.5-second heartbeat timeout.

Build with `pio run -e denky32`. Run `.venv/bin/python -m unittest discover -s test/test_robot_monitor -v` for USB/Bluetooth pseudo-terminal sessions, command forwarding, heartbeat/restart handling, shutdown, stream parsing and saved-plot rendering. Existing balance/velocity/protocol host tests remain applicable.

Before motor trials, secure the chassis and check sensor startup, stationary calibration, rotation response and motor direction. Verify live graphs over the intended USB/Bluetooth connection, motor stop on monitor exit, heartbeat stop after link loss and control timing under traffic. Compilation and simulated connections do not validate physical Bluetooth behavior or robot stability.
