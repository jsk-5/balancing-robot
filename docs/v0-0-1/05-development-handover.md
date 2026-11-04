# Development handover — 23 October 2026

## Current implementation

The v0.1 goal is PID balancing. As of 3 November 2026, `src/main.cpp` implements filtered X-axis tilt estimation and a nominal 200 Hz PID driving both motors through a hardware step timer. It includes stationary gyro calibration, live serial tuning, quiet PC file logging via `scripts/robot_monitor.py` (telemetry off by default), integral anti-windup, speed/acceleration limits and fall/sensor/watchdog stops. Motor 1 remains inverted. Motors start disarmed; send `zero`, hold upright/still for 0.5 s, then `arm` after calibration. The physical wheel-speed cap has been removed. Default gains are Kp 50, Ki 0, Kd 12. `limit 0` disables the optional speed cap; positive values set a per-motor pulse rate. The 20 kHz step generator retains a 10000 pulses/s implementation ceiling. Wheel-speed logging currently assumes 100 mm wheels, 200 full steps/revolution and the previous full-step wiring; the revised diagrams specify 1/8 stepping as noted below. Falls latch off and immediately gate STEP outputs; optional enable wiring can also release coil holding torque. See [PID implementation and tuning](10-pid-balancing-and-tuning.md). Build and host controller tests pass; hardware stability and gains remain unverified.

PlatformIO targets `denky32` with Arduino and `hideakitai/MPU9250`. Motor 1 STEP/DIR are GPIO 4/16; motor 2 STEP/DIR are GPIO 5/18. I2C SDA/SCL are GPIO 21/23; the sensor address is 0x68. Serial runs at 115200 baud. The separate root-level motor experiment is outside the default build and its GPIO 23/21 pins conflict with the current sensor wiring.

The [circuit diagram](assets/balance_robot_circuit.svg) and [editable block diagram](images/balancing_robot_block_diagram.drawio.svg) now show the chosen MPU9250 and motor GPIO assignments. Both drivers are specified for **1/8 stepping: M0 and M1 to 3V3, M2 to GND**, matching the [DRV8825 mode table](https://www.pololu.com/product/2133/). The current firmware still has `MOTOR_MICROSTEPS = 1`; set it to `8` when adopting this wiring so speed conversion matches the drivers. The full-step speed examples in the README and tuning notes describe the existing firmware assumption; at 1/8 stepping the same pulse rate gives one eighth of that wheel speed. Component purchase status in the original selection notes may be historical.

## Mechanical state

Blender sources, previews, printable STLs and generation scripts are present. The chassis is 161 mm wide with 100 mm wheels and a nominal 16 mm upright ground clearance.

The perfboard test with 2.0 mm pins fitted successfully on 16 October 2026. The one-piece chassis preserves 45.8 × 65.8 mm hole-centre spacing, 7 mm spacers, 3 mm pins and 0.5 mm tapered tips. The modular middle plate now retains the spacing and spacer height but replaces the pins with [M2 fasteners](08-bolted-middle-plate.md). The [M3 sensor mount is beneath the protected battery top deck](09-protected-battery-top.md). Material and printer settings were not recorded.

Grooved wheel and rim-only test models exist for a 6 mm wide, 1 mm thick band: the groove is 6.2 mm wide and 0.8 mm deep. Physical band fit remains unverified.

The middle shelf now has two calibrated perfboard mounts and supports with zip-tie slots for a 28 × 64 mm converter; see [the circuit layout](06-middle-layer-circuit-mounts.md). The updated mesh and bare-board removal paths were checked; physical assembly fit remains unverified.

A separate [five-part modular chassis](07-modular-chassis.md) now includes locating tabs, six captive-nut joints matching the user’s 16 mm shank / 7 × 4 mm cylindrical-head bolts, a small joint fit test, and zip-tie slots for the 140 × 45 × 20 mm battery. Pending mechanical work includes printing the joint test, checking frame stiffness and integrated circuit clearance, and increasing wheel/corner clearance. See the preceding prototype and fit-test notes for calibrated dimensions.

## Arrival snapshot (23 October 2026)

- Repository was clean on arrival, on `main` at `ef6542b`, tracking `origin/main`. Remote: `https://github.com/jsk-5/balancing-robot.git`. Remote freshness and authentication were not checked.
- Blender 5.2.2 LTS starts successfully outside the execution sandbox. Source scenes have not yet been opened or regenerated on this computer.
- PlatformIO was not found on PATH or in common per-user locations; system Python also has no pip module. Firmware compilation remains unverified. Install PlatformIO Core or the recommended VS Code PlatformIO extension, then run `pio run -e denky32`.
- No `/dev/ttyUSB*` or `/dev/ttyACM*` device was visible. Uploading, serial access permissions and hardware operation remain unverified.
- All seven binary STL files have lengths consistent with their declared triangle counts. This is a file-integrity check, not a mesh or printability validation.
- Relative model links in the perfboard and grooved-wheel notes were corrected during this review.

Host tests now cover the filter and PID; see the tuning notes for their command. Secure the prototype and check sensor startup, stationary calibration, rotation response, motor direction and fault stops before tuning on the floor.
