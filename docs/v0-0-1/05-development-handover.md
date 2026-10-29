# Development handover — 23 October 2026

## Current implementation

The v0.1 goal is PID balancing. The active firmware in `src/main.cpp` is an intermediate experiment: it calibrates gyro Z, applies a low-pass filter, integrates rotation and commands one stepper to follow that angle. It does not yet implement a balancing controller or drive both motors.

PlatformIO targets `denky32` with Arduino and `hideakitai/MPU9250`. STEP/DIR are GPIO 23/5; I2C SDA/SCL are GPIO 21/22; the sensor address is 0x68. Serial runs at 115200 baud. The separate root-level motor experiment uses DIR GPIO 21 and is outside the default build.

The detailed [circuit diagram](assets/balance_robot_circuit.svg) proposes GPIO 25/26 for the second motor; those pins are not implemented in firmware. The older block diagram labels the sensor MPU6050, while the active firmware and detailed circuit diagram use MPU9250. Confirm actual hardware before changing sensor code or wiring. Component purchase status in the original selection notes may be historical.

## Mechanical state

Blender sources, previews, printable STLs and generation scripts are present. The chassis is 161 mm wide with 100 mm wheels and a nominal 16 mm upright ground clearance.

The perfboard test with 2.0 mm pins fitted successfully on 16 October 2026. Preserve 45.8 × 65.8 mm hole-centre spacing, 7 mm spacers, 3 mm pins and 0.5 mm tapered tips when integrating it into the chassis. Material and printer settings were not recorded.

Grooved wheel and rim-only test models exist for a 6 mm wide, 1 mm thick band: the groove is 6.2 mm wide and 0.8 mm deep. Physical band fit remains unverified.

The middle shelf now has two calibrated perfboard mounts and supports with zip-tie slots for a 28 × 64 mm converter; see [the circuit layout](06-middle-layer-circuit-mounts.md). The updated mesh and bare-board removal paths were checked; physical assembly fit remains unverified.

A separate [five-part modular chassis](07-modular-chassis.md) now includes locating tabs, six captive-nut joints matching the user’s 16 mm shank / 7 × 4 mm cylindrical-head bolts, a small joint fit test, and zip-tie slots for the 140 × 45 × 20 mm battery. Pending mechanical work includes printing the joint test, checking frame stiffness and integrated circuit clearance, and increasing wheel/corner clearance. See the preceding prototype and fit-test notes for calibrated dimensions.

## This computer

- Repository was clean on arrival, on `main` at `ef6542b`, tracking `origin/main`. Remote: `https://github.com/jsk-5/balancing-robot.git`. Remote freshness and authentication were not checked.
- Blender 5.2.2 LTS starts successfully outside the execution sandbox. Source scenes have not yet been opened or regenerated on this computer.
- PlatformIO was not found on PATH or in common per-user locations; system Python also has no pip module. Firmware compilation remains unverified. Install PlatformIO Core or the recommended VS Code PlatformIO extension, then run `pio run -e denky32`.
- No `/dev/ttyUSB*` or `/dev/ttyACM*` device was visible. Uploading, serial access permissions and hardware operation remain unverified.
- All seven binary STL files have lengths consistent with their declared triangle counts. This is a file-integrity check, not a mesh or printability validation.
- Relative model links in the perfboard and grooved-wheel notes were corrected during this review.

No automated test suites exist. After a successful build, secure the prototype and check sensor startup, stationary calibration, rotation response and motor direction using the active firmware wiring.
