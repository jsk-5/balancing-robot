# Repository Guidelines

## Project Structure & Module Organization

This repository develops an ESP32 balancing robot using Arduino firmware and a 3D-printed chassis.

- `src/main.cpp` is the active firmware entry point, containing MPU9250 calibration, gyro filtering, and stepper control.
- `platformio.ini` configures the `denky32` environment and the `hideakitai/MPU9250` dependency.
- `include/` holds project headers; `lib/` holds private libraries. Both currently contain only guidance files.
- `test/` is reserved for PlatformIO tests; no test suites are implemented yet.
- `docs/v0-0-1/` contains goals, component selection, prototype notes, and diagram assets.
- `models/blender/` contains the editable chassis scene and preview; `models/stl/` contains printable exports.
- Root-level `main_stepper.cpp` is a standalone motor experiment and is outside PlatformIO's default `src/` build.

## Build, Test, and Development Commands

Run these commands from the repository root with PlatformIO installed:

- `pio run -e denky32`: compile the firmware and resolve configured dependencies.
- `pio run -e denky32 -t upload`: flash a connected ESP32 board.
- `pio device monitor -b 115200`: inspect calibration and motor telemetry.
- `pio test -e denky32`: run tests once suites have been added under `test/`.

## Coding Style & Naming Conventions

Match existing C++ style: four-space indentation, opening braces on separate lines, `camelCase` functions and variables, and `UPPER_SNAKE_CASE` pin definitions and constants. Keep hardware values named, with units evident in names such as `STEP_DELAY_US`. No formatter or linter is configured.

Use numbered Markdown filenames for versioned design notes and descriptive `balance_robot_*` names for model assets. Update prototype notes when dimensions or component choices change.

## Testing Guidelines

There is no configured test framework or coverage threshold. For new automated suites, use directories such as `test/test_gyro_filter/`. Build firmware changes and document hardware checks: sensor startup, stationary calibration, rotation response, and motor direction. Secure the prototype before motor tests. Confirm wiring against the active firmware; the standalone stepper experiment uses a different direction pin.

## Commit & Pull Request Guidelines

History uses short, descriptive messages such as `Added 3d print writeup along with files and picture`; no formal prefix convention is established. Keep commits focused.

Pull requests should explain the change, list build or hardware validation, link relevant issues when available, and include previews for mechanical changes. Update Blender sources alongside affected STL exports. Keep generated `.pio/`, `outputs/`, and `work/` files out of commits.
