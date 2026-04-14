# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

## Build Commands

```bash
# Configure (out-of-source build)
cmake -B build -DCMAKE_BUILD_TYPE=Release

# Build all targets
cmake --build build

# Run the simulation (opens ImGui visualizer window)
./build/autonomous_drone

# Run all tests
cd build && ctest --output-on-failure

# Run a single test binary
./build/test_drone
./build/test_pid
```

**Prerequisites:** CMake 3.16+, C++17 compiler, GLFW3 and OpenGL. On macOS: `brew install glfw`. ImGui is fetched automatically via CMake FetchContent.

**Compiler warnings:** The build uses strict flags (`-Wall -Wextra -Wpedantic -Wshadow -Wconversion -Wsign-conversion` and more) on all project targets. These are real errors in CI-style builds.

## Architecture

This is a C++17 autonomous drone control simulator with an ImGui real-time visualizer.

**Threading model:** The simulation runs on a background thread; the main thread runs the ImGui/GLFW render loop. They communicate through `SharedState` (defined in `include/visualizer.h`), guarded by a `std::mutex`. The sim pushes telemetry at configurable rates (10 Hz display, 5 Hz trail, 1 Hz charts).

**Core data flow (each 0.01s tick on the sim thread):**
1. `FlightController::update()` — reads mock sensors, runs PID loops, sets drone velocity
2. `Navigator::update()` — advances waypoint state machine, issues commands to FlightController
3. `Drone::update()` — applies velocity, integrates position, drains battery

**Components:**
- `include/drone.h` / `src/drone.cpp` — `Drone` class: position, velocity, battery, arm/disarm state machine. Also defines `Vec3` math utility.
- `include/sensor.h` / `src/sensor.cpp` — Abstract `Imu`/`Gps`/`Barometer` interfaces + `Mock*` implementations with Gaussian noise (MT19937).
- `include/flight_controller.h` / `src/flight_controller.cpp` — Reusable `PidController` (single-axis) + `FlightController` (4 PID instances for altitude/x/y/yaw), with high-level commands: `takeoff`, `land`, `hover`, `go_to`.
- `include/navigation.h` / `src/navigation.cpp` — `Navigator` drives `FlightController` through a `std::vector<Waypoint>` sequence with loiter timers and return-to-home logic.
- `include/visualizer.h` / `src/visualizer.cpp` — ImGui/GLFW/OpenGL visualizer. Defines `SharedState` (the sim↔render bridge) and `run_visualizer()` which blocks until the window closes.

**Configuration:** All tuneable parameters (PID gains, flight envelope limits, battery thresholds, sensor noise, simulation timestep) are `constexpr` values in `config/drone_config.h`. Tune here first before touching logic.

**Test structure:** No external test framework — uses minimal custom assertions. Tests are linked against the `drone_core` static library (built from the 4 `src/*.cpp` files excluding `main.cpp` and `visualizer.cpp`).
