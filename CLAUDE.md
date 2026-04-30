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

# Run with a vehicle config
./build/autonomous_drone --vehicle vehicles/racing_quad.json

# Run headless CI scenario
./build/autonomous_drone --headless scenarios/basic_mission.json

# Run scripted scenario (events + assertions)
./build/autonomous_drone --script scenarios/gps_recovery.json

# Run all tests
cd build && ctest --output-on-failure

# Run a single test binary
./build/test_drone
./build/test_physics
./build/test_sensors
```

**Prerequisites:** CMake 3.16+, C++17 compiler, GLFW3 and OpenGL. On macOS: `brew install glfw`. ImGui is fetched automatically via CMake FetchContent.

**Compiler warnings:** The build uses strict flags (`-Wall -Wextra -Wpedantic -Wshadow -Wconversion -Wsign-conversion` and more) on all project targets. These are real errors in CI-style builds.

## Architecture

This is a C++17 autonomous drone control simulator with an ImGui real-time visualizer, designed for testing autopilot software in a low-cost SITL environment.

**Threading model:** The simulation runs on a background thread; the main thread runs the ImGui/GLFW render loop. They communicate through `SharedState` (defined in `include/visualizer.h`), guarded by a `std::mutex`. The sim pushes telemetry at configurable rates (10 Hz display, 5 Hz trail, 1 Hz charts).

**Core data flow (each 0.01s tick on the sim thread):**
1. Sensor drift models update (`MockImu::update()`, `MockGps::update()`, `MockBarometer::update()`)
2. `FlightController::update()` — reads sensors, runs PID loops, sets drone velocity
3. `Navigator::update()` — advances waypoint state machine, issues commands to FlightController
4. Terrain height query + `Drone::update()` — applies velocity or 6-DOF physics, drains battery

**Core components:**
- `include/vec3.h` — Standalone Vec3 struct (extracted to break circular deps with physics_model.h)
- `include/drone.h` / `src/drone.cpp` — `Drone` class: position, velocity, battery, arm/disarm, optional 6-DOF physics mode, terrain ground elevation
- `include/sensor.h` / `src/sensor.cpp` — Abstract `Imu`/`Gps`/`Barometer`/`Magnetometer`/`Rangefinder` interfaces + `Mock*` implementations with bias drift, HDOP variability, pressure drift, hard/soft iron distortion
- `include/flight_controller.h` / `src/flight_controller.cpp` — `PidController` + `FlightController` with runtime-configurable PID gains and flight envelope limits via `apply_vehicle_config()`
- `include/navigation.h` / `src/navigation.cpp` — `Navigator` drives `FlightController` through waypoints with loiter timers and return-to-home
- `include/visualizer.h` / `src/visualizer.cpp` — ImGui/GLFW/OpenGL visualizer with `SharedState` bridge

**Physics and environment:**
- `include/physics_model.h` — 6-DOF rigid body physics: rotor thrust model, aerodynamic drag, ground effect, differential thrust torques, terrain-aware ground contact
- `include/terrain.h` — Procedural Perlin noise heightmap with configurable amplitude, frequency, octaves, seed
- `include/battery_model.h` — Non-linear LiPo discharge curve, voltage sag, temperature model

**External interfaces:**
- `include/mavlink_emulator.h` — Bidirectional MAVLink v2 SITL over UDP (outbound telemetry + inbound commands from external autopilots)
- `include/ros2_bridge.h` — JSON/UDP bridge to ROS 2 (companion node: `scripts/ros2_bridge_node.py`)

**Configuration and scenarios:**
- `config/drone_config.h` — Compile-time default parameters (PID gains, flight envelope, battery, sensor noise)
- `include/vehicle_config.h` — Runtime vehicle config loader from JSON (`vehicles/*.json`); overrides PID, envelope, physics params
- `include/json_parser.h` — Shared minimal JSON parser (no external dependency)
- `include/headless.h` — Basic headless CI: load JSON scenario, run sim, evaluate pass/fail
- `include/scenario_script.h` — Extended scripting: timed events (failures, wind changes, commands), conditional assertions, vehicle overrides

**Test structure:** No external test framework — uses `assert()`. Tests link against `drone_core` (built from `src/drone.cpp`, `src/sensor.cpp`, `src/flight_controller.cpp`, `src/navigation.cpp`). Integration tests run headless scenarios and scripted scenarios via CTest.
