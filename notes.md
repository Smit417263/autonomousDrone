# Codebase Notes -- Autonomous Drone Control Simulator

## High-Level Architecture Overview

This is a C++17 autonomous drone control simulator with a real-time ImGui/OpenGL visualizer. The system models a quadrotor drone that follows waypoint missions, avoids obstacles, and provides both first-person and top-down views of the flight.

### Threading Model

Two threads cooperate:

- **Main thread**: Runs the GLFW/ImGui render loop at ~60 fps. Handles all user interaction (scenario selection, waypoint editing, mission start, timeline scrubbing).
- **Simulation thread**: Runs a fixed-timestep (0.01s) physics loop. Pushes telemetry snapshots to the render thread at configurable rates (10 Hz display, 5 Hz trail, 1 Hz charts).

The threads communicate through `SharedState`, a struct guarded by `std::mutex`. Atomic flags (`sim_started`, `sim_done`, `keep_running`, `sim_paused`) coordinate lifecycle without holding the mutex.

### Core Data Flow (per 0.01s simulation tick)

1. `FlightController::update()` -- reads mock sensors (GPS, barometer, IMU), runs PID loops for altitude/position/yaw, computes obstacle repulsion, sets drone velocity.
2. `Navigator::update()` -- advances waypoint state machine, issues commands (takeoff, go_to, hover, land) to the FlightController.
3. `Drone::update()` -- integrates position from velocity, drains battery proportionally to speed.

### Build System

CMake 3.16+ with C++17. Dear ImGui is fetched via FetchContent. GLFW3 and OpenGL are required system dependencies. The project compiles a `drone_core` static library (drone, sensor, flight_controller, navigation) that tests link against, plus the main executable that adds the visualizer and FPV renderer.

### Namespace Organization

- `drone::` -- Drone class, Vec3, DroneState
- `sensor::` -- Abstract sensor interfaces and mock implementations
- `control::` -- PidController and FlightController
- `nav::` -- Navigator, Waypoint, MissionState
- `obstacle::` -- Obstacle struct and potential-field avoidance functions
- `scenarios::` -- Predefined mission scenarios
- Anonymous namespaces in visualizer.cpp and fpv_renderer.cpp for rendering internals

---

## Configuration

### `config/drone_config.h`

**Purpose**: Centralised compile-time configuration for the entire system. All tunable parameters are `inline constexpr` values in the `config` namespace. This is the first place to adjust behavior before touching any logic.

**Key parameter groups**:

- **Physical properties**: `kDroneMassKg` (1.5 kg), `kMaxTakeoffWeightKg` (2.5 kg), `kMaxThrustN` (30 N).
- **Battery**: `kBatteryCapacityMah` (5000 mAh), voltage range (13.2-16.8 V), low battery threshold (20%) triggers return-to-home, critical threshold (10%) triggers emergency landing.
- **Flight envelope**: Default altitude (10 m), max altitude (120 m), max horizontal speed (15 m/s), max vertical speed (5 m/s climb, 3 m/s descent).
- **PID gains**: Altitude (Kp=2.5, Ki=0.6, Kd=0.0), Position (Kp=2.0, Ki=0.4, Kd=0.0), Yaw (Kp=1.0, Ki=0.1, Kd=0.3). Notable design decision: Kd is set to 0.0 for altitude and position because the mock sensors inject unfiltered Gaussian noise, and the derivative term would amplify that noise to max velocity every tick.
- **Navigation**: Waypoint reached radius (2 m), max waypoints (100), deceleration gain (1.8) for approach speed scaling.
- **Sensor rates**: IMU at 200 Hz, GPS at 10 Hz, barometer at 50 Hz (these rates are declared but not yet used for rate-limiting in the mock sensors).
- **Simulation**: Fixed timestep of 0.01 s, gravity at 9.81 m/s^2.

**Dependencies**: None (leaf header). Included by drone.cpp, flight_controller.cpp, navigation.cpp, sensor.cpp, and test files.

---

## Core Simulation

### `include/drone.h` / `src/drone.cpp`

**Purpose**: Defines the fundamental drone entity -- its kinematic state (position, velocity, orientation), battery model, and arming state machine.

**Key types and functions**:

- `Vec3` -- Lightweight 3-component vector with arithmetic operators (+, -, *, +=, -=), `magnitude()`, and `normalised()` (zero-safe, returns zero vector for near-zero magnitude). Used throughout the codebase for positions, velocities, and angular quantities.
- `DroneState` enum -- Seven states: `kDisarmed`, `kArmed`, `kTakingOff`, `kHovering`, `kNavigating`, `kLanding`, `kEmergency`. Stored as `uint8_t`.
- `Drone` class:
  - Constructor takes optional start position (defaults to origin).
  - Accessors: `position()`, `velocity()`, `orientation()`, `battery_pct()`, `state()`.
  - Mutators: `set_velocity()`, `set_orientation()`, `set_state()` -- used by FlightController to control the drone.
  - `adjust_battery(delta_pct)` -- clamps to [0, 100].
  - `update(dt)` -- integrates position from velocity (`position += velocity * dt`), drains battery proportional to speed: `drain = (0.08 + 0.02 * speed) * dt` percent per tick. At hover (~0 speed) this is ~0.08%/tick; at full speed (~15 m/s) it is ~0.38%/tick.
  - `arm()` -- transitions Disarmed to Armed; refuses if battery is below critical threshold (10%). Returns success/failure.
  - `disarm()` -- only allowed when altitude < 0.5 m and speed < 0.1 m/s. Zeroes velocity.
- `to_string(DroneState)` -- converts state enum to human-readable string.

**Design decisions**: The Drone is a pure data/physics object. It does not know about sensors or controllers -- those operate on it from outside (composition over inheritance).

**Connected to**: Everything. FlightController writes velocity/state, Navigator reads state/battery, sensors read position/orientation, visualizer reads all state.

### `include/obstacle.h`

**Purpose**: Defines cylindrical obstacles and a potential-field obstacle avoidance algorithm. This is a header-only file (all functions are `inline`).

**Key types and functions**:

- `Obstacle` struct -- center (Vec3, z ignored for 2-D avoidance), physical radius, safety margin, label. `avoidance_radius()` returns radius + margin.
- `horizontal_distance(obs, pos)` -- 2-D Euclidean distance from obstacle center to position.
- `repulsive_velocity(obs, pos, detection_mul=2.5, max_repulsion=10.0)` -- Potential-field repulsion algorithm. Returns a 2-D push-away vector (z=0). The detection zone extends to `avoidance_radius * detection_mul`. Strength is linearly interpolated: 0 at the detection boundary, `max_repulsion` at the avoidance radius, clamped inside. Direction is along the line from obstacle center to drone position (normalized).
- `combined_repulsion(obstacles, pos)` -- sums repulsive velocities from all obstacles. This simple additive approach can create local minima between closely-spaced obstacles, but works well for the scenarios defined.

**Connected to**: FlightController (blends repulsion into velocity commands), FpvRenderer and visualizer (renders obstacles), scenarios.h (defines obstacle layouts).

### `include/scenarios.h`

**Purpose**: Defines predefined test mission scenarios with waypoints and obstacles. Header-only.

**Key types and functions**:

- `Scenario` struct -- name, description, vector of Waypoints, vector of Obstacles.
- `get_all()` -- returns a vector of 5 predefined scenarios:
  1. **Simple Square** -- basic rectangular course at 10 m altitude, no obstacles.
  2. **Obstacle Slalom** -- 8 waypoints weaving between 4 tower obstacles with altitude changes.
  3. **Altitude Challenge** -- rapid altitude changes between 5-25 m, no obstacles.
  4. **Speed Run** -- long straight legs (100 m) at max speed, no obstacles.
  5. **Tight Corridors** -- navigate narrow gaps between 6 closely-spaced obstacle walls.

**Connected to**: visualizer.cpp (scenario selection dropdown in setup panel).

---

## Sensors

### `include/sensor.h` / `src/sensor.cpp`

**Purpose**: Abstract sensor interfaces and simulated (mock) implementations that inject Gaussian noise.

**Key types and functions**:

- **Abstract interfaces** (pure virtual):
  - `Imu` -- `read()` returns `ImuReading` (acceleration Vec3, angular_velocity Vec3).
  - `Gps` -- `read()` returns `GpsReading` (position Vec3 in ENU relative to home, num_sats).
  - `Barometer` -- `read()` returns `BarometerReading` (altitude_m, pressure_pa, temperature_c).
- **Mock implementations**:
  - `MockImu` -- reads drone orientation, adds Gaussian noise (default: accel_noise=0.1 m/s^2, gyro_noise=0.01 rad/s). Accelerometer includes gravity on the Z axis. Uses `mutable std::mt19937` seeded from high-resolution clock for non-deterministic runs.
  - `MockGps` -- reads drone position, adds Gaussian noise per axis (default: pos_noise=0.5 m). Reports a fixed 12-satellite fix.
  - `MockBarometer` -- reads drone altitude with noise (default: 0.3 m). Also computes realistic pressure using the international barometric formula and temperature using the ISA lapse rate.

**Design decisions**: Sensors use `mutable` RNG members so that `read()` can be `const` (matching the abstract interface). The abstract interfaces are designed for future hardware driver swap-in without touching the control stack.

**Connected to**: FlightController reads sensors each tick. Main.cpp creates mock instances and passes them to FlightController.

---

## Flight Control

### `include/flight_controller.h` / `src/flight_controller.cpp`

**Purpose**: PID-based flight controller that translates high-level commands into velocity setpoints.

**Key types and functions**:

- **`PidController`** -- Single-axis PID with:
  - **Anti-windup clamping**: The integral term is symmetrically clamped to `output_max / ki` (the value that would saturate the output from the integral term alone). This replaced an earlier dynamic clamp based on the proportional term that caused the integral to go deeply negative during large setpoint steps, severely degrading convergence.
  - **Derivative-kick guard**: On the first call (or after reset), the derivative term is zero to avoid a spike from undefined previous error.
  - **Output saturation**: Final output clamped to [output_min, output_max].
  - `reset()` -- clears integral accumulator, previous error, and first_call flag.
  - `set_gains()` -- runtime gain tuning; calls reset() since changing gains invalidates accumulated state.

- **`FlightController`** -- Owns 4 PID instances:
  - Altitude PID: output range [-kMaxDescentSpeedMs, kMaxVerticalSpeedMs] (asymmetric for climb vs descent).
  - Position X PID: output range [-kMaxHorizontalSpeedMs, kMaxHorizontalSpeedMs].
  - Position Y PID: same as X.
  - Yaw PID: output range [-pi, pi].

  **High-level commands**:
  - `takeoff(altitude)` -- arms the drone, sets target altitude, resets all PIDs.
  - `land()` -- sets target altitude to 0, resets altitude PID.
  - `hover()` -- locks current position as target.
  - `go_to(target)` -- sets 3-D target, resets horizontal PIDs (but NOT altitude PID, since altitude often stays the same between waypoints).
  - `emergency_stop()` -- sets emergency state, commands max descent, clears target.

  **`update(dt)` control loop**:
  1. Returns early if disarmed or in emergency.
  2. Checks battery -- triggers emergency if critically low.
  3. Reads GPS and barometer (IMU is read but not yet fused).
  4. Runs altitude PID on barometer altitude vs target Z.
  5. Runs position X/Y PIDs on GPS position vs target X/Y.
  6. Applies deceleration profile: scales horizontal speed proportionally to distance to target using `kDecelerationGain`, so the drone naturally slows on approach instead of overshooting.
  7. Applies obstacle avoidance: adds `combined_repulsion()` vector to the commanded velocity.
  8. Clamps final velocity to flight envelope limits (asymmetric vertical limits).
  9. Sets drone velocity.
  10. Handles state transitions: TakingOff -> Hovering when target reached; Landing -> Disarmed when altitude < 0.3 m.

  `is_target_reached()` -- checks if distance to target is less than `kWaypointReachedRadiusM` (2 m).

**Connected to**: Reads from sensor interfaces, writes to Drone. Navigator issues commands to FlightController. Receives obstacle list from main.cpp via `set_obstacles()`.

---

## Navigation

### `include/navigation.h` / `src/navigation.cpp`

**Purpose**: Waypoint-based mission planner and path follower. Drives the FlightController through an ordered sequence of waypoints.

**Key types and functions**:

- `Waypoint` struct -- position (Vec3), loiter_time_sec, label.
- `MissionState` enum -- 8 states: `kIdle`, `kTakingOff`, `kNavigating`, `kLoitering`, `kReturningHome`, `kLanding`, `kComplete`, `kAborted`.
- **Callback types**: `WaypointReachedCb(index, waypoint)` and `MissionCompleteCb()` -- optional function callbacks for mission events.

- **`Navigator`** class:
  - **Mission building**: `add_waypoint()` (with max cap at kMaxWaypoints=100), `clear_mission()`, `waypoint_count()`, `current_waypoint_index()` (returns `std::optional`, only valid during Navigation/Loitering states).
  - **Mission control**:
    - `start_mission()` -- requires waypoints and idle/complete state. Records home position, initiates takeoff to first waypoint's altitude (or default 10 m if first waypoint is at ground level).
    - `pause()` -- switches to hover at current position.
    - `resume()` -- re-issues go_to command for current waypoint.
    - `abort()` -- initiates return-to-home at current altitude.

  - **`update(dt)` state machine**:
    - **TakingOff**: waits for FlightController to reach target, then issues go_to for first waypoint.
    - **Navigating**: when target reached, fires waypoint callback, then either starts loiter timer or advances to next waypoint.
    - **Loitering**: accumulates elapsed time, advances when loiter duration is met.
    - **ReturningHome**: when home reached, issues land command.
    - **Landing**: when drone reports Disarmed, transitions to Complete and fires mission complete callback.

  - `advance_waypoint()` -- increments waypoint index; if all visited, initiates return-to-home (maintains current altitude during transit).
  - `check_battery_for_rth()` -- if battery drops below kLowBatteryThresholdPct (20%), triggers abort() (return-to-home), unless already heading home/landing/complete/aborted.

**Connected to**: Calls FlightController commands. Reads Drone state (battery, position, arm state). Used by main.cpp simulation loop.

---

## Visualization

### `include/visualizer.h` / `src/visualizer.cpp`

**Purpose**: ImGui/GLFW/OpenGL visualizer. Defines the shared state bridge between simulation and render threads, and implements the full UI.

**Key types and functions**:

- **`TelemetryFrame`** -- copyable snapshot of simulation state: position, velocity, battery_pct, drone_state, mission_state, sim_time, current_wp.
- **`SharedState`** -- thread-safe state bridge:
  - `mtx` (mutex) guards: latest TelemetryFrame, trail (position history), waypoints, obstacles, battery/altitude chart histories.
  - `HistoryEntry` -- snapshot with trail_count and chart_count for replay scrubbing.
  - Atomic flags: `sim_done`, `keep_running`, `sim_started`, `sim_paused`, `selected_scenario`.

- **`run_visualizer(state)`** -- public entry point. Blocks until window close. Initializes GLFW (OpenGL 3.2 core profile), creates ImGui context with dark theme, creates FpvRenderer, runs render loop.

- **Internal rendering** (anonymous namespace in visualizer.cpp):
  - `RenderSnap` -- lock-free copy of SharedState taken once per frame via `take_snapshot()`.
  - `MapXform` -- coordinate transform from world space to 2-D map screen coordinates. Auto-scales to fit all waypoints and obstacles with margin.
  - `draw_map()` -- renders 2-D top-down view: grid, obstacles (with physical radius and avoidance zone circles), planned path lines between waypoints, drone trail (color fading by age), waypoint markers (color-coded: gold=current, green=passed, blue=future), drone triangle marker.
  - `bat_col()` -- returns green/yellow/red ImVec4 based on battery percentage.
  - `render_setup_panel()` -- pre-mission UI: scenario dropdown, waypoint list with add/remove, obstacle list with add/remove, "Clear All" button, "START MISSION" button (disabled until at least one waypoint exists).
  - `render_frame()` -- main UI frame:
    - **Setup mode**: left panel = full 2-D map preview, right panel = setup screen.
    - **Runtime mode**: left panel = FPV camera (top 48%) + 2-D map (bottom), right panel = telemetry readouts (position, velocity, battery bar, states, waypoint list, obstacle list, altitude and battery charts), reset button.
    - **Timeline scrubber**: bottom bar with "LIVE" button and slider to scrub through history entries. Replay mode overrides displayed frame and trail/chart extent.

**Connected to**: SharedState is written by the simulation thread in main.cpp and read by the visualizer. Uses FpvRenderer for 3-D camera view. Uses scenarios.h for predefined missions.

### `include/fpv_renderer.h` / `src/fpv_renderer.cpp`

**Purpose**: Off-screen OpenGL 3.2 core-profile 3-D renderer for first-person and third-person camera views.

**Key types and functions**:

- `CameraMode` enum -- `kFirstPerson`, `kThirdPerson`.
- **`FpvRenderer`** class:
  - `init(width, height)` -- creates shader program, VAO/VBO, FBO with color texture and depth renderbuffer.
  - `resize(width, height)` -- recreates FBO when viewport changes.
  - `render(cam_pos, cam_vel, target, waypoints, obstacles, current_wp)` -- main render call:
    1. **Camera smoothing**: position is exponentially interpolated toward telemetry (factor 0.18), avoiding jitter from 10 Hz telemetry updates on a 60 fps render.
    2. **Look direction smoothing**: derived from velocity (if moving) or target direction (if slow), smoothed with factor 0.18.
    3. **View-projection matrix**: custom minimal mat4 math (identity, multiply, perspective at ~70 deg FOV, look_at). No dependency on GLM or similar.
    4. **First-person mode**: camera at drone position, looking forward with slight downward tilt (-2 m).
    5. **Third-person mode**: chase camera 15 m behind and 8 m above, looking at drone. Drone rendered as blue sphere.
    6. **Scene elements rendered**:
       - Ground: dark earth base quad, checkerboard grass tiles (10 m squares, two green tones), reference grid lines.
       - Trees: 50 procedural trees placed by a deterministic LCG PRNG (seed 0xDEADBEEF). Each has a brown cylinder trunk and green cone foliage with randomized dimensions. Trees are skipped if too close to waypoints or obstacles (8 m clearance).
       - Clouds: 12 fixed-position semi-transparent white ellipses at 35-50 m altitude.
       - Obstacles: red cylinders (30 m tall) with orange avoidance rings on ground.
       - Waypoints: colored poles with pyramidal top markers (gold=current, green=passed, blue=future).
  - `texture_id()` -- returns the FBO color texture for use with `ImGui::Image()`.

  **Drawing helpers**: `draw_cylinder()`, `draw_cone()`, `draw_sphere()`, `draw_ring()`, `draw_pole()`, `draw_ground()`, `draw_clouds()`, `draw_trees()` -- all generate triangle/line vertex arrays and upload via `upload_and_draw()` using GL_STREAM_DRAW.

  **Shader**: Minimal GLSL 150 vertex/fragment shader. Vertex shader applies MVP transform. Fragment shader outputs a uniform color. All geometry is flat-shaded (no lighting).

**Design decisions**: All matrix math is hand-rolled (no external math library). Camera smoothing via exponential interpolation avoids jitter from low-rate telemetry. Tree placement uses a deterministic LCG so positions are stable across frames. The FBO approach allows the 3-D scene to be rendered at a different resolution than the window.

**Connected to**: Used by visualizer.cpp's render_frame(). Receives drone state, waypoints, and obstacles.

---

## Application Entry Point

### `src/main.cpp`

**Purpose**: Entry point. Creates all objects, launches the simulation thread, runs the visualizer on the main thread.

**Key flow**:

1. Creates `SharedState` (waypoints/obstacles start empty -- UI populates them).
2. Launches `run_simulation()` on a background thread.
3. Calls `run_visualizer(state)` on the main thread (blocks until window closes).
4. Sets `keep_running = false` and joins the simulation thread.

**`run_simulation(state)` loop**:
- Outer loop: waits for `sim_started` flag (set by UI's "START MISSION" button), then runs a mission. After completion, loops back to wait for the next run.
- Per-mission setup: copies waypoints/obstacles from SharedState, creates fresh Drone, MockImu/MockGps/MockBarometer, FlightController, Navigator. Passes obstacles to FlightController. Registers waypoint/mission callbacks that print to stdout.
- Inner simulation loop: runs at 0.01 s timestep with a 600 s time limit. Calls `fc.update(dt)`, `navigator.update(dt)`, `quad.update(dt)` each tick. Pushes telemetry at 10 Hz, trail/history at 5 Hz, chart data at 1 Hz. Breaks on mission Complete or Aborted.

**Connected to**: Ties together all subsystems. SharedState bridges to visualizer.

---

## Tests

All tests use a minimal assertion-based approach with no external test framework. Each test binary is registered with CTest. Tests link against the `drone_core` static library.

### `tests/test_drone.cpp`

**Purpose**: Unit tests for `Vec3` and `Drone` classes.

**Tests** (12 total):
- `test_vec3_add`, `test_vec3_subtract`, `test_vec3_scalar_multiply` -- basic arithmetic.
- `test_vec3_magnitude` -- verifies 3-4-5 triangle gives magnitude 5.
- `test_vec3_normalised` -- unit vector from (0,0,5) gives (0,0,1).
- `test_vec3_normalised_zero` -- zero vector stays zero (no crash).
- `test_drone_initial_state` -- starts Disarmed, 100% battery, at origin.
- `test_drone_arm_disarm` -- arm succeeds with full battery, disarm works on ground.
- `test_drone_arm_low_battery` -- arm refuses at 5% battery.
- `test_drone_update_moves_position` -- velocity integration check.
- `test_drone_battery_drains` -- battery decreases after update with nonzero velocity.
- `test_drone_state_to_string` -- verifies string conversion.

Uses `approx()` helper with epsilon of 1e-6.

### `tests/test_pid.cpp`

**Purpose**: Unit tests for the PID controller.

**Tests** (8 total):
- `test_pid_proportional_only` -- Kp=2, error=4, output=8.
- `test_pid_integral_accumulates` -- Ki=1, constant error=5 for 10 steps of 0.1s, output converges to 5.
- `test_pid_derivative_responds_to_change` -- Kd=1, sudden error change of 10 in 0.1s, output=100.
- `test_pid_output_clamping` -- Kp=10, large error, output clamped to 5.
- `test_pid_negative_clamping` -- same but negative direction, clamped to -5.
- `test_pid_reset` -- after reset, first call has no derivative term; verifies P+I output.
- `test_pid_set_gains` -- runtime gain change works correctly.
- `test_pid_zero_dt_returns_zero` -- zero timestep produces zero output (guards division).

### `tests/test_pid_windup.cpp`

**Purpose**: Isolates PID anti-windup behavior for a large setpoint step (50 m position target), simulating horizontal approach without sensor noise.

**What it does**: Creates a position PID with the same gains as FlightController's position X PID. Runs a simple loop: compute velocity from PID, integrate position, repeat at 0.01 s timestep. Prints position/error/velocity at intervals. Expects convergence (error < 0.1 m) within 200 seconds. Returns 0 on success, 1 on failure.

**Notable**: This test was created to validate the anti-windup fix. The original dynamic integral clamp (based on proportional term) caused the integral to go deeply negative during large steps, preventing convergence. The fix uses a symmetric integral limit of `output_max / ki`.

### `tests/test_navigation_bug.cpp`

**Purpose**: Reproduces a "never clears leg 1" navigation bug by running the full simulation stack headless.

**What it does**: Sets up a 3-waypoint mission (launch at (0,0,10), leg 1 to (50,0,10), leg 2 to (50,30,10)). Runs the full simulation loop (FlightController + Navigator + Drone) for up to 120 seconds. Prints position every 5 seconds. Expects at least 2 waypoints to be reached. Returns 1 (bug confirmed) if fewer than 2 waypoints reached.

**Connected to**: Tests the full integration of FlightController, Navigator, Drone, and sensors working together.

---

## Build Configuration

### `CMakeLists.txt`

**Purpose**: CMake build configuration for the entire project.

**Key elements**:

- **Project**: `AutonomousDrone` v1.0.0, C++17 required, no extensions.
- **Dependencies**:
  - Dear ImGui v1.91.5 fetched via FetchContent (shallow clone).
  - OpenGL and glfw3 found via find_package.
  - On Apple, adds `/opt/homebrew` to CMAKE_PREFIX_PATH for Homebrew packages.
- **ImGui library** (`imgui_lib`): Static library built from ImGui core + GLFW/OpenGL3 backends. Warnings suppressed with `-w`.
- **Strict warnings** (`DRONE_WARNINGS`): Applied to all project targets: `-Wall -Wextra -Wpedantic -Wshadow -Wnon-virtual-dtor -Wold-style-cast -Wcast-align -Woverloaded-virtual -Wconversion -Wsign-conversion -Wnull-dereference -Wformat=2`.
- **drone_core** library: Static library from drone.cpp, sensor.cpp, flight_controller.cpp, navigation.cpp. Include paths: `include/` and `config/`.
- **autonomous_drone** executable: main.cpp + visualizer.cpp + fpv_renderer.cpp. Links against drone_core and imgui_lib. On Apple, links Cocoa, IOKit, CoreVideo frameworks.
- **Tests**: 4 test executables (test_drone, test_pid, test_navigation_bug, test_pid_windup), each linked against drone_core with strict warnings. Registered with CTest.
- **Install rules**: binary to `bin/`, library to `lib/`, headers to `include/`.
