# Autonomous Drone Control System

A modern C++17 starter template for developing autonomous drone software. This project provides a clean, well-documented foundation with PID-based flight control, simulated sensors, and waypoint-following navigation.

## Project Structure

```
testing/
├── CMakeLists.txt              # Build configuration
├── README.md
├── .gitignore
├── config/
│   └── drone_config.h          # Compile-time tuneable parameters
├── include/
│   ├── drone.h                 # Drone class (position, velocity, orientation, battery)
│   ├── sensor.h                # Abstract sensor interfaces + mock implementations
│   ├── flight_controller.h     # PID controller and high-level flight commands
│   └── navigation.h            # Waypoint mission planner
├── src/
│   ├── main.cpp                # Entry point – runs a simulated mission
│   ├── drone.cpp               # Drone kinematic model and battery
│   ├── sensor.cpp              # Mock IMU, GPS, and barometer with Gaussian noise
│   ├── flight_controller.cpp   # PID loops for altitude, position, and yaw
│   └── navigation.cpp          # Waypoint sequencer with loiter and RTH
├── tests/
│   ├── test_drone.cpp          # Unit tests for Drone and Vec3
│   └── test_pid.cpp            # Unit tests for the PID controller
├── lib/                        # Third-party libraries (empty – add Eigen, MAVLink, etc.)
└── build/                      # Out-of-source build directory (gitignored)
```

## Key Components

### Drone (`drone.h` / `drone.cpp`)
Core vehicle model with 3-D position, velocity, and orientation. Includes a simple battery drain model and arming/disarming logic with safety checks.

### Sensors (`sensor.h` / `sensor.cpp`)
Abstract interfaces for IMU, GPS, and barometer. Mock implementations read the drone's true state and inject configurable Gaussian noise, enabling realistic controller testing without hardware.

### Flight Controller (`flight_controller.h` / `flight_controller.cpp`)
Three independent PID loops (altitude, horizontal position, yaw) with integral anti-windup and output clamping. Exposes high-level commands: `takeoff()`, `land()`, `hover()`, `go_to()`, and `emergency_stop()`.

### Navigation (`navigation.h` / `navigation.cpp`)
Mission-level waypoint sequencer. Supports loiter timers at each waypoint, automatic return-to-home on mission completion or low battery, and pause/resume/abort commands.

### Configuration (`config/drone_config.h`)
All tuneable parameters (PID gains, flight envelope limits, battery thresholds, sensor rates) are centralised as `inline constexpr` values for easy adjustment.

## Prerequisites

- **CMake** 3.16 or later
- A C++17-capable compiler (GCC 7+, Clang 5+, MSVC 19.14+)

## Building

```bash
# Configure (from the project root)
cmake -B build -DCMAKE_BUILD_TYPE=Release

# Build
cmake --build build

# Run the simulation
./build/autonomous_drone
```

## Running Tests

```bash
# After building:
cd build
ctest --output-on-failure
```

Or run individual test executables directly:

```bash
./build/test_drone
./build/test_pid
```

## Extending the Project

Some natural next steps:

- **Sensor fusion** – Add a Kalman filter (EKF) to fuse IMU, GPS, and barometer readings.
- **Obstacle avoidance** – Integrate a LIDAR or depth-camera sensor and add reactive planning.
- **MAVLink integration** – Replace the mock sensors with MAVLink message parsing for real autopilots.
- **Visualisation** – Pipe telemetry to a 3-D viewer (e.g. RViz, Gazebo, or a simple OpenGL window).
- **Hardware-in-the-loop (HITL)** – Swap mock sensors for serial/UDP drivers and run against a real flight controller.

## Licence

This template is released into the public domain. Use it however you like.
