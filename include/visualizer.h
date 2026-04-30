#pragma once
/// @file visualizer.h
/// @brief Shared state and entry point for the Dear ImGui visualizer.

#include "drone.h"
#include "failure_injection.h"
#include "flight_logger.h"
#include "geofence.h"
#include "navigation.h"
#include "obstacle.h"
#include "run_recorder.h"

#include <atomic>
#include <memory>
#include <mutex>
#include <vector>

/// One copyable snapshot of simulation telemetry (written by sim thread).
struct TelemetryFrame {
    drone::Vec3       position      = {};
    drone::Vec3       velocity      = {};
    drone::Vec3       wind          = {};
    float             battery_pct   = 100.f;
    float             battery_voltage    = 16.8f;
    float             battery_temp_c     = 20.f;
    float             battery_current_a  = 0.f;
    float             est_flight_time_sec = 0.f;
    drone::DroneState drone_state   = drone::DroneState::kDisarmed;
    nav::MissionState mission_state = nav::MissionState::kIdle;
    double            sim_time      = 0.0;
    std::size_t       current_wp    = 0;
};

/// Thread-safe state shared between the simulation thread and the render thread.
struct SharedState {
    std::mutex mtx;

    TelemetryFrame           latest;
    std::vector<drone::Vec3> trail;             ///< Sampled position history.
    std::vector<nav::Waypoint>       waypoints;   ///< Set once before sim starts.
    std::vector<obstacle::Obstacle>  obstacles;   ///< Set once before sim starts.
    std::vector<geofence::GeofenceZone> geofence_zones;  ///< No-fly zones.
    geofence::GeofenceBounds geofence_bounds{-200, 200, -200, 200, 120}; ///< Max flight area.
    std::vector<float>       battery_history;   ///< Time-series for chart.
    std::vector<float>       altitude_history;  ///< Time-series for chart.

    // ── Replay history (written by sim, read by renderer) ──────────────────
    struct HistoryEntry {
        TelemetryFrame frame;
        std::size_t    trail_count;  ///< Elements of trail[] valid at this time.
        std::size_t    chart_count;  ///< Elements of battery/altitude history at this time.
    };
    std::vector<HistoryEntry> history;  ///< Sampled at trail_hz (5 Hz).

    std::shared_ptr<FlightLogger> logger = std::make_shared<FlightLogger>();

    std::atomic<bool> sim_done    {false};
    std::atomic<bool> keep_running{true};

    // ── Simulation control ───────────────────────────────────────────────
    std::atomic<bool> sim_started{false};     ///< Play button pressed.
    std::atomic<bool> sim_paused {false};     ///< Pause toggle.
    std::atomic<int>  selected_scenario{-1};  ///< -1 = custom, 0+ = predefined.

    // ── Path planning ───────────────────────────────────────────────────
    std::atomic<bool> use_path_planning{false}; ///< Enable RRT* path planning.
    std::vector<drone::Vec3> planned_path;      ///< Planned path for visualizer (guarded by mtx).

    // ── Manual flight control ────────────────────────────────────────────
    std::atomic<bool> manual_mode{false};     ///< Toggle between auto and manual.
    drone::Vec3       manual_velocity{};      ///< Commanded velocity (guarded by mtx).

    // ── Swarm ───────────────────────────────────────────────────────────
    std::atomic<bool> swarm_enabled{false};
    std::atomic<int>  swarm_count{3};         ///< 2-5 drones.
    std::atomic<int>  swarm_formation{0};     ///< 0=line, 1=V, 2=circle, 3=grid.
    std::vector<std::vector<drone::Vec3>> swarm_trails;  ///< Per-drone trails (guarded by mtx).
    std::vector<TelemetryFrame>           swarm_latest;  ///< Per-drone telemetry (guarded by mtx).

    // ── Failure injection ────────────────────────────────────────────────
    std::vector<failure::FailureEvent> scheduled_failures;  ///< Set in setup (guarded by mtx).
    std::vector<failure::FailureEvent> active_failures;     ///< Updated by sim (guarded by mtx).

    // ── Deterministic replay ────────────────────────────────────────────
    std::atomic<unsigned> sim_seed{42};           ///< Sensor RNG seed (0 = random).
    std::vector<recorder::RunRecord> past_runs;   ///< Completed runs (guarded by mtx).

    // ── Physics mode ────────────────────────────────────────────────────
    std::atomic<bool> physics_enabled{false}; ///< 6-DOF rigid body physics.

    // ── Terrain ─────────────────────────────────────────────────────────
    std::atomic<bool> terrain_enabled{false};  ///< Procedural terrain heightmap.
    std::atomic<int>  terrain_amplitude{15};   ///< Peak-to-valley height (m).
    std::atomic<int>  terrain_seed{0};         ///< Terrain noise seed.

    // ── Vehicle config ──────────────────────────────────────────────────
    std::string vehicle_name;  ///< Loaded vehicle name (guarded by mtx).

    // ── ROS 2 bridge ──────────────────────────────────────────────────────
    std::atomic<bool> ros2_bridge_enabled{false};
    std::atomic<int>  ros2_bridge_port{9090};

    // ── MAVLink ─────────────────────────────────────────────────────────
    std::atomic<bool> mavlink_enabled{false};
    std::atomic<int>  mavlink_port{14550};
    std::atomic<bool> mavlink_external_connected{false}; ///< External autopilot detected.
};

/// Launch the ImGui window. Blocks until the user closes it.
void run_visualizer(SharedState& state);
