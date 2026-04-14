#pragma once
/// @file visualizer.h
/// @brief Shared state and entry point for the Dear ImGui visualizer.

#include "drone.h"
#include "navigation.h"
#include "obstacle.h"

#include <atomic>
#include <mutex>
#include <vector>

/// One copyable snapshot of simulation telemetry (written by sim thread).
struct TelemetryFrame {
    drone::Vec3       position      = {};
    drone::Vec3       velocity      = {};
    float             battery_pct   = 100.f;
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
    std::vector<float>       battery_history;   ///< Time-series for chart.
    std::vector<float>       altitude_history;  ///< Time-series for chart.

    // ── Replay history (written by sim, read by renderer) ──────────────────
    struct HistoryEntry {
        TelemetryFrame frame;
        std::size_t    trail_count;  ///< Elements of trail[] valid at this time.
        std::size_t    chart_count;  ///< Elements of battery/altitude history at this time.
    };
    std::vector<HistoryEntry> history;  ///< Sampled at trail_hz (5 Hz).

    std::atomic<bool> sim_done    {false};
    std::atomic<bool> keep_running{true};

    // ── Simulation control ───────────────────────────────────────────────
    std::atomic<bool> sim_started{false};     ///< Play button pressed.
    std::atomic<bool> sim_paused {false};     ///< Pause toggle.
    std::atomic<int>  selected_scenario{-1};  ///< -1 = custom, 0+ = predefined.
};

/// Launch the ImGui window. Blocks until the user closes it.
void run_visualizer(SharedState& state);
