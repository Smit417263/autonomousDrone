/// @file main.cpp
/// @brief Entry point for the Autonomous Drone simulation with ImGui visualizer.
///
/// The simulation runs on a background thread and pushes telemetry into a
/// SharedState struct.  The main thread runs the ImGui render loop, consuming
/// those snapshots at ~60 fps.

#include "drone.h"
#include "drone_config.h"
#include "flight_controller.h"
#include "navigation.h"
#include "sensor.h"
#include "visualizer.h"

#include <cstdio>
#include <cstdlib>
#include <thread>

// ─── Simulation (runs on background thread) ───────────────────────────────────
static void run_simulation(SharedState& state) {
    // ── Drone + sensors + controller ────────────────────────────────────────
    drone::Drone quad({0.0, 0.0, 0.0});

    sensor::MockImu       imu {quad};
    sensor::MockGps       gps {quad};
    sensor::MockBarometer baro{quad};

    control::FlightController fc{quad, imu, gps, baro};

    // ── Mission ──────────────────────────────────────────────────────────────
    nav::Navigator navigator{fc, quad};
    navigator.add_waypoint({{  0.0,  0.0, 10.0}, 2.0, "Launch climb"});
    navigator.add_waypoint({{ 50.0,  0.0, 10.0}, 0.0, "Leg 1 end"});
    navigator.add_waypoint({{ 50.0, 30.0, 10.0}, 0.0, "Leg 2 end"});
    navigator.add_waypoint({{  0.0, 30.0, 10.0}, 0.0, "Leg 3 end"});
    navigator.add_waypoint({{  0.0,  0.0, 10.0}, 0.0, "Return overhead"});

    navigator.on_waypoint_reached([](std::size_t idx, const nav::Waypoint& wp) {
        std::printf("  >>> Waypoint %zu reached: \"%s\"\n", idx, wp.label.c_str());
    });
    navigator.on_mission_complete([]() {
        std::puts("  >>> Mission complete – landed safely.");
    });

    if (!navigator.start_mission()) {
        std::fputs("[error] Failed to start mission.\n", stderr);
        return;
    }

    // ── Simulation loop ──────────────────────────────────────────────────────
    constexpr double dt         = config::kSimTimeStepSec;
    constexpr double max_time   = 600.0;
    constexpr double update_hz  = 10.0;   // telemetry push rate to renderer
    constexpr double trail_hz   =  5.0;   // trail dot sampling rate
    constexpr double chart_hz   =  1.0;   // time-series chart sampling rate

    double sim_time    = 0.0;
    double next_update = 0.0;
    double next_trail  = 0.0;
    double next_chart  = 0.0;

    while (sim_time < max_time && state.keep_running.load()) {
        fc.update(dt);
        navigator.update(dt);
        quad.update(dt);

        // Push latest telemetry
        if (sim_time >= next_update) {
            auto wp_idx = navigator.current_waypoint_index();
            std::lock_guard<std::mutex> lk(state.mtx);
            auto& f        = state.latest;
            f.position      = quad.position();
            f.velocity      = quad.velocity();
            f.battery_pct   = (float)quad.battery_pct();
            f.drone_state   = quad.state();
            f.mission_state = navigator.mission_state();
            f.sim_time      = sim_time;
            f.current_wp    = wp_idx.value_or(0);
            next_update += 1.0 / update_hz;
        }

        // Trail + history sample (same rate — one lock, always in sync)
        if (sim_time >= next_trail) {
            auto wp_hist = navigator.current_waypoint_index();
            std::lock_guard<std::mutex> lk(state.mtx);
            if (state.trail.size() < 3000) {
                state.trail.push_back(quad.position());

                SharedState::HistoryEntry entry;
                auto& hf        = entry.frame;
                hf.position      = quad.position();
                hf.velocity      = quad.velocity();
                hf.battery_pct   = (float)quad.battery_pct();
                hf.drone_state   = quad.state();
                hf.mission_state = navigator.mission_state();
                hf.sim_time      = sim_time;
                hf.current_wp    = wp_hist.value_or(0);
                entry.trail_count = state.trail.size();
                entry.chart_count = state.altitude_history.size();
                state.history.push_back(std::move(entry));
            }
            next_trail += 1.0 / trail_hz;
        }

        // Chart sample
        if (sim_time >= next_chart) {
            std::lock_guard<std::mutex> lk(state.mtx);
            if (state.altitude_history.size() < 600) {
                state.altitude_history.push_back((float)quad.position().z);
                state.battery_history .push_back((float)quad.battery_pct());
            }
            next_chart += 1.0 / chart_hz;
        }

        sim_time += dt;

        if (navigator.mission_state() == nav::MissionState::kComplete ||
            navigator.mission_state() == nav::MissionState::kAborted)
            break;
    }

    state.sim_done.store(true);
    std::puts("[done] Simulation finished.");
}

// ═══════════════════════════════════════════════════════════════════════════════

int main() {
    std::puts("========================================");
    std::puts("   Autonomous Drone Control System");
    std::puts("   v1.0.0 – Simulation Mode");
    std::puts("========================================\n");
    std::puts("[init] Opening visualizer window...");

    SharedState state;

    // Pre-populate waypoints so the map renders them from frame 1.
    state.waypoints = {
        {{  0.0,  0.0, 10.0}, 2.0, "Launch climb"},
        {{ 50.0,  0.0, 10.0}, 0.0, "Leg 1 end"},
        {{ 50.0, 30.0, 10.0}, 0.0, "Leg 2 end"},
        {{  0.0, 30.0, 10.0}, 0.0, "Leg 3 end"},
        {{  0.0,  0.0, 10.0}, 0.0, "Return overhead"},
    };

    // Launch simulation on background thread
    std::thread sim_thread(run_simulation, std::ref(state));

    // Run the visualizer on the main thread (blocks until window is closed)
    run_visualizer(state);

    // Signal sim thread to stop, then wait for it
    state.keep_running.store(false);
    sim_thread.join();

    return EXIT_SUCCESS;
}
