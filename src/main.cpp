/// @file main.cpp
/// @brief Entry point for the Autonomous Drone simulation with ImGui visualizer.
///
/// The simulation runs on a background thread and pushes telemetry into a
/// SharedState struct.  The main thread runs the ImGui render loop, consuming
/// those snapshots at ~60 fps.

#include "drone.h"
#include "drone_config.h"
#include "flight_controller.h"
#include "flight_logger.h"
#include "geofence.h"
#include "navigation.h"
#include "obstacle.h"
#include "path_planner.h"
#include "sensor.h"
#include "visualizer.h"
#include "wind.h"

#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <thread>

// ─── Simulation (runs on background thread) ───────────────────────────────────
static void run_simulation(SharedState& state) {
    while (state.keep_running.load()) {
        // Wait for the user to press the play button in the UI.
        while (!state.sim_started.load() && state.keep_running.load()) {
            std::this_thread::sleep_for(std::chrono::milliseconds(50));
        }
        if (!state.keep_running.load()) return;

        // Read the mission configuration that the UI thread prepared.
        std::vector<nav::Waypoint> mission_wps;
        std::vector<obstacle::Obstacle> mission_obs;
        std::vector<geofence::GeofenceZone> mission_gzones;
        geofence::GeofenceBounds mission_gbounds;
        {
            std::lock_guard<std::mutex> lk(state.mtx);
            mission_wps = state.waypoints;
            mission_obs = state.obstacles;
            mission_gzones = state.geofence_zones;
            mission_gbounds = state.geofence_bounds;
        }

        // ── RRT* path planning (runs once at mission start) ────────────────
        if (state.use_path_planning.load() && mission_wps.size() >= 2 &&
            (!mission_obs.empty() || !mission_gzones.empty())) {
            std::puts("[plan] Running RRT* path planner...");
            planner::PlannerConfig pcfg;
            std::vector<nav::Waypoint> planned_wps;
            std::vector<drone::Vec3> full_planned_path;

            drone::Vec3 prev_pos = {0.0, 0.0, mission_wps[0].position.z};
            for (std::size_t wi = 0; wi < mission_wps.size(); ++wi) {
                const auto& wp = mission_wps[wi];
                auto segment = planner::plan_path(
                    prev_pos, wp.position, mission_obs, mission_gzones, pcfg);

                for (std::size_t si = 1; si < segment.size(); ++si) {
                    full_planned_path.push_back(segment[si]);
                    if (si < segment.size() - 1) {
                        nav::Waypoint iwp;
                        iwp.position = segment[si];
                        iwp.loiter_time_sec = 0.0;
                        iwp.label = "";
                        planned_wps.push_back(iwp);
                    } else {
                        planned_wps.push_back(wp);
                    }
                }
                prev_pos = wp.position;
            }

            std::printf("[plan] Planned %zu waypoints (was %zu).\n",
                        planned_wps.size(), mission_wps.size());
            mission_wps = planned_wps;

            {
                std::lock_guard<std::mutex> lk(state.mtx);
                state.planned_path = full_planned_path;
            }
        } else {
            std::lock_guard<std::mutex> lk(state.mtx);
            state.planned_path.clear();
        }

        // ── Drone + sensors + controller ────────────────────────────────────
        drone::Drone quad({0.0, 0.0, 0.0});

        sensor::MockImu       imu {quad};
        sensor::MockGps       gps {quad};
        sensor::MockBarometer baro{quad};

        control::FlightController fc{quad, imu, gps, baro};

        // Pass obstacles to the flight controller for avoidance
        if (!mission_obs.empty()) {
            fc.set_obstacles(mission_obs);
        }

        // ── Mission ─────────────────────────────────────────────────────────
        nav::Navigator navigator{fc, quad};
        for (const auto& wp : mission_wps) {
            navigator.add_waypoint(wp);
        }

        navigator.on_waypoint_reached([](std::size_t idx, const nav::Waypoint& wp) {
            std::printf("  >>> Waypoint %zu reached: \"%s\"\n", idx, wp.label.c_str());
        });
        navigator.on_mission_complete([]() {
            std::puts("  >>> Mission complete – landed safely.");
        });

        if (!navigator.start_mission()) {
            std::fputs("[error] Failed to start mission.\n", stderr);
            state.sim_started.store(false);
            continue;
        }

        // ── Wind ────────────────────────────────────────────────────────────
        wind::Wind wind_sim(
            {config::kWindDirectionX, config::kWindDirectionY, 0.0},
            config::kWindEnabled ? config::kWindSpeedMs : 0.0,
            config::kWindEnabled ? config::kGustMaxSpeedMs : 0.0,
            config::kGustIntervalSec,
            config::kWindEnabled ? config::kTurbulenceIntensity : 0.0);

        // ── Simulation loop ─────────────────────────────────────────────────
        constexpr double dt         = config::kSimTimeStepSec;
        constexpr double max_time   = 600.0;
        constexpr double update_hz  = 10.0;   // telemetry push rate to renderer
        constexpr double trail_hz   =  5.0;   // trail dot sampling rate
        constexpr double chart_hz   =  1.0;   // time-series chart sampling rate

        double sim_time    = 0.0;
        double next_update = 0.0;
        double next_trail  = 0.0;
        double next_chart  = 0.0;
        bool   geofence_rth_triggered = false;
        const drone::Vec3 home_pos{0.0, 0.0, 0.0};

        while (sim_time < max_time && state.keep_running.load()
               && state.sim_started.load()) {
            // Manual vs autonomous control
            if (state.manual_mode.load()) {
                drone::Vec3 manual_vel;
                {
                    std::lock_guard<std::mutex> lk(state.mtx);
                    manual_vel = state.manual_velocity;
                }
                quad.set_velocity(manual_vel);
            } else {
                fc.update(dt);
                navigator.update(dt);
            }
            quad.set_wind(wind_sim.sample(dt));
            quad.update(dt);

            // ── Geofence enforcement ───────────────────────────────────────
            if (quad.state() != drone::DroneState::kDisarmed &&
                quad.state() != drone::DroneState::kEmergency) {
                const auto& pos = quad.position();

                // Check hard breach: inside a no-fly zone or outside bounds
                const bool inside_nfz = geofence::is_inside_any(mission_gzones, pos);
                const bool outside_bounds = geofence::is_outside_bounds(mission_gbounds, pos);

                if ((inside_nfz || outside_bounds) && !geofence_rth_triggered) {
                    // Emergency RTH: fly back to start position
                    std::puts("  !!! GEOFENCE BREACH – emergency return to home");
                    geofence_rth_triggered = true;
                    fc.go_to({home_pos.x, home_pos.y, 10.0});
                }

                // Soft repulsion: push away from nearby zone boundaries
                if (!geofence_rth_triggered) {
                    const auto zone_rep = geofence::geofence_repulsion(mission_gzones, pos);
                    const auto bounds_rep = geofence::bounds_repulsion(mission_gbounds, pos);
                    const auto combined = zone_rep + bounds_rep;
                    if (combined.magnitude() > 0.1) {
                        // Blend repulsion into the drone velocity
                        auto vel = quad.velocity();
                        vel += combined * dt * 5.0;  // Scale for responsiveness
                        quad.set_velocity(vel);
                    }
                }
            }

            // Push latest telemetry
            if (sim_time >= next_update) {
                auto wp_idx = navigator.current_waypoint_index();
                {
                    std::lock_guard<std::mutex> lk(state.mtx);
                    auto& f        = state.latest;
                    f.position      = quad.position();
                    f.velocity      = quad.velocity();
                    f.wind          = quad.wind_velocity();
                    f.battery_pct   = static_cast<float>(quad.battery_pct());
                    f.battery_voltage    = static_cast<float>(quad.battery_model().voltage());
                    f.battery_temp_c     = static_cast<float>(quad.battery_model().temperature_c());
                    f.battery_current_a  = static_cast<float>(quad.battery_model().current_amps());
                    f.est_flight_time_sec = static_cast<float>(quad.battery_model().time_remaining_sec());
                    f.drone_state   = quad.state();
                    f.mission_state = navigator.mission_state();
                    f.sim_time      = sim_time;
                    f.current_wp    = wp_idx.value_or(0);
                }
                // Log telemetry (FlightLogger has its own mutex)
                state.logger->log(
                    sim_time,
                    quad.position(),
                    quad.velocity(),
                    quad.battery_pct(),
                    drone::to_string(quad.state()),
                    nav::to_string(navigator.mission_state()),
                    wp_idx.value_or(0));
                next_update += 1.0 / update_hz;
            }

            // Trail + history sample
            if (sim_time >= next_trail) {
                auto wp_hist = navigator.current_waypoint_index();
                std::lock_guard<std::mutex> lk(state.mtx);
                if (state.trail.size() < 3000) {
                    state.trail.push_back(quad.position());

                    SharedState::HistoryEntry entry;
                    auto& hf        = entry.frame;
                    hf.position      = quad.position();
                    hf.velocity      = quad.velocity();
                    hf.wind          = quad.wind_velocity();
                    hf.battery_pct   = static_cast<float>(quad.battery_pct());
                    hf.battery_voltage    = static_cast<float>(quad.battery_model().voltage());
                    hf.battery_temp_c     = static_cast<float>(quad.battery_model().temperature_c());
                    hf.battery_current_a  = static_cast<float>(quad.battery_model().current_amps());
                    hf.est_flight_time_sec = static_cast<float>(quad.battery_model().time_remaining_sec());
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
                    state.altitude_history.push_back(static_cast<float>(quad.position().z));
                    state.battery_history .push_back(static_cast<float>(quad.battery_pct()));
                }
                next_chart += 1.0 / chart_hz;
            }

            sim_time += dt;

            if (navigator.mission_state() == nav::MissionState::kComplete ||
                navigator.mission_state() == nav::MissionState::kAborted)
                break;
        }

        // Only mark sim_done if the run wasn't aborted by the UI (RESET
        // clears sim_started).  Without this guard the sim thread would
        // re-set sim_done=true after the user already cleared it, forcing
        // the user back to the "MISSION COMPLETE" screen instead of setup.
        if (state.sim_started.load()) {
            state.sim_done.store(true);
            state.sim_started.store(false);
            std::puts("[done] Simulation finished.");
        } else {
            std::puts("[done] Simulation aborted by user.");
        }
    }  // outer while — wait for next run
}

// ═══════════════════════════════════════════════════════════════════════════════

int main() {
    std::puts("========================================");
    std::puts("   Autonomous Drone Control System");
    std::puts("   v1.0.0 – Simulation Mode");
    std::puts("========================================\n");
    std::puts("[init] Opening visualizer window...");

    SharedState state;
    // Waypoints and obstacles start empty — the UI setup screen populates them.

    // Launch simulation on background thread (waits for sim_started flag)
    std::thread sim_thread(run_simulation, std::ref(state));

    // Run the visualizer on the main thread (blocks until window is closed)
    run_visualizer(state);

    // Signal sim thread to stop, then wait for it
    state.keep_running.store(false);
    sim_thread.join();

    return EXIT_SUCCESS;
}
