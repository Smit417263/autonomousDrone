/// @file main.cpp
/// @brief Entry point for the Autonomous Drone simulation with ImGui visualizer.
///
/// The simulation runs on a background thread and pushes telemetry into a
/// SharedState struct.  The main thread runs the ImGui render loop, consuming
/// those snapshots at ~60 fps.

#include "drone.h"
#include "drone_config.h"
#include "failure_injection.h"
#include "flight_controller.h"
#include "flight_logger.h"
#include "geofence.h"
#include "headless.h"
#include "mavlink_emulator.h"
#include "navigation.h"
#include "obstacle.h"
#include "path_planner.h"
#include "ros2_bridge.h"
#include "scenario_script.h"
#include "sensor.h"
#include "swarm.h"
#include "terrain.h"
#include "vehicle_config.h"
#include "visualizer.h"
#include "wind.h"

#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <thread>

// ─── Optional vehicle config (loaded from --vehicle flag) ─────────────────────
static std::unique_ptr<vehicle::VehicleConfig> g_vehicle_config;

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

        // ── Wind ────────────────────────────────────────────────────────────
        wind::Wind wind_sim(
            {config::kWindDirectionX, config::kWindDirectionY, 0.0},
            config::kWindEnabled ? config::kWindSpeedMs : 0.0,
            config::kWindEnabled ? config::kGustMaxSpeedMs : 0.0,
            config::kGustIntervalSec,
            config::kWindEnabled ? config::kTurbulenceIntensity : 0.0);

        // ── MAVLink emulator (optional) ─────────────────────────────────────
        std::unique_ptr<mavlink::MavlinkEmulator> mav;
        if (state.mavlink_enabled.load()) {
            mav = std::make_unique<mavlink::MavlinkEmulator>(
                      state.mavlink_port.load());
            if (mav->start())
                std::printf("[mavlink] Streaming to UDP 127.0.0.1:%d\n",
                            state.mavlink_port.load());
            else
                std::puts("[mavlink] Failed to open UDP socket.");
        }

        // ── ROS 2 bridge (optional) ─────────────────────────────────────────
        std::unique_ptr<ros2_bridge::Ros2Bridge> ros2;
        if (state.ros2_bridge_enabled.load()) {
            ros2 = std::make_unique<ros2_bridge::Ros2Bridge>(
                       "127.0.0.1", state.ros2_bridge_port.load());
            if (!ros2->start())
                ros2.reset();
        }

        // ── Simulation timing ───────────────────────────────────────────────
        constexpr double dt         = config::kSimTimeStepSec;
        constexpr double max_time   = 600.0;
        constexpr double update_hz  = 10.0;
        constexpr double trail_hz   =  5.0;
        constexpr double chart_hz   =  1.0;

        double sim_time    = 0.0;
        double next_update = 0.0;
        double next_trail  = 0.0;
        double next_chart  = 0.0;
        bool   geofence_rth_triggered = false;
        const drone::Vec3 home_pos{0.0, 0.0, 0.0};

        const bool is_swarm = state.swarm_enabled.load();

        // ── Swarm setup (if enabled) ────────────────────────────────────────
        std::unique_ptr<swarm::Swarm> swarm_ptr;
        if (is_swarm) {
            int sc = state.swarm_count.load();
            auto strat = static_cast<swarm::SwarmStrategy>(state.swarm_formation.load());
            auto sw = swarm::Swarm::create(sc, strat, mission_wps, mission_obs);
            if (!sw.start_all()) {
                std::fputs("[error] Failed to start swarm mission.\n", stderr);
                state.sim_started.store(false);
                continue;
            }
            std::printf("[swarm] Started %d drones in formation %d\n", sc,
                        state.swarm_formation.load());
            // Initialize per-drone trail storage
            {
                std::lock_guard<std::mutex> lk(state.mtx);
                state.swarm_trails.assign(static_cast<std::size_t>(sc), {});
                state.swarm_latest.assign(static_cast<std::size_t>(sc), TelemetryFrame{});
            }
            swarm_ptr = std::make_unique<swarm::Swarm>(std::move(sw));
        }

        // ── Single-drone setup (if not swarm) ──────────────────────────────
        // Use unique_ptr so these only exist when needed.
        std::unique_ptr<drone::Drone>             solo_quad;
        std::unique_ptr<sensor::MockImu>          solo_imu;
        std::unique_ptr<sensor::MockGps>          solo_gps;
        std::unique_ptr<sensor::MockBarometer>    solo_baro;
        std::unique_ptr<control::FlightController> solo_fc;
        std::unique_ptr<nav::Navigator>           solo_nav;

        // ── Failure injection ────────────────────────────────────────────────
        failure::FailureManager failure_mgr;
        {
            std::lock_guard<std::mutex> lk(state.mtx);
            for (const auto& ev : state.scheduled_failures)
                failure_mgr.add_failure(ev);
        }

        unsigned seed = state.sim_seed.load();

        if (!is_swarm) {
            solo_quad = std::make_unique<drone::Drone>(drone::Vec3{0.0, 0.0, 0.0});
            if (state.physics_enabled.load()) {
                if (g_vehicle_config)
                    solo_quad->enable_physics(g_vehicle_config->physics);
                else
                    solo_quad->enable_physics();
            }
            solo_imu  = std::make_unique<sensor::MockImu>(*solo_quad, 0.1, 0.01, seed);
            solo_gps  = std::make_unique<sensor::MockGps>(*solo_quad, 0.5,
                            seed != 0 ? seed + 1 : 0u);
            solo_baro = std::make_unique<sensor::MockBarometer>(*solo_quad, 0.3,
                            seed != 0 ? seed + 2 : 0u);
            solo_fc   = std::make_unique<control::FlightController>(
                            *solo_quad, *solo_imu, *solo_gps, *solo_baro);
            if (g_vehicle_config)
                solo_fc->apply_vehicle_config(*g_vehicle_config);
            if (!mission_obs.empty()) solo_fc->set_obstacles(mission_obs);
            solo_fc->set_failure_manager(&failure_mgr);

            solo_nav = std::make_unique<nav::Navigator>(*solo_fc, *solo_quad);
            for (const auto& wp : mission_wps)
                solo_nav->add_waypoint(wp);

            solo_nav->on_waypoint_reached([](std::size_t idx, const nav::Waypoint& wp) {
                std::printf("  >>> Waypoint %zu reached: \"%s\"\n", idx, wp.label.c_str());
            });
            solo_nav->on_mission_complete([]() {
                std::puts("  >>> Mission complete – landed safely.");
            });

            if (!solo_nav->start_mission()) {
                std::fputs("[error] Failed to start mission.\n", stderr);
                state.sim_started.store(false);
                continue;
            }
        }

        // ── Terrain (optional) ──────────────────────────────────────────────
        std::unique_ptr<terrain::Terrain> terrain_ptr;
        if (state.terrain_enabled.load()) {
            terrain::TerrainParams tp;
            tp.amplitude = static_cast<double>(state.terrain_amplitude.load());
            tp.seed = static_cast<unsigned>(state.terrain_seed.load());
            terrain_ptr = std::make_unique<terrain::Terrain>(tp);
            std::printf("[terrain] Enabled: amplitude=%.0fm, seed=%u\n",
                        tp.amplitude, tp.seed);
        }

        // ── Simulation loop (wall-clock paced) ──────────────────────────────
        auto wall_start = std::chrono::steady_clock::now();

        while (sim_time < max_time && state.keep_running.load()
               && state.sim_started.load()) {

            // Pace simulation to real time: sleep if sim is ahead of wall clock
            {
                auto now = std::chrono::steady_clock::now();
                double wall_elapsed = std::chrono::duration<double>(
                    now - wall_start).count();
                double ahead = sim_time - wall_elapsed;
                if (ahead > 0.001) {
                    std::this_thread::sleep_for(
                        std::chrono::microseconds(
                            static_cast<long long>(ahead * 1e6)));
                }
            }

            auto wind_sample = wind_sim.sample(dt);

            if (is_swarm) {
                // ── Swarm tick ──────────────────────────────────────────────
                swarm_ptr->set_wind(wind_sample);
                swarm_ptr->update(dt);

                // Push per-drone telemetry
                if (sim_time >= next_update) {
                    std::lock_guard<std::mutex> lk(state.mtx);
                    for (std::size_t di = 0; di < swarm_ptr->size(); ++di) {
                        const auto& m = swarm_ptr->member(di);
                        auto& sf = state.swarm_latest[di];
                        sf.position          = m.quad->position();
                        sf.velocity          = m.quad->velocity();
                        sf.wind              = m.quad->wind_velocity();
                        sf.battery_pct       = static_cast<float>(m.quad->battery_pct());
                        sf.battery_voltage   = static_cast<float>(m.quad->battery_model().voltage());
                        sf.battery_temp_c    = static_cast<float>(m.quad->battery_model().temperature_c());
                        sf.battery_current_a = static_cast<float>(m.quad->battery_model().current_amps());
                        sf.est_flight_time_sec = static_cast<float>(m.quad->battery_model().time_remaining_sec());
                        sf.drone_state       = m.quad->state();
                        sf.mission_state     = m.navigator->mission_state();
                        sf.sim_time          = sim_time;
                        sf.current_wp        = m.navigator->current_waypoint_index().value_or(0);
                    }
                    // Leader goes to main telemetry too
                    state.latest = state.swarm_latest[0];
                    if (mav) mav->send_telemetry(state.latest, sim_time);
                    next_update += 1.0 / update_hz;
                }

                // Per-drone trails
                if (sim_time >= next_trail) {
                    std::lock_guard<std::mutex> lk(state.mtx);
                    for (std::size_t di = 0; di < swarm_ptr->size(); ++di) {
                        if (state.swarm_trails[di].size() < 3000)
                            state.swarm_trails[di].push_back(
                                swarm_ptr->member(di).quad->position());
                    }
                    // Leader trail also in main trail
                    if (state.trail.size() < 3000)
                        state.trail.push_back(swarm_ptr->leader().position());

                    // History entry (leader only)
                    SharedState::HistoryEntry entry;
                    entry.frame = state.swarm_latest[0];
                    entry.trail_count = state.trail.size();
                    entry.chart_count = state.altitude_history.size();
                    state.history.push_back(std::move(entry));

                    next_trail += 1.0 / trail_hz;
                }

                // Chart (leader)
                if (sim_time >= next_chart) {
                    std::lock_guard<std::mutex> lk(state.mtx);
                    if (state.altitude_history.size() < 600) {
                        state.altitude_history.push_back(
                            static_cast<float>(swarm_ptr->leader().position().z));
                        state.battery_history.push_back(
                            static_cast<float>(swarm_ptr->leader().battery_pct()));
                    }
                    next_chart += 1.0 / chart_hz;
                }

                sim_time += dt;
                if (swarm_ptr->all_done()) break;

            } else {
                // ── Single-drone tick ───────────────────────────────────────
                auto& quad      = *solo_quad;
                auto& fc        = *solo_fc;
                auto& navigator = *solo_nav;

                // Failure manager tick
                failure_mgr.update(sim_time, dt);

                // Step sensor drift models
                solo_imu->update(dt);
                solo_gps->update(dt);
                solo_baro->update(dt);

                // ── MAVLink inbound command dispatch ────────────────────────
                if (mav) {
                    mav->poll_incoming();
                    mavlink::SitlCommand cmd;
                    while (mav->pop_command(cmd)) {
                        using CT = mavlink::SitlCommand::Type;
                        switch (cmd.type) {
                            case CT::kArm:
                                (void)quad.arm();
                                break;
                            case CT::kDisarm:
                                quad.disarm();
                                break;
                            case CT::kTakeoff:
                                fc.takeoff(static_cast<double>(cmd.altitude_m));
                                break;
                            case CT::kLand:
                                fc.land();
                                break;
                            case CT::kReturnToLaunch:
                                navigator.abort();
                                break;
                            case CT::kGoTo:
                                fc.go_to({static_cast<double>(cmd.x),
                                          static_cast<double>(cmd.y),
                                          static_cast<double>(cmd.z)});
                                break;
                            case CT::kSetVelocity:
                                quad.set_velocity({static_cast<double>(cmd.x),
                                                   static_cast<double>(cmd.y),
                                                   static_cast<double>(cmd.z)});
                                break;
                        }
                    }
                }

                if (state.manual_mode.load()) {
                    drone::Vec3 manual_vel;
                    {
                        std::lock_guard<std::mutex> lk(state.mtx);
                        manual_vel = state.manual_velocity;
                    }
                    quad.set_velocity(manual_vel);
                } else if (!mav || !mav->external_connected()) {
                    // Only run internal autopilot when no external is connected
                    fc.update(dt);
                    if (!failure_mgr.is_comms_lost())
                        navigator.update(dt);
                } else {
                    // External autopilot is in control — just run FC for
                    // sensor reading and PID (external sends position targets)
                    fc.update(dt);
                }

                // Apply drone-level failure effects
                auto gust = failure_mgr.get_wind_gust();
                quad.set_wind(wind_sample + gust);

                auto motor_drift = failure_mgr.get_motor_drift();
                if (motor_drift.magnitude() > 0.01) {
                    auto vel = quad.velocity();
                    vel += motor_drift * dt;
                    quad.set_velocity(vel);
                }

                failure_mgr.apply_battery_failure(quad);

                // Update terrain ground elevation
                if (terrain_ptr) {
                    quad.set_ground_elevation(
                        terrain_ptr->height_at(quad.position().x, quad.position().y));
                }

                quad.update(dt);

                // Geofence enforcement
                if (quad.state() != drone::DroneState::kDisarmed &&
                    quad.state() != drone::DroneState::kEmergency) {
                    const auto& pos = quad.position();
                    const bool inside_nfz = geofence::is_inside_any(mission_gzones, pos);
                    const bool outside_bounds = geofence::is_outside_bounds(mission_gbounds, pos);

                    if ((inside_nfz || outside_bounds) && !geofence_rth_triggered) {
                        std::puts("  !!! GEOFENCE BREACH – emergency return to home");
                        geofence_rth_triggered = true;
                        fc.go_to({home_pos.x, home_pos.y, 10.0});
                    }
                    if (!geofence_rth_triggered) {
                        const auto zone_rep = geofence::geofence_repulsion(mission_gzones, pos);
                        const auto bounds_rep = geofence::bounds_repulsion(mission_gbounds, pos);
                        const auto combined = zone_rep + bounds_rep;
                        if (combined.magnitude() > 0.1) {
                            auto vel = quad.velocity();
                            vel += combined * dt * 5.0;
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
                        // Push active failures at same rate as telemetry
                        state.active_failures.clear();
                        for (const auto& ev : failure_mgr.events())
                            if (ev.active) state.active_failures.push_back(ev);
                    }
                    state.logger->log(
                        sim_time, quad.position(), quad.velocity(),
                        quad.battery_pct(), drone::to_string(quad.state()),
                        nav::to_string(navigator.mission_state()),
                        wp_idx.value_or(0));
                    if (mav) {
                        mav->send_telemetry(state.latest, sim_time);
                        state.mavlink_external_connected.store(
                            mav->external_connected());
                    }
                    if (ros2) {
                        ros2->publish_pose(sim_time, {
                            quad.position().x, quad.position().y, quad.position().z,
                            quad.orientation().x, quad.orientation().y, quad.orientation().z});
                        ros2->publish_twist(sim_time, {
                            quad.velocity().x, quad.velocity().y, quad.velocity().z,
                            0.0, 0.0, 0.0});
                        ros2->publish_battery(sim_time, {
                            quad.battery_model().voltage(),
                            quad.battery_model().current_amps(),
                            quad.battery_pct(),
                            quad.battery_model().temperature_c()});
                        ros2->publish_state(sim_time,
                            drone::to_string(quad.state()),
                            nav::to_string(navigator.mission_state()));
                    }
                    next_update += 1.0 / update_hz;
                }

                // Trail + history
                if (sim_time >= next_trail) {
                    auto wp_hist = navigator.current_waypoint_index();
                    std::lock_guard<std::mutex> lk(state.mtx);
                    if (state.trail.size() < 3000) {
                        state.trail.push_back(quad.position());
                        SharedState::HistoryEntry entry;
                        auto& hf = entry.frame;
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

                // Chart
                if (sim_time >= next_chart) {
                    std::lock_guard<std::mutex> lk(state.mtx);
                    if (state.altitude_history.size() < 600) {
                        state.altitude_history.push_back(static_cast<float>(quad.position().z));
                        state.battery_history.push_back(static_cast<float>(quad.battery_pct()));
                    }
                    next_chart += 1.0 / chart_hz;
                }

                sim_time += dt;

                if (navigator.mission_state() == nav::MissionState::kComplete ||
                    navigator.mission_state() == nav::MissionState::kAborted)
                    break;
            }
        }

        // ── Record this run for comparison ────────────────────────────────
        if (state.sim_started.load()) {
            std::lock_guard<std::mutex> lk(state.mtx);
            recorder::RunConfig cfg;
            cfg.sensor_seed     = seed;
            cfg.waypoints       = mission_wps;
            cfg.obstacles       = mission_obs;
            cfg.geofence_zones  = mission_gzones;
            cfg.geofence_bounds = mission_gbounds;
            cfg.wind_enabled    = config::kWindEnabled;
            cfg.wind_speed      = config::kWindSpeedMs;
            cfg.gust_max        = config::kGustMaxSpeedMs;
            cfg.turbulence      = config::kTurbulenceIntensity;
            cfg.label           = "Run " + std::to_string(state.past_runs.size() + 1);

            bool mission_ok = false;
            std::size_t last_wp = 0;
            if (!is_swarm && solo_nav) {
                mission_ok = (solo_nav->mission_state() == nav::MissionState::kComplete);
                last_wp = solo_nav->current_waypoint_index().value_or(0);
            }
            auto result = recorder::compute_result(
                state.trail, state.altitude_history, state.battery_history,
                mission_wps.size(), last_wp, mission_ok, sim_time);
            state.past_runs.push_back({cfg, result});
            std::printf("[record] Saved run %zu (seed=%u, time=%.1fs)\n",
                        state.past_runs.size(), seed, sim_time);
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

int main(int argc, char* argv[]) {
    std::puts("========================================");
    std::puts("   Autonomous Drone Control System");
    std::puts("   v1.0.0 – Simulation Mode");
    std::puts("========================================\n");

    // ── Parse CLI flags ──────────────────────────────────────────────────────
    const char* headless_file = nullptr;
    const char* vehicle_file  = nullptr;
    const char* script_file   = nullptr;

    for (int i = 1; i < argc; ++i) {
        if (std::strcmp(argv[i], "--headless") == 0 && i + 1 < argc) {
            headless_file = argv[++i];
        } else if (std::strcmp(argv[i], "--vehicle") == 0 && i + 1 < argc) {
            vehicle_file = argv[++i];
        } else if (std::strcmp(argv[i], "--script") == 0 && i + 1 < argc) {
            script_file = argv[++i];
        } else if (std::strcmp(argv[i], "--help") == 0 ||
                   std::strcmp(argv[i], "-h") == 0) {
            std::puts("Usage: autonomous_drone [OPTIONS]");
            std::puts("");
            std::puts("Options:");
            std::puts("  --headless <file.json>  Run basic scenario without GUI");
            std::puts("  --script   <file.json>  Run scripted scenario (events + assertions)");
            std::puts("  --vehicle  <file.json>  Load vehicle config from JSON");
            std::puts("  --help, -h              Show this help");
            return EXIT_SUCCESS;
        }
    }

    // ── Load vehicle config if specified ─────────────────────────────────────
    if (vehicle_file) {
        g_vehicle_config = std::make_unique<vehicle::VehicleConfig>(
            vehicle::load_vehicle_config(vehicle_file));
    }

    // ── Script mode ─────────────────────────────────────────────────────────
    if (script_file) {
        std::puts("[init] Script mode.");
        auto script = scenario::load_script(script_file);
        if (script.base.waypoints.empty()) {
            std::fputs("[error] No waypoints in script file.\n", stderr);
            return EXIT_FAILURE;
        }
        return scenario::run_script(script);
    }

    // ── Headless mode ────────────────────────────────────────────────────────
    if (headless_file) {
        std::puts("[init] Headless CI mode.");
        auto scenario = headless::load_scenario(headless_file);
        if (scenario.waypoints.empty()) {
            std::fputs("[error] No waypoints in scenario file.\n", stderr);
            return EXIT_FAILURE;
        }
        return headless::run_headless(scenario);
    }

    // ── GUI mode (default) ──────────────────────────────────────────────────
    std::puts("[init] Opening visualizer window...");

    SharedState state;
    if (g_vehicle_config) {
        std::lock_guard<std::mutex> lk(state.mtx);
        state.vehicle_name = g_vehicle_config->name;
    }

    // Launch simulation on background thread (waits for sim_started flag)
    std::thread sim_thread(run_simulation, std::ref(state));

    // Run the visualizer on the main thread (blocks until window is closed)
    run_visualizer(state);

    // Signal sim thread to stop, then wait for it
    state.keep_running.store(false);
    sim_thread.join();

    return EXIT_SUCCESS;
}
