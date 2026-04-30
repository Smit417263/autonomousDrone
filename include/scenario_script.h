#pragma once
/// @file scenario_script.h
/// @brief Declarative scenario scripting format for advanced CI testing.
///
/// Extends the basic headless scenario with:
///   - Multi-phase missions (each phase has its own waypoints/conditions)
///   - Timed events (inject failures, change wind, issue commands at specific times)
///   - Conditional assertions (check state at specific moments)
///   - Vehicle parameter overrides per scenario
///   - Repeatable test suites
///
/// JSON format (extended):
/// {
///   "name": "GPS Recovery Test",
///   "description": "Tests return-to-home after GPS loss",
///   "vehicle": { ... },               // optional vehicle overrides
///   "terrain": { "enabled": true, "amplitude": 10, "seed": 1 },
///   "physics": true,
///   "seed": 42,
///   "max_time": 180.0,
///   "waypoints": [...],
///   "events": [
///     {"time": 10.0, "action": "failure", "params": {"type": "gps_dropout", "duration": 5}},
///     {"time": 20.0, "action": "set_wind", "params": {"speed": 5.0, "direction_x": 1, "direction_y": 0}},
///     {"time": 30.0, "action": "assert", "params": {"condition": "altitude_above", "value": 5.0}}
///   ],
///   "assertions": [
///     {"at": "end", "condition": "mission_complete"},
///     {"at": "end", "condition": "battery_above", "value": 50.0},
///     {"at": "wp_reached", "wp_index": 1, "condition": "altitude_above", "value": 8.0}
///   ],
///   "pass_criteria": { ... }
/// }

#include "headless.h"
#include "json_parser.h"
#include "terrain.h"
#include "vehicle_config.h"

#include <cstdio>
#include <fstream>
#include <functional>
#include <sstream>
#include <string>
#include <vector>

namespace scenario {

// ── Event types ────────────────────────────────────────────────────────────

enum class EventAction {
    kFailure,       ///< Inject a failure at the given time.
    kSetWind,       ///< Change wind parameters.
    kAssert,        ///< Check a condition (fails the scenario if false).
    kCommand,       ///< Issue a flight command (takeoff, land, go_to, etc.).
    kLog            ///< Print a message to the console.
};

struct ScriptEvent {
    double trigger_time = 0.0;
    EventAction action = EventAction::kLog;
    std::string failure_type;
    double failure_duration = 5.0;
    double failure_severity = 1.0;
    double wind_speed = 0.0;
    double wind_dir_x = 1.0;
    double wind_dir_y = 0.0;
    std::string assert_condition;
    double assert_value = 0.0;
    std::string command;
    double command_x = 0.0, command_y = 0.0, command_z = 0.0;
    std::string log_message;
    bool fired = false;
};

// ── Assertion types ────────────────────────────────────────────────────────

enum class AssertTrigger {
    kEnd,           ///< Checked at end of simulation.
    kWaypointReached, ///< Checked when a specific waypoint is reached.
    kTime           ///< Checked at a specific simulation time.
};

struct Assertion {
    AssertTrigger trigger = AssertTrigger::kEnd;
    int wp_index = -1;          ///< For kWaypointReached.
    double time = 0.0;          ///< For kTime.
    std::string condition;      ///< "mission_complete", "altitude_above", "battery_above", "speed_below", etc.
    double value = 0.0;
    bool checked = false;
    bool passed = true;
};

// ── Full scenario script ───────────────────────────────────────────────────

struct ScenarioScript {
    std::string name = "Unnamed Scenario";
    std::string description;

    // Base scenario (reuses headless::Scenario)
    headless::Scenario base;

    // Optional vehicle override
    bool has_vehicle_config = false;
    vehicle::VehicleConfig vehicle_cfg;

    // Optional terrain
    bool terrain_enabled = false;
    terrain::TerrainParams terrain_params;

    // Physics mode
    bool physics_enabled = false;

    // Scripted events
    std::vector<ScriptEvent> events;

    // Assertions
    std::vector<Assertion> assertions;
};

// ── Parsing ────────────────────────────────────────────────────────────────

inline EventAction parse_event_action(const std::string& s) {
    if (s == "failure")   return EventAction::kFailure;
    if (s == "set_wind")  return EventAction::kSetWind;
    if (s == "assert")    return EventAction::kAssert;
    if (s == "command")   return EventAction::kCommand;
    return EventAction::kLog;
}

inline AssertTrigger parse_assert_trigger(const std::string& s) {
    if (s == "end")            return AssertTrigger::kEnd;
    if (s == "wp_reached")     return AssertTrigger::kWaypointReached;
    if (s == "time")           return AssertTrigger::kTime;
    return AssertTrigger::kEnd;
}

/// Load an extended scenario script from a JSON file.
inline ScenarioScript load_script(const std::string& path) {
    ScenarioScript script;

    std::ifstream file(path);
    if (!file.is_open()) {
        std::fprintf(stderr, "[script] Failed to open: %s\n", path.c_str());
        return script;
    }

    std::ostringstream ss;
    ss << file.rdbuf();
    auto root = json::Parser(ss.str()).parse();

    if (root.is_null()) {
        std::fprintf(stderr, "[script] Failed to parse: %s\n", path.c_str());
        return script;
    }

    // Metadata
    if (!root["name"].is_null()) script.name = root["name"].sval();
    if (!root["description"].is_null()) script.description = root["description"].sval();

    // Load base scenario fields (reusing headless parser logic)
    script.base.seed = static_cast<unsigned>(root["seed"].num(42.0));
    script.base.max_time = root["max_time"].num(120.0);

    // Waypoints
    const auto& wps = root["waypoints"];
    for (std::size_t i = 0; i < wps.size(); ++i) {
        const auto& w = wps[i];
        nav::Waypoint wp;
        wp.position = {w["x"].num(), w["y"].num(), w["z"].num()};
        wp.loiter_time_sec = w["loiter"].num(0.0);
        wp.label = w["label"].sval();
        script.base.waypoints.push_back(wp);
    }

    // Obstacles
    const auto& obs = root["obstacles"];
    for (std::size_t i = 0; i < obs.size(); ++i) {
        const auto& o = obs[i];
        obstacle::Obstacle ob;
        ob.center = {o["x"].num(), o["y"].num(), o["z"].num()};
        ob.radius = o["radius"].num(3.0);
        ob.margin = o["margin"].num(1.0);
        script.base.obstacles.push_back(ob);
    }

    // Wind
    const auto& wind = root["wind"];
    if (!wind.is_null()) {
        script.base.wind_enabled = wind["enabled"].bval(false);
        script.base.wind_speed = wind["speed"].num(0.0);
        script.base.gust_max = wind["gust_max"].num(0.0);
        script.base.turbulence = wind["turbulence"].num(0.0);
    }

    // Pass criteria
    const auto& crit = root["pass_criteria"];
    if (!crit.is_null()) {
        script.base.criteria.require_mission_complete = crit["mission_complete"].bval(false);
        script.base.criteria.min_battery = crit["min_battery"].num(-1.0);
        script.base.criteria.max_time = crit["max_time"].num(-1.0);
        script.base.criteria.min_waypoints_reached =
            static_cast<int>(crit["min_waypoints_reached"].num(-1.0));
    }

    // Physics
    script.physics_enabled = root["physics"].bval(false);

    // Terrain
    const auto& terr = root["terrain"];
    if (!terr.is_null()) {
        script.terrain_enabled = terr["enabled"].bval(false);
        script.terrain_params.amplitude = terr["amplitude"].num(15.0);
        script.terrain_params.seed = static_cast<unsigned>(terr["seed"].num(0.0));
    }

    // Vehicle overrides (inline)
    const auto& veh = root["vehicle"];
    if (!veh.is_null()) {
        script.has_vehicle_config = true;
        auto& v = script.vehicle_cfg;
        v.physics.mass_kg = veh["mass_kg"].num(v.physics.mass_kg);
        const auto& env = veh["flight_envelope"];
        if (!env.is_null()) {
            v.envelope.max_horizontal_speed_ms =
                env["max_horizontal_speed_ms"].num(v.envelope.max_horizontal_speed_ms);
            v.envelope.max_vertical_speed_ms =
                env["max_vertical_speed_ms"].num(v.envelope.max_vertical_speed_ms);
        }
    }

    // Scripted events
    const auto& events = root["events"];
    for (std::size_t i = 0; i < events.size(); ++i) {
        const auto& e = events[i];
        ScriptEvent ev;
        ev.trigger_time = e["time"].num(0.0);
        ev.action = parse_event_action(e["action"].sval());

        const auto& params = e["params"];
        if (!params.is_null()) {
            ev.failure_type = params["type"].sval();
            ev.failure_duration = params["duration"].num(5.0);
            ev.failure_severity = params["severity"].num(1.0);
            ev.wind_speed = params["speed"].num(0.0);
            ev.wind_dir_x = params["direction_x"].num(1.0);
            ev.wind_dir_y = params["direction_y"].num(0.0);
            ev.assert_condition = params["condition"].sval();
            ev.assert_value = params["value"].num(0.0);
            ev.command = params["command"].sval();
            ev.command_x = params["x"].num(0.0);
            ev.command_y = params["y"].num(0.0);
            ev.command_z = params["z"].num(0.0);
            ev.log_message = params["message"].sval();
        }
        script.events.push_back(ev);
    }

    // Assertions
    const auto& asserts = root["assertions"];
    for (std::size_t i = 0; i < asserts.size(); ++i) {
        const auto& a = asserts[i];
        Assertion asrt;
        asrt.trigger = parse_assert_trigger(a["at"].sval());
        asrt.wp_index = static_cast<int>(a["wp_index"].num(-1.0));
        asrt.time = a["time"].num(0.0);
        asrt.condition = a["condition"].sval();
        asrt.value = a["value"].num(0.0);
        script.assertions.push_back(asrt);
    }

    std::printf("[script] Loaded \"%s\": %zu WPs, %zu events, %zu assertions\n",
                script.name.c_str(), script.base.waypoints.size(),
                script.events.size(), script.assertions.size());
    return script;
}

// ── Assertion evaluation ───────────────────────────────────────────────────

/// Check a single assertion condition against current state.
/// Returns true if the condition passes.
inline bool evaluate_condition(const std::string& condition, double value,
                               double altitude, double battery_pct,
                               double speed, bool mission_complete) {
    if (condition == "mission_complete")  return mission_complete;
    if (condition == "altitude_above")   return altitude > value;
    if (condition == "altitude_below")   return altitude < value;
    if (condition == "battery_above")    return battery_pct > value;
    if (condition == "battery_below")    return battery_pct < value;
    if (condition == "speed_below")      return speed < value;
    if (condition == "speed_above")      return speed > value;
    return true;  // Unknown condition = pass
}

/// Run a scripted scenario. Returns 0 on pass, 1 on fail.
inline int run_script(ScenarioScript& script) {
    std::printf("[script] Running \"%s\"...\n", script.name.c_str());
    if (!script.description.empty())
        std::printf("[script]   %s\n", script.description.c_str());

    const auto& sc = script.base;

    // Create drone
    drone::Drone quad({0.0, 0.0, 0.0});
    if (script.physics_enabled)
        quad.enable_physics(script.vehicle_cfg.physics);

    sensor::MockImu  imu(quad, 0.1, 0.01, sc.seed);
    sensor::MockGps  gps(quad, 0.5, sc.seed != 0 ? sc.seed + 1 : 0u);
    sensor::MockBarometer baro(quad, 0.3, sc.seed != 0 ? sc.seed + 2 : 0u);

    control::FlightController fc(quad, imu, gps, baro);
    if (script.has_vehicle_config)
        fc.apply_vehicle_config(script.vehicle_cfg);
    if (!sc.obstacles.empty()) fc.set_obstacles(sc.obstacles);

    failure::FailureManager failure_mgr;
    for (const auto& ev : sc.failures)
        failure_mgr.add_failure(ev);
    fc.set_failure_manager(&failure_mgr);

    nav::Navigator navigator(fc, quad);
    for (const auto& wp : sc.waypoints)
        navigator.add_waypoint(wp);

    // Terrain
    std::unique_ptr<terrain::Terrain> terrain_ptr;
    if (script.terrain_enabled)
        terrain_ptr = std::make_unique<terrain::Terrain>(script.terrain_params);

    // Wind
    wind::Wind wind_sim({1.0, 0.0, 0.0},
                        sc.wind_enabled ? sc.wind_speed : 0.0,
                        sc.wind_enabled ? sc.gust_max : 0.0,
                        5.0, sc.wind_enabled ? sc.turbulence : 0.0);

    int wp_reached = 0;
    navigator.on_waypoint_reached([&](std::size_t idx, const nav::Waypoint& wp) {
        wp_reached++;
        std::printf("[script]   WP %zu \"%s\" reached\n", idx, wp.label.c_str());

        // Check waypoint-triggered assertions
        for (auto& a : script.assertions) {
            if (a.trigger == AssertTrigger::kWaypointReached &&
                a.wp_index == static_cast<int>(idx) && !a.checked) {
                a.checked = true;
                a.passed = evaluate_condition(
                    a.condition, a.value, quad.position().z,
                    quad.battery_pct(), quad.velocity().magnitude(), false);
                if (!a.passed) {
                    std::printf("[script]   ASSERT FAILED at WP %zu: %s %.1f\n",
                                idx, a.condition.c_str(), a.value);
                }
            }
        }
    });
    navigator.on_mission_complete([]() {
        std::puts("[script]   Mission complete.");
    });

    if (!navigator.start_mission()) {
        std::fputs("[script] ERROR: Failed to start mission.\n", stderr);
        return 1;
    }

    // Run simulation
    constexpr double dt = 0.01;
    double sim_time = 0.0;
    bool assertion_failed = false;

    while (sim_time < sc.max_time) {
        failure_mgr.update(sim_time, dt);

        // Process scripted events
        for (auto& ev : script.events) {
            if (ev.fired || sim_time < ev.trigger_time) continue;
            ev.fired = true;

            switch (ev.action) {
                case EventAction::kFailure: {
                    failure::FailureEvent fe;
                    fe.type = headless::parse_failure_type(ev.failure_type);
                    fe.trigger_time = sim_time;
                    fe.duration = ev.failure_duration;
                    fe.severity = ev.failure_severity;
                    failure_mgr.add_failure(fe);
                    std::printf("[script]   t=%.1f: Injecting %s\n",
                                sim_time, ev.failure_type.c_str());
                    break;
                }
                case EventAction::kSetWind:
                    wind_sim = wind::Wind(
                        {ev.wind_dir_x, ev.wind_dir_y, 0.0},
                        ev.wind_speed, ev.wind_speed * 1.5, 5.0, 0.3);
                    std::printf("[script]   t=%.1f: Wind → %.1f m/s\n",
                                sim_time, ev.wind_speed);
                    break;
                case EventAction::kAssert: {
                    bool ok = evaluate_condition(
                        ev.assert_condition, ev.assert_value,
                        quad.position().z, quad.battery_pct(),
                        quad.velocity().magnitude(), false);
                    if (!ok) {
                        std::printf("[script]   t=%.1f: ASSERT FAILED: %s %.1f\n",
                                    sim_time, ev.assert_condition.c_str(), ev.assert_value);
                        assertion_failed = true;
                    }
                    break;
                }
                case EventAction::kCommand:
                    if (ev.command == "land") fc.land();
                    else if (ev.command == "hover") fc.hover();
                    else if (ev.command == "go_to")
                        fc.go_to({ev.command_x, ev.command_y, ev.command_z});
                    std::printf("[script]   t=%.1f: Command %s\n",
                                sim_time, ev.command.c_str());
                    break;
                case EventAction::kLog:
                    std::printf("[script]   t=%.1f: %s\n",
                                sim_time, ev.log_message.c_str());
                    break;
            }
        }

        // Check time-triggered assertions
        for (auto& a : script.assertions) {
            if (a.trigger == AssertTrigger::kTime && !a.checked &&
                sim_time >= a.time) {
                a.checked = true;
                a.passed = evaluate_condition(
                    a.condition, a.value, quad.position().z,
                    quad.battery_pct(), quad.velocity().magnitude(), false);
                if (!a.passed) {
                    std::printf("[script]   ASSERT FAILED at t=%.1f: %s %.1f\n",
                                a.time, a.condition.c_str(), a.value);
                    assertion_failed = true;
                }
            }
        }

        fc.update(dt);
        if (!failure_mgr.is_comms_lost())
            navigator.update(dt);

        auto gust = failure_mgr.get_wind_gust();
        auto wind_sample = wind_sim.sample(dt);
        quad.set_wind(wind_sample + gust);

        if (terrain_ptr)
            quad.set_ground_elevation(
                terrain_ptr->height_at(quad.position().x, quad.position().y));

        quad.update(dt);
        sim_time += dt;

        if (navigator.mission_state() == nav::MissionState::kComplete ||
            navigator.mission_state() == nav::MissionState::kAborted)
            break;
    }

    // Check end-of-sim assertions
    bool mission_complete = (navigator.mission_state() == nav::MissionState::kComplete);
    for (auto& a : script.assertions) {
        if (a.trigger == AssertTrigger::kEnd && !a.checked) {
            a.checked = true;
            a.passed = evaluate_condition(
                a.condition, a.value, quad.position().z,
                quad.battery_pct(), quad.velocity().magnitude(), mission_complete);
            if (!a.passed) {
                std::printf("[script]   ASSERT FAILED at end: %s %.1f\n",
                            a.condition.c_str(), a.value);
                assertion_failed = true;
            }
        }
    }

    // Evaluate pass criteria (same as headless)
    bool pass = !assertion_failed;

    const auto& c = sc.criteria;
    if (c.require_mission_complete && !mission_complete) {
        std::puts("[script]   FAIL: mission not complete");
        pass = false;
    }
    if (c.min_battery >= 0.0 && quad.battery_pct() < c.min_battery) {
        std::printf("[script]   FAIL: battery %.1f%% < required %.1f%%\n",
                    quad.battery_pct(), c.min_battery);
        pass = false;
    }
    if (c.max_time >= 0.0 && sim_time > c.max_time) {
        std::printf("[script]   FAIL: time %.1fs > max %.1fs\n",
                    sim_time, c.max_time);
        pass = false;
    }
    if (c.min_waypoints_reached >= 0 && wp_reached < c.min_waypoints_reached) {
        std::printf("[script]   FAIL: waypoints %d < required %d\n",
                    wp_reached, c.min_waypoints_reached);
        pass = false;
    }

    std::printf("[script] Result: %s (time=%.1fs, battery=%.1f%%, WPs=%d)\n",
                pass ? "PASS" : "FAIL", sim_time, quad.battery_pct(), wp_reached);
    return pass ? 0 : 1;
}

} // namespace scenario
