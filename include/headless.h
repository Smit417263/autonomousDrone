#pragma once
/// @file headless.h
/// @brief Headless CI mode: load scenario from JSON, run simulation, evaluate
///        pass/fail criteria, exit with return code.
///
/// JSON scenario format:
/// {
///   "waypoints": [
///     {"x": 20, "y": 0, "z": 10, "loiter": 2.0, "label": "WP1"},
///     ...
///   ],
///   "obstacles": [
///     {"x": 10, "y": 5, "z": 5, "radius": 3.0},
///     ...
///   ],
///   "wind": {"enabled": true, "speed": 3.0, "gust_max": 5.0, "turbulence": 0.3},
///   "seed": 42,
///   "max_time": 120.0,
///   "failures": [
///     {"type": "gps_dropout", "trigger_time": 30.0, "duration": 5.0, "severity": 1.0},
///     ...
///   ],
///   "pass_criteria": {
///     "mission_complete": true,
///     "min_battery": 15.0,
///     "max_time": 60.0,
///     "min_waypoints_reached": 3
///   }
/// }

#include "drone.h"
#include "failure_injection.h"
#include "json_parser.h"
#include "navigation.h"
#include "obstacle.h"
#include "wind.h"

#include <cstdio>
#include <cstring>
#include <fstream>
#include <sstream>
#include <string>
#include <vector>

namespace headless {

// Aliases for backward compatibility within this file.
using JsonValue  = json::Value;
using JsonType   = json::Type;
using JsonParser = json::Parser;

// ── Scenario data structures ────────────────────────────────────────────────

struct PassCriteria {
    bool require_mission_complete = false;
    double min_battery = -1.0;       ///< -1 = don't check
    double max_time    = -1.0;       ///< -1 = don't check
    int    min_waypoints_reached = -1; ///< -1 = don't check
};

struct Scenario {
    std::vector<nav::Waypoint> waypoints;
    std::vector<obstacle::Obstacle> obstacles;
    std::vector<failure::FailureEvent> failures;
    bool wind_enabled = false;
    double wind_speed = 0.0;
    double gust_max = 0.0;
    double turbulence = 0.0;
    unsigned seed = 42;
    double max_time = 120.0;
    PassCriteria criteria;
};

// ── Parsing helpers ─────────────────────────────────────────────────────────

inline failure::FailureType parse_failure_type(const std::string& s) {
    if (s == "motor_failure")   return failure::FailureType::kMotorFailure;
    if (s == "gps_dropout")     return failure::FailureType::kGpsDropout;
    if (s == "gps_drift")       return failure::FailureType::kGpsDrift;
    if (s == "barometer_bias")  return failure::FailureType::kBarometerBias;
    if (s == "imu_drift")       return failure::FailureType::kImuDrift;
    if (s == "battery_failure") return failure::FailureType::kBatteryFailure;
    if (s == "wind_gust")       return failure::FailureType::kWindGust;
    if (s == "comms_loss")      return failure::FailureType::kCommsLoss;
    return failure::FailureType::kMotorFailure;
}

inline Scenario load_scenario(const std::string& path) {
    std::ifstream file(path);
    if (!file.is_open()) {
        std::fprintf(stderr, "[headless] Failed to open scenario file: %s\n",
                     path.c_str());
        return {};
    }

    std::ostringstream ss;
    ss << file.rdbuf();
    auto root = JsonParser(ss.str()).parse();

    Scenario sc;

    // Waypoints
    const auto& wps = root["waypoints"];
    for (std::size_t i = 0; i < wps.size(); ++i) {
        const auto& w = wps[i];
        nav::Waypoint wp;
        wp.position = {w["x"].num(), w["y"].num(), w["z"].num()};
        wp.loiter_time_sec = w["loiter"].num(0.0);
        wp.label = w["label"].sval();
        sc.waypoints.push_back(wp);
    }

    // Obstacles
    const auto& obs = root["obstacles"];
    for (std::size_t i = 0; i < obs.size(); ++i) {
        const auto& o = obs[i];
        obstacle::Obstacle ob;
        ob.center = {o["x"].num(), o["y"].num(), o["z"].num()};
        ob.radius = o["radius"].num(3.0);
        ob.margin = o["margin"].num(1.0);
        sc.obstacles.push_back(ob);
    }

    // Wind
    const auto& wind = root["wind"];
    if (!wind.is_null()) {
        sc.wind_enabled = wind["enabled"].bval(false);
        sc.wind_speed = wind["speed"].num(0.0);
        sc.gust_max = wind["gust_max"].num(0.0);
        sc.turbulence = wind["turbulence"].num(0.0);
    }

    // Failures
    const auto& fails = root["failures"];
    for (std::size_t i = 0; i < fails.size(); ++i) {
        const auto& f = fails[i];
        failure::FailureEvent ev;
        ev.type = parse_failure_type(f["type"].sval());
        ev.trigger_time = f["trigger_time"].num(-1.0);
        ev.duration = f["duration"].num(-1.0);
        ev.severity = f["severity"].num(0.5);
        ev.motor_index = static_cast<int>(f["motor_index"].num(0.0));
        sc.failures.push_back(ev);
    }

    sc.seed = static_cast<unsigned>(root["seed"].num(42.0));
    sc.max_time = root["max_time"].num(120.0);

    // Pass criteria
    const auto& crit = root["pass_criteria"];
    if (!crit.is_null()) {
        sc.criteria.require_mission_complete = crit["mission_complete"].bval(false);
        sc.criteria.min_battery = crit["min_battery"].num(-1.0);
        sc.criteria.max_time = crit["max_time"].num(-1.0);
        sc.criteria.min_waypoints_reached =
            static_cast<int>(crit["min_waypoints_reached"].num(-1.0));
    }

    return sc;
}

// ── Headless runner ─────────────────────────────────────────────────────────

struct HeadlessResult {
    bool   mission_complete = false;
    double total_time       = 0.0;
    double min_battery      = 100.0;
    int    waypoints_reached = 0;
    int    total_waypoints   = 0;
};

/// Run a scenario headlessly (no GUI). Returns 0 on pass, 1 on fail.
inline int run_headless(const Scenario& sc) {
    std::puts("[headless] Starting headless simulation...");
    std::printf("[headless] %zu waypoints, seed=%u, max_time=%.0fs\n",
                sc.waypoints.size(), sc.seed, sc.max_time);

    // Create drone + sensors + FC + navigator
    drone::Drone quad({0.0, 0.0, 0.0});
    sensor::MockImu  imu(quad, 0.1, 0.01, sc.seed);
    sensor::MockGps  gps(quad, 0.5, sc.seed != 0 ? sc.seed + 1 : 0u);
    sensor::MockBarometer baro(quad, 0.3, sc.seed != 0 ? sc.seed + 2 : 0u);

    control::FlightController fc(quad, imu, gps, baro);
    if (!sc.obstacles.empty()) fc.set_obstacles(sc.obstacles);

    failure::FailureManager failure_mgr;
    for (const auto& ev : sc.failures)
        failure_mgr.add_failure(ev);
    fc.set_failure_manager(&failure_mgr);

    nav::Navigator navigator(fc, quad);
    for (const auto& wp : sc.waypoints)
        navigator.add_waypoint(wp);

    int wp_reached = 0;
    navigator.on_waypoint_reached([&](std::size_t idx, const nav::Waypoint& wp) {
        wp_reached++;
        std::printf("[headless]   WP %zu \"%s\" reached at pos=(%.1f, %.1f, %.1f)\n",
                    idx, wp.label.c_str(),
                    quad.position().x, quad.position().y, quad.position().z);
    });
    navigator.on_mission_complete([]() {
        std::puts("[headless]   Mission complete.");
    });

    if (!navigator.start_mission()) {
        std::fputs("[headless] ERROR: Failed to start mission.\n", stderr);
        return 1;
    }

    // Wind
    wind::Wind wind_sim({1.0, 0.0, 0.0},
                        sc.wind_enabled ? sc.wind_speed : 0.0,
                        sc.wind_enabled ? sc.gust_max : 0.0,
                        5.0,  // gust interval
                        sc.wind_enabled ? sc.turbulence : 0.0);

    // Run simulation
    constexpr double dt = 0.01;
    double sim_time = 0.0;
    double min_battery = 100.0;

    while (sim_time < sc.max_time) {
        failure_mgr.update(sim_time, dt);

        fc.update(dt);
        if (!failure_mgr.is_comms_lost())
            navigator.update(dt);

        auto gust = failure_mgr.get_wind_gust();
        auto wind_sample = wind_sim.sample(dt);
        quad.set_wind(wind_sample + gust);

        auto motor_drift = failure_mgr.get_motor_drift();
        if (motor_drift.magnitude() > 0.01) {
            auto vel = quad.velocity();
            vel += motor_drift * dt;
            quad.set_velocity(vel);
        }

        failure_mgr.apply_battery_failure(quad);
        quad.update(dt);

        if (quad.battery_pct() < min_battery)
            min_battery = quad.battery_pct();

        sim_time += dt;

        if (navigator.mission_state() == nav::MissionState::kComplete ||
            navigator.mission_state() == nav::MissionState::kAborted)
            break;
    }

    // Evaluate results
    HeadlessResult result;
    result.mission_complete = (navigator.mission_state() == nav::MissionState::kComplete);
    result.total_time = sim_time;
    result.min_battery = min_battery;
    result.waypoints_reached = wp_reached;
    result.total_waypoints = static_cast<int>(sc.waypoints.size());

    std::puts("\n[headless] ═══ RESULTS ═══");
    std::printf("[headless]   Mission complete: %s\n",
                result.mission_complete ? "YES" : "NO");
    std::printf("[headless]   Time:            %.1f s\n", result.total_time);
    std::printf("[headless]   Min battery:     %.1f%%\n", result.min_battery);
    std::printf("[headless]   Waypoints:       %d / %d\n",
                result.waypoints_reached, result.total_waypoints);
    std::printf("[headless]   Final position:  (%.1f, %.1f, %.1f)\n",
                quad.position().x, quad.position().y, quad.position().z);

    // Evaluate pass criteria
    bool pass = true;
    const auto& c = sc.criteria;

    if (c.require_mission_complete && !result.mission_complete) {
        std::puts("[headless]   FAIL: mission not complete");
        pass = false;
    }
    if (c.min_battery >= 0.0 && result.min_battery < c.min_battery) {
        std::printf("[headless]   FAIL: min battery %.1f%% < required %.1f%%\n",
                    result.min_battery, c.min_battery);
        pass = false;
    }
    if (c.max_time >= 0.0 && result.total_time > c.max_time) {
        std::printf("[headless]   FAIL: time %.1fs > max %.1fs\n",
                    result.total_time, c.max_time);
        pass = false;
    }
    if (c.min_waypoints_reached >= 0 &&
        result.waypoints_reached < c.min_waypoints_reached) {
        std::printf("[headless]   FAIL: waypoints %d < required %d\n",
                    result.waypoints_reached, c.min_waypoints_reached);
        pass = false;
    }

    if (pass) {
        std::puts("[headless] ══ PASS ══");
    } else {
        std::puts("[headless] ══ FAIL ══");
    }

    return pass ? 0 : 1;
}

} // namespace headless
