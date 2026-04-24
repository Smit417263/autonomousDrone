#pragma once
/// @file run_recorder.h
/// @brief Records simulation run configuration and results for comparison.
///
/// Captures everything needed to reproduce a run (seed, waypoints, config)
/// and summary statistics (time, distance, battery, waypoints reached).

#include "drone.h"
#include "geofence.h"
#include "navigation.h"
#include "obstacle.h"

#include <cmath>
#include <cstddef>
#include <string>
#include <vector>

namespace recorder {

struct RunConfig {
    unsigned sensor_seed = 0;  ///< 0 = non-deterministic.
    std::vector<nav::Waypoint>           waypoints;
    std::vector<obstacle::Obstacle>      obstacles;
    std::vector<geofence::GeofenceZone>  geofence_zones;
    geofence::GeofenceBounds             geofence_bounds{};
    bool   wind_enabled  = false;
    double wind_speed    = 0.0;
    double gust_max      = 0.0;
    double turbulence    = 0.0;
    std::string label    = "Run";
};

struct RunResult {
    double      total_time       = 0.0;
    double      total_distance   = 0.0;
    double      max_altitude     = 0.0;
    double      min_battery      = 100.0;
    double      avg_speed        = 0.0;
    std::size_t waypoints_reached = 0;
    std::size_t total_waypoints   = 0;
    bool        mission_complete  = false;
    std::vector<float> altitude_curve;
    std::vector<float> battery_curve;
    std::vector<float> speed_curve;
};

struct RunRecord {
    RunConfig config;
    RunResult result;
};

/// Compute run statistics from simulation history data.
inline RunResult compute_result(const std::vector<drone::Vec3>& trail,
                                const std::vector<float>& altitude_history,
                                const std::vector<float>& battery_history,
                                std::size_t total_waypoints,
                                std::size_t last_wp_index,
                                bool mission_complete,
                                double final_sim_time) {
    RunResult r;
    r.total_time = final_sim_time;
    r.total_waypoints = total_waypoints;
    r.waypoints_reached = last_wp_index;
    r.mission_complete = mission_complete;
    r.altitude_curve = altitude_history;
    r.battery_curve = battery_history;

    // Total distance from trail
    for (std::size_t i = 1; i < trail.size(); ++i) {
        auto diff = trail[i] - trail[i - 1];
        r.total_distance += diff.magnitude();
    }

    // Max altitude and average speed
    double speed_sum = 0.0;
    std::size_t speed_count = 0;
    for (std::size_t i = 1; i < trail.size(); ++i) {
        auto diff = trail[i] - trail[i - 1];
        double seg_dist = diff.magnitude();
        speed_sum += seg_dist;
        speed_count++;
    }
    if (speed_count > 0)
        r.avg_speed = speed_sum / (static_cast<double>(speed_count) * 0.2); // trail at 5Hz

    for (float alt : altitude_history) {
        if (static_cast<double>(alt) > r.max_altitude)
            r.max_altitude = static_cast<double>(alt);
    }

    r.min_battery = 100.0;
    for (float bat : battery_history) {
        if (static_cast<double>(bat) < r.min_battery)
            r.min_battery = static_cast<double>(bat);
    }

    // Speed curve (derived from altitude curve timing — 1 Hz)
    for (std::size_t i = 1; i < altitude_history.size(); ++i) {
        // Approximate speed from altitude change + horizontal
        float dalt = std::abs(altitude_history[i] - altitude_history[i - 1]);
        r.speed_curve.push_back(dalt + r.avg_speed > 0.0
            ? static_cast<float>(r.avg_speed) : 0.f);
    }

    return r;
}

} // namespace recorder
