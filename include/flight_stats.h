#pragma once
/// @file flight_stats.h
/// @brief Post-flight statistics computation (header-only).

#include "drone.h"
#include "visualizer.h"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <vector>

/// Computed post-flight statistics.
struct FlightStats {
    double      total_distance_m   = 0.0;
    double      max_altitude_m     = 0.0;
    double      max_speed_ms       = 0.0;
    double      avg_speed_ms       = 0.0;
    double      flight_time_sec    = 0.0;
    double      battery_used_pct   = 0.0;
    double      efficiency         = 0.0;   ///< metres per battery percent
    std::size_t waypoints_reached  = 0;
    std::size_t total_waypoints    = 0;
    double      max_wind_speed_ms  = 0.0;
};

/// Compute post-flight statistics from recorded trail and history data.
inline FlightStats compute_stats(const std::vector<drone::Vec3>& trail,
                                 const std::vector<SharedState::HistoryEntry>& history,
                                 std::size_t total_wps) {
    FlightStats fs;
    fs.total_waypoints = total_wps;

    // ── Distance from trail points ──────────────────────────────────────────
    for (std::size_t i = 1; i < trail.size(); ++i) {
        fs.total_distance_m += (trail[i] - trail[i - 1]).magnitude();
    }

    // ── Scan history for max/avg speed, max altitude, wind, waypoints ───────
    double speed_sum   = 0.0;
    std::size_t speed_count = 0;
    std::size_t max_wp_seen = 0;

    for (const auto& entry : history) {
        const auto& f = entry.frame;

        // Altitude
        if (f.position.z > fs.max_altitude_m) {
            fs.max_altitude_m = f.position.z;
        }

        // Speed
        const double spd = f.velocity.magnitude();
        if (spd > fs.max_speed_ms) {
            fs.max_speed_ms = spd;
        }
        speed_sum += spd;
        ++speed_count;

        // Wind
        const double wspd = std::sqrt(f.wind.x * f.wind.x +
                                      f.wind.y * f.wind.y +
                                      f.wind.z * f.wind.z);
        if (wspd > fs.max_wind_speed_ms) {
            fs.max_wind_speed_ms = wspd;
        }

        // Track highest waypoint index seen (current_wp advances as reached)
        if (f.current_wp > max_wp_seen) {
            max_wp_seen = f.current_wp;
        }
    }

    fs.avg_speed_ms = (speed_count > 0) ? (speed_sum / static_cast<double>(speed_count)) : 0.0;

    // ── Flight time ─────────────────────────────────────────────────────────
    if (!history.empty()) {
        fs.flight_time_sec = history.back().frame.sim_time;
    }

    // ── Battery ─────────────────────────────────────────────────────────────
    if (!history.empty()) {
        fs.battery_used_pct = 100.0 - static_cast<double>(history.back().frame.battery_pct);
    }

    // ── Efficiency ──────────────────────────────────────────────────────────
    if (fs.battery_used_pct > 0.0) {
        fs.efficiency = fs.total_distance_m / fs.battery_used_pct;
    }

    // ── Waypoints reached ───────────────────────────────────────────────────
    // The current_wp field advances past each completed waypoint.  If the
    // mission completed normally, the last history entry's mission_state will
    // be kComplete — meaning all waypoints were reached.  Otherwise, max_wp_seen
    // gives a lower bound.
    if (!history.empty() &&
        history.back().frame.mission_state == nav::MissionState::kComplete) {
        fs.waypoints_reached = total_wps;
    } else {
        fs.waypoints_reached = max_wp_seen;
    }

    return fs;
}
