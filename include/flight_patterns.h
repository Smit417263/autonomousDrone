#pragma once
/// @file flight_patterns.h
/// @brief Generators for common automated flight patterns (grid survey,
///        orbit, spiral).  Each function returns a vector of standard
///        nav::Waypoint objects that can be fed directly to the Navigator.

#include "navigation.h"

#include <cmath>
#include <string>
#include <vector>

namespace flight_patterns {

/// Generate a lawnmower / boustrophedon grid survey pattern.
///
/// The grid starts at @p origin and covers a rectangular area of
/// @p width (X-axis) by @p height (Y-axis) at a fixed @p altitude.
/// Parallel flight lines are spaced @p spacing apart along Y, with
/// alternating direction on each row.
///
/// @return Ordered waypoints tracing the survey grid.
inline std::vector<nav::Waypoint> grid_survey(
        drone::Vec3       origin,
        double            width,
        double            height,
        double            altitude,
        double            spacing,
        const std::string& label_prefix = "GS") {

    std::vector<nav::Waypoint> wps;

    // Number of parallel lines (at least 1).
    int num_lines = static_cast<int>(std::floor(height / spacing)) + 1;

    for (int i = 0; i < num_lines; ++i) {
        double y_offset = static_cast<double>(i) * spacing;
        if (y_offset > height) y_offset = height;

        double x_start = (i % 2 == 0) ? 0.0 : width;
        double x_end   = (i % 2 == 0) ? width : 0.0;

        // Start of line
        nav::Waypoint wp_start;
        wp_start.position = {origin.x + x_start,
                             origin.y + y_offset,
                             altitude};
        wp_start.loiter_time_sec = 0.0;
        wp_start.label = label_prefix + " R" + std::to_string(i) + " start";
        wps.push_back(wp_start);

        // End of line
        nav::Waypoint wp_end;
        wp_end.position = {origin.x + x_end,
                           origin.y + y_offset,
                           altitude};
        wp_end.loiter_time_sec = 0.0;
        wp_end.label = label_prefix + " R" + std::to_string(i) + " end";
        wps.push_back(wp_end);
    }

    return wps;
}

/// Generate waypoints arranged in a circle around @p center (orbit /
/// point-of-interest pattern).  Useful for aerial photography where the
/// drone should loiter briefly at each station.
///
/// @param num_points       Number of evenly-spaced stations on the circle.
/// @param loiter_per_point Seconds to hover at each station.
/// @return Ordered waypoints tracing the orbit.
inline std::vector<nav::Waypoint> orbit_pattern(
        drone::Vec3       center,
        double            radius,
        double            altitude,
        int               num_points,
        double            loiter_per_point = 0.0,
        const std::string& label_prefix = "ORB") {

    std::vector<nav::Waypoint> wps;

    for (int i = 0; i < num_points; ++i) {
        double angle = 2.0 * M_PI * static_cast<double>(i)
                       / static_cast<double>(num_points);

        nav::Waypoint wp;
        wp.position = {center.x + radius * std::cos(angle),
                       center.y + radius * std::sin(angle),
                       altitude};
        wp.loiter_time_sec = loiter_per_point;
        wp.label = label_prefix + " P" + std::to_string(i);
        wps.push_back(wp);
    }

    return wps;
}

/// Generate waypoints in an expanding (or contracting) spiral around
/// @p center.  The radius interpolates linearly from @p start_radius to
/// @p end_radius over @p num_points stations.
///
/// @return Ordered waypoints tracing the spiral.
inline std::vector<nav::Waypoint> spiral_pattern(
        drone::Vec3       center,
        double            start_radius,
        double            end_radius,
        double            altitude,
        int               num_points,
        const std::string& label_prefix = "SPR") {

    std::vector<nav::Waypoint> wps;

    for (int i = 0; i < num_points; ++i) {
        double t     = (num_points > 1)
                       ? static_cast<double>(i) / static_cast<double>(num_points - 1)
                       : 0.0;
        double r     = start_radius + t * (end_radius - start_radius);
        double angle = 2.0 * M_PI * static_cast<double>(i)
                       / static_cast<double>(num_points) * 3.0;  // ~3 full turns

        nav::Waypoint wp;
        wp.position = {center.x + r * std::cos(angle),
                       center.y + r * std::sin(angle),
                       altitude};
        wp.loiter_time_sec = 0.0;
        wp.label = label_prefix + " P" + std::to_string(i);
        wps.push_back(wp);
    }

    return wps;
}

} // namespace flight_patterns
