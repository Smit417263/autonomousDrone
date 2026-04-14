#pragma once
/// @file obstacle.h
/// @brief Obstacle definitions and proximity detection for avoidance.
///
/// Obstacles are axis-aligned cylinders (infinite in Z) defined by a 2-D
/// centre and radius.  The avoidance strategy uses a potential-field approach:
/// when the drone enters the detection zone, a repulsive velocity vector is
/// blended with the commanded velocity to steer it around the obstacle.

#include "drone.h"

#include <cmath>
#include <string>
#include <vector>

namespace obstacle {

/// A cylindrical no-fly zone (infinite height, defined by 2-D footprint).
struct Obstacle {
    drone::Vec3 center;       ///< Centre of the obstacle (z is ignored for avoidance).
    double      radius;       ///< Physical radius of the obstacle (metres).
    double      margin;       ///< Extra clearance beyond the physical radius.
    std::string label;        ///< Optional display label.

    /// Total avoidance radius = physical radius + safety margin.
    [[nodiscard]] double avoidance_radius() const { return radius + margin; }
};

/// Check whether a position is inside an obstacle's avoidance zone (2-D only).
[[nodiscard]] inline double horizontal_distance(const Obstacle& obs,
                                                 const drone::Vec3& pos) {
    const double dx = pos.x - obs.center.x;
    const double dy = pos.y - obs.center.y;
    return std::sqrt(dx * dx + dy * dy);
}

/// Compute a repulsive velocity adjustment using a potential-field method.
/// Returns a 2-D push-away vector (z = 0) that grows stronger as the drone
/// gets closer to the obstacle.  Returns zero if outside the detection zone.
///
/// @param obs           The obstacle to avoid.
/// @param pos           Current drone position.
/// @param detection_mul Multiplier on avoidance_radius for early detection
///                      (e.g. 2.0 means start reacting at 2x the avoidance radius).
/// @param max_repulsion Maximum magnitude of the repulsive velocity (m/s).
[[nodiscard]] inline drone::Vec3 repulsive_velocity(
        const Obstacle& obs,
        const drone::Vec3& pos,
        double detection_mul = 2.5,
        double max_repulsion = 10.0) {

    const double dx   = pos.x - obs.center.x;
    const double dy   = pos.y - obs.center.y;
    const double dist = std::sqrt(dx * dx + dy * dy);

    const double avoid_r   = obs.avoidance_radius();
    const double detect_r  = avoid_r * detection_mul;

    if (dist >= detect_r || dist < 1e-9) {
        return {0.0, 0.0, 0.0};
    }

    // Normalised push direction (away from obstacle centre).
    const double nx = dx / dist;
    const double ny = dy / dist;

    // Strength: 0 at detect_r, max_repulsion at avoid_r, capped inside.
    const double t = 1.0 - (dist - avoid_r) / (detect_r - avoid_r);
    const double strength = max_repulsion * std::clamp(t, 0.0, 1.0);

    return {nx * strength, ny * strength, 0.0};
}

/// Compute the combined repulsive velocity from all obstacles.
[[nodiscard]] inline drone::Vec3 combined_repulsion(
        const std::vector<Obstacle>& obstacles,
        const drone::Vec3& pos,
        double detection_mul = 2.5,
        double max_repulsion = 10.0) {
    drone::Vec3 total{0.0, 0.0, 0.0};
    for (const auto& obs : obstacles) {
        total += repulsive_velocity(obs, pos, detection_mul, max_repulsion);
    }
    return total;
}

} // namespace obstacle
