#pragma once
/// @file geofence.h
/// @brief Geofencing / no-fly zone definitions and proximity checks.
///
/// Geofence zones are circular no-fly areas defined by a 2-D centre and radius.
/// The module also provides a rectangular boundary (max flight area) check.
/// When the drone approaches a zone boundary, a repulsive velocity is generated
/// to push it away.  If the drone actually enters a zone, the caller should
/// trigger an emergency return-to-home.

#include "drone.h"

#include <cmath>
#include <string>
#include <vector>

namespace geofence {

/// A circular no-fly zone (2-D, Z is ignored).
struct GeofenceZone {
    drone::Vec3 center;       ///< Centre of the zone (z is ignored).
    double      radius;       ///< Radius of the no-fly zone (metres).
    std::string label;        ///< Display label (e.g. "NO FLY").
};

/// Rectangular boundary limiting the maximum flight area.
struct GeofenceBounds {
    double min_x = -200.0;
    double max_x =  200.0;
    double min_y = -200.0;
    double max_y =  200.0;
    double max_z =  120.0;
};

/// Check whether a position is inside any geofence zone (2-D, ignores Z).
[[nodiscard]] inline bool is_inside_any(const std::vector<GeofenceZone>& zones,
                                         const drone::Vec3& pos) {
    for (const auto& z : zones) {
        const double dx = pos.x - z.center.x;
        const double dy = pos.y - z.center.y;
        const double dist = std::sqrt(dx * dx + dy * dy);
        if (dist < z.radius) {
            return true;
        }
    }
    return false;
}

/// Check whether a position is outside the rectangular boundary (2-D + Z).
[[nodiscard]] inline bool is_outside_bounds(const GeofenceBounds& bounds,
                                             const drone::Vec3& pos) {
    return pos.x < bounds.min_x || pos.x > bounds.max_x ||
           pos.y < bounds.min_y || pos.y > bounds.max_y ||
           pos.z > bounds.max_z;
}

/// Compute a combined repulsive velocity pushing the drone away from nearby
/// geofence zone boundaries.  Returns a 2-D vector (z = 0).
///
/// The repulsion activates when the drone is within 2x the zone radius and
/// grows stronger as the drone approaches the boundary.
[[nodiscard]] inline drone::Vec3 geofence_repulsion(
        const std::vector<GeofenceZone>& zones,
        const drone::Vec3& pos,
        double detection_mul = 2.0,
        double max_repulsion = 12.0) {

    drone::Vec3 total{0.0, 0.0, 0.0};

    for (const auto& z : zones) {
        const double dx   = pos.x - z.center.x;
        const double dy   = pos.y - z.center.y;
        const double dist = std::sqrt(dx * dx + dy * dy);

        const double detect_r = z.radius * detection_mul;

        if (dist >= detect_r || dist < 1e-9) {
            continue;
        }

        // Normalised push direction (away from zone centre).
        const double nx = dx / dist;
        const double ny = dy / dist;

        // Strength: 0 at detect_r, max at zone boundary, capped inside.
        const double t = 1.0 - (dist - z.radius) / (detect_r - z.radius);
        const double strength = max_repulsion * std::clamp(t, 0.0, 1.0);

        total.x += nx * strength;
        total.y += ny * strength;
    }

    return total;
}

/// Compute a repulsive velocity pushing the drone away from the rectangular
/// boundary edges.  Activates within @p margin metres of a boundary edge.
[[nodiscard]] inline drone::Vec3 bounds_repulsion(
        const GeofenceBounds& bounds,
        const drone::Vec3& pos,
        double margin = 30.0,
        double max_repulsion = 12.0) {

    drone::Vec3 total{0.0, 0.0, 0.0};

    auto ramp = [&](double dist_to_edge) -> double {
        if (dist_to_edge >= margin || dist_to_edge < 0.0) return 0.0;
        return max_repulsion * (1.0 - dist_to_edge / margin);
    };

    // Push away from each edge.
    total.x += ramp(pos.x - bounds.min_x);   // near min_x -> push +x
    total.x -= ramp(bounds.max_x - pos.x);   // near max_x -> push -x
    total.y += ramp(pos.y - bounds.min_y);   // near min_y -> push +y
    total.y -= ramp(bounds.max_y - pos.y);   // near max_y -> push -y
    total.z -= ramp(bounds.max_z - pos.z);   // near max_z -> push -z

    return total;
}

} // namespace geofence
