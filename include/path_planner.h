#pragma once
/// @file path_planner.h
/// @brief RRT* (Rapidly-exploring Random Tree Star) path planner.
///
/// Generates obstacle-aware 2D paths between waypoints, avoiding both
/// cylindrical obstacles and circular geofence no-fly zones.  Planning
/// is done in the XY plane; the Z coordinate is carried through from
/// the goal waypoint.

#include "drone.h"
#include "geofence.h"
#include "obstacle.h"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <limits>
#include <random>
#include <vector>

namespace planner {

struct PlannerConfig {
    double step_size    = 3.0;       ///< Metres per tree extension.
    int    max_iterations = 2000;
    double goal_radius  = 3.0;       ///< Close enough to goal.
    double rewire_radius = 10.0;     ///< Neighbourhood for rewiring.
    double bounds_min_x = -250.0;
    double bounds_max_x =  250.0;
    double bounds_min_y = -250.0;
    double bounds_max_y =  250.0;
    unsigned seed       = 123;
};

namespace detail {

struct Node {
    drone::Vec3 pos;
    int         parent = -1;  ///< Index of parent in the node list (-1 = root).
    double      cost   = 0.0; ///< Cost from root to this node.
};

/// Check whether the line segment from a to b intersects a circle at centre c
/// with the given radius (2D only, ignores Z).
inline bool segment_intersects_circle(const drone::Vec3& a,
                                       const drone::Vec3& b,
                                       const drone::Vec3& c,
                                       double radius) {
    // Vector from a to b.
    const double dx = b.x - a.x;
    const double dy = b.y - a.y;
    // Vector from a to circle centre.
    const double fx = a.x - c.x;
    const double fy = a.y - c.y;

    const double aa = dx * dx + dy * dy;
    const double bb = 2.0 * (fx * dx + fy * dy);
    const double cc = fx * fx + fy * fy - radius * radius;

    double discriminant = bb * bb - 4.0 * aa * cc;
    if (discriminant < 0.0) return false;

    discriminant = std::sqrt(discriminant);

    const double t1 = (-bb - discriminant) / (2.0 * aa);
    const double t2 = (-bb + discriminant) / (2.0 * aa);

    // Intersection if either root is in [0, 1].
    if ((t1 >= 0.0 && t1 <= 1.0) || (t2 >= 0.0 && t2 <= 1.0)) return true;
    // Or if the segment is entirely inside the circle.
    if (t1 < 0.0 && t2 > 1.0) return true;

    return false;
}

/// Check whether a line segment collides with any obstacle or geofence zone.
inline bool segment_collides(const drone::Vec3& a,
                              const drone::Vec3& b,
                              const std::vector<obstacle::Obstacle>& obstacles,
                              const std::vector<geofence::GeofenceZone>& geofences) {
    for (const auto& obs : obstacles) {
        if (segment_intersects_circle(a, b, obs.center, obs.avoidance_radius()))
            return true;
    }
    for (const auto& gz : geofences) {
        if (segment_intersects_circle(a, b, gz.center, gz.radius))
            return true;
    }
    return false;
}

/// Euclidean distance in 2D.
inline double dist2d(const drone::Vec3& a, const drone::Vec3& b) {
    const double dx = a.x - b.x;
    const double dy = a.y - b.y;
    return std::sqrt(dx * dx + dy * dy);
}

/// Find the index of the nearest node to a given position.
inline int nearest_node(const std::vector<Node>& nodes, const drone::Vec3& pos) {
    int best = 0;
    double best_dist = std::numeric_limits<double>::max();
    for (std::size_t i = 0; i < nodes.size(); ++i) {
        double d = dist2d(nodes[i].pos, pos);
        if (d < best_dist) {
            best_dist = d;
            best = static_cast<int>(i);
        }
    }
    return best;
}

/// Steer from 'from' toward 'to' by at most step_size.
inline drone::Vec3 steer(const drone::Vec3& from, const drone::Vec3& to,
                          double step_size) {
    const double dx = to.x - from.x;
    const double dy = to.y - from.y;
    const double d = std::sqrt(dx * dx + dy * dy);
    if (d <= step_size) return to;
    const double ratio = step_size / d;
    return {from.x + dx * ratio, from.y + dy * ratio, from.z};
}

/// Simplify path by removing collinear points and points with clear line-of-sight.
inline std::vector<drone::Vec3> simplify_path(
        const std::vector<drone::Vec3>& path,
        const std::vector<obstacle::Obstacle>& obstacles,
        const std::vector<geofence::GeofenceZone>& geofences) {
    if (path.size() <= 2) return path;

    std::vector<drone::Vec3> result;
    result.push_back(path.front());

    std::size_t i = 0;
    while (i < path.size() - 1) {
        // Try to skip as far ahead as possible while maintaining clear line-of-sight.
        std::size_t farthest = i + 1;
        for (std::size_t j = i + 2; j < path.size(); ++j) {
            if (!segment_collides(path[i], path[j], obstacles, geofences)) {
                farthest = j;
            }
        }
        result.push_back(path[farthest]);
        i = farthest;
    }

    return result;
}

} // namespace detail

/// Plan a path from start to goal that avoids all obstacles and geofence zones.
///
/// Uses the RRT* algorithm with random sampling, nearest-neighbour search,
/// and neighbourhood rewiring.  Planning is 2D (XY); the Z coordinate of
/// returned waypoints is taken from goal.z.
///
/// If no path is found within max_iterations, returns a direct path as fallback.
inline std::vector<drone::Vec3> plan_path(
        const drone::Vec3& start,
        const drone::Vec3& goal,
        const std::vector<obstacle::Obstacle>& obstacles,
        const std::vector<geofence::GeofenceZone>& geofences,
        const PlannerConfig& cfg = {}) {

    using namespace detail;

    const double goal_z = goal.z;

    // Quick check: if direct path is clear, just return it.
    if (!segment_collides(start, goal, obstacles, geofences)) {
        return {start, goal};
    }

    std::mt19937 rng(cfg.seed);
    std::uniform_real_distribution<double> dist_x(cfg.bounds_min_x, cfg.bounds_max_x);
    std::uniform_real_distribution<double> dist_y(cfg.bounds_min_y, cfg.bounds_max_y);
    std::uniform_real_distribution<double> dist_01(0.0, 1.0);

    std::vector<Node> nodes;
    nodes.reserve(static_cast<std::size_t>(cfg.max_iterations) + 1u);
    nodes.push_back({start, -1, 0.0});

    int goal_node = -1;

    for (int iter = 0; iter < cfg.max_iterations; ++iter) {
        // Sample random point (with 10% bias toward goal).
        drone::Vec3 sample;
        if (dist_01(rng) < 0.1) {
            sample = goal;
        } else {
            sample = {dist_x(rng), dist_y(rng), 0.0};
        }

        // Find nearest node.
        int nearest_idx = nearest_node(nodes, sample);
        const drone::Vec3& nearest_pos = nodes[static_cast<std::size_t>(nearest_idx)].pos;

        // Steer toward sample.
        drone::Vec3 new_pos = steer(nearest_pos, sample, cfg.step_size);

        // Check collision.
        if (segment_collides(nearest_pos, new_pos, obstacles, geofences))
            continue;

        // Compute cost through nearest.
        double new_cost = nodes[static_cast<std::size_t>(nearest_idx)].cost +
                          dist2d(nearest_pos, new_pos);

        // RRT* rewire: find best parent in neighbourhood.
        int best_parent = nearest_idx;
        double best_cost = new_cost;

        std::vector<int> near_indices;
        for (std::size_t ni = 0; ni < nodes.size(); ++ni) {
            if (dist2d(nodes[ni].pos, new_pos) <= cfg.rewire_radius) {
                near_indices.push_back(static_cast<int>(ni));
            }
        }

        for (int ni : near_indices) {
            double candidate_cost = nodes[static_cast<std::size_t>(ni)].cost +
                                    dist2d(nodes[static_cast<std::size_t>(ni)].pos, new_pos);
            if (candidate_cost < best_cost &&
                !segment_collides(nodes[static_cast<std::size_t>(ni)].pos, new_pos,
                                  obstacles, geofences)) {
                best_parent = ni;
                best_cost = candidate_cost;
            }
        }

        // Add new node.
        int new_idx = static_cast<int>(nodes.size());
        nodes.push_back({new_pos, best_parent, best_cost});

        // Rewire neighbours through the new node if it provides a shorter path.
        for (int ni : near_indices) {
            double rewire_cost = best_cost +
                                 dist2d(new_pos, nodes[static_cast<std::size_t>(ni)].pos);
            if (rewire_cost < nodes[static_cast<std::size_t>(ni)].cost &&
                !segment_collides(new_pos, nodes[static_cast<std::size_t>(ni)].pos,
                                  obstacles, geofences)) {
                nodes[static_cast<std::size_t>(ni)].parent = new_idx;
                nodes[static_cast<std::size_t>(ni)].cost = rewire_cost;
            }
        }

        // Check if goal is reached.
        if (dist2d(new_pos, goal) <= cfg.goal_radius) {
            // If we can connect directly to the exact goal, do so.
            if (!segment_collides(new_pos, goal, obstacles, geofences)) {
                double final_cost = best_cost + dist2d(new_pos, goal);
                if (goal_node < 0 ||
                    final_cost < nodes[static_cast<std::size_t>(goal_node)].cost) {
                    // Replace or add goal node.
                    if (goal_node < 0) {
                        goal_node = static_cast<int>(nodes.size());
                        nodes.push_back({goal, new_idx, final_cost});
                    } else {
                        nodes[static_cast<std::size_t>(goal_node)].parent = new_idx;
                        nodes[static_cast<std::size_t>(goal_node)].cost = final_cost;
                    }
                }
            }
        }
    }

    // Trace back path.
    std::vector<drone::Vec3> path;
    if (goal_node >= 0) {
        int idx = goal_node;
        while (idx >= 0) {
            path.push_back(nodes[static_cast<std::size_t>(idx)].pos);
            idx = nodes[static_cast<std::size_t>(idx)].parent;
        }
        std::reverse(path.begin(), path.end());
    } else {
        // Fallback: direct path.
        path = {start, goal};
    }

    // Set Z for all points.
    for (auto& p : path) {
        p.z = goal_z;
    }

    // Simplify.
    path = simplify_path(path, obstacles, geofences);

    // Re-apply Z after simplification.
    for (auto& p : path) {
        p.z = goal_z;
    }

    return path;
}

} // namespace planner
