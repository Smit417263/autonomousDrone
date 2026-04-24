#pragma once
/// @file swarm.h
/// @brief Multi-drone swarm with cooperative task allocation.
///
/// Three strategies for dividing mission work among N drones:
///   - WaypointSplit: even round-robin distribution of waypoints
///   - AreaPartition: divide XY bounding box into N vertical strips
///   - LeaderFollower: leader scouts ahead, followers do detailed passes

#include "drone.h"
#include "flight_controller.h"
#include "navigation.h"
#include "obstacle.h"
#include "sensor.h"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <memory>
#include <vector>

namespace swarm {

enum class SwarmStrategy : int {
    kWaypointSplit  = 0,  ///< Divide waypoints evenly among drones.
    kAreaPartition  = 1,  ///< Divide XY space into sectors per drone.
    kLeaderFollower = 2,  ///< Leader scouts, followers cover visited WPs.
};

/// Distribute waypoints among `count` drones according to strategy.
/// Returns a vector of waypoint lists, one per drone.
inline std::vector<std::vector<nav::Waypoint>>
distribute_waypoints(SwarmStrategy strategy,
                     const std::vector<nav::Waypoint>& waypoints,
                     int count) {
    auto n = static_cast<std::size_t>(count);
    std::vector<std::vector<nav::Waypoint>> assignments(n);

    if (waypoints.empty() || count <= 0) return assignments;

    switch (strategy) {
        case SwarmStrategy::kWaypointSplit: {
            // Round-robin: drone 0 gets WP 0, drone 1 gets WP 1, etc.
            for (std::size_t i = 0; i < waypoints.size(); ++i)
                assignments[i % n].push_back(waypoints[i]);
            break;
        }
        case SwarmStrategy::kAreaPartition: {
            // Find X bounds, divide into N vertical strips.
            double min_x = waypoints[0].position.x;
            double max_x = min_x;
            for (const auto& wp : waypoints) {
                min_x = std::min(min_x, wp.position.x);
                max_x = std::max(max_x, wp.position.x);
            }
            double range = max_x - min_x;
            if (range < 1.0) range = 1.0;  // avoid division issues
            double strip_w = range / static_cast<double>(count);

            for (const auto& wp : waypoints) {
                int strip = static_cast<int>((wp.position.x - min_x) / strip_w);
                if (strip >= count) strip = count - 1;
                if (strip < 0) strip = 0;
                assignments[static_cast<std::size_t>(strip)].push_back(wp);
            }
            // Sort each strip's waypoints by Y for efficient traversal
            for (auto& list : assignments) {
                std::sort(list.begin(), list.end(),
                    [](const nav::Waypoint& a, const nav::Waypoint& b) {
                        return a.position.y < b.position.y;
                    });
            }
            break;
        }
        case SwarmStrategy::kLeaderFollower: {
            // Leader (0) gets ALL waypoints.  Followers get nothing initially —
            // they're assigned dynamically as the leader visits waypoints.
            assignments[0] = waypoints;
            break;
        }
    }

    return assignments;
}

/// One member of the swarm.
struct SwarmMember {
    std::unique_ptr<drone::Drone>               quad;
    std::unique_ptr<sensor::MockImu>             imu;
    std::unique_ptr<sensor::MockGps>             gps;
    std::unique_ptr<sensor::MockBarometer>       baro;
    std::unique_ptr<control::FlightController>   fc;
    std::unique_ptr<nav::Navigator>              navigator;
    std::vector<nav::Waypoint> assigned_wps;  ///< This drone's waypoints.
};

class Swarm {
public:
    static Swarm create(int count, SwarmStrategy strategy,
                        const std::vector<nav::Waypoint>& waypoints,
                        const std::vector<obstacle::Obstacle>& obstacles) {
        Swarm s;
        s.strategy_ = strategy;
        s.all_waypoints_ = waypoints;
        auto assignments = distribute_waypoints(strategy, waypoints, count);
        s.members_.reserve(static_cast<std::size_t>(count));

        for (int i = 0; i < count; ++i) {
            auto idx = static_cast<std::size_t>(i);
            auto m = std::make_unique<SwarmMember>();

            // Small lateral offset to avoid initial collision
            drone::Vec3 start = {0.0, static_cast<double>(i) * 2.0, 0.0};
            m->quad = std::make_unique<drone::Drone>(start);
            m->imu  = std::make_unique<sensor::MockImu>(*m->quad);
            m->gps  = std::make_unique<sensor::MockGps>(*m->quad);
            m->baro = std::make_unique<sensor::MockBarometer>(*m->quad);
            m->fc   = std::make_unique<control::FlightController>(
                          *m->quad, *m->imu, *m->gps, *m->baro);
            if (!obstacles.empty()) m->fc->set_obstacles(obstacles);
            m->navigator = std::make_unique<nav::Navigator>(*m->fc, *m->quad);

            m->assigned_wps = assignments[idx];
            for (const auto& wp : m->assigned_wps)
                m->navigator->add_waypoint(wp);

            s.members_.push_back(std::move(m));
        }
        return s;
    }

    bool start_all() {
        for (auto& m : members_) {
            // Skip drones with no waypoints (LeaderFollower followers)
            if (m->assigned_wps.empty()) continue;
            if (!m->navigator->start_mission()) return false;
        }
        return true;
    }

    void update(double dt) {
        // Leader-follower dynamic assignment
        if (strategy_ == SwarmStrategy::kLeaderFollower && members_.size() > 1) {
            update_leader_follower();
        }

        for (auto& m : members_)  {
            m->fc->update(dt);
            m->navigator->update(dt);
        }

        // Inter-drone collision avoidance
        constexpr double avoid_dist = 5.0;
        constexpr double repulsion_strength = 8.0;
        for (std::size_t i = 0; i < members_.size(); ++i) {
            for (std::size_t j = i + 1; j < members_.size(); ++j) {
                auto diff = members_[i]->quad->position() -
                            members_[j]->quad->position();
                double dist = diff.magnitude();
                if (dist < avoid_dist && dist > 0.01) {
                    auto push = diff.normalised() *
                        (repulsion_strength * (avoid_dist - dist) / avoid_dist * dt);
                    auto vi = members_[i]->quad->velocity() + push;
                    auto vj = members_[j]->quad->velocity() - push;
                    members_[i]->quad->set_velocity(vi);
                    members_[j]->quad->set_velocity(vj);
                }
            }
        }

        for (auto& m : members_)
            m->quad->update(dt);
    }

    void set_wind(const drone::Vec3& w) {
        for (auto& m : members_) m->quad->set_wind(w);
    }

    [[nodiscard]] std::size_t size() const { return members_.size(); }

    [[nodiscard]] const SwarmMember& member(std::size_t i) const {
        return *members_[i];
    }

    [[nodiscard]] const drone::Drone& leader() const {
        return *members_[0]->quad;
    }

    [[nodiscard]] const nav::Navigator& leader_nav() const {
        return *members_[0]->navigator;
    }

    [[nodiscard]] SwarmStrategy strategy() const { return strategy_; }

    /// Get the per-drone waypoint assignments (for visualization).
    [[nodiscard]] std::vector<std::vector<nav::Waypoint>> get_assignments() const {
        std::vector<std::vector<nav::Waypoint>> result;
        result.reserve(members_.size());
        for (const auto& m : members_)
            result.push_back(m->assigned_wps);
        return result;
    }

    [[nodiscard]] bool all_done() const {
        for (const auto& m : members_) {
            if (m->assigned_wps.empty()) continue;
            auto st = m->navigator->mission_state();
            if (st != nav::MissionState::kComplete && st != nav::MissionState::kAborted)
                return false;
        }
        return true;
    }

private:
    std::vector<std::unique_ptr<SwarmMember>> members_;
    SwarmStrategy strategy_ = SwarmStrategy::kWaypointSplit;
    std::vector<nav::Waypoint> all_waypoints_;
    std::size_t leader_last_wp_ = 0;  ///< Track leader's progress for L-F mode.
    std::size_t next_follower_ = 1;   ///< Round-robin follower assignment.

    /// In LeaderFollower mode: when leader reaches a waypoint, assign it to
    /// the next idle follower for a detailed pass.
    void update_leader_follower() {
        if (members_.empty()) return;
        auto& leader = members_[0];
        auto leader_wp = leader->navigator->current_waypoint_index();

        // Has the leader advanced past a waypoint?
        std::size_t cur = leader_wp.value_or(0);
        while (leader_last_wp_ < cur && leader_last_wp_ < all_waypoints_.size()) {
            // Assign the visited waypoint to a follower
            if (members_.size() > 1) {
                auto& follower = members_[next_follower_];
                follower->assigned_wps.push_back(all_waypoints_[leader_last_wp_]);

                // If follower is idle, start its mission with the new waypoint
                if (follower->navigator->mission_state() == nav::MissionState::kIdle ||
                    follower->navigator->mission_state() == nav::MissionState::kComplete) {
                    follower->navigator->clear_mission();
                    for (const auto& wp : follower->assigned_wps)
                        follower->navigator->add_waypoint(wp);
                    (void)follower->navigator->start_mission();
                }

                // Round-robin among followers (indices 1..N-1)
                next_follower_++;
                if (next_follower_ >= members_.size()) next_follower_ = 1;
            }
            leader_last_wp_++;
        }
    }
};

} // namespace swarm
