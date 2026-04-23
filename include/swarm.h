#pragma once
/// @file swarm.h
/// @brief Multi-drone swarm with formation flying and inter-drone avoidance.

#include "drone.h"
#include "flight_controller.h"
#include "navigation.h"
#include "obstacle.h"
#include "sensor.h"

#include <cmath>
#include <cstddef>
#include <memory>
#include <vector>

namespace swarm {

enum class Formation : int { kLine = 0, kVee = 1, kCircle = 2, kGrid = 3 };

/// Compute formation offsets for `count` drones (index 0 = leader, offset 0,0).
inline std::vector<drone::Vec3> formation_offsets(Formation f, int count) {
    std::vector<drone::Vec3> off(static_cast<std::size_t>(count));
    off[0] = {0.0, 0.0, 0.0};  // leader

    constexpr double spacing = 8.0;

    for (int i = 1; i < count; ++i) {
        double di = static_cast<double>(i);
        switch (f) {
            case Formation::kLine:
                off[static_cast<std::size_t>(i)] = {0.0, di * spacing, 0.0};
                break;
            case Formation::kVee: {
                // Alternating left/right behind leader
                double side = (i % 2 == 1) ? 1.0 : -1.0;
                double rank = std::ceil(di / 2.0);
                off[static_cast<std::size_t>(i)] = {
                    side * rank * spacing * 0.707,
                    -rank * spacing * 0.707,
                    0.0};
                break;
            }
            case Formation::kCircle: {
                double angle = 2.0 * 3.14159265358979 * di / static_cast<double>(count);
                off[static_cast<std::size_t>(i)] = {
                    spacing * std::cos(angle),
                    spacing * std::sin(angle),
                    0.0};
                break;
            }
            case Formation::kGrid: {
                int cols = static_cast<int>(std::ceil(std::sqrt(static_cast<double>(count))));
                int row = i / cols;
                int col = i % cols;
                off[static_cast<std::size_t>(i)] = {
                    static_cast<double>(col) * spacing,
                    static_cast<double>(row) * spacing,
                    0.0};
                break;
            }
        }
    }
    return off;
}

/// One member of the swarm.  Owns its full flight stack via unique_ptr so
/// that references taken by FC/Navigator remain stable.
struct SwarmMember {
    std::unique_ptr<drone::Drone>               quad;
    std::unique_ptr<sensor::MockImu>             imu;
    std::unique_ptr<sensor::MockGps>             gps;
    std::unique_ptr<sensor::MockBarometer>       baro;
    std::unique_ptr<control::FlightController>   fc;
    std::unique_ptr<nav::Navigator>              navigator;
    drone::Vec3 offset;  ///< Formation offset relative to leader.
};

/// Manages multiple drones flying in formation.
class Swarm {
public:
    /// Build the swarm.  Leader (index 0) gets the original waypoints.
    /// Followers get the same waypoints offset by their formation position.
    static Swarm create(int count, Formation form,
                        const std::vector<nav::Waypoint>& waypoints,
                        const std::vector<obstacle::Obstacle>& obstacles) {
        Swarm s;
        auto offsets = formation_offsets(form, count);
        s.members_.reserve(static_cast<std::size_t>(count));

        for (int i = 0; i < count; ++i) {
            auto idx = static_cast<std::size_t>(i);
            auto m = std::make_unique<SwarmMember>();
            m->offset = offsets[idx];

            drone::Vec3 start = {offsets[idx].x, offsets[idx].y, 0.0};
            m->quad = std::make_unique<drone::Drone>(start);
            m->imu  = std::make_unique<sensor::MockImu>(*m->quad);
            m->gps  = std::make_unique<sensor::MockGps>(*m->quad);
            m->baro = std::make_unique<sensor::MockBarometer>(*m->quad);
            m->fc   = std::make_unique<control::FlightController>(
                          *m->quad, *m->imu, *m->gps, *m->baro);
            if (!obstacles.empty()) m->fc->set_obstacles(obstacles);
            m->navigator = std::make_unique<nav::Navigator>(*m->fc, *m->quad);

            // Offset waypoints for followers
            for (const auto& wp : waypoints) {
                nav::Waypoint owp = wp;
                owp.position.x += offsets[idx].x;
                owp.position.y += offsets[idx].y;
                m->navigator->add_waypoint(owp);
            }

            s.members_.push_back(std::move(m));
        }
        return s;
    }

    /// Start all missions.  Returns false if leader fails to start.
    bool start_all() {
        for (auto& m : members_) {
            if (!m->navigator->start_mission()) return false;
        }
        return true;
    }

    /// Advance the whole swarm by dt.
    void update(double dt) {
        // Update each drone's flight controller and navigator
        for (auto& m : members_) {
            m->fc->update(dt);
            m->navigator->update(dt);
        }

        // Inter-drone collision avoidance (simple repulsion)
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

        // Apply physics
        for (auto& m : members_) {
            m->quad->update(dt);
        }
    }

    /// Set wind for all drones.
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

    /// Check if all missions are complete or aborted.
    [[nodiscard]] bool all_done() const {
        for (const auto& m : members_) {
            auto s = m->navigator->mission_state();
            if (s != nav::MissionState::kComplete && s != nav::MissionState::kAborted)
                return false;
        }
        return true;
    }

private:
    std::vector<std::unique_ptr<SwarmMember>> members_;
};

} // namespace swarm
