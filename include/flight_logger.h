#pragma once
/// @file flight_logger.h
/// @brief In-memory flight telemetry logger with CSV export.

#include "drone.h"

#include <cmath>
#include <cstddef>
#include <fstream>
#include <mutex>
#include <string>
#include <vector>

/// Thread-safe flight data logger.  The simulation thread calls log() and the
/// UI thread calls export_csv() / clear().
class FlightLogger {
public:
    struct LogEntry {
        double      sim_time      = 0.0;
        drone::Vec3 position      = {};
        drone::Vec3 velocity      = {};
        double      battery_pct   = 0.0;
        std::string drone_state;
        std::string mission_state;
        std::size_t waypoint_idx  = 0;
    };

    /// Append one telemetry sample (called from the sim thread).
    void log(double sim_time,
             const drone::Vec3& pos,
             const drone::Vec3& vel,
             double battery_pct,
             const std::string& drone_state,
             const std::string& mission_state,
             std::size_t current_wp)
    {
        std::lock_guard<std::mutex> lk(mtx_);
        entries_.push_back(LogEntry{
            sim_time, pos, vel, battery_pct,
            drone_state, mission_state, current_wp
        });
    }

    /// Write all logged entries to a CSV file.  Returns true on success.
    bool export_csv(const std::string& filepath) const
    {
        std::lock_guard<std::mutex> lk(mtx_);

        std::ofstream ofs(filepath);
        if (!ofs.is_open()) return false;

        ofs << "time,pos_x,pos_y,pos_z,vel_x,vel_y,vel_z,speed,"
               "battery_pct,drone_state,mission_state,waypoint_idx\n";

        for (const auto& e : entries_) {
            const double spd = std::sqrt(e.velocity.x * e.velocity.x +
                                         e.velocity.y * e.velocity.y +
                                         e.velocity.z * e.velocity.z);
            ofs << e.sim_time       << ','
                << e.position.x     << ','
                << e.position.y     << ','
                << e.position.z     << ','
                << e.velocity.x     << ','
                << e.velocity.y     << ','
                << e.velocity.z     << ','
                << spd              << ','
                << e.battery_pct    << ','
                << e.drone_state    << ','
                << e.mission_state  << ','
                << e.waypoint_idx   << '\n';
        }

        return ofs.good();
    }

    /// Discard all logged entries.
    void clear()
    {
        std::lock_guard<std::mutex> lk(mtx_);
        entries_.clear();
    }

    /// Number of entries currently stored.
    [[nodiscard]] std::size_t size() const
    {
        std::lock_guard<std::mutex> lk(mtx_);
        return entries_.size();
    }

private:
    mutable std::mutex       mtx_;
    std::vector<LogEntry>    entries_;
};
