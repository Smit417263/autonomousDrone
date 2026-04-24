#pragma once
/// @file failure_injection.h
/// @brief Systematic hardware failure injection for drone simulation.
///
/// Lets users schedule realistic failures (motor loss, GPS dropout, sensor
/// drift, battery cell failure, wind gusts, comms loss) during a mission.

#include "drone.h"
#include "sensor.h"

#include <cmath>
#include <cstdint>
#include <string>
#include <vector>

namespace failure {

enum class FailureType : int {
    kMotorFailure = 0,
    kGpsDropout,
    kGpsDrift,
    kBarometerBias,
    kImuDrift,
    kBatteryFailure,
    kWindGust,
    kCommsLoss,
};

inline constexpr int kFailureTypeCount = 8;

inline const char* type_name(FailureType t) {
    switch (t) {
        case FailureType::kMotorFailure:   return "Motor Failure";
        case FailureType::kGpsDropout:     return "GPS Dropout";
        case FailureType::kGpsDrift:       return "GPS Drift";
        case FailureType::kBarometerBias:  return "Barometer Bias";
        case FailureType::kImuDrift:       return "IMU Drift";
        case FailureType::kBatteryFailure: return "Battery Failure";
        case FailureType::kWindGust:       return "Wind Gust";
        case FailureType::kCommsLoss:      return "Comms Loss";
    }
    return "Unknown";
}

struct FailureEvent {
    FailureType type         = FailureType::kMotorFailure;
    double trigger_time      = -1.0;   ///< Sim seconds to activate (-1 = manual).
    double duration          = -1.0;   ///< Seconds active (-1 = permanent).
    double severity          = 0.5;    ///< 0–1 (meaning depends on type).
    int    motor_index       = 0;      ///< For motor failure: which motor 0-3.
    bool   active            = false;
    bool   triggered         = false;  ///< Activated at least once.
    bool   battery_applied   = false;  ///< Battery penalty already applied.
    double elapsed           = 0.0;
    drone::Vec3 frozen_gps   = {};     ///< GPS pos captured at dropout start.
};

class FailureManager {
public:
    void add_failure(FailureEvent ev) { events_.push_back(ev); }
    void clear_all() { events_.clear(); }

    void remove(std::size_t i) {
        if (i < events_.size())
            events_.erase(events_.begin() + static_cast<std::ptrdiff_t>(i));
    }

    void trigger_manual(std::size_t i) {
        if (i < events_.size() && !events_[i].active) {
            events_[i].active = true;
            events_[i].triggered = true;
            events_[i].elapsed = 0.0;
        }
    }

    void update(double sim_time, double dt) {
        for (auto& ev : events_) {
            if (!ev.triggered && ev.trigger_time >= 0.0 && sim_time >= ev.trigger_time) {
                ev.active = true;
                ev.triggered = true;
                ev.elapsed = 0.0;
            }
            if (ev.active) {
                ev.elapsed += dt;
                if (ev.duration > 0.0 && ev.elapsed >= ev.duration)
                    ev.active = false;
            }
        }
    }

    // ── Sensor effects ──────────────────────────────────────────────────

    void apply_to_gps(sensor::GpsReading& r, const drone::Vec3& true_pos) {
        for (auto& ev : events_) {
            if (!ev.active) continue;
            if (ev.type == FailureType::kGpsDropout) {
                if (ev.elapsed < 0.02) ev.frozen_gps = true_pos;
                r.position = ev.frozen_gps;
                r.num_sats = 0;
            } else if (ev.type == FailureType::kGpsDrift) {
                double drift = ev.severity * ev.elapsed * 0.5;
                r.position.x += drift * 0.7;
                r.position.y += drift * 0.7;
                r.num_sats = 4;
            }
        }
    }

    void apply_to_barometer(sensor::BarometerReading& r) {
        for (const auto& ev : events_) {
            if (!ev.active || ev.type != FailureType::kBarometerBias) continue;
            double bias = ev.severity * ev.elapsed * 0.2;
            r.altitude_m += bias;
            r.pressure_pa -= bias * 12.0;
        }
    }

    void apply_to_imu(sensor::ImuReading& r) {
        for (const auto& ev : events_) {
            if (!ev.active || ev.type != FailureType::kImuDrift) continue;
            double bias = ev.severity * ev.elapsed * 0.01;
            r.angular_velocity.x += bias;
            r.angular_velocity.z += bias * 0.5;
        }
    }

    // ── Drone-level effects ─────────────────────────────────────────────

    /// Lateral drift from motor imbalance (add to velocity each tick).
    [[nodiscard]] drone::Vec3 get_motor_drift() const {
        drone::Vec3 drift = {};
        for (const auto& ev : events_) {
            if (!ev.active || ev.type != FailureType::kMotorFailure) continue;
            double force = ev.severity * 3.0;
            switch (ev.motor_index) {
                case 0: drift.x += force; drift.y += force; break;
                case 1: drift.x -= force; drift.y += force; break;
                case 2: drift.x -= force; drift.y -= force; break;
                case 3: drift.x += force; drift.y -= force; break;
                default: break;
            }
        }
        return drift;
    }

    [[nodiscard]] drone::Vec3 get_wind_gust() const {
        drone::Vec3 gust = {};
        for (const auto& ev : events_) {
            if (!ev.active || ev.type != FailureType::kWindGust) continue;
            double angle = ev.elapsed * 0.3;
            double mag = ev.severity * 15.0;
            gust.x += mag * std::cos(angle);
            gust.y += mag * std::sin(angle);
            gust.z += mag * 0.2 * std::sin(angle * 2.0);
        }
        return gust;
    }

    void apply_battery_failure(drone::Drone& quad) {
        for (auto& ev : events_) {
            if (!ev.active || ev.type != FailureType::kBatteryFailure) continue;
            if (!ev.battery_applied) {
                quad.adjust_battery(-ev.severity * 30.0);
                ev.battery_applied = true;
            }
        }
    }

    [[nodiscard]] bool is_comms_lost() const {
        for (const auto& ev : events_)
            if (ev.active && ev.type == FailureType::kCommsLoss) return true;
        return false;
    }

    [[nodiscard]] bool has_any_active() const {
        for (const auto& ev : events_)
            if (ev.active) return true;
        return false;
    }

    [[nodiscard]] const std::vector<FailureEvent>& events() const { return events_; }
    [[nodiscard]] std::vector<FailureEvent>& events() { return events_; }

private:
    std::vector<FailureEvent> events_;
};

} // namespace failure
