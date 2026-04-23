#pragma once
/// @file wind.h
/// @brief Wind and weather simulation for the drone simulation.
///
/// Provides steady wind, random gusts, and Gaussian turbulence.
/// Uses a deterministic RNG (MT19937) for reproducible results.

#include "drone.h"

#include <cmath>
#include <random>

namespace wind {

class Wind {
public:
    /// @param direction  Steady wind direction (will be normalised internally).
    /// @param speed      Steady wind speed (m/s).
    /// @param gust_max   Maximum gust speed (m/s).
    /// @param gust_interval  Average seconds between gusts.
    /// @param turbulence Std-dev of Gaussian turbulence noise (m/s).
    /// @param seed       RNG seed for reproducibility.
    Wind(drone::Vec3 direction, double speed, double gust_max,
         double gust_interval, double turbulence, unsigned seed = 42u)
        : dir_{direction.normalised()}
        , speed_{speed}
        , gust_max_{gust_max}
        , gust_interval_{gust_interval}
        , turbulence_{turbulence}
        , rng_{seed}
        , normal_{0.0, 1.0}
        , uniform_{0.0, 1.0}
    {}

    /// Sample the current wind velocity for this tick.  Call once per tick.
    drone::Vec3 sample(double dt) {
        drone::Vec3 result = dir_ * speed_;

        // ── Gusts ──────────────────────────────────────────────────────
        gust_timer_ -= dt;
        if (gust_timer_ <= 0.0) {
            // Start a new gust
            gust_strength_ = uniform_(rng_) * gust_max_;
            gust_remaining_ = 0.5 + uniform_(rng_) * 1.5;  // 0.5-2s duration
            // Next gust after random interval
            gust_timer_ = gust_interval_ * (0.5 + uniform_(rng_));
        }
        if (gust_remaining_ > 0.0) {
            // Gust fades linearly
            double fade = gust_remaining_ / 2.0;
            if (fade > 1.0) fade = 1.0;
            result += dir_ * (gust_strength_ * fade);
            gust_remaining_ -= dt;
        }

        // ── Turbulence (Gaussian noise in all axes) ────────────────────
        if (turbulence_ > 0.0) {
            result.x += normal_(rng_) * turbulence_;
            result.y += normal_(rng_) * turbulence_;
            result.z += normal_(rng_) * turbulence_ * 0.3;  // Less vertical
        }

        current_ = result;
        return result;
    }

    /// Last sampled wind vector (for telemetry display).
    [[nodiscard]] const drone::Vec3& current() const { return current_; }

    /// Steady wind speed setting.
    [[nodiscard]] double speed() const { return speed_; }

private:
    drone::Vec3 dir_;
    double speed_;
    double gust_max_;
    double gust_interval_;
    double turbulence_;

    std::mt19937 rng_;
    std::normal_distribution<double> normal_;
    std::uniform_real_distribution<double> uniform_;

    double gust_timer_     = 0.0;
    double gust_strength_  = 0.0;
    double gust_remaining_ = 0.0;

    drone::Vec3 current_ = {};
};

} // namespace wind
