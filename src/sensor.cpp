/// @file sensor.cpp
/// @brief Simulated (mock) sensor implementations for testing and simulation.
///
/// Each mock sensor reads the true state from the Drone object and adds
/// configurable Gaussian noise plus realistic error models (bias drift,
/// HDOP variability, pressure drift, hard/soft iron distortion).

#include "sensor.h"
#include "drone_config.h"

#include <algorithm>
#include <chrono>
#include <cmath>

namespace sensor {

// ─── Helper: draw from a normal distribution ────────────────────────────────

static double gaussian(std::mt19937& rng, double stddev) {
    std::normal_distribution<double> dist(0.0, stddev);
    return dist(rng);
}

/// Seed an RNG from the high-resolution clock for non-deterministic runs.
static std::mt19937 make_rng() {
    auto seed = static_cast<unsigned>(
        std::chrono::high_resolution_clock::now().time_since_epoch().count());
    return std::mt19937{seed};
}

// ═══════════════════════════════════════════════════════════════════════════
//  MockImu (with bias drift)
// ═══════════════════════════════════════════════════════════════════════════

MockImu::MockImu(const drone::Drone& drone,
                 double accel_noise,
                 double gyro_noise,
                 unsigned seed,
                 double accel_bias_drift,
                 double gyro_bias_drift)
    : drone_{drone}
    , accel_noise_{accel_noise}
    , gyro_noise_{gyro_noise}
    , accel_bias_drift_{accel_bias_drift}
    , gyro_bias_drift_{gyro_bias_drift}
    , rng_{seed != 0 ? std::mt19937{seed} : make_rng()}
{}

void MockImu::update(double dt) {
    // Random walk on bias: bias += N(0, drift_rate * sqrt(dt))
    double sqrt_dt = std::sqrt(dt);
    accel_bias_.x += gaussian(rng_, accel_bias_drift_ * sqrt_dt);
    accel_bias_.y += gaussian(rng_, accel_bias_drift_ * sqrt_dt);
    accel_bias_.z += gaussian(rng_, accel_bias_drift_ * sqrt_dt);
    gyro_bias_.x  += gaussian(rng_, gyro_bias_drift_ * sqrt_dt);
    gyro_bias_.y  += gaussian(rng_, gyro_bias_drift_ * sqrt_dt);
    gyro_bias_.z  += gaussian(rng_, gyro_bias_drift_ * sqrt_dt);
}

ImuReading MockImu::read() const {
    ImuReading r;

    // Accelerometer: gravity + bias + noise
    r.acceleration.x = accel_bias_.x + gaussian(rng_, accel_noise_);
    r.acceleration.y = accel_bias_.y + gaussian(rng_, accel_noise_);
    r.acceleration.z = config::kGravity + accel_bias_.z + gaussian(rng_, accel_noise_);

    // Gyroscope: true angular velocity + bias + noise
    r.angular_velocity.x = drone_.orientation().x + gyro_bias_.x + gaussian(rng_, gyro_noise_);
    r.angular_velocity.y = drone_.orientation().y + gyro_bias_.y + gaussian(rng_, gyro_noise_);
    r.angular_velocity.z = drone_.orientation().z + gyro_bias_.z + gaussian(rng_, gyro_noise_);

    return r;
}

// ═══════════════════════════════════════════════════════════════════════════
//  MockGps (with HDOP variability)
// ═══════════════════════════════════════════════════════════════════════════

MockGps::MockGps(const drone::Drone& drone, double pos_noise, unsigned seed)
    : drone_{drone}
    , pos_noise_{pos_noise}
    , rng_{seed != 0 ? std::mt19937{seed} : make_rng()}
{}

void MockGps::update(double dt) {
    // Satellite geometry changes slowly over time
    sat_change_timer_ += dt;
    if (sat_change_timer_ > 5.0) {  // Update every ~5 seconds
        sat_change_timer_ = 0.0;

        // Satellite count varies between 6 and 14
        std::uniform_int_distribution<int> sat_dist(6, 14);
        num_sats_ = sat_dist(rng_);

        // HDOP inversely related to satellite count + random variation
        // Good fix (12+ sats): HDOP ~0.8-1.2
        // Degraded (6-8 sats): HDOP ~2.0-4.0
        double base_hdop = 15.0 / static_cast<double>(num_sats_);
        hdop_ = base_hdop + gaussian(rng_, 0.2);
        hdop_ = std::clamp(hdop_, 0.7, 5.0);
    }
}

GpsReading MockGps::read() const {
    GpsReading r;
    // Position noise scaled by HDOP
    double effective_noise = pos_noise_ * hdop_;
    r.position.x = drone_.position().x + gaussian(rng_, effective_noise);
    r.position.y = drone_.position().y + gaussian(rng_, effective_noise);
    r.position.z = drone_.position().z + gaussian(rng_, effective_noise * 1.5);  // Vertical is worse
    r.num_sats   = num_sats_;
    r.hdop       = hdop_;
    return r;
}

// ═══════════════════════════════════════════════════════════════════════════
//  MockBarometer (with pressure drift)
// ═══════════════════════════════════════════════════════════════════════════

MockBarometer::MockBarometer(const drone::Drone& drone, double altitude_noise,
                             unsigned seed)
    : drone_{drone}
    , altitude_noise_{altitude_noise}
    , rng_{seed != 0 ? std::mt19937{seed} : make_rng()}
{}

void MockBarometer::update(double dt) {
    // Slow random walk simulating atmospheric pressure changes.
    // Drift rate: ~0.01 m/sqrt(s) → after 100s, ~0.1m drift.
    pressure_drift_ += gaussian(rng_, 0.01 * std::sqrt(dt));
    // Clamp to prevent runaway drift
    pressure_drift_ = std::clamp(pressure_drift_, -2.0, 2.0);
}

BarometerReading MockBarometer::read() const {
    BarometerReading r;
    r.altitude_m    = drone_.position().z + pressure_drift_ +
                      gaussian(rng_, altitude_noise_);
    // International barometric formula approximation at low altitudes.
    r.pressure_pa   = 101325.0 * std::pow(1.0 - 2.25577e-5 * r.altitude_m, 5.25588);
    r.temperature_c = 15.0 - 0.0065 * r.altitude_m;  // ISA lapse rate.
    return r;
}

// ═══════════════════════════════════════════════════════════════════════════
//  MockMagnetometer
// ═══════════════════════════════════════════════════════════════════════════

MockMagnetometer::MockMagnetometer(const drone::Drone& drone,
                                   double noise_stddev,
                                   unsigned seed,
                                   drone::Vec3 hard_iron,
                                   drone::Vec3 soft_iron_scale)
    : drone_{drone}
    , noise_stddev_{noise_stddev}
    , hard_iron_{hard_iron}
    , soft_iron_scale_{soft_iron_scale}
    , rng_{seed != 0 ? std::mt19937{seed} : make_rng()}
{}

MagReading MockMagnetometer::read() const {
    // Earth's field in NED: (North, East=0, Down)
    // Rotate into body frame using drone's yaw (simplified: only yaw rotation)
    double yaw = drone_.orientation().z;
    double cy = std::cos(yaw), sy = std::sin(yaw);

    // Body-frame magnetic field (rotated from world NED)
    drone::Vec3 body_field;
    body_field.x = kFieldNorth_uT * cy;            // forward
    body_field.y = kFieldNorth_uT * (-sy);          // right
    body_field.z = kFieldDown_uT;                   // down (unchanged by yaw)

    // Apply soft iron distortion (scale per axis)
    body_field.x *= soft_iron_scale_.x;
    body_field.y *= soft_iron_scale_.y;
    body_field.z *= soft_iron_scale_.z;

    // Apply hard iron offset (constant bias from nearby ferromagnetic material)
    body_field.x += hard_iron_.x;
    body_field.y += hard_iron_.y;
    body_field.z += hard_iron_.z;

    // Add noise
    body_field.x += gaussian(rng_, noise_stddev_);
    body_field.y += gaussian(rng_, noise_stddev_);
    body_field.z += gaussian(rng_, noise_stddev_);

    MagReading r;
    r.field = body_field;
    // Compute heading from horizontal components (atan2 of east/north in body frame)
    r.heading_rad = std::atan2(-body_field.y, body_field.x);
    return r;
}

// ═══════════════════════════════════════════════════════════════════════════
//  MockRangefinder
// ═══════════════════════════════════════════════════════════════════════════

MockRangefinder::MockRangefinder(const drone::Drone& drone,
                                 double noise,
                                 double max_range,
                                 double min_range,
                                 unsigned seed)
    : drone_{drone}
    , noise_{noise}
    , max_range_{max_range}
    , min_range_{min_range}
    , rng_{seed != 0 ? std::mt19937{seed} : make_rng()}
{}

RangefinderReading MockRangefinder::read() const {
    // Distance is altitude / cos(tilt) — the rangefinder beam is body-fixed
    double roll  = drone_.orientation().x;
    double pitch = drone_.orientation().y;
    double cos_tilt = std::cos(roll) * std::cos(pitch);

    RangefinderReading r;
    if (cos_tilt < 0.3) {
        // Too tilted — beam doesn't hit ground reliably
        r.distance_m = -1.0;
        r.valid = false;
        return r;
    }

    double true_distance = drone_.position().z / cos_tilt;

    if (true_distance < min_range_ || true_distance > max_range_) {
        r.distance_m = -1.0;
        r.valid = false;
        return r;
    }

    // Noise scales slightly with distance (typical for ToF sensors)
    double eff_noise = noise_ * (1.0 + 0.01 * true_distance);
    r.distance_m = true_distance + gaussian(rng_, eff_noise);
    r.distance_m = std::max(r.distance_m, 0.0);
    r.valid = true;
    return r;
}

} // namespace sensor
