/// @file sensor.cpp
/// @brief Simulated (mock) sensor implementations for testing and simulation.
///
/// Each mock sensor reads the true state from the Drone object and adds
/// configurable Gaussian noise.  This lets you develop and tune controllers
/// without requiring real hardware.

#include "sensor.h"
#include "drone_config.h"

#include <chrono>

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
//  MockImu
// ═══════════════════════════════════════════════════════════════════════════

MockImu::MockImu(const drone::Drone& drone,
                 double accel_noise,
                 double gyro_noise,
                 unsigned seed)
    : drone_{drone}
    , accel_noise_{accel_noise}
    , gyro_noise_{gyro_noise}
    , rng_{seed != 0 ? std::mt19937{seed} : make_rng()}
{}

ImuReading MockImu::read() const {
    // In a real system the IMU measures body-frame acceleration (including
    // gravity) and angular rates.  Here we approximate by using the drone's
    // velocity change as a proxy and orientation rate for the gyroscope.
    ImuReading r;

    // Accelerometer – add gravity on Z and noise on all axes.
    r.acceleration.x = gaussian(rng_, accel_noise_);
    r.acceleration.y = gaussian(rng_, accel_noise_);
    r.acceleration.z = config::kGravity + gaussian(rng_, accel_noise_);

    // Gyroscope – the drone's current angular velocity plus noise.
    // (In this simple model we derive it from orientation; a real IMU would
    //  report body-frame rates directly.)
    r.angular_velocity.x = drone_.orientation().x + gaussian(rng_, gyro_noise_);
    r.angular_velocity.y = drone_.orientation().y + gaussian(rng_, gyro_noise_);
    r.angular_velocity.z = drone_.orientation().z + gaussian(rng_, gyro_noise_);

    return r;
}

// ═══════════════════════════════════════════════════════════════════════════
//  MockGps
// ═══════════════════════════════════════════════════════════════════════════

MockGps::MockGps(const drone::Drone& drone, double pos_noise, unsigned seed)
    : drone_{drone}
    , pos_noise_{pos_noise}
    , rng_{seed != 0 ? std::mt19937{seed} : make_rng()}
{}

GpsReading MockGps::read() const {
    GpsReading r;
    r.position.x = drone_.position().x + gaussian(rng_, pos_noise_);
    r.position.y = drone_.position().y + gaussian(rng_, pos_noise_);
    r.position.z = drone_.position().z + gaussian(rng_, pos_noise_);
    r.num_sats   = 12;  // Simulated "good fix".
    return r;
}

// ═══════════════════════════════════════════════════════════════════════════
//  MockBarometer
// ═══════════════════════════════════════════════════════════════════════════

MockBarometer::MockBarometer(const drone::Drone& drone, double altitude_noise,
                             unsigned seed)
    : drone_{drone}
    , altitude_noise_{altitude_noise}
    , rng_{seed != 0 ? std::mt19937{seed} : make_rng()}
{}

BarometerReading MockBarometer::read() const {
    BarometerReading r;
    r.altitude_m    = drone_.position().z + gaussian(rng_, altitude_noise_);
    // International barometric formula approximation at low altitudes.
    r.pressure_pa   = 101325.0 * std::pow(1.0 - 2.25577e-5 * r.altitude_m, 5.25588);
    r.temperature_c = 15.0 - 0.0065 * r.altitude_m;  // ISA lapse rate.
    return r;
}

} // namespace sensor
