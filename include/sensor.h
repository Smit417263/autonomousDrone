#pragma once
/// @file sensor.h
/// @brief Abstract sensor interfaces and simulated (mock) implementations.
///
/// Each sensor is modelled as a pure-virtual interface so that real hardware
/// drivers can be swapped in later without touching the control stack.  The
/// accompanying mock classes inject configurable Gaussian noise so that
/// controllers can be tested under realistic conditions.

#include "drone.h"
#include <random>

namespace sensor {

// ─── IMU (Inertial Measurement Unit) ────────────────────────────────────────

/// Raw IMU reading: linear acceleration and angular velocity.
struct ImuReading {
    drone::Vec3 acceleration;       ///< m/s² in body frame.
    drone::Vec3 angular_velocity;   ///< rad/s in body frame.
};

/// Abstract IMU interface.
class Imu {
public:
    virtual ~Imu() = default;
    [[nodiscard]] virtual ImuReading read() const = 0;
};

// ─── GPS ────────────────────────────────────────────────────────────────────

/// GPS fix: latitude/longitude/altitude simplified to an ENU position.
struct GpsReading {
    drone::Vec3 position;   ///< East-North-Up (m) relative to home.
    int         num_sats;   ///< Number of satellites in view.
};

/// Abstract GPS interface.
class Gps {
public:
    virtual ~Gps() = default;
    [[nodiscard]] virtual GpsReading read() const = 0;
};

// ─── Barometer ──────────────────────────────────────────────────────────────

struct BarometerReading {
    double altitude_m;     ///< Altitude above sea level (m).
    double pressure_pa;    ///< Atmospheric pressure (Pa).
    double temperature_c;  ///< Temperature (°C).
};

/// Abstract barometer interface.
class Barometer {
public:
    virtual ~Barometer() = default;
    [[nodiscard]] virtual BarometerReading read() const = 0;
};

// ═══════════════════════════════════════════════════════════════════════════
//  Mock / simulated implementations
// ═══════════════════════════════════════════════════════════════════════════

/// A simulated IMU that reads the drone's true state and adds Gaussian noise.
class MockImu final : public Imu {
public:
    /// @param drone       Reference to the drone whose state we observe.
    /// @param accel_noise Standard deviation of acceleration noise (m/s²).
    /// @param gyro_noise  Standard deviation of gyroscope noise (rad/s).
    explicit MockImu(const drone::Drone& drone,
                     double accel_noise = 0.1,
                     double gyro_noise  = 0.01,
                     unsigned seed = 0);

    [[nodiscard]] ImuReading read() const override;

private:
    const drone::Drone& drone_;
    double accel_noise_;
    double gyro_noise_;
    mutable std::mt19937 rng_;
};

/// A simulated GPS receiver.
class MockGps final : public Gps {
public:
    /// @param drone      Reference drone.
    /// @param pos_noise  Std-dev of position noise per axis (m).
    explicit MockGps(const drone::Drone& drone, double pos_noise = 0.5,
                     unsigned seed = 0);

    [[nodiscard]] GpsReading read() const override;

private:
    const drone::Drone& drone_;
    double pos_noise_;
    mutable std::mt19937 rng_;
};

/// A simulated barometric altimeter.
class MockBarometer final : public Barometer {
public:
    /// @param drone          Reference drone.
    /// @param altitude_noise Std-dev of altitude noise (m).
    explicit MockBarometer(const drone::Drone& drone,
                           double altitude_noise = 0.3,
                           unsigned seed = 0);

    [[nodiscard]] BarometerReading read() const override;

private:
    const drone::Drone& drone_;
    double altitude_noise_;
    mutable std::mt19937 rng_;
};

} // namespace sensor
