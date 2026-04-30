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

/// GPS fix: ENU position with dilution of precision.
struct GpsReading {
    drone::Vec3 position;   ///< East-North-Up (m) relative to home.
    int         num_sats = 12;  ///< Number of satellites in view.
    double      hdop = 1.0;     ///< Horizontal dilution of precision (1.0 = ideal).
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

// ─── Magnetometer ──────────────────────────────────────────────────────────

/// Magnetometer reading: 3-axis magnetic field in body frame.
struct MagReading {
    drone::Vec3 field;     ///< Magnetic field vector (microtesla, body frame).
    double heading_rad;    ///< Computed heading (yaw) in radians.
};

/// Abstract magnetometer interface.
class Magnetometer {
public:
    virtual ~Magnetometer() = default;
    [[nodiscard]] virtual MagReading read() const = 0;
};

// ─── Rangefinder ───────────────────────────────────────────────────────────

struct RangefinderReading {
    double distance_m;     ///< Measured distance (m), -1 if out of range.
    bool   valid;          ///< Whether the reading is within sensor range.
};

/// Abstract rangefinder interface (downward-facing lidar/sonar).
class Rangefinder {
public:
    virtual ~Rangefinder() = default;
    [[nodiscard]] virtual RangefinderReading read() const = 0;
};

// ═══════════════════════════════════════════════════════════════════════════
//  Mock / simulated implementations
// ═══════════════════════════════════════════════════════════════════════════

/// A simulated IMU that reads the drone's true state and adds Gaussian noise
/// plus realistic bias drift (random walk).
class MockImu final : public Imu {
public:
    /// @param drone       Reference to the drone whose state we observe.
    /// @param accel_noise Standard deviation of acceleration noise (m/s²).
    /// @param gyro_noise  Standard deviation of gyroscope noise (rad/s).
    /// @param accel_bias_drift Rate of accelerometer bias random walk (m/s²/sqrt(s)).
    /// @param gyro_bias_drift  Rate of gyroscope bias random walk (rad/s/sqrt(s)).
    explicit MockImu(const drone::Drone& drone,
                     double accel_noise = 0.1,
                     double gyro_noise  = 0.01,
                     unsigned seed = 0,
                     double accel_bias_drift = 0.001,
                     double gyro_bias_drift  = 0.0002);

    [[nodiscard]] ImuReading read() const override;

    /// Step the bias drift model forward by dt seconds.
    void update(double dt);

private:
    const drone::Drone& drone_;
    double accel_noise_;
    double gyro_noise_;
    double accel_bias_drift_;
    double gyro_bias_drift_;
    mutable std::mt19937 rng_;

    // Bias state (drifts over time via random walk)
    mutable drone::Vec3 accel_bias_;
    mutable drone::Vec3 gyro_bias_;
};

/// A simulated GPS receiver with variable satellite count and HDOP.
class MockGps final : public Gps {
public:
    /// @param drone      Reference drone.
    /// @param pos_noise  Base std-dev of position noise per axis (m) at HDOP=1.
    explicit MockGps(const drone::Drone& drone, double pos_noise = 0.5,
                     unsigned seed = 0);

    [[nodiscard]] GpsReading read() const override;

    /// Step the satellite geometry simulation forward.
    void update(double dt);

private:
    const drone::Drone& drone_;
    double pos_noise_;
    mutable std::mt19937 rng_;
    mutable double hdop_ = 1.0;           ///< Current HDOP (varies over time).
    mutable int    num_sats_ = 12;        ///< Current satellite count.
    mutable double sat_change_timer_ = 0; ///< Timer for satellite geometry changes.
};

/// A simulated barometric altimeter with slow pressure drift.
class MockBarometer final : public Barometer {
public:
    /// @param drone          Reference drone.
    /// @param altitude_noise Std-dev of altitude noise (m).
    explicit MockBarometer(const drone::Drone& drone,
                           double altitude_noise = 0.3,
                           unsigned seed = 0);

    [[nodiscard]] BarometerReading read() const override;

    /// Step the drift model forward by dt seconds.
    void update(double dt);

private:
    const drone::Drone& drone_;
    double altitude_noise_;
    mutable std::mt19937 rng_;
    mutable double pressure_drift_ = 0.0;  ///< Slow random walk drift (m equivalent).
};

/// A simulated magnetometer with hard/soft iron distortion.
class MockMagnetometer final : public Magnetometer {
public:
    /// @param drone          Reference drone.
    /// @param noise_stddev   Noise std-dev in microtesla.
    /// @param hard_iron      Hard iron offset (constant bias in uT, body frame).
    /// @param soft_iron_scale Soft iron scale factor per axis (1.0 = no distortion).
    explicit MockMagnetometer(const drone::Drone& drone,
                              double noise_stddev = 0.5,
                              unsigned seed = 0,
                              drone::Vec3 hard_iron = {2.0, -1.0, 0.5},
                              drone::Vec3 soft_iron_scale = {1.0, 1.05, 0.95});

    [[nodiscard]] MagReading read() const override;

private:
    const drone::Drone& drone_;
    double noise_stddev_;
    drone::Vec3 hard_iron_;
    drone::Vec3 soft_iron_scale_;
    mutable std::mt19937 rng_;

    // Earth's magnetic field in NED frame (approximate mid-latitudes)
    static constexpr double kFieldNorth_uT = 20.0;
    static constexpr double kFieldDown_uT  = 40.0;
};

/// A simulated downward-facing rangefinder (lidar or sonar).
class MockRangefinder final : public Rangefinder {
public:
    /// @param drone       Reference drone.
    /// @param noise       Measurement noise std-dev (m).
    /// @param max_range   Maximum measurable range (m).
    /// @param min_range   Minimum measurable range (m).
    explicit MockRangefinder(const drone::Drone& drone,
                             double noise = 0.02,
                             double max_range = 40.0,
                             double min_range = 0.1,
                             unsigned seed = 0);

    [[nodiscard]] RangefinderReading read() const override;

private:
    const drone::Drone& drone_;
    double noise_;
    double max_range_;
    double min_range_;
    mutable std::mt19937 rng_;
};

} // namespace sensor
