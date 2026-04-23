#pragma once
/// @file drone_config.h
/// @brief Centralised, compile-time configurable parameters for the drone
///        system. Adjust these values to match your airframe, sensors, and
///        mission requirements.

namespace config {

// ─── Physical Properties ────────────────────────────────────────────────────

/// Dry mass of the drone in kilograms (no payload).
inline constexpr double kDroneMassKg = 1.5;

/// Maximum take-off weight the frame/motors can support (kg).
inline constexpr double kMaxTakeoffWeightKg = 2.5;

/// Maximum thrust the motors can collectively produce (Newtons).
inline constexpr double kMaxThrustN = 30.0;

// ─── Battery ────────────────────────────────────────────────────────────────

/// Fully-charged battery capacity in milliamp-hours.
inline constexpr double kBatteryCapacityMah = 5000.0;

/// Nominal voltage of a fully-charged LiPo pack.
inline constexpr double kBatteryFullVoltage = 16.8;

/// Voltage at which the battery is considered empty (land immediately).
inline constexpr double kBatteryEmptyVoltage = 13.2;

/// Battery percentage below which a return-to-home is triggered.
inline constexpr double kLowBatteryThresholdPct = 20.0;

/// Battery percentage below which an emergency landing is initiated.
inline constexpr double kCriticalBatteryThresholdPct = 10.0;

// ─── Flight Envelope ────────────────────────────────────────────────────────

/// Default cruising altitude in metres above ground level (AGL).
inline constexpr double kDefaultAltitudeM = 10.0;

/// Hard ceiling – the drone will not climb above this (metres AGL).
inline constexpr double kMaxAltitudeM = 120.0;

/// Maximum horizontal speed in metres per second.
inline constexpr double kMaxHorizontalSpeedMs = 15.0;

/// Maximum vertical (climb) speed in metres per second.
inline constexpr double kMaxVerticalSpeedMs = 5.0;

/// Maximum descent speed in metres per second.
inline constexpr double kMaxDescentSpeedMs = 3.0;

// ─── PID Gains – Altitude Hold ──────────────────────────────────────────────

inline constexpr double kAltitudeKp = 2.5;
inline constexpr double kAltitudeKi = 0.6;
inline constexpr double kAltitudeKd = 0.0;  // barometer noise is unfiltered; derivative saturates altitude output every tick

// ─── PID Gains – Position Hold (Horizontal) ────────────────────────────────

inline constexpr double kPositionKp = 2.0;
inline constexpr double kPositionKi = 0.4;
inline constexpr double kPositionKd = 0.0;  // GPS noise is unfiltered; derivative amplifies it to max velocity every tick

// ─── PID Gains – Yaw Control ───────────────────────────────────────────────

inline constexpr double kYawKp = 1.0;
inline constexpr double kYawKi = 0.1;
inline constexpr double kYawKd = 0.3;

// ─── Navigation ─────────────────────────────────────────────────────────────

/// Distance (metres) at which a waypoint is considered "reached".
inline constexpr double kWaypointReachedRadiusM = 2.0;

/// Maximum number of waypoints in a single mission.
inline constexpr int kMaxWaypoints = 100;

/// Default loiter time at each waypoint (seconds).  0 = fly through.
inline constexpr double kDefaultLoiterTimeSec = 0.0;

/// Deceleration gain – controls how aggressively the drone slows on approach
/// to a waypoint.  max_approach_speed = min(kMaxHorizontalSpeedMs, distance * kDecelerationGain).
inline constexpr double kDecelerationGain = 1.8;

// ─── Sensor Configuration ───────────────────────────────────────────────────

/// IMU sampling rate (Hz).
inline constexpr double kImuRateHz = 200.0;

/// GPS update rate (Hz).
inline constexpr double kGpsRateHz = 10.0;

/// Barometer update rate (Hz).
inline constexpr double kBarometerRateHz = 50.0;

// ─── Wind & Weather ─────────────────────────────────────────────────────────

/// Master switch: when false, no wind forces are applied.
inline constexpr bool   kWindEnabled          = true;

/// Steady wind direction (X = east, Y = north).
inline constexpr double kWindDirectionX       = 1.0;
inline constexpr double kWindDirectionY       = 0.3;

/// Steady wind speed in metres per second.
inline constexpr double kWindSpeedMs          = 2.0;

/// Maximum gust speed in metres per second.
inline constexpr double kGustMaxSpeedMs       = 5.0;

/// Average interval between gusts in seconds.
inline constexpr double kGustIntervalSec      = 8.0;

/// Turbulence intensity (standard deviation of Gaussian noise, m/s).
inline constexpr double kTurbulenceIntensity  = 0.3;

// ─── Simulation ─────────────────────────────────────────────────────────────

/// Fixed time-step for the simulation loop (seconds).
inline constexpr double kSimTimeStepSec = 0.01;

/// Gravitational acceleration (m/s²).
inline constexpr double kGravity = 9.81;

} // namespace config
