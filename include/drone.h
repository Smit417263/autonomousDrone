#pragma once
/// @file drone.h
/// @brief Core Drone class representing a single autonomous vehicle.
///
/// The Drone class owns the kinematic state (position, velocity, orientation)
/// and battery model.  Higher-level modules such as the FlightController and
/// Navigator operate *on* a Drone instance rather than inheriting from it,
/// keeping the design composable and easy to test.

#include "battery_model.h"

#include <cstdint>
#include <string>

namespace drone {

// ─── Lightweight 3-D vector ─────────────────────────────────────────────────
/// A minimal 3-component vector used for positions, velocities, and angular
/// quantities.  For a production codebase you would likely pull in Eigen or
/// a similar linear-algebra library.
struct Vec3 {
    double x = 0.0;
    double y = 0.0;
    double z = 0.0;

    Vec3 operator+(const Vec3& rhs) const;
    Vec3 operator-(const Vec3& rhs) const;
    Vec3 operator*(double scalar) const;
    Vec3& operator+=(const Vec3& rhs);
    Vec3& operator-=(const Vec3& rhs);

    /// Euclidean magnitude.
    [[nodiscard]] double magnitude() const;

    /// Return a unit vector in the same direction (zero-safe).
    [[nodiscard]] Vec3 normalised() const;
};

// ─── Drone state enumeration ────────────────────────────────────────────────
enum class DroneState : uint8_t {
    kDisarmed,     ///< Motors off, safe to handle.
    kArmed,        ///< Motors idle, ready for flight commands.
    kTakingOff,    ///< Ascending to target altitude.
    kHovering,     ///< Holding position in the air.
    kNavigating,   ///< Following a waypoint path.
    kLanding,      ///< Descending to ground.
    kEmergency     ///< Failsafe – immediate landing or motor cut.
};

/// Convert a DroneState to a human-readable string.
[[nodiscard]] std::string to_string(DroneState state);

// ─── Drone class ────────────────────────────────────────────────────────────
class Drone {
public:
    /// Construct a drone at a given starting position.
    explicit Drone(Vec3 start_position = {0, 0, 0});

    // ── Accessors ───────────────────────────────────────────────────────
    [[nodiscard]] const Vec3& position()    const { return position_; }
    [[nodiscard]] const Vec3& velocity()    const { return velocity_; }
    [[nodiscard]] const Vec3& orientation()    const { return orientation_; }
    [[nodiscard]] const Vec3& wind_velocity() const { return wind_velocity_; }
    [[nodiscard]] double      battery_pct()   const { return battery_model_.soc(); }
    [[nodiscard]] DroneState  state()         const { return state_; }

    /// Access the full battery model (voltage, temperature, current, etc.).
    [[nodiscard]] const battery::BatteryModel& battery_model() const { return battery_model_; }

    // ── Mutators (used by FlightController) ─────────────────────────────
    void set_velocity(const Vec3& v);
    void set_orientation(const Vec3& o);
    void set_state(DroneState s);
    void set_wind(const Vec3& w);


    /// Deplete or charge the battery by a delta percentage.
    void adjust_battery(double delta_pct);

    /// Advance the kinematic state by @p dt seconds using the current
    /// velocity.  Also drains the battery proportionally.
    void update(double dt);

    /// Arm the drone (transition from Disarmed → Armed).  Returns false if
    /// preconditions are not met (e.g. low battery).
    [[nodiscard]] bool arm();

    /// Disarm the drone (only allowed when landed).
    void disarm();

private:
    Vec3       position_;
    Vec3       velocity_;
    Vec3       orientation_;     ///< roll, pitch, yaw in radians.
    Vec3       wind_velocity_;  ///< Current wind effect (set externally).
    battery::BatteryModel battery_model_;  ///< Realistic non-linear battery.
    DroneState state_;
};

} // namespace drone
