#pragma once
/// @file drone.h
/// @brief Core Drone class representing a single autonomous vehicle.
///
/// The Drone class owns the kinematic state (position, velocity, orientation)
/// and battery model.  Higher-level modules such as the FlightController and
/// Navigator operate *on* a Drone instance rather than inheriting from it,
/// keeping the design composable and easy to test.

#include "battery_model.h"
#include "physics_model.h"
#include "vec3.h"

#include <cstdint>
#include <memory>
#include <string>

namespace drone {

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

    // ── Physics mode ────────────────────────────────────────────────────
    /// Enable 6-DOF rigid body physics (replaces kinematic integration).
    void enable_physics(const physics::VehicleParams& params = {});

    /// Whether physics mode is active.
    [[nodiscard]] bool physics_enabled() const { return physics_ != nullptr; }

    /// Access the physics model (only valid if physics_enabled()).
    [[nodiscard]] const physics::PhysicsModel* physics_model() const { return physics_.get(); }

    /// Set ground elevation at current position (from terrain heightmap).
    void set_ground_elevation(double z) { ground_elevation_ = z; }
    [[nodiscard]] double ground_elevation() const { return ground_elevation_; }

private:
    Vec3       position_;
    Vec3       velocity_;
    Vec3       orientation_;     ///< roll, pitch, yaw in radians.
    Vec3       wind_velocity_;  ///< Current wind effect (set externally).
    battery::BatteryModel battery_model_;  ///< Realistic non-linear battery.
    DroneState state_;
    double     ground_elevation_ = 0.0;  ///< Terrain height at current XY.
    std::unique_ptr<physics::PhysicsModel> physics_;
    physics::RigidBodyState phys_state_;   ///< 6-DOF state (used when physics_ != null).
};

} // namespace drone
