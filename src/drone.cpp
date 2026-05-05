/// @file drone.cpp
/// @brief Implementation of the Drone class and its supporting types.

#include "drone.h"
#include "drone_config.h"

#include <cmath>
#include <stdexcept>

namespace drone {

// ═══════════════════════════════════════════════════════════════════════════
//  Vec3 helpers
// ═══════════════════════════════════════════════════════════════════════════

Vec3 Vec3::operator+(const Vec3& rhs) const { return {x + rhs.x, y + rhs.y, z + rhs.z}; }
Vec3 Vec3::operator-(const Vec3& rhs) const { return {x - rhs.x, y - rhs.y, z - rhs.z}; }
Vec3 Vec3::operator*(double s)        const { return {x * s, y * s, z * s}; }

Vec3& Vec3::operator+=(const Vec3& rhs) { x += rhs.x; y += rhs.y; z += rhs.z; return *this; }
Vec3& Vec3::operator-=(const Vec3& rhs) { x -= rhs.x; y -= rhs.y; z -= rhs.z; return *this; }

double Vec3::magnitude() const {
    return std::sqrt(x * x + y * y + z * z);
}

Vec3 Vec3::normalised() const {
    const double mag = magnitude();
    if (mag < 1e-9) {
        return {0.0, 0.0, 0.0};   // Avoid division by zero.
    }
    return {x / mag, y / mag, z / mag};
}

// ═══════════════════════════════════════════════════════════════════════════
//  DroneState to string
// ═══════════════════════════════════════════════════════════════════════════

std::string to_string(DroneState state) {
    switch (state) {
        case DroneState::kDisarmed:   return "Disarmed";
        case DroneState::kArmed:      return "Armed";
        case DroneState::kTakingOff:  return "Taking Off";
        case DroneState::kHovering:   return "Hovering";
        case DroneState::kNavigating: return "Navigating";
        case DroneState::kLanding:    return "Landing";
        case DroneState::kEmergency:  return "Emergency";
    }
    return "Unknown";
}

// ═══════════════════════════════════════════════════════════════════════════
//  Drone
// ═══════════════════════════════════════════════════════════════════════════

Drone::Drone(Vec3 start_position)
    : position_{start_position}
    , velocity_{0, 0, 0}
    , orientation_{0, 0, 0}
    , battery_model_{}
    , state_{DroneState::kDisarmed}
{}

// ── Mutators ────────────────────────────────────────────────────────────────

void Drone::set_velocity(const Vec3& v)    { velocity_    = v; }
void Drone::set_orientation(const Vec3& o) { orientation_ = o; }
void Drone::set_state(DroneState s)        { state_       = s; }
void Drone::set_wind(const Vec3& w) {
    wind_velocity_ = w;
    if (physics_) physics_->set_wind(w);
}

void Drone::adjust_battery(double delta_pct) {
    battery_model_.adjust_soc(delta_pct);
}

// ── Physics mode ──────────────────────────────────────��─────────────────────

void Drone::enable_physics(const physics::VehicleParams& params) {
    physics_ = std::make_unique<physics::PhysicsModel>(params);
    phys_state_ = {};
    phys_state_.position = position_;
    phys_state_.velocity = velocity_;
}

// ── Update ──────────────────────────────────────────────────────────────────

void Drone::update(double dt) {
    if (physics_) {
        // 6-DOF rigid body mode: velocity_ is treated as a command target.
        physics_->set_commanded_velocity(velocity_);
        physics_->set_ground_elevation(ground_elevation_);
        physics_->step(phys_state_, dt);

        // Sync back to Drone state
        position_    = phys_state_.position;
        velocity_    = phys_state_.velocity;
        orientation_ = phys_state_.attitude;
    } else {
        // Kinematic mode: direct velocity integration.
        position_ += velocity_ * dt;
        position_ += wind_velocity_ * dt;

        // Ground contact in kinematic mode
        if (position_.z < ground_elevation_) {
            position_.z = ground_elevation_;
            if (velocity_.z < 0.0) velocity_.z = 0.0;
        }
    }

    // Battery drain (same in both modes)
    const double speed = velocity_.magnitude();
    const double max_speed = config::kMaxHorizontalSpeedMs;
    const double vertical  = std::abs(velocity_.z);
    const double thrust_frac = std::min(
        (speed + vertical * 0.5) / max_speed, 1.0);

    battery_model_.update(dt, thrust_frac);
}

// ── Arming / disarming ──────────────────────────────────────────────────────

bool Drone::arm() {
    if (state_ != DroneState::kDisarmed) {
        return false;   // Already armed or in-flight.
    }
    if (battery_model_.soc() < config::kCriticalBatteryThresholdPct) {
        return false;   // Refuse to arm on a nearly-dead battery.
    }
    state_ = DroneState::kArmed;
    return true;
}

void Drone::disarm() {
    // Only allow disarming when on the ground (AGL ≈ 0, velocity ≈ 0).
    double agl = position_.z - ground_elevation_;
    if (agl < 0.5 && velocity_.magnitude() < 0.1) {
        state_ = DroneState::kDisarmed;
        velocity_ = {0, 0, 0};
    }
}

} // namespace drone
