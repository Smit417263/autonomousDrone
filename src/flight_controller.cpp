/// @file flight_controller.cpp
/// @brief PID-based flight controller implementation.
///
/// This module translates high-level commands (takeoff, land, hover, go_to)
/// into velocity setpoints by running three independent PID loops:
///   1. Altitude  – controls vertical speed from barometer readings.
///   2. Position  – controls horizontal speed from GPS readings (X and Y).
///   3. Yaw       – controls heading rate (currently simplified).
///
/// The PID implementation includes integral-windup clamping and a
/// derivative-kick guard (derivative is computed on the error, with a
/// first-call flag to avoid a spike).

#include "flight_controller.h"
#include "drone_config.h"

#include <algorithm>
#include <cmath>

namespace control {

// ═══════════════════════════════════════════════════════════════════════════
//  PidController
// ═══════════════════════════════════════════════════════════════════════════

PidController::PidController(double kp, double ki, double kd,
                             double output_min, double output_max)
    : kp_{kp}, ki_{ki}, kd_{kd}
    , output_min_{output_min}, output_max_{output_max}
{}

double PidController::compute(double setpoint, double measured, double dt) {
    if (dt <= 0.0) return 0.0;

    const double error = setpoint - measured;

    // ── Proportional term ───────────────────────────────────────────────
    const double p_term = kp_ * error;

    // ── Integral term (with anti-windup clamping) ───────────────────────
    integral_ += error * dt;

    // Clamp the integral so it cannot push the output beyond saturation.
    const double max_integral = (output_max_ - p_term) / (ki_ + 1e-12);
    const double min_integral = (output_min_ - p_term) / (ki_ + 1e-12);
    integral_ = std::clamp(integral_, min_integral, max_integral);

    const double i_term = ki_ * integral_;

    // ── Derivative term ─────────────────────────────────────────────────
    double d_term = 0.0;
    if (!first_call_) {
        // Derivative on error (simple form).  A more advanced version
        // would differentiate the measurement to avoid "derivative kick"
        // on setpoint changes.
        d_term = kd_ * (error - prev_error_) / dt;
    }
    first_call_ = false;
    prev_error_  = error;

    // ── Sum and clamp ───────────────────────────────────────────────────
    const double output = p_term + i_term + d_term;
    return std::clamp(output, output_min_, output_max_);
}

void PidController::reset() {
    integral_   = 0.0;
    prev_error_ = 0.0;
    first_call_ = true;
}

void PidController::set_gains(double kp, double ki, double kd) {
    kp_ = kp;
    ki_ = ki;
    kd_ = kd;
    reset();   // Changing gains invalidates the accumulated state.
}

// ═══════════════════════════════════════════════════════════════════════════
//  FlightController
// ═══════════════════════════════════════════════════════════════════════════

FlightController::FlightController(drone::Drone&            drone,
                                   const sensor::Imu&       imu,
                                   const sensor::Gps&       gps,
                                   const sensor::Barometer& baro)
    : drone_{drone}
    , imu_{imu}
    , gps_{gps}
    , baro_{baro}
    , altitude_pid_{config::kAltitudeKp,  config::kAltitudeKi,  config::kAltitudeKd,
                    -config::kMaxDescentSpeedMs, config::kMaxVerticalSpeedMs}
    , position_x_pid_{config::kPositionKp, config::kPositionKi, config::kPositionKd,
                      -config::kMaxHorizontalSpeedMs, config::kMaxHorizontalSpeedMs}
    , position_y_pid_{config::kPositionKp, config::kPositionKi, config::kPositionKd,
                      -config::kMaxHorizontalSpeedMs, config::kMaxHorizontalSpeedMs}
    , yaw_pid_{config::kYawKp, config::kYawKi, config::kYawKd, -3.14, 3.14}
{}

// ── High-level commands ─────────────────────────────────────────────────────

void FlightController::takeoff(double target_altitude_m) {
    if (!drone_.arm()) return;  // Arming failed – bail out.

    target_ = drone_.position();
    target_.z = target_altitude_m;
    has_target_ = true;
    drone_.set_state(drone::DroneState::kTakingOff);

    // Reset PIDs so stale integral terms don't cause a jump.
    altitude_pid_.reset();
    position_x_pid_.reset();
    position_y_pid_.reset();
    yaw_pid_.reset();
}

void FlightController::land() {
    target_ = drone_.position();
    target_.z = 0.0;   // Ground level.
    has_target_ = true;
    drone_.set_state(drone::DroneState::kLanding);
    altitude_pid_.reset();
}

void FlightController::hover() {
    // Lock the current position as the target.
    target_     = drone_.position();
    has_target_ = true;
    drone_.set_state(drone::DroneState::kHovering);
}

void FlightController::go_to(const drone::Vec3& target) {
    target_     = target;
    has_target_ = true;
    drone_.set_state(drone::DroneState::kNavigating);
}

void FlightController::emergency_stop() {
    drone_.set_state(drone::DroneState::kEmergency);
    drone_.set_velocity({0, 0, -config::kMaxDescentSpeedMs});
    has_target_ = false;
}

// ── Control loop tick ───────────────────────────────────────────────────────

void FlightController::update(double dt) {
    if (drone_.state() == drone::DroneState::kDisarmed ||
        drone_.state() == drone::DroneState::kEmergency) {
        return;   // Nothing to control.
    }

    check_battery();

    if (!has_target_) return;

    // Read sensors.
    const auto gps_reading  = gps_.read();
    const auto baro_reading = baro_.read();
    // IMU is read but not yet fused in this simple controller.
    [[maybe_unused]] const auto imu_reading = imu_.read();

    // ── Altitude PID ────────────────────────────────────────────────────
    const double vz = altitude_pid_.compute(target_.z, baro_reading.altitude_m, dt);

    // ── Horizontal position PID ─────────────────────────────────────────
    const double vx = position_x_pid_.compute(target_.x, gps_reading.position.x, dt);
    const double vy = position_y_pid_.compute(target_.y, gps_reading.position.y, dt);

    // ── Apply velocity command ──────────────────────────────────────────
    drone::Vec3 cmd{vx, vy, vz};
    clamp_velocity(cmd);
    drone_.set_velocity(cmd);

    // ── State transitions ───────────────────────────────────────────────
    if (drone_.state() == drone::DroneState::kTakingOff && is_target_reached()) {
        drone_.set_state(drone::DroneState::kHovering);
    }
    if (drone_.state() == drone::DroneState::kLanding &&
        drone_.position().z < 0.3) {
        drone_.set_velocity({0, 0, 0});
        drone_.disarm();
    }
}

// ── Helpers ─────────────────────────────────────────────────────────────────

bool FlightController::is_target_reached() const {
    const auto diff = target_ - drone_.position();
    return diff.magnitude() < config::kWaypointReachedRadiusM;
}

void FlightController::clamp_velocity(drone::Vec3& vel) const {
    // Horizontal speed limit.
    const double h_speed = std::sqrt(vel.x * vel.x + vel.y * vel.y);
    if (h_speed > config::kMaxHorizontalSpeedMs) {
        const double scale = config::kMaxHorizontalSpeedMs / h_speed;
        vel.x *= scale;
        vel.y *= scale;
    }
    // Vertical speed limits (asymmetric climb / descent).
    vel.z = std::clamp(vel.z,
                       -config::kMaxDescentSpeedMs,
                        config::kMaxVerticalSpeedMs);
}

void FlightController::check_battery() {
    if (drone_.battery_pct() < config::kCriticalBatteryThresholdPct) {
        emergency_stop();
    }
}

} // namespace control
