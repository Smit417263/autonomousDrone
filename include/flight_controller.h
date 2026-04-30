#pragma once
/// @file flight_controller.h
/// @brief PID-based flight controller for stabilisation and basic manoeuvres.
///
/// The FlightController owns three independent PID loops (altitude, horizontal
/// position, and yaw) and exposes high-level commands such as takeoff(),
/// land(), hover(), and go_to().  Each tick of the control loop reads the
/// sensor suite, computes errors, and applies corrective velocities to the
/// Drone object.

#include "drone.h"
#include "drone_config.h"
#include "obstacle.h"
#include "sensor.h"

namespace vehicle { struct VehicleConfig; }
namespace failure { class FailureManager; }

namespace control {

// ─── PID Controller ─────────────────────────────────────────────────────────
/// A textbook single-axis PID controller with integral windup protection and
/// derivative filtering.
class PidController {
public:
    /// @param kp  Proportional gain.
    /// @param ki  Integral gain.
    /// @param kd  Derivative gain.
    /// @param output_min  Lower saturation limit.
    /// @param output_max  Upper saturation limit.
    PidController(double kp, double ki, double kd,
                  double output_min = -100.0,
                  double output_max =  100.0);

    /// Compute the control output for one time-step.
    /// @param setpoint  Desired value.
    /// @param measured  Current measured value.
    /// @param dt        Time-step in seconds.
    /// @return Control effort (clamped to [output_min, output_max]).
    [[nodiscard]] double compute(double setpoint, double measured, double dt);

    /// Reset internal state (integral accumulator, previous error).
    void reset();

    // ── Gain tuning at run-time ─────────────────────────────────────────
    void set_gains(double kp, double ki, double kd);
    [[nodiscard]] double kp() const { return kp_; }
    [[nodiscard]] double ki() const { return ki_; }
    [[nodiscard]] double kd() const { return kd_; }

private:
    double kp_, ki_, kd_;
    double output_min_, output_max_;
    double integral_   = 0.0;
    double prev_error_ = 0.0;
    bool   first_call_ = true;
};

// ─── Flight Controller ──────────────────────────────────────────────────────

class FlightController {
public:
    /// Construct the controller with references to the drone and its sensors.
    FlightController(drone::Drone&        drone,
                     const sensor::Imu&       imu,
                     const sensor::Gps&       gps,
                     const sensor::Barometer& baro);

    // ── High-level commands ─────────────────────────────────────────────

    /// Arm motors and ascend to the given altitude (metres AGL).
    void takeoff(double target_altitude_m);

    /// Descend and disarm on touchdown.
    void land();

    /// Hold current position and altitude.
    void hover();

    /// Fly to a 3-D target position.
    void go_to(const drone::Vec3& target);

    /// Trigger emergency landing / motor cut.
    void emergency_stop();

    /// Set obstacles for avoidance. The controller will blend repulsive
    /// velocities into its output when the drone enters a detection zone.
    void set_obstacles(const std::vector<obstacle::Obstacle>& obstacles);

    /// Attach a failure manager (null = no failures).
    void set_failure_manager(failure::FailureManager* fm) { failure_mgr_ = fm; }

    /// Get the current obstacle list (for rendering / queries).
    [[nodiscard]] const std::vector<obstacle::Obstacle>& obstacles() const { return obstacles_; }

    /// Apply a vehicle configuration (PID gains + flight envelope).
    void apply_vehicle_config(const vehicle::VehicleConfig& vcfg);

    // ── Control loop tick ───────────────────────────────────────────────

    /// Must be called every control cycle.  Reads sensors, runs PID loops,
    /// and applies the resulting velocity commands to the drone.
    /// @param dt  Time since last call (seconds).
    void update(double dt);

    // ── Accessors ───────────────────────────────────────────────────────

    [[nodiscard]] const drone::Vec3& target_position() const { return target_; }
    [[nodiscard]] bool is_target_reached() const;

private:
    drone::Drone&            drone_;
    const sensor::Imu&       imu_;
    const sensor::Gps&       gps_;
    const sensor::Barometer& baro_;

    drone::Vec3 target_;
    bool        has_target_ = false;

    std::vector<obstacle::Obstacle> obstacles_;
    failure::FailureManager* failure_mgr_ = nullptr;

    // Three independent PID loops.
    PidController altitude_pid_;
    PidController position_x_pid_;
    PidController position_y_pid_;
    PidController yaw_pid_;

    // Runtime flight envelope (defaults from drone_config.h, overridden by vehicle config).
    double max_horizontal_speed_ = config::kMaxHorizontalSpeedMs;
    double max_vertical_speed_   = config::kMaxVerticalSpeedMs;
    double max_descent_speed_    = config::kMaxDescentSpeedMs;

    /// Clamp velocity commands to the drone's physical limits.
    void clamp_velocity(drone::Vec3& vel) const;

    /// Check battery and trigger emergency if critically low.
    void check_battery();
};

} // namespace control
