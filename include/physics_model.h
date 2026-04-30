#pragma once
/// @file physics_model.h
/// @brief Simplified 6-DOF rigid body physics for quadrotor simulation.
///
/// Models:
///   - Mass and diagonal inertia tensor
///   - 4 rotors producing thrust (vertical) and torque (yaw)
///   - Aerodynamic drag (linear + quadratic)
///   - Gravity
///   - Ground contact (prevents falling through z=0)
///   - Ground effect (increased lift efficiency near ground)
///
/// The physics model takes a "commanded velocity" from the flight controller
/// and internally computes the required rotor thrusts, then integrates forces
/// and torques to produce realistic motion with inertia and lag.

#include "vec3.h"

#include <algorithm>
#include <cmath>

namespace physics {

/// Vehicle parameters (can be loaded from config in the future).
struct VehicleParams {
    double mass_kg          = 1.5;     ///< Total mass including battery.
    double arm_length_m     = 0.25;    ///< Motor-to-center distance.

    // Diagonal inertia tensor (kg*m^2) — estimated for a typical quad.
    double Ixx              = 0.0125;  ///< Roll inertia.
    double Iyy              = 0.0125;  ///< Pitch inertia.
    double Izz              = 0.0220;  ///< Yaw inertia.

    // Rotor parameters
    double max_thrust_per_motor_N = 8.0;   ///< Max thrust from one motor.
    double thrust_response_tau    = 0.05;  ///< Motor response time constant (s).
    double torque_coeff           = 0.01;  ///< Torque per unit thrust (N*m/N).

    // Drag coefficients
    double drag_linear      = 0.3;     ///< Linear drag (N per m/s).
    double drag_quadratic   = 0.05;    ///< Quadratic drag (N per (m/s)^2).

    // Ground effect
    double ground_effect_height = 1.0; ///< Full ground effect below this altitude.
    double ground_effect_gain   = 0.3; ///< Extra thrust multiplier at ground level.

    double gravity = 9.81;
};

/// State of the 6-DOF rigid body.
struct RigidBodyState {
    // Position and linear velocity (world frame, ENU)
    drone::Vec3 position;
    drone::Vec3 velocity;

    // Orientation (Euler angles: roll, pitch, yaw) and angular velocity (body frame)
    drone::Vec3 attitude;        ///< roll, pitch, yaw (rad)
    drone::Vec3 angular_velocity; ///< p, q, r (rad/s)

    // Current rotor thrusts (0-3, normalized 0..1)
    double rotor_thrust[4] = {0, 0, 0, 0};
};

/// 6-DOF physics engine.
class PhysicsModel {
public:
    explicit PhysicsModel(const VehicleParams& params = {})
        : params_(params) {}

    /// Set the commanded velocity (from the flight controller).
    /// The physics model will compute required thrusts to track this.
    void set_commanded_velocity(const drone::Vec3& cmd_vel) {
        cmd_vel_ = cmd_vel;
    }

    /// Set external wind force.
    void set_wind(const drone::Vec3& wind) { wind_ = wind; }

    /// Set ground elevation at the drone's current position.
    /// Call before step() each tick if using terrain.
    void set_ground_elevation(double elevation) { ground_z_ = elevation; }

    /// Step the physics forward by dt seconds.
    /// Updates the rigid body state in-place.
    void step(RigidBodyState& s, double dt) {
        if (dt <= 0.0) return;

        // ── Compute desired thrusts from commanded velocity ─────────────
        // This is a simplified velocity-tracking controller that converts
        // the FC's velocity command into rotor thrusts.
        compute_rotor_commands(s, dt);

        // ── Apply motor dynamics (first-order lag) ──────────────────────
        for (int i = 0; i < 4; ++i) {
            double err = cmd_rotor_[i] - s.rotor_thrust[i];
            s.rotor_thrust[i] += err * dt / (params_.thrust_response_tau + dt);
            s.rotor_thrust[i] = std::clamp(s.rotor_thrust[i], 0.0, 1.0);
        }

        // ── Compute total forces and torques ────────────────────────────
        double total_thrust = 0.0;
        for (int i = 0; i < 4; ++i)
            total_thrust += s.rotor_thrust[i] * params_.max_thrust_per_motor_N;

        // Ground effect: boost thrust when close to ground
        double agl = s.position.z - ground_z_;
        if (agl < params_.ground_effect_height && agl > 0.0) {
            double ge_factor = 1.0 + params_.ground_effect_gain *
                (1.0 - agl / params_.ground_effect_height);
            total_thrust *= ge_factor;
        }

        // Attitude from roll/pitch determines thrust direction
        double cr = std::cos(s.attitude.x), sr = std::sin(s.attitude.x);
        double cp = std::cos(s.attitude.y), sp = std::sin(s.attitude.y);

        // Thrust vector in world frame (rotated by roll and pitch)
        drone::Vec3 thrust_world;
        thrust_world.x = total_thrust * (-sp);
        thrust_world.y = total_thrust * (sr * cp);
        thrust_world.z = total_thrust * (cr * cp);

        // Gravity
        drone::Vec3 gravity_force = {0.0, 0.0, -params_.mass_kg * params_.gravity};

        // Aerodynamic drag (opposes velocity relative to air)
        drone::Vec3 airspeed = s.velocity - wind_;
        double speed = airspeed.magnitude();
        drone::Vec3 drag = {};
        if (speed > 0.01) {
            double drag_mag = params_.drag_linear * speed +
                              params_.drag_quadratic * speed * speed;
            drag = airspeed.normalised() * (-drag_mag);
        }

        // Net force
        drone::Vec3 net_force = thrust_world + gravity_force + drag;

        // ── Torques from differential thrust ────────────────────────────
        double L = params_.arm_length_m;
        // Rotor layout (X-config):
        //   0: front-right (+x, +y), 1: front-left (-x, +y)
        //   2: back-left (-x, -y),   3: back-right (+x, -y)
        double t0 = s.rotor_thrust[0] * params_.max_thrust_per_motor_N;
        double t1 = s.rotor_thrust[1] * params_.max_thrust_per_motor_N;
        double t2 = s.rotor_thrust[2] * params_.max_thrust_per_motor_N;
        double t3 = s.rotor_thrust[3] * params_.max_thrust_per_motor_N;

        double torque_roll  = L * (t0 + t3 - t1 - t2);  // differential left-right
        double torque_pitch = L * (t0 + t1 - t2 - t3);  // differential front-back
        double torque_yaw   = params_.torque_coeff * (t0 - t1 + t2 - t3);  // CW vs CCW

        // Angular damping
        constexpr double ang_damp = 0.5;
        torque_roll  -= ang_damp * s.angular_velocity.x;
        torque_pitch -= ang_damp * s.angular_velocity.y;
        torque_yaw   -= ang_damp * s.angular_velocity.z;

        // ── Integrate linear dynamics ───────────────────────────────────
        drone::Vec3 accel = net_force * (1.0 / params_.mass_kg);
        s.velocity += accel * dt;
        s.position += s.velocity * dt;

        // ── Integrate angular dynamics ──────────────────────────────────
        s.angular_velocity.x += (torque_roll  / params_.Ixx) * dt;
        s.angular_velocity.y += (torque_pitch / params_.Iyy) * dt;
        s.angular_velocity.z += (torque_yaw   / params_.Izz) * dt;

        s.attitude.x += s.angular_velocity.x * dt;
        s.attitude.y += s.angular_velocity.y * dt;
        s.attitude.z += s.angular_velocity.z * dt;

        // Wrap yaw to [-pi, pi]
        while (s.attitude.z > 3.14159265) s.attitude.z -= 2.0 * 3.14159265;
        while (s.attitude.z < -3.14159265) s.attitude.z += 2.0 * 3.14159265;

        // ── Ground contact ──────────────────────────────────────────────
        if (s.position.z < ground_z_) {
            s.position.z = ground_z_;
            if (s.velocity.z < 0.0) s.velocity.z = 0.0;
            // Dampen horizontal velocity on ground (friction)
            s.velocity.x *= 0.95;
            s.velocity.y *= 0.95;
            // Reset attitude on ground
            s.attitude.x *= 0.9;
            s.attitude.y *= 0.9;
            s.angular_velocity = {};
        }
    }

    [[nodiscard]] const VehicleParams& params() const { return params_; }
    VehicleParams& params() { return params_; }

private:
    VehicleParams params_;
    drone::Vec3 cmd_vel_;
    drone::Vec3 wind_;
    double ground_z_ = 0.0;
    double cmd_rotor_[4] = {0, 0, 0, 0};

    /// Convert commanded velocity into individual rotor thrust commands.
    /// This is a simplified mixer: compute the total thrust needed, then
    /// distribute to rotors to achieve desired roll/pitch/yaw torques.
    void compute_rotor_commands(const RigidBodyState& s, double /*dt*/) {
        // Velocity error
        drone::Vec3 vel_err = cmd_vel_ - s.velocity;

        // Desired acceleration (P controller on velocity)
        constexpr double kVelP = 4.0;
        double ax_des = vel_err.x * kVelP;
        double ay_des = vel_err.y * kVelP;
        double az_des = vel_err.z * kVelP + params_.gravity;  // counteract gravity

        // Desired total thrust (in body Z direction)
        double cr = std::cos(s.attitude.x), cp = std::cos(s.attitude.y);
        double thrust_des = params_.mass_kg * az_des / (cr * cp + 0.01);
        thrust_des = std::clamp(thrust_des, 0.0,
                                4.0 * params_.max_thrust_per_motor_N);

        // Desired roll and pitch to produce horizontal acceleration
        // pitch = -atan(ax / (az + g))
        // roll  =  atan(ay / (az + g))
        double az_eff = az_des + 0.1;  // prevent division by zero
        double pitch_des = std::atan2(-ax_des, az_eff);
        double roll_des  = std::atan2(ay_des, az_eff);

        // Clamp desired angles
        constexpr double max_angle = 0.5;  // ~28 degrees
        pitch_des = std::clamp(pitch_des, -max_angle, max_angle);
        roll_des  = std::clamp(roll_des, -max_angle, max_angle);

        // Attitude error → differential thrust
        double roll_err  = roll_des - s.attitude.x;
        double pitch_err = pitch_des - s.attitude.y;
        double yaw_err   = -s.attitude.z;  // try to maintain heading

        constexpr double kAttP = 15.0;
        double roll_torque  = roll_err * kAttP;
        double pitch_torque = pitch_err * kAttP;
        double yaw_torque   = yaw_err * kAttP * 0.3;

        // Mix: convert total thrust + torques to individual motors
        double base = thrust_des / (4.0 * params_.max_thrust_per_motor_N);
        double L = params_.arm_length_m;
        double max_t = params_.max_thrust_per_motor_N;

        double dr = (roll_torque  / (2.0 * L * max_t));
        double dp = (pitch_torque / (2.0 * L * max_t));
        double dy = (yaw_torque   / (4.0 * params_.torque_coeff * max_t));

        cmd_rotor_[0] = base + dr + dp + dy;   // front-right
        cmd_rotor_[1] = base - dr + dp - dy;   // front-left
        cmd_rotor_[2] = base - dr - dp + dy;   // back-left
        cmd_rotor_[3] = base + dr - dp - dy;   // back-right

        for (auto& r : cmd_rotor_)
            r = std::clamp(r, 0.0, 1.0);
    }
};

} // namespace physics
