#pragma once
/// @file vehicle_config.h
/// @brief Runtime-loadable vehicle configuration from JSON files.
///
/// Replaces compile-time constants from drone_config.h with values that can be
/// loaded at startup from a JSON vehicle definition file, enabling users to
/// simulate different airframes without recompiling.
///
/// JSON format:
/// {
///   "name": "Generic Quadrotor",
///   "type": "quadrotor",
///   "mass_kg": 1.5,
///   "arm_length_m": 0.25,
///   "inertia": { "Ixx": 0.0125, "Iyy": 0.0125, "Izz": 0.022 },
///   "motors": {
///     "max_thrust_N": 8.0,
///     "response_tau": 0.05,
///     "torque_coeff": 0.01
///   },
///   "drag": { "linear": 0.3, "quadratic": 0.05 },
///   "ground_effect": { "height_m": 1.0, "gain": 0.3 },
///   "battery": {
///     "capacity_mah": 5000,
///     "full_voltage": 16.8,
///     "empty_voltage": 13.2,
///     "cells": 4
///   },
///   "flight_envelope": {
///     "max_horizontal_speed_ms": 15.0,
///     "max_vertical_speed_ms": 5.0,
///     "max_descent_speed_ms": 3.0,
///     "max_altitude_m": 120.0,
///     "default_altitude_m": 10.0
///   },
///   "pid": {
///     "altitude":  { "kp": 2.5, "ki": 0.6, "kd": 0.0 },
///     "position":  { "kp": 2.0, "ki": 0.4, "kd": 0.0 },
///     "yaw":       { "kp": 1.0, "ki": 0.1, "kd": 0.3 }
///   }
/// }

#include "drone_config.h"
#include "json_parser.h"
#include "physics_model.h"

#include <cstdio>
#include <fstream>
#include <sstream>
#include <string>

namespace vehicle {

/// PID gain triplet.
struct PidGains {
    double kp = 0.0;
    double ki = 0.0;
    double kd = 0.0;
};

/// Flight envelope limits.
struct FlightEnvelope {
    double max_horizontal_speed_ms = config::kMaxHorizontalSpeedMs;
    double max_vertical_speed_ms   = config::kMaxVerticalSpeedMs;
    double max_descent_speed_ms    = config::kMaxDescentSpeedMs;
    double max_altitude_m          = config::kMaxAltitudeM;
    double default_altitude_m      = config::kDefaultAltitudeM;
};

/// Battery configuration.
struct BatteryConfig {
    double capacity_mah  = config::kBatteryCapacityMah;
    double full_voltage  = config::kBatteryFullVoltage;
    double empty_voltage = config::kBatteryEmptyVoltage;
    int    cells         = 4;
};

/// Complete vehicle configuration loaded from a JSON file.
struct VehicleConfig {
    std::string name = "Default Quadrotor";
    std::string type = "quadrotor";

    // Physics model parameters
    physics::VehicleParams physics;

    // Flight envelope
    FlightEnvelope envelope;

    // Battery
    BatteryConfig battery;

    // PID gains
    PidGains altitude_pid  = {config::kAltitudeKp,  config::kAltitudeKi,  config::kAltitudeKd};
    PidGains position_pid  = {config::kPositionKp,  config::kPositionKi,  config::kPositionKd};
    PidGains yaw_pid       = {config::kYawKp,       config::kYawKi,       config::kYawKd};
};

/// Load a vehicle configuration from a JSON file.
/// Returns a default config if the file cannot be opened or parsed.
inline VehicleConfig load_vehicle_config(const std::string& path) {
    VehicleConfig cfg;

    std::ifstream file(path);
    if (!file.is_open()) {
        std::fprintf(stderr, "[vehicle] Failed to open config file: %s\n",
                     path.c_str());
        return cfg;
    }

    std::ostringstream ss;
    ss << file.rdbuf();
    auto root = json::Parser(ss.str()).parse();

    if (root.is_null()) {
        std::fprintf(stderr, "[vehicle] Failed to parse config file: %s\n",
                     path.c_str());
        return cfg;
    }

    // Top-level fields
    if (!root["name"].is_null())  cfg.name = root["name"].sval();
    if (!root["type"].is_null())  cfg.type = root["type"].sval();

    // Mass and geometry
    cfg.physics.mass_kg      = root["mass_kg"].num(cfg.physics.mass_kg);
    cfg.physics.arm_length_m = root["arm_length_m"].num(cfg.physics.arm_length_m);

    // Inertia tensor
    const auto& inertia = root["inertia"];
    if (!inertia.is_null()) {
        cfg.physics.Ixx = inertia["Ixx"].num(cfg.physics.Ixx);
        cfg.physics.Iyy = inertia["Iyy"].num(cfg.physics.Iyy);
        cfg.physics.Izz = inertia["Izz"].num(cfg.physics.Izz);
    }

    // Motors
    const auto& motors = root["motors"];
    if (!motors.is_null()) {
        cfg.physics.max_thrust_per_motor_N =
            motors["max_thrust_N"].num(cfg.physics.max_thrust_per_motor_N);
        cfg.physics.thrust_response_tau =
            motors["response_tau"].num(cfg.physics.thrust_response_tau);
        cfg.physics.torque_coeff =
            motors["torque_coeff"].num(cfg.physics.torque_coeff);
    }

    // Drag
    const auto& drag = root["drag"];
    if (!drag.is_null()) {
        cfg.physics.drag_linear    = drag["linear"].num(cfg.physics.drag_linear);
        cfg.physics.drag_quadratic = drag["quadratic"].num(cfg.physics.drag_quadratic);
    }

    // Ground effect
    const auto& ge = root["ground_effect"];
    if (!ge.is_null()) {
        cfg.physics.ground_effect_height = ge["height_m"].num(cfg.physics.ground_effect_height);
        cfg.physics.ground_effect_gain   = ge["gain"].num(cfg.physics.ground_effect_gain);
    }

    // Battery
    const auto& bat = root["battery"];
    if (!bat.is_null()) {
        cfg.battery.capacity_mah  = bat["capacity_mah"].num(cfg.battery.capacity_mah);
        cfg.battery.full_voltage  = bat["full_voltage"].num(cfg.battery.full_voltage);
        cfg.battery.empty_voltage = bat["empty_voltage"].num(cfg.battery.empty_voltage);
        cfg.battery.cells         = static_cast<int>(bat["cells"].num(cfg.battery.cells));
    }

    // Flight envelope
    const auto& env = root["flight_envelope"];
    if (!env.is_null()) {
        cfg.envelope.max_horizontal_speed_ms =
            env["max_horizontal_speed_ms"].num(cfg.envelope.max_horizontal_speed_ms);
        cfg.envelope.max_vertical_speed_ms =
            env["max_vertical_speed_ms"].num(cfg.envelope.max_vertical_speed_ms);
        cfg.envelope.max_descent_speed_ms =
            env["max_descent_speed_ms"].num(cfg.envelope.max_descent_speed_ms);
        cfg.envelope.max_altitude_m =
            env["max_altitude_m"].num(cfg.envelope.max_altitude_m);
        cfg.envelope.default_altitude_m =
            env["default_altitude_m"].num(cfg.envelope.default_altitude_m);
    }

    // PID gains
    const auto& pid = root["pid"];
    if (!pid.is_null()) {
        const auto& alt = pid["altitude"];
        if (!alt.is_null()) {
            cfg.altitude_pid.kp = alt["kp"].num(cfg.altitude_pid.kp);
            cfg.altitude_pid.ki = alt["ki"].num(cfg.altitude_pid.ki);
            cfg.altitude_pid.kd = alt["kd"].num(cfg.altitude_pid.kd);
        }
        const auto& pos = pid["position"];
        if (!pos.is_null()) {
            cfg.position_pid.kp = pos["kp"].num(cfg.position_pid.kp);
            cfg.position_pid.ki = pos["ki"].num(cfg.position_pid.ki);
            cfg.position_pid.kd = pos["kd"].num(cfg.position_pid.kd);
        }
        const auto& yaw = pid["yaw"];
        if (!yaw.is_null()) {
            cfg.yaw_pid.kp = yaw["kp"].num(cfg.yaw_pid.kp);
            cfg.yaw_pid.ki = yaw["ki"].num(cfg.yaw_pid.ki);
            cfg.yaw_pid.kd = yaw["kd"].num(cfg.yaw_pid.kd);
        }
    }

    std::printf("[vehicle] Loaded \"%s\" (%s) from %s\n",
                cfg.name.c_str(), cfg.type.c_str(), path.c_str());
    return cfg;
}

} // namespace vehicle
