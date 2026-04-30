/// @file test_vehicle_config.cpp
/// @brief Tests for vehicle configuration loading from JSON.

#include "vehicle_config.h"

#include <cassert>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <string>

static const char* kTestFile = "/tmp/test_vehicle_config.json";

static void write_test_json(const std::string& content) {
    std::ofstream f(kTestFile);
    f << content;
}

int main() {
    std::puts("=== Vehicle Config Tests ===\n");

    // Test 1: Default config has sane values
    {
        vehicle::VehicleConfig cfg;
        assert(cfg.physics.mass_kg > 0.0);
        assert(cfg.envelope.max_horizontal_speed_ms > 0.0);
        assert(cfg.altitude_pid.kp > 0.0);
        std::puts("  PASS: Default config has sane values");
    }

    // Test 2: Load full vehicle JSON
    {
        write_test_json(R"({
            "name": "Test Drone",
            "type": "quadrotor",
            "mass_kg": 2.5,
            "arm_length_m": 0.3,
            "inertia": { "Ixx": 0.02, "Iyy": 0.02, "Izz": 0.04 },
            "motors": {
                "max_thrust_N": 10.0,
                "response_tau": 0.03,
                "torque_coeff": 0.02
            },
            "drag": { "linear": 0.5, "quadratic": 0.1 },
            "ground_effect": { "height_m": 1.5, "gain": 0.4 },
            "battery": {
                "capacity_mah": 8000,
                "full_voltage": 25.2,
                "empty_voltage": 19.8,
                "cells": 6
            },
            "flight_envelope": {
                "max_horizontal_speed_ms": 20.0,
                "max_vertical_speed_ms": 8.0,
                "max_descent_speed_ms": 5.0,
                "max_altitude_m": 200.0,
                "default_altitude_m": 15.0
            },
            "pid": {
                "altitude":  { "kp": 3.0, "ki": 0.7, "kd": 0.1 },
                "position":  { "kp": 2.5, "ki": 0.5, "kd": 0.05 },
                "yaw":       { "kp": 1.5, "ki": 0.2, "kd": 0.4 }
            }
        })");

        auto cfg = vehicle::load_vehicle_config(kTestFile);
        assert(cfg.name == "Test Drone");
        assert(cfg.type == "quadrotor");
        assert(std::abs(cfg.physics.mass_kg - 2.5) < 0.01);
        assert(std::abs(cfg.physics.arm_length_m - 0.3) < 0.01);
        assert(std::abs(cfg.physics.Ixx - 0.02) < 0.001);
        assert(std::abs(cfg.physics.max_thrust_per_motor_N - 10.0) < 0.01);
        assert(std::abs(cfg.physics.thrust_response_tau - 0.03) < 0.001);
        assert(std::abs(cfg.physics.drag_linear - 0.5) < 0.01);
        assert(std::abs(cfg.physics.ground_effect_height - 1.5) < 0.01);
        assert(std::abs(cfg.battery.capacity_mah - 8000.0) < 0.01);
        assert(cfg.battery.cells == 6);
        assert(std::abs(cfg.envelope.max_horizontal_speed_ms - 20.0) < 0.01);
        assert(std::abs(cfg.envelope.max_descent_speed_ms - 5.0) < 0.01);
        assert(std::abs(cfg.altitude_pid.kp - 3.0) < 0.01);
        assert(std::abs(cfg.position_pid.ki - 0.5) < 0.01);
        assert(std::abs(cfg.yaw_pid.kd - 0.4) < 0.01);
        std::puts("  PASS: Full vehicle JSON loaded correctly");
    }

    // Test 3: Partial JSON uses defaults for missing fields
    {
        write_test_json(R"({
            "name": "Minimal",
            "mass_kg": 3.0
        })");

        auto cfg = vehicle::load_vehicle_config(kTestFile);
        assert(cfg.name == "Minimal");
        assert(std::abs(cfg.physics.mass_kg - 3.0) < 0.01);
        // Everything else should be defaults
        assert(std::abs(cfg.physics.arm_length_m - 0.25) < 0.01);
        assert(std::abs(cfg.envelope.max_horizontal_speed_ms - 15.0) < 0.01);
        assert(std::abs(cfg.altitude_pid.kp - 2.5) < 0.01);
        std::puts("  PASS: Partial JSON uses defaults");
    }

    // Test 4: Non-existent file returns defaults
    {
        auto cfg = vehicle::load_vehicle_config("/tmp/nonexistent_vehicle.json");
        assert(cfg.name == "Default Quadrotor");
        assert(std::abs(cfg.physics.mass_kg - 1.5) < 0.01);
        std::puts("  PASS: Missing file returns defaults");
    }

    // Test 5: Load one of the bundled vehicle files
    {
        auto cfg = vehicle::load_vehicle_config("vehicles/racing_quad.json");
        // May or may not exist depending on CWD; if it loads, validate
        if (cfg.name == "5-inch Racing Quad") {
            assert(std::abs(cfg.physics.mass_kg - 0.65) < 0.01);
            assert(std::abs(cfg.envelope.max_horizontal_speed_ms - 40.0) < 0.01);
            std::puts("  PASS: Racing quad loaded from bundled file");
        } else {
            std::puts("  SKIP: Racing quad file not found (CWD issue)");
        }
    }

    // Cleanup
    std::remove(kTestFile);

    std::puts("\nAll vehicle config tests passed.");
    return 0;
}
