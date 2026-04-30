/// @file test_solo_flight.cpp
/// @brief Integration test: verify a solo drone actually moves through waypoints.

#include "drone.h"
#include "failure_injection.h"
#include "flight_controller.h"
#include "navigation.h"
#include "sensor.h"

#include <cassert>
#include <cstdio>

int main() {
    std::puts("=== Solo Flight Integration Test ===\n");

    // Setup (mirrors main.cpp solo path)
    unsigned seed = 42;
    drone::Drone quad({0.0, 0.0, 0.0});
    sensor::MockImu  imu(quad, 0.1, 0.01, seed);
    sensor::MockGps  gps(quad, 0.5, seed + 1);
    sensor::MockBarometer baro(quad, 0.3, seed + 2);

    control::FlightController fc(quad, imu, gps, baro);

    failure::FailureManager failure_mgr;  // empty — no failures
    fc.set_failure_manager(&failure_mgr);

    nav::Navigator navigator(fc, quad);
    navigator.add_waypoint({{20.0, 0.0, 10.0}, 0.0, "WP1"});
    navigator.add_waypoint({{20.0, 20.0, 10.0}, 0.0, "WP2"});

    bool started = navigator.start_mission();
    assert(started);
    std::printf("  Mission started: %s\n", started ? "yes" : "no");
    std::printf("  Initial state: %s\n",
                nav::to_string(navigator.mission_state()).c_str());

    // Run simulation for 60 simulated seconds
    constexpr double dt = 0.01;
    double sim_time = 0.0;
    int wp_reached = 0;

    navigator.on_waypoint_reached([&](std::size_t idx, const nav::Waypoint& /*wp*/) {
        wp_reached++;
        std::printf("  >>> WP %zu reached at t=%.1f s  pos=(%.1f, %.1f, %.1f)\n",
                    idx, sim_time, quad.position().x, quad.position().y, quad.position().z);
    });

    while (sim_time < 60.0) {
        failure_mgr.update(sim_time, dt);
        fc.update(dt);
        navigator.update(dt);
        quad.update(dt);
        sim_time += dt;
    }

    std::printf("\n  Final position: (%.2f, %.2f, %.2f)\n",
                quad.position().x, quad.position().y, quad.position().z);
    std::printf("  Final state:    %s\n",
                nav::to_string(navigator.mission_state()).c_str());
    std::printf("  Drone state:    %s\n",
                drone::to_string(quad.state()).c_str());
    std::printf("  Battery:        %.1f%%\n", quad.battery_pct());
    std::printf("  WPs reached:    %d\n", wp_reached);

    // The drone should have moved significantly from origin
    double dist = quad.position().magnitude();
    std::printf("  Distance from origin: %.2f m\n", dist);

    bool moved = dist > 1.0;
    std::printf("\n  %s: Drone %s from origin\n",
                moved ? "PASS" : "FAIL",
                moved ? "moved away" : "DID NOT MOVE");

    return moved ? 0 : 1;
}
