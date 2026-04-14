/// @file test_navigation_bug.cpp
/// @brief Reproduces the "never clears leg 1" bug by running the full
///        navigation loop headless and checking whether waypoints are reached.

#include "drone.h"
#include "drone_config.h"
#include "flight_controller.h"
#include "navigation.h"
#include "sensor.h"

#include <cassert>
#include <cstdio>

int main() {
    std::puts("=== Navigation Bug Reproduction ===\n");

    drone::Drone quad({0.0, 0.0, 0.0});

    sensor::MockImu       imu {quad};
    sensor::MockGps       gps {quad};
    sensor::MockBarometer baro{quad};

    control::FlightController fc{quad, imu, gps, baro};

    nav::Navigator navigator{fc, quad};
    navigator.add_waypoint({{  0.0,  0.0, 10.0}, 2.0, "Launch climb"});
    navigator.add_waypoint({{ 50.0,  0.0, 10.0}, 0.0, "Leg 1 end"});
    navigator.add_waypoint({{ 50.0, 30.0, 10.0}, 0.0, "Leg 2 end"});

    int wp_reached_count = 0;
    navigator.on_waypoint_reached([&](std::size_t idx, const nav::Waypoint& wp) {
        std::printf("  [%.1fs] Waypoint %zu reached: \"%s\"  pos=(%.1f, %.1f, %.1f)\n",
                    0.0, idx, wp.label.c_str(),
                    quad.position().x, quad.position().y, quad.position().z);
        wp_reached_count++;
    });

    bool mission_complete = false;
    navigator.on_mission_complete([&]() { mission_complete = true; });

    if (!navigator.start_mission()) {
        std::puts("FAIL: Could not start mission");
        return 1;
    }

    constexpr double dt       = config::kSimTimeStepSec;
    constexpr double max_time = 120.0;  // 2 minutes should be more than enough
    double sim_time = 0.0;
    double next_log = 0.0;

    while (sim_time < max_time) {
        fc.update(dt);
        navigator.update(dt);
        quad.update(dt);

        // Print position every 5 seconds
        if (sim_time >= next_log) {
            auto state = navigator.mission_state();
            std::printf("  t=%5.1fs  state=%-15s  pos=(%6.1f, %6.1f, %6.1f)  vel=(%6.1f, %6.1f, %6.1f)  batt=%.1f%%\n",
                        sim_time,
                        nav::to_string(state).c_str(),
                        quad.position().x, quad.position().y, quad.position().z,
                        quad.velocity().x, quad.velocity().y, quad.velocity().z,
                        quad.battery_pct());
            next_log += 5.0;
        }

        sim_time += dt;

        if (navigator.mission_state() == nav::MissionState::kComplete ||
            navigator.mission_state() == nav::MissionState::kAborted)
            break;
    }

    std::printf("\n  Simulation ended at t=%.1fs\n", sim_time);
    std::printf("  Waypoints reached: %d / 3\n", wp_reached_count);
    std::printf("  Final position: (%.1f, %.1f, %.1f)\n",
                quad.position().x, quad.position().y, quad.position().z);

    if (wp_reached_count < 2) {
        std::puts("\n  *** BUG CONFIRMED: Drone never cleared leg 1 ***");
        return 1;
    }
    return 0;
}
