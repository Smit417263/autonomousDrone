/// @file test_drone.cpp
/// @brief Basic unit tests for the Drone and Vec3 classes.
///
/// This file uses a minimal assertion-based approach (no external test
/// framework required).  Each test function returns true on success.
/// Failed assertions print the file/line and abort.

#include "drone.h"

#include <cassert>
#include <cmath>
#include <cstdio>

// ─── Helpers ────────────────────────────────────────────────────────────────

static constexpr double kEps = 1e-6;

static bool approx(double a, double b) {
    return std::abs(a - b) < kEps;
}

// ─── Vec3 tests ─────────────────────────────────────────────────────────────

static bool test_vec3_add() {
    drone::Vec3 a{1, 2, 3};
    drone::Vec3 b{4, 5, 6};
    auto c = a + b;
    assert(approx(c.x, 5) && approx(c.y, 7) && approx(c.z, 9));
    return true;
}

static bool test_vec3_subtract() {
    drone::Vec3 a{10, 20, 30};
    drone::Vec3 b{1,  2,  3};
    auto c = a - b;
    assert(approx(c.x, 9) && approx(c.y, 18) && approx(c.z, 27));
    return true;
}

static bool test_vec3_scalar_multiply() {
    drone::Vec3 a{2, 3, 4};
    auto b = a * 2.5;
    assert(approx(b.x, 5) && approx(b.y, 7.5) && approx(b.z, 10));
    return true;
}

static bool test_vec3_magnitude() {
    drone::Vec3 v{3, 4, 0};
    assert(approx(v.magnitude(), 5.0));
    return true;
}

static bool test_vec3_normalised() {
    drone::Vec3 v{0, 0, 5};
    auto n = v.normalised();
    assert(approx(n.x, 0) && approx(n.y, 0) && approx(n.z, 1));
    return true;
}

static bool test_vec3_normalised_zero() {
    drone::Vec3 v{0, 0, 0};
    auto n = v.normalised();
    assert(approx(n.magnitude(), 0.0));
    return true;
}

// ─── Drone tests ────────────────────────────────────────────────────────────

static bool test_drone_initial_state() {
    drone::Drone d;
    assert(d.state() == drone::DroneState::kDisarmed);
    assert(approx(d.battery_pct(), 100.0));
    assert(approx(d.position().x, 0) &&
           approx(d.position().y, 0) &&
           approx(d.position().z, 0));
    return true;
}

static bool test_drone_arm_disarm() {
    drone::Drone d;
    assert(d.arm());   // Should succeed on a full battery.
    assert(d.state() == drone::DroneState::kArmed);
    d.disarm();        // Allowed because we are still on the ground.
    assert(d.state() == drone::DroneState::kDisarmed);
    return true;
}

static bool test_drone_arm_low_battery() {
    drone::Drone d;
    d.adjust_battery(-95.0);   // Drop to 5 %.
    assert(!d.arm());          // Should refuse.
    assert(d.state() == drone::DroneState::kDisarmed);
    return true;
}

static bool test_drone_update_moves_position() {
    drone::Drone d;
    d.set_velocity({1, 0, 0});
    d.update(1.0);   // 1 second at 1 m/s → should move ~1 m in X.
    assert(approx(d.position().x, 1.0));
    return true;
}

static bool test_drone_battery_drains() {
    drone::Drone d;
    d.set_velocity({5, 0, 0});
    d.update(10.0);
    assert(d.battery_pct() < 100.0);
    return true;
}

static bool test_drone_state_to_string() {
    assert(drone::to_string(drone::DroneState::kDisarmed) == "Disarmed");
    assert(drone::to_string(drone::DroneState::kHovering) == "Hovering");
    return true;
}

// ─── Runner ─────────────────────────────────────────────────────────────────

#define RUN(test) do {                              \
    if (test()) {                                   \
        std::printf("  PASS  %s\n", #test);         \
    } else {                                        \
        std::printf("  FAIL  %s\n", #test);         \
        failures++;                                 \
    }                                               \
} while (0)

int main() {
    int failures = 0;
    std::puts("=== Drone Unit Tests ===\n");

    RUN(test_vec3_add);
    RUN(test_vec3_subtract);
    RUN(test_vec3_scalar_multiply);
    RUN(test_vec3_magnitude);
    RUN(test_vec3_normalised);
    RUN(test_vec3_normalised_zero);
    RUN(test_drone_initial_state);
    RUN(test_drone_arm_disarm);
    RUN(test_drone_arm_low_battery);
    RUN(test_drone_update_moves_position);
    RUN(test_drone_battery_drains);
    RUN(test_drone_state_to_string);

    std::printf("\n%d test(s) failed.\n", failures);
    return failures;
}
