/// @file test_physics.cpp
/// @brief Test that the 6-DOF physics model produces realistic motion.

#include "drone.h"
#include "physics_model.h"

#include <cassert>
#include <cmath>
#include <cstdio>

int main() {
    std::puts("=== Physics Model Tests ===\n");

    // Test 1: Drone with physics should hover when given upward velocity command
    {
        drone::Drone quad({0.0, 0.0, 0.0});
        quad.enable_physics();
        assert(quad.physics_enabled());

        // Command upward velocity to counteract gravity
        quad.set_velocity({0.0, 0.0, 2.0});
        for (int i = 0; i < 300; ++i)  // 3 seconds
            quad.update(0.01);

        double alt = quad.position().z;
        std::printf("  Hover test: altitude = %.2f m (expected > 0)\n", alt);
        assert(alt > 0.0);
        std::puts("  PASS: Drone ascends with upward velocity command");
    }

    // Test 2: Drone should fall under gravity with no thrust
    {
        drone::Drone quad({0.0, 0.0, 10.0});
        quad.enable_physics();

        // No velocity command — should fall
        quad.set_velocity({0.0, 0.0, 0.0});
        for (int i = 0; i < 500; ++i)  // 5 seconds
            quad.update(0.01);

        double alt = quad.position().z;
        std::printf("  Gravity test: altitude = %.2f m (expected near 0)\n", alt);
        assert(alt < 5.0);  // Should have fallen significantly
        std::puts("  PASS: Drone falls under gravity");
    }

    // Test 3: Horizontal command should produce horizontal motion
    {
        drone::Drone quad({0.0, 0.0, 0.0});
        quad.enable_physics();

        // Command forward + up
        quad.set_velocity({5.0, 0.0, 3.0});
        for (int i = 0; i < 500; ++i)
            quad.update(0.01);

        double x = quad.position().x;
        double z = quad.position().z;
        std::printf("  Horizontal test: x=%.2f, z=%.2f\n", x, z);
        assert(x > 1.0);  // Should have moved forward
        assert(z > 0.0);  // Should be above ground
        std::puts("  PASS: Drone moves horizontally");
    }

    // Test 4: Ground contact prevents falling below z=0
    {
        drone::Drone quad({0.0, 0.0, 1.0});
        quad.enable_physics();

        quad.set_velocity({0.0, 0.0, -10.0});  // Command hard down
        for (int i = 0; i < 500; ++i)
            quad.update(0.01);

        double z = quad.position().z;
        std::printf("  Ground contact test: z=%.4f (expected >= 0)\n", z);
        assert(z >= 0.0);
        std::puts("  PASS: Ground contact works");
    }

    // Test 5: Drag limits terminal velocity
    {
        drone::Drone quad({0.0, 0.0, 5.0});
        quad.enable_physics();

        quad.set_velocity({20.0, 0.0, 3.0});  // Very high speed command
        for (int i = 0; i < 500; ++i)
            quad.update(0.01);

        double speed = quad.velocity().magnitude();
        std::printf("  Drag test: speed=%.2f m/s (should be finite)\n", speed);
        assert(speed < 100.0);
        std::puts("  PASS: Drag limits velocity");
    }

    std::puts("\nAll physics tests passed.");
    return 0;
}
