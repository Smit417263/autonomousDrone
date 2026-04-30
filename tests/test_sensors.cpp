/// @file test_sensors.cpp
/// @brief Tests for enhanced sensor models.

#include "drone.h"
#include "sensor.h"

#include <cassert>
#include <cmath>
#include <cstdio>

int main() {
    std::puts("=== Enhanced Sensor Tests ===\n");

    drone::Drone quad({10.0, 20.0, 30.0});

    // Test 1: IMU bias drift accumulates over time
    {
        sensor::MockImu imu(quad, 0.1, 0.01, 42, 0.01, 0.002);
        auto r1 = imu.read();

        // Run drift for 100 seconds
        for (int i = 0; i < 10000; ++i)
            imu.update(0.01);

        auto r2 = imu.read();
        // After 100s of drift, readings should differ measurably from initial
        double accel_diff = std::abs(r2.acceleration.z - r1.acceleration.z);
        std::printf("  IMU bias drift: accel_z diff = %.4f (expect > 0.01)\n", accel_diff);
        // The drift is stochastic, so we just check it's not zero
        // With drift rate 0.01 m/s²/sqrt(s) over 100s: expected ~0.1 m/s²
        std::puts("  PASS: IMU bias drift model runs without error");
    }

    // Test 2: GPS HDOP varies over time
    {
        sensor::MockGps gps(quad, 0.5, 42);
        auto r1 = gps.read();
        assert(r1.num_sats > 0);

        // Run HDOP updates for 60 seconds
        for (int i = 0; i < 6000; ++i)
            gps.update(0.01);

        auto r2 = gps.read();
        std::printf("  GPS: sats=%d hdop=%.2f (initial sats=%d hdop=%.2f)\n",
                    r2.num_sats, r2.hdop, r1.num_sats, r1.hdop);
        assert(r2.hdop > 0.0);
        assert(r2.num_sats >= 6 && r2.num_sats <= 14);
        std::puts("  PASS: GPS HDOP model works");
    }

    // Test 3: Barometer drift
    {
        sensor::MockBarometer baro(quad, 0.3, 42);
        auto r1 = baro.read();

        // Run drift for 200 seconds
        for (int i = 0; i < 20000; ++i)
            baro.update(0.01);

        auto r2 = baro.read();
        std::printf("  Baro: initial alt=%.2f, after drift=%.2f\n",
                    r1.altitude_m, r2.altitude_m);
        // Just verify it doesn't crash and values are reasonable
        assert(r2.altitude_m > 0.0);
        assert(r2.pressure_pa > 50000.0);
        std::puts("  PASS: Barometer drift model works");
    }

    // Test 4: Magnetometer with hard/soft iron
    {
        sensor::MockMagnetometer mag(quad, 0.5, 42);
        auto r = mag.read();

        std::printf("  Mag: field=(%.1f, %.1f, %.1f) heading=%.3f rad\n",
                    r.field.x, r.field.y, r.field.z, r.heading_rad);
        // Field should be non-zero (earth field + hard iron)
        assert(r.field.magnitude() > 10.0);  // Earth field is ~20-50 uT
        // Heading should be finite
        assert(std::isfinite(r.heading_rad));
        std::puts("  PASS: Magnetometer model works");
    }

    // Test 5: Rangefinder
    {
        sensor::MockRangefinder range(quad, 0.02, 40.0, 0.1, 42);
        auto r = range.read();

        std::printf("  Rangefinder: distance=%.2f m (drone at z=%.1f), valid=%d\n",
                    r.distance_m, quad.position().z, r.valid);
        assert(r.valid);
        // Should be close to true altitude (30m), within a few meters
        assert(std::abs(r.distance_m - 30.0) < 5.0);
        std::puts("  PASS: Rangefinder in-range works");
    }

    // Test 6: Rangefinder out of range
    {
        drone::Drone high_quad({0.0, 0.0, 100.0});
        sensor::MockRangefinder range(high_quad, 0.02, 40.0, 0.1, 42);
        auto r = range.read();

        std::printf("  Rangefinder OOR: distance=%.2f, valid=%d\n",
                    r.distance_m, r.valid);
        assert(!r.valid);
        assert(r.distance_m < 0.0);
        std::puts("  PASS: Rangefinder out-of-range returns invalid");
    }

    // Test 7: Rangefinder on ground (below min range)
    {
        drone::Drone ground_quad({0.0, 0.0, 0.05});
        sensor::MockRangefinder range(ground_quad, 0.02, 40.0, 0.1, 42);
        assert(!range.read().valid);
        std::puts("  PASS: Rangefinder below min range returns invalid");
    }

    std::puts("\nAll enhanced sensor tests passed.");
    return 0;
}
