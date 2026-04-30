/// @file test_terrain.cpp
/// @brief Tests for the procedural terrain heightmap.

#include "terrain.h"
#include "drone.h"
#include "physics_model.h"

#include <cassert>
#include <cmath>
#include <cstdio>

int main() {
    std::puts("=== Terrain Tests ===\n");

    // Test 1: Terrain returns consistent heights
    {
        terrain::Terrain t;
        double h1 = t.height_at(10.0, 20.0);
        assert(h1 == t.height_at(10.0, 20.0));
        std::printf("  Consistency: h(10,20) = %.2f m\n", h1);
        std::puts("  PASS: Same input gives same output");
    }

    // Test 2: Terrain is not flat
    {
        terrain::Terrain t;
        double h_origin = t.height_at(0.0, 0.0);
        double h_far    = t.height_at(100.0, 100.0);
        double h_neg    = t.height_at(-50.0, -50.0);
        std::printf("  Variation: h(0,0)=%.2f, h(100,100)=%.2f, h(-50,-50)=%.2f\n",
                    h_origin, h_far, h_neg);
        // At least two of three should differ
        assert((h_origin != h_far) || (h_origin != h_neg));
        std::puts("  PASS: Terrain is not flat");
    }

    // Test 3: Different seeds produce different terrain
    {
        terrain::TerrainParams p1, p2;
        p1.seed = 42;
        p2.seed = 99;
        terrain::Terrain t1(p1), t2(p2);
        double h1 = t1.height_at(50.0, 50.0);
        double h2 = t2.height_at(50.0, 50.0);
        std::printf("  Seeds: seed42=%.2f, seed99=%.2f\n", h1, h2);
        assert(h1 != h2);
        std::puts("  PASS: Different seeds give different terrain");
    }

    // Test 4: Amplitude controls range
    {
        terrain::TerrainParams p_small, p_large;
        p_small.amplitude = 1.0;
        p_small.seed = 42;
        p_large.amplitude = 50.0;
        p_large.seed = 42;
        terrain::Terrain t_small(p_small), t_large(p_large);

        // Sample many points
        double min_s = 1e9, max_s = -1e9;
        double min_l = 1e9, max_l = -1e9;
        for (double x = -100; x <= 100; x += 5) {
            for (double y = -100; y <= 100; y += 5) {
                double hs = t_small.height_at(x, y);
                double hl = t_large.height_at(x, y);
                min_s = std::min(min_s, hs);
                max_s = std::max(max_s, hs);
                min_l = std::min(min_l, hl);
                max_l = std::max(max_l, hl);
            }
        }
        double range_s = max_s - min_s;
        double range_l = max_l - min_l;
        std::printf("  Amplitude: small range=%.1f, large range=%.1f\n",
                    range_s, range_l);
        assert(range_l > range_s);
        std::puts("  PASS: Larger amplitude gives larger terrain range");
    }

    // Test 5: Surface normal is roughly upward on gentle terrain
    {
        terrain::TerrainParams p;
        p.amplitude = 5.0;
        p.frequency = 0.005;  // Very gentle
        terrain::Terrain t(p);
        auto n = t.normal_at(10.0, 10.0);
        std::printf("  Normal: (%.3f, %.3f, %.3f)\n", n.x, n.y, n.z);
        assert(n.z > 0.5);  // Mostly upward for gentle terrain
        std::puts("  PASS: Surface normal points upward on gentle terrain");
    }

    // Test 6: AGL computation
    {
        terrain::Terrain t;
        double ground_h = t.height_at(10.0, 10.0);
        double drone_z = ground_h + 5.0;
        double agl = t.agl(10.0, 10.0, drone_z);
        std::printf("  AGL: ground=%.2f, drone_z=%.2f, AGL=%.2f\n",
                    ground_h, drone_z, agl);
        assert(std::abs(agl - 5.0) < 0.01);
        std::puts("  PASS: AGL computed correctly");
    }

    // Test 7: Physics model respects terrain ground contact
    {
        terrain::Terrain t;
        double ground_h = t.height_at(0.0, 0.0);

        physics::PhysicsModel phys;
        physics::RigidBodyState s;
        s.position = {0.0, 0.0, ground_h + 10.0};

        // Set ground elevation and command downward
        phys.set_ground_elevation(ground_h);
        phys.set_commanded_velocity({0.0, 0.0, -10.0});

        for (int i = 0; i < 500; ++i)
            phys.step(s, 0.01);

        std::printf("  Physics ground: pos_z=%.2f, ground=%.2f\n",
                    s.position.z, ground_h);
        assert(s.position.z >= ground_h - 0.01);  // Should not go below terrain
        std::puts("  PASS: Physics model stops at terrain height");
    }

    std::puts("\nAll terrain tests passed.");
    return 0;
}
