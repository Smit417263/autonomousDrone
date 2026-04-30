#pragma once
/// @file terrain.h
/// @brief Procedural terrain heightmap for realistic ground interaction.
///
/// Provides terrain elevation queries using layered simplex-like noise.
/// Integrates with the physics model (ground contact at terrain height instead
/// of z=0), rangefinder (measures distance to terrain surface), and barometer
/// (altitude above mean sea level vs altitude above ground level).

#include "vec3.h"

#include <algorithm>
#include <cmath>
#include <cstdint>

namespace terrain {

/// Terrain generation parameters.
struct TerrainParams {
    double base_elevation = 0.0;    ///< Mean terrain elevation (m).
    double amplitude      = 15.0;   ///< Peak-to-valley height (m).
    double frequency      = 0.01;   ///< Base noise frequency (lower = smoother hills).
    int    octaves        = 4;      ///< Number of noise octaves (detail layers).
    double lacunarity     = 2.0;    ///< Frequency multiplier per octave.
    double persistence    = 0.5;    ///< Amplitude multiplier per octave.
    unsigned seed         = 0;      ///< Seed for the noise permutation table.
};

/// Procedural terrain with elevation queries.
class Terrain {
public:
    explicit Terrain(const TerrainParams& params = {})
        : params_(params) {
        init_permutation(params.seed);
    }

    /// Query terrain elevation at world position (x, y).
    [[nodiscard]] double height_at(double x, double y) const {
        double h = 0.0;
        double freq = params_.frequency;
        double amp  = params_.amplitude;

        for (int i = 0; i < params_.octaves; ++i) {
            h += noise2d(x * freq, y * freq) * amp;
            freq *= params_.lacunarity;
            amp  *= params_.persistence;
        }

        return params_.base_elevation + h;
    }

    /// Surface normal at (x, y), computed via finite differences.
    [[nodiscard]] drone::Vec3 normal_at(double x, double y) const {
        constexpr double eps = 0.1;
        double hc = height_at(x, y);
        double hx = height_at(x + eps, y);
        double hy = height_at(x, y + eps);

        // Tangent vectors: (eps, 0, hx-hc) and (0, eps, hy-hc)
        // Normal = cross product, then normalise
        drone::Vec3 n;
        n.x = -(hx - hc) / eps;
        n.y = -(hy - hc) / eps;
        n.z = 1.0;
        return n.normalised();
    }

    /// Altitude above ground level for a given world position.
    [[nodiscard]] double agl(double x, double y, double z) const {
        return z - height_at(x, y);
    }

    /// Whether a point is below the terrain surface.
    [[nodiscard]] bool is_underground(double x, double y, double z) const {
        return z < height_at(x, y);
    }

    [[nodiscard]] const TerrainParams& params() const { return params_; }

private:
    TerrainParams params_;
    uint8_t perm_[512]{};

    void init_permutation(unsigned seed) {
        // Initialize with identity
        for (int i = 0; i < 256; ++i)
            perm_[i] = static_cast<uint8_t>(i);

        // Fisher-Yates shuffle
        uint32_t s = seed != 0 ? seed : 42u;
        for (int i = 255; i > 0; --i) {
            s = s * 1664525u + 1013904223u;  // LCG
            int j = static_cast<int>(s % static_cast<uint32_t>(i + 1));
            uint8_t tmp = perm_[i];
            perm_[i] = perm_[j];
            perm_[j] = tmp;
        }
        // Duplicate for wrapping
        for (int i = 0; i < 256; ++i)
            perm_[256 + i] = perm_[i];
    }

    // Improved Perlin noise helpers
    [[nodiscard]] static double fade(double t) {
        return t * t * t * (t * (t * 6.0 - 15.0) + 10.0);
    }

    [[nodiscard]] static double lerp(double a, double b, double t) {
        return a + t * (b - a);
    }

    [[nodiscard]] static double grad2d(int hash, double x, double y) {
        int h = hash & 7;
        double u = h < 4 ? x : y;
        double v = h < 4 ? y : x;
        return ((h & 1) != 0 ? -u : u) + ((h & 2) != 0 ? -v : v);
    }

    /// 2D Perlin noise, output in [-1, 1].
    [[nodiscard]] double noise2d(double x, double y) const {
        int xi = static_cast<int>(std::floor(x)) & 255;
        int yi = static_cast<int>(std::floor(y)) & 255;
        double xf = x - std::floor(x);
        double yf = y - std::floor(y);

        double u = fade(xf);
        double v = fade(yf);

        int aa = perm_[perm_[xi] + yi];
        int ab = perm_[perm_[xi] + yi + 1];
        int ba = perm_[perm_[xi + 1] + yi];
        int bb = perm_[perm_[xi + 1] + yi + 1];

        double x1 = lerp(grad2d(aa, xf, yf),     grad2d(ba, xf - 1, yf),     u);
        double x2 = lerp(grad2d(ab, xf, yf - 1),  grad2d(bb, xf - 1, yf - 1), u);

        return lerp(x1, x2, v);
    }
};

} // namespace terrain
