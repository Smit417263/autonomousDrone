#pragma once
/// @file vec3.h
/// @brief Lightweight 3-component vector used throughout the simulation.

#include <cmath>

namespace drone {

struct Vec3 {
    double x = 0.0;
    double y = 0.0;
    double z = 0.0;

    Vec3 operator+(const Vec3& rhs) const;
    Vec3 operator-(const Vec3& rhs) const;
    Vec3 operator*(double scalar) const;
    Vec3& operator+=(const Vec3& rhs);
    Vec3& operator-=(const Vec3& rhs);

    [[nodiscard]] double magnitude() const;
    [[nodiscard]] Vec3 normalised() const;
};

} // namespace drone
