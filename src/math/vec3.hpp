#pragma once

#include <cassert>
#include <cmath>

namespace impulse::math {

struct Vec3 {
    float x = 0.0F;
    float y = 0.0F;
    float z = 0.0F;

    constexpr Vec3& operator+=(const Vec3& other) {
        x += other.x;
        y += other.y;
        z += other.z;
        return *this;
    }
    constexpr Vec3& operator-=(const Vec3& other) {
        x -= other.x;
        y -= other.y;
        z -= other.z;
        return *this;
    }
    constexpr Vec3& operator*=(float scale) {
        x *= scale;
        y *= scale;
        z *= scale;
        return *this;
    }

    /// Exact comparison.
    constexpr bool operator==(const Vec3&) const = default;
};

constexpr Vec3 operator+(const Vec3& a, const Vec3& b) {
    return {a.x + b.x, a.y + b.y, a.z + b.z};
}

constexpr Vec3 operator-(const Vec3& a, const Vec3& b) {
    return {a.x - b.x, a.y - b.y, a.z - b.z};
}

constexpr Vec3 operator-(const Vec3& v) {
    return {-v.x, -v.y, -v.z};
}

constexpr Vec3 operator*(const Vec3& v, float scale) {
    return {v.x * scale, v.y * scale, v.z * scale};
}

constexpr Vec3 operator*(float scale, const Vec3& v) {
    return v * scale;
}

constexpr Vec3 operator/(const Vec3& v, float divisor) {
    return {v.x / divisor, v.y / divisor, v.z / divisor};
}

constexpr float dot(const Vec3& a, const Vec3& b) {
    return a.x * b.x + a.y * b.y + a.z * b.z;
}

constexpr Vec3 cross(const Vec3& a, const Vec3& b) {
    return {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x};
}

constexpr float length_squared(const Vec3& v) {
    return dot(v, v);
}

inline float length(const Vec3& v) {
    return std::sqrt(length_squared(v));
}

/// The vector must not be zero. Use normalize_or() where it can be.
inline Vec3 normalize(const Vec3& v) {
    const float v_length = length(v);
    assert(v_length > 0.0F);
    return v / v_length;
}

/// Returns `fallback` when `v` is too short to have a reliable direction.
inline Vec3 normalize_or(const Vec3& v, const Vec3& fallback) {
    constexpr float min_length_squared = 1e-12F;
    const float v_length_squared = length_squared(v);
    return v_length_squared > min_length_squared ? v / std::sqrt(v_length_squared) : fallback;
}

constexpr Vec3 lerp(const Vec3& a, const Vec3& b, float t) {
    return a * (1.0F - t) + b * t;
}

} // namespace impulse::math
