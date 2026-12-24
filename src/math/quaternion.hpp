#pragma once

#include "math/mat3.hpp"
#include "math/vec3.hpp"

namespace impulse::math {

/// Fields and construction are in the order x, y, z, w. The default is the identity rotation.
struct Quaternion {
    float x = 0.0F;
    float y = 0.0F;
    float z = 0.0F;
    float w = 1.0F;

    static constexpr Quaternion identity() { return {}; }

    /// Exact comparison. Note that q and -q are the same rotation but do not compare equal.
    constexpr bool operator==(const Quaternion&) const = default;
};

/// The Hamilton product. As rotations, `b` is applied first.
constexpr Quaternion operator*(const Quaternion& a, const Quaternion& b) {
    return {a.w * b.x + a.x * b.w + a.y * b.z - a.z * b.y,
            a.w * b.y - a.x * b.z + a.y * b.w + a.z * b.x,
            a.w * b.z + a.x * b.y - a.y * b.x + a.z * b.w,
            a.w * b.w - a.x * b.x - a.y * b.y - a.z * b.z};
}

constexpr Quaternion operator+(const Quaternion& a, const Quaternion& b) {
    return {a.x + b.x, a.y + b.y, a.z + b.z, a.w + b.w};
}

constexpr Quaternion operator*(const Quaternion& q, float scale) {
    return {q.x * scale, q.y * scale, q.z * scale, q.w * scale};
}

constexpr float dot(const Quaternion& a, const Quaternion& b) {
    return a.x * b.x + a.y * b.y + a.z * b.z + a.w * b.w;
}

/// The inverse rotation of a unit quaternion.
constexpr Quaternion conjugate(const Quaternion& q) {
    return {-q.x, -q.y, -q.z, q.w};
}

/// Rotates `v` by a unit quaternion.
constexpr Vec3 rotate(const Quaternion& q, const Vec3& v) {
    const Vec3 axis_part{q.x, q.y, q.z};
    const Vec3 t = 2.0F * cross(axis_part, v);
    return v + t * q.w + cross(axis_part, t);
}

float length(const Quaternion& q);

/// The quaternion must not be zero.
Quaternion normalize(const Quaternion& q);

/// `unit_axis` has length 1; the angle is in radians, counter-clockwise when the axis points at the
/// viewer.
Quaternion from_axis_angle(const Vec3& unit_axis, float angle);

/// The rotation matrix of a unit quaternion.
Mat3 to_mat3(const Quaternion& q);

/// Interpolates between unit quaternions along the shorter arc at a constant angular speed.
Quaternion slerp(const Quaternion& a, const Quaternion& b, float t);

} // namespace impulse::math
