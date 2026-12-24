#pragma once

#include "math/mat4.hpp"
#include "math/quaternion.hpp"
#include "math/vec3.hpp"

namespace impulse::math {

/// A rigid transform: a rotation by a unit quaternion followed by a translation. It has no scale.
struct Transform {
    Vec3 position;
    Quaternion orientation;

    /// Exact comparison.
    constexpr bool operator==(const Transform&) const = default;
};

constexpr Vec3 transform_point(const Transform& transform, const Vec3& point) {
    return rotate(transform.orientation, point) + transform.position;
}

constexpr Vec3 transform_direction(const Transform& transform, const Vec3& direction) {
    return rotate(transform.orientation, direction);
}

/// Applies `b` first, then `a`.
Transform operator*(const Transform& a, const Transform& b);

Transform inverse(const Transform& transform);

/// The pose between `a` (t = 0) and `b` (t = 1).
Transform interpolate(const Transform& a, const Transform& b, float t);

Mat4 to_mat4(const Transform& transform);

} // namespace impulse::math
