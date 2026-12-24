#include "math/quaternion.hpp"

#include <cassert>
#include <cmath>

namespace impulse::math {

float length(const Quaternion& q) {
    return std::sqrt(dot(q, q));
}

Quaternion normalize(const Quaternion& q) {
    const float q_length = length(q);
    assert(q_length > 0.0F);
    return q * (1.0F / q_length);
}

Quaternion from_axis_angle(const Vec3& unit_axis, float angle) {
    const Vec3 v = unit_axis * std::sin(angle * 0.5F);
    return {v.x, v.y, v.z, std::cos(angle * 0.5F)};
}

Mat3 to_mat3(const Quaternion& q) {
    const float xx = q.x * q.x;
    const float yy = q.y * q.y;
    const float zz = q.z * q.z;
    const float xy = q.x * q.y;
    const float xz = q.x * q.z;
    const float yz = q.y * q.z;
    const float wx = q.w * q.x;
    const float wy = q.w * q.y;
    const float wz = q.w * q.z;
    return Mat3::from_columns({1.0F - 2.0F * (yy + zz), 2.0F * (xy + wz), 2.0F * (xz - wy)},
                              {2.0F * (xy - wz), 1.0F - 2.0F * (xx + zz), 2.0F * (yz + wx)},
                              {2.0F * (xz + wy), 2.0F * (yz - wx), 1.0F - 2.0F * (xx + yy)});
}

Quaternion slerp(const Quaternion& a, const Quaternion& b, float t) {
    // q and -q are the same rotation; the one with a positive dot product is on the shorter arc.
    const float signed_cosine = dot(a, b);
    const float sign = signed_cosine < 0.0F ? -1.0F : 1.0F;
    const float cosine = signed_cosine * sign;

    // For small angles sin(angle) approaches zero, and linear interpolation is accurate enough.
    constexpr float linear_threshold = 0.9995F;
    if (cosine > linear_threshold) {
        return normalize(a * (1.0F - t) + b * (t * sign));
    }
    const float angle = std::acos(cosine);
    const float a_weight = std::sin((1.0F - t) * angle);
    const float b_weight = std::sin(t * angle) * sign;
    // Both weights share the factor 1 / sin(angle), which normalize() removes.
    return normalize(a * a_weight + b * b_weight);
}

} // namespace impulse::math
