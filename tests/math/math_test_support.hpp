#pragma once

#include "math/mat3.hpp"
#include "math/mat4.hpp"
#include "math/quaternion.hpp"
#include "math/vec3.hpp"

#include <glm/ext/quaternion_float.hpp>
#include <glm/mat3x3.hpp>
#include <glm/mat4x4.hpp>
#include <glm/vec3.hpp>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <random>

namespace impulse::test {

/// Random inputs that are the same on every platform: std::mt19937 is specified exactly, while the
/// standard distributions are not.
class Random {
public:
    explicit Random(std::uint32_t seed) : engine_(seed) {}

    float number(float low, float high) {
        const float unit = static_cast<float>(engine_() >> 8U) / 16777216.0F; // 24 bits
        return low + (high - low) * unit;
    }
    math::Vec3 vector(float limit) {
        const float x = number(-limit, limit);
        const float y = number(-limit, limit);
        const float z = number(-limit, limit);
        return {x, y, z};
    }
    math::Vec3 unit_vector() {
        while (true) {
            const math::Vec3 v = vector(1.0F);
            const float v_length = math::length(v);
            if (v_length > 0.1F && v_length <= 1.0F) {
                return math::normalize(v);
            }
        }
    }
    math::Quaternion rotation() {
        const math::Vec3 axis = unit_vector();
        return math::from_axis_angle(axis, number(-3.1F, 3.1F));
    }
    math::Mat3 matrix3(float limit) {
        math::Mat3 m;
        std::ranges::generate(m.elements, [&] { return number(-limit, limit); });
        return m;
    }
    math::Mat4 matrix4(float limit) {
        math::Mat4 m;
        std::ranges::generate(m.elements, [&] { return number(-limit, limit); });
        return m;
    }

private:
    std::mt19937 engine_;
};

inline constexpr int random_cases = 1000;

inline glm::vec3 to_glm(const math::Vec3& v) {
    return {v.x, v.y, v.z};
}
inline glm::quat to_glm(const math::Quaternion& q) {
    return {q.w, q.x, q.y, q.z}; // glm's constructor takes w first
}
inline glm::mat3 to_glm(const math::Mat3& m) {
    return {to_glm(m.column(0)), to_glm(m.column(1)), to_glm(m.column(2))};
}
inline glm::mat4 to_glm(const math::Mat4& m) {
    glm::mat4 result;
    for (int column = 0; column < 4; ++column) {
        for (int row = 0; row < 4; ++row) {
            result[column][row] =
                m(static_cast<std::size_t>(row), static_cast<std::size_t>(column));
        }
    }
    return result;
}

/// The largest absolute difference between two components. NaN counts as infinitely different.
inline float difference(float a, float b) {
    const float result = std::abs(a - b);
    return std::isnan(result) ? INFINITY : result;
}
inline float difference(const math::Vec3& a, const glm::vec3& b) {
    return std::max({difference(a.x, b.x), difference(a.y, b.y), difference(a.z, b.z)});
}
inline float difference(const math::Vec3& a, const math::Vec3& b) {
    return difference(a, to_glm(b));
}
inline float difference(const math::Quaternion& a, const glm::quat& b) {
    return std::max(
        {difference(a.x, b.x), difference(a.y, b.y), difference(a.z, b.z), difference(a.w, b.w)});
}
inline float difference(const math::Quaternion& a, const math::Quaternion& b) {
    return difference(a, to_glm(b));
}
inline float difference(const math::Mat3& a, const glm::mat3& b) {
    return std::max({difference(a.column(0), b[0]), difference(a.column(1), b[1]),
                     difference(a.column(2), b[2])});
}
inline float difference(const math::Mat3& a, const math::Mat3& b) {
    return difference(a, to_glm(b));
}
inline float difference(const math::Mat4& a, const glm::mat4& b) {
    float worst = 0.0F;
    for (int column = 0; column < 4; ++column) {
        for (int row = 0; row < 4; ++row) {
            const float ours = a(static_cast<std::size_t>(row), static_cast<std::size_t>(column));
            worst = std::max(worst, difference(ours, b[column][row]));
        }
    }
    return worst;
}
inline float difference(const math::Mat4& a, const math::Mat4& b) {
    return difference(a, to_glm(b));
}

} // namespace impulse::test
