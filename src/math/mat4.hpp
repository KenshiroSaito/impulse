#pragma once

#include "math/mat3.hpp"
#include "math/vec3.hpp"

#include <array>
#include <cstddef>

namespace impulse::math {

/// A 4x4 matrix for column vectors, stored column by column like in OpenGL.
struct Mat4 {
    std::array<float, 16> elements{};

    static constexpr Mat4 identity() { return from_affine(Mat3::identity(), {}); }
    /// Applies `linear` first, then `translation`.
    static constexpr Mat4 from_affine(const Mat3& linear, const Vec3& translation) {
        Mat4 result;
        for (std::size_t column = 0; column < 3; ++column) {
            for (std::size_t row = 0; row < 3; ++row) {
                result(row, column) = linear(row, column);
            }
        }
        result(0, 3) = translation.x;
        result(1, 3) = translation.y;
        result(2, 3) = translation.z;
        result(3, 3) = 1.0F;
        return result;
    }
    static constexpr Mat4 translation(const Vec3& offset) {
        return from_affine(Mat3::identity(), offset);
    }
    static constexpr Mat4 scaling(const Vec3& factors) {
        return from_affine(Mat3::diagonal(factors), {});
    }

    constexpr float& operator()(std::size_t row, std::size_t column) {
        return elements[column * 4 + row];
    }
    constexpr float operator()(std::size_t row, std::size_t column) const {
        return elements[column * 4 + row];
    }
    /// The elements in the order glUniformMatrix4fv expects without transposing.
    [[nodiscard]] constexpr const float* data() const { return elements.data(); }

    /// Exact comparison.
    constexpr bool operator==(const Mat4&) const = default;
};

Mat4 operator*(const Mat4& a, const Mat4& b);

/// A right-handed view matrix looking from `eye` to `target`. `up` must not be parallel to the view
/// direction.
Mat4 look_at(const Vec3& eye, const Vec3& target, const Vec3& up);

/// The vertical field of view is in radians. The distances satisfy 0 < near < far.
struct Perspective {
    float vertical_fov;
    float aspect_ratio;
    float near_distance;
    float far_distance;
};

/// A right-handed projection to OpenGL clip space, with depth from -1 to 1.
Mat4 perspective_opengl(const Perspective& view);

/// A right-handed projection with depth from 0 to 1, as used by Vulkan, Metal and Direct3D.
Mat4 perspective_zero_to_one(const Perspective& view);

} // namespace impulse::math
