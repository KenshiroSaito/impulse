#include "math/mat4.hpp"

#include <cassert>
#include <cmath>

namespace impulse::math {

namespace {

/// Everything except the two depth terms, which depend on the clip space.
Mat4 perspective_without_depth(const Perspective& view) {
    assert(view.aspect_ratio > 0.0F);
    assert(0.0F < view.near_distance && view.near_distance < view.far_distance);
    const float focal_length = 1.0F / std::tan(view.vertical_fov * 0.5F);
    Mat4 result;
    result(0, 0) = focal_length / view.aspect_ratio;
    result(1, 1) = focal_length;
    result(3, 2) = -1.0F;
    return result;
}

} // namespace

Mat4 operator*(const Mat4& a, const Mat4& b) {
    Mat4 result;
    for (std::size_t column = 0; column < 4; ++column) {
        for (std::size_t row = 0; row < 4; ++row) {
            result(row, column) = a(row, 0) * b(0, column) + a(row, 1) * b(1, column) +
                                  a(row, 2) * b(2, column) + a(row, 3) * b(3, column);
        }
    }
    return result;
}

Mat4 look_at(const Vec3& eye, const Vec3& target, const Vec3& up) {
    const Vec3 forward = normalize(target - eye);
    const Vec3 right = normalize(cross(forward, up));
    const Vec3 camera_up = cross(right, forward);
    const Mat3 rotation = transpose(Mat3::from_columns(right, camera_up, -forward));
    return Mat4::from_affine(rotation, -(rotation * eye));
}

Mat4 perspective_opengl(const Perspective& view) {
    const float depth = view.far_distance - view.near_distance;
    Mat4 result = perspective_without_depth(view);
    result(2, 2) = -(view.far_distance + view.near_distance) / depth;
    result(2, 3) = -2.0F * view.far_distance * view.near_distance / depth;
    return result;
}

Mat4 perspective_zero_to_one(const Perspective& view) {
    const float depth = view.far_distance - view.near_distance;
    Mat4 result = perspective_without_depth(view);
    result(2, 2) = -view.far_distance / depth;
    result(2, 3) = -view.far_distance * view.near_distance / depth;
    return result;
}

} // namespace impulse::math
