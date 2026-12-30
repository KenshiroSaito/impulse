#include "math/fly_camera.hpp"

#include <algorithm>
#include <cmath>
#include <numbers>

namespace impulse::math {

namespace {
constexpr Vec3 world_up{0.0F, 1.0F, 0.0F};
}

FlyCamera::FlyCamera(const Vec3& position, float yaw, float pitch) : position_(position) {
    turn(yaw, pitch);
}

void FlyCamera::turn(float yaw, float pitch) {
    // Keeps the yaw small, because a float loses precision as it grows.
    yaw_ = std::remainder(yaw_ + yaw, 2.0F * std::numbers::pi_v<float>);
    pitch_ = std::clamp(pitch_ + pitch, -max_pitch, max_pitch);
}

void FlyCamera::move(const Vec3& direction, float distance) {
    const Vec3 offset = right() * direction.x + world_up * direction.y + forward() * direction.z;
    position_ += normalize_or(offset, {}) * distance;
}

Vec3 FlyCamera::forward() const {
    return {std::sin(yaw_) * std::cos(pitch_), std::sin(pitch_),
            -std::cos(yaw_) * std::cos(pitch_)};
}

Vec3 FlyCamera::right() const {
    return {std::cos(yaw_), 0.0F, std::sin(yaw_)};
}

Mat4 FlyCamera::view() const {
    return look_at(position_, position_ + forward(), world_up);
}

Vec3 FlyCamera::direction_through(float x, float y, float vertical_fov, float aspect_ratio) const {
    const float half_height = std::tan(0.5F * vertical_fov); // of the picture, at distance 1
    const Vec3 up = cross(right(), forward());
    return normalize(forward() + right() * (x * half_height * aspect_ratio) +
                     up * (y * half_height));
}

} // namespace impulse::math
