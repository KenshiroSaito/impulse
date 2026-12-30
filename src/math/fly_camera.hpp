#pragma once

#include "math/mat4.hpp"
#include "math/vec3.hpp"

namespace impulse::math {

/// A camera that moves freely and never rolls. With yaw and pitch at zero it looks along -Z.
class FlyCamera {
public:
    static constexpr float max_pitch = 1.55F; // just under 90 degrees, where "up" is undefined

    FlyCamera() = default;
    FlyCamera(const Vec3& position, float yaw, float pitch);

    /// Positive yaw turns right and positive pitch looks up, in radians.
    void turn(float yaw, float pitch);

    /// Moves by `distance` along `direction`, given as x = right, y = world up, z = forward. The
    /// length of `direction` is ignored; a zero direction does not move.
    void move(const Vec3& direction, float distance);

    [[nodiscard]] const Vec3& position() const { return position_; }
    [[nodiscard]] Vec3 forward() const;
    [[nodiscard]] Vec3 right() const;
    [[nodiscard]] Mat4 view() const;

    /// The unit direction from the camera through a point of the picture. The point is (-1, -1) at
    /// the lower left corner and (1, 1) at the upper right one.
    [[nodiscard]] Vec3 direction_through(float x, float y, float vertical_fov,
                                         float aspect_ratio) const;

private:
    Vec3 position_;
    float yaw_ = 0.0F;
    float pitch_ = 0.0F;
};

} // namespace impulse::math
