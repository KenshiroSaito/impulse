#pragma once

#include "math/vec3.hpp"
#include "physics/plane.hpp"

#include <optional>

namespace impulse::physics {

/// Where two shapes A and B touch or overlap.
struct ContactPoint {
    math::Vec3 position;
    math::Vec3 normal;  // unit length, from B towards A
    float depth = 0.0F; // how far the shapes overlap along the normal, at least 0
};

/// The position is halfway through the overlap. Spheres with the same centre are separated upwards.
std::optional<ContactPoint> collide_spheres(const math::Vec3& center_a, float radius_a,
                                            const math::Vec3& center_b, float radius_b);

/// The sphere is A and the plane is B. The position is the point of the sphere deepest in the
/// plane.
std::optional<ContactPoint> collide_sphere_plane(const math::Vec3& center, float radius,
                                                 const Plane& plane);

} // namespace impulse::physics
