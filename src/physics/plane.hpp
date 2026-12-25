#pragma once

#include "math/vec3.hpp"

namespace impulse::physics {

/// A static half-space. Everything on the side that the normal points away from is solid.
struct Plane {
    math::Vec3 normal{0.0F, 1.0F, 0.0F}; // unit length
    float offset = 0.0F;                 // distance from the origin along the normal
};

/// Negative inside the solid side.
constexpr float signed_distance(const Plane& plane, const math::Vec3& point) {
    return math::dot(plane.normal, point) - plane.offset;
}

} // namespace impulse::physics
