#pragma once

#include "math/vec3.hpp"
#include "physics/contact_solver.hpp"
#include "physics/rigid_body.hpp"

#include <optional>
#include <span>

namespace impulse::physics {

struct RayHit {
    BodyId body = no_body;
    math::Vec3 point;
};

/// The first body that a ray meets. `direction` has unit length. A body that contains the origin
/// does not count.
std::optional<RayHit> raycast(std::span<const RigidBody> bodies, const math::Vec3& origin,
                              const math::Vec3& direction);

} // namespace impulse::physics
