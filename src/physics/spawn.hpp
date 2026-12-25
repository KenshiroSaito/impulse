#pragma once

#include "math/vec3.hpp"
#include "physics/rigid_body.hpp"
#include "physics/world.hpp"

#include <random>
#include <vector>

namespace impulse::physics {

/// `count` spheres of random size, in layers from the height `bottom` upwards, inside a square
/// around the origin that extends at least 1 m from its centre. They do not overlap. The same state
/// of the engine gives the same spheres on every platform.
std::vector<BodyDef> sphere_shower(int count, float half_width, float bottom, std::mt19937& engine);

/// The highest point of all spheres, or 0 if that is lower.
float highest_point(const World& world);

/// The nearest place inside the planes and above other spheres where a sphere fits. It moves
/// straight up to avoid spheres.
math::Vec3 free_position(const World& world, const math::Vec3& wanted, float radius);

/// Up to this speed a new sphere cannot pass through a resting one, because it moves less than the
/// radius of the smallest sphere in each step.
float safe_speed(const World& world, float radius);

} // namespace impulse::physics
