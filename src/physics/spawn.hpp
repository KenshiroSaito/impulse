#pragma once

#include "math/vec3.hpp"
#include "physics/rigid_body.hpp"
#include "physics/world.hpp"

#include <cstdint>
#include <random>
#include <vector>

namespace impulse::physics {

enum class ShowerKind : std::uint8_t { spheres, boxes, mixed };

/// Adds the ground y = 0 and four walls that form a square around the origin.
void add_pit(World& world, float half_width);

/// `count` bodies of random size, in layers from the height `bottom` upwards, inside a square
/// around the origin that extends at least 1 m from its centre. They do not overlap, and boxes are
/// turned at random. The same state of the engine gives the same bodies on every platform.
std::vector<BodyDef> shower(ShowerKind kind, int count, float half_width, float bottom,
                            std::mt19937& engine);

/// `count` cubes that stand exactly on top of each other, the lowest one on the ground y = 0.
std::vector<BodyDef> tower(int count, float edge);

/// A wall of cubes on the ground y = 0 with `base` cubes in the lowest row and one less in each row
/// above it.
std::vector<BodyDef> pyramid(int base, float edge);

/// A height that no body reaches above, or 0 if that is higher.
float highest_point(const World& world);

/// The nearest place inside the planes and above other bodies where a sphere fits. It moves
/// straight up to avoid them. Boxes count as the spheres around them.
math::Vec3 free_position(const World& world, const math::Vec3& wanted, float radius);

/// Up to this speed a new body cannot pass through a resting one, because it moves less than the
/// inner radius of the smallest body in each step.
float safe_speed(const World& world, const Shape& shape);

} // namespace impulse::physics
