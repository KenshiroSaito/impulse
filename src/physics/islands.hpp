#pragma once

#include "physics/contact_solver.hpp"
#include "physics/rigid_body.hpp"

#include <span>
#include <vector>

namespace impulse::physics {

/// Finds the groups of bodies that touch each other directly or through other bodies. For each body
/// it writes the smallest ID in its island to `islands`. Static bodies and planes do not move, so
/// they do not connect others; each static body is an island of its own.
void find_islands(std::span<const RigidBody> bodies, std::span<const Contact> contacts,
                  std::vector<BodyId>& islands);

} // namespace impulse::physics
