#pragma once

#include "physics/world.hpp"
#include "render/renderer.hpp"

namespace impulse::app {

/// The pit is a square around the origin.
inline constexpr float pit_half_width = 3.0F;

/// Spheres and boxes of different sizes above the pit.
physics::World make_scene();

/// Draws the ground, the edge of the pit and the bodies, between the previous step (alpha 0) and
/// the current one (alpha 1).
void draw_world(render::Renderer& renderer, const physics::World& world, float alpha);

/// What to draw on top of the world.
struct DebugView {
    bool contact_points = false;
    bool contact_normals = false;
    bool velocities = false;
};

void draw_debug(render::Renderer& renderer, const physics::World& world, float alpha,
                const DebugView& view);

} // namespace impulse::app
