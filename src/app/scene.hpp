#pragma once

#include "physics/world.hpp"
#include "render/renderer.hpp"

namespace impulse::app {

/// The pit is a square around the origin.
inline constexpr float pit_half_width = 3.0F;

/// Spheres and boxes of different sizes above the pit.
physics::World make_scene();

/// What to show besides the bodies.
struct DebugView {
    bool islands = false; // as the colors of the bodies
    bool contact_points = false;
    bool contact_normals = false;
    bool velocities = false;
    bool bounding_boxes = false;
    bool tree = false; // of the broad phase
};

/// Draws the ground, the edge of the pit and the bodies, between the previous step (alpha 0) and
/// the current one (alpha 1). Sleeping bodies are darker.
void draw_world(render::Renderer& renderer, const physics::World& world, float alpha,
                const DebugView& view);

/// Draws the contacts, velocities and boxes on top of the world.
void draw_debug(render::Renderer& renderer, const physics::World& world, float alpha,
                const DebugView& view);

} // namespace impulse::app
