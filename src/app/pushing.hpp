#pragma once

#include "math/fly_camera.hpp"
#include "physics/simulation.hpp"

namespace impulse::app {

/// Pushes the body under the cursor away from the camera when the left mouse button is clicked.
/// Call once per frame after ImGui::NewFrame() and Simulation::apply_commands(), so that the bodies
/// are the ones that the user sees.
void push_clicked_body(const math::FlyCamera& camera, physics::Simulation& simulation);

} // namespace impulse::app
