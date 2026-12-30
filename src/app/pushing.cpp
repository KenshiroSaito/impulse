#include "app/pushing.hpp"

#include "math/vec3.hpp"
#include "physics/raycast.hpp"
#include "physics/spawn.hpp"
#include "render/renderer.hpp"

#include <imgui.h>

#include <algorithm>

namespace impulse::app {

void push_clicked_body(const math::FlyCamera& camera, physics::Simulation& simulation) {
    const ImGuiIO& io = ImGui::GetIO();
    if (io.WantCaptureMouse || !ImGui::IsMouseClicked(ImGuiMouseButton_Left) ||
        !ImGui::IsMousePosValid() || io.DisplaySize.x <= 0.0F || io.DisplaySize.y <= 0.0F) {
        return;
    }
    const math::Vec3 direction = camera.direction_through(
        2.0F * io.MousePos.x / io.DisplaySize.x - 1.0F,
        1.0F - 2.0F * io.MousePos.y / io.DisplaySize.y, render::Renderer::vertical_fov,
        io.DisplaySize.x / io.DisplaySize.y);
    const physics::World& world = simulation.world();
    const auto hit = physics::raycast(world.bodies(), camera.position(), direction);
    if (!hit || world.bodies()[hit->body].is_static()) {
        return;
    }
    constexpr float push_speed = 2.0F; // m/s that a free body gains
    const physics::RigidBody& body = world.bodies()[hit->body];
    const float speed = std::min(push_speed, physics::safe_speed(world, body.shape));
    simulation.queue(physics::Push{.body = hit->body,
                                   .impulse = direction * (speed / body.inverse_mass),
                                   .point = hit->point});
}

} // namespace impulse::app
