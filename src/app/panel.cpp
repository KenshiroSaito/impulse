#include "app/panel.hpp"

#include "app/build_info.hpp"
#include "physics/fixed_timestep.hpp"
#include "physics/spawn.hpp"

#include <GLFW/glfw3.h>
#include <imgui.h>

#include <algorithm>
#include <cmath>
#include <span>
#include <utility>

namespace impulse::app {

using math::Vec3;

namespace {

/// So many boxes in one pile can still be simulated and drawn in real time.
constexpr int max_bodies = 2000;

constexpr ImGuiSliderFlags clamped = ImGuiSliderFlags_AlwaysClamp; // also for typed values
// NOLINTNEXTLINE(bugprone-signed-bitwise): ImGui declares its flags as int
constexpr ImGuiSliderFlags clamped_logarithmic = clamped | ImGuiSliderFlags_Logarithmic;

/// Replaces all bodies.
void load(physics::Simulation& simulation, std::span<const physics::BodyDef> bodies) {
    simulation.queue(physics::Clear{});
    for (const physics::BodyDef& body : bodies) {
        simulation.queue(physics::AddBody{body});
    }
}

void draw_parameters(physics::Simulation& simulation) {
    if (!ImGui::CollapsingHeader("Parameters", ImGuiTreeNodeFlags_DefaultOpen)) {
        return;
    }
    physics::WorldSettings settings = simulation.world().settings();
    bool changed =
        ImGui::SliderFloat("Gravity", &settings.gravity.y, -20.0F, 5.0F, "%.2f m/s2", clamped);
    changed |=
        ImGui::SliderFloat("Restitution", &settings.restitution, 0.0F, 1.0F, "%.2f", clamped);
    changed |= ImGui::SliderFloat("Friction", &settings.friction, 0.0F, 1.5F, "%.2f", clamped);

    constexpr int min_rate = 30; // the range of FixedTimestep
    constexpr int max_rate = 240;
    int rate = static_cast<int>(std::lround(1.0F / settings.time_step));
    if (ImGui::SliderInt("Time step", &rate, min_rate, max_rate, "1/%d s", clamped)) {
        settings.time_step = 1.0F / static_cast<float>(rate);
        changed = true;
    }
    changed |= ImGui::Checkbox("Sleeping", &settings.sleeping);
    ImGui::SameLine();
    if (ImGui::Button("Defaults")) {
        settings = {};
        changed = true;
    }
    if (changed) {
        simulation.queue(physics::ChangeSettings{settings});
    }
}

void draw_controls() {
    if (ImGui::CollapsingHeader("Controls", ImGuiTreeNodeFlags_DefaultOpen)) {
        ImGui::TextUnformatted("Right mouse button: look around\n"
                               "W A S D: move\n"
                               "Space or E: up    Left Ctrl or Q: down\n"
                               "Shift: faster\n"
                               "Left click on a body: push it");
    }
}

void draw_build(GLFWwindow* window, const GlInfo& gl) {
    if (!ImGui::CollapsingHeader("Build")) {
        return;
    }
    int window_width = 0;
    int window_height = 0;
    int framebuffer_width = 0;
    int framebuffer_height = 0;
    glfwGetWindowSize(window, &window_width, &window_height);
    glfwGetFramebufferSize(window, &framebuffer_width, &framebuffer_height);

    ImGui::Text("Architecture: %s", build_architecture);
    ImGui::Text("Compiler:     %s", build_compiler);
    ImGui::Text("Build type:   %s", build_type);
    ImGui::Text("Sanitizers:   %s", build_sanitizers);
    ImGui::Text("OpenGL:       %s", gl.version);
    ImGui::Text("GLSL:         %s", gl.glsl_version);
    ImGui::Text("Renderer:     %s", gl.renderer);
    ImGui::Text("Window:       %d x %d", window_width, window_height);
    ImGui::Text("Framebuffer:  %d x %d", framebuffer_width, framebuffer_height);
}

} // namespace

void StepStats::add(const physics::StepTimes& times) {
    total.add(times.total());
    broad_phase.add(times.broad_phase);
    narrow_phase.add(times.narrow_phase);
    solver.add(times.solver);
    integration.add(times.integration);
}

bool Panel::take_step_request() {
    return std::exchange(step_requested_, false);
}

void Panel::draw(GLFWwindow* window, const GlInfo& gl, const Timings& timings,
                 physics::Simulation& simulation) {
    ImGui::SetNextWindowPos(ImVec2(16.0F, 16.0F), ImGuiCond_FirstUseEver);
    ImGui::SetNextWindowSize(ImVec2(360.0F, 0.0F), ImGuiCond_FirstUseEver);
    if (ImGui::Begin("Impulse")) {
        draw_simulation(timings, simulation);
        draw_spawn(simulation);
        draw_parameters(simulation);
        if (ImGui::CollapsingHeader("Debug drawing", ImGuiTreeNodeFlags_DefaultOpen)) {
            constexpr float second_column = 120.0F;
            constexpr float third_column = 230.0F;
            ImGui::Checkbox("Contacts", &debug_view_.contact_points);
            ImGui::SameLine(second_column);
            ImGui::Checkbox("Normals", &debug_view_.contact_normals);
            ImGui::SameLine(third_column);
            ImGui::Checkbox("Velocities", &debug_view_.velocities);
            ImGui::Checkbox("Islands", &debug_view_.islands);
            ImGui::SameLine(second_column);
            ImGui::Checkbox("Bounds", &debug_view_.bounding_boxes);
            ImGui::SameLine(third_column);
            ImGui::Checkbox("Tree", &debug_view_.tree);
        }
        draw_controls();
        draw_build(window, gl);
    }
    ImGui::End();
}

void Panel::draw_simulation(const Timings& timings, physics::Simulation& simulation) {
    ImGui::Text("%.1f FPS", static_cast<double>(ImGui::GetIO().Framerate));
    if (timings.slowed) {
        ImGui::SameLine();
        ImGui::TextColored(ImVec4(1.0F, 0.6F, 0.1F, 1.0F), "Slowed");
    }
    ImGui::Text("Step: mean %.3f ms, max %.3f ms", static_cast<double>(timings.steps.total.mean()),
                static_cast<double>(timings.steps.total.max()));
    ImGui::Text("Broad %.2f  Narrow %.2f  Solver %.2f  Move %.2f",
                static_cast<double>(timings.steps.broad_phase.mean()),
                static_cast<double>(timings.steps.narrow_phase.mean()),
                static_cast<double>(timings.steps.solver.mean()),
                static_cast<double>(timings.steps.integration.mean()));
    const physics::World& world = simulation.world();
    ImGui::Text("Bodies: %zu (%td asleep)   Contacts: %zu", world.bodies().size(),
                std::ranges::count_if(world.bodies(), &physics::RigidBody::asleep),
                world.contacts().size());

    if (ImGui::Button(paused_ ? "Resume" : "Pause")) {
        paused_ = !paused_;
        step_requested_ = false;
    }
    ImGui::SameLine();
    ImGui::BeginDisabled(!paused_);
    if (ImGui::Button("Step")) {
        step_requested_ = true;
    }
    ImGui::EndDisabled();
    ImGui::SameLine();
    if (ImGui::Button("Reset")) {
        simulation.queue(physics::Reset{});
    }
    ImGui::SameLine();
    if (ImGui::Button("Tower")) {
        load(simulation, physics::tower(10, 0.5F));
    }
    ImGui::SameLine();
    if (ImGui::Button("Pyramid")) {
        load(simulation, physics::pyramid(6, 0.5F));
    }
}

void Panel::draw_spawn(physics::Simulation& simulation) {
    if (!ImGui::CollapsingHeader("Spawn", ImGuiTreeNodeFlags_DefaultOpen)) {
        return;
    }
    const physics::World& world = simulation.world();
    if (ImGui::RadioButton("Sphere", !spawn_box_)) {
        spawn_box_ = false;
    }
    ImGui::SameLine();
    if (ImGui::RadioButton("Box", spawn_box_)) {
        spawn_box_ = true;
    }
    if (spawn_box_) {
        ImGui::SliderFloat3("Size", &size_.x, 0.1F, 2.0F, "%.2f m", clamped);
    } else {
        ImGui::SliderFloat("Radius", &radius_, 0.1F, 1.0F, "%.2f m", clamped);
    }
    const physics::Shape shape = spawn_box_ ? physics::Shape{physics::Box{.size = size_}}
                                            : physics::Shape{physics::Sphere{.radius = radius_}};
    ImGui::SliderFloat("Mass", &mass_, 1.0F, 5000.0F, "%.1f kg", clamped_logarithmic);
    ImGui::DragFloat3("Position", &position_.x, 0.05F, -10.0F, 10.0F, "%.2f", clamped);
    ImGui::DragFloat3("Velocity", &velocity_.x, 0.1F, -100.0F, 100.0F, "%.1f", clamped);

    // A faster body could pass through another one between two steps.
    const float limit = physics::safe_speed(world, shape);
    const float speed = math::length(velocity_);
    const Vec3 velocity = speed > limit ? velocity_ * (limit / speed) : velocity_;
    ImGui::TextDisabled("Speed %.1f m/s, limit %.1f m/s",
                        static_cast<double>(std::min(speed, limit)), static_cast<double>(limit));

    const int room = max_bodies - static_cast<int>(world.bodies().size());
    ImGui::BeginDisabled(room <= 0);
    if (ImGui::Button("Spawn body")) {
        const float radius = physics::bounding_radius(shape);
        simulation.queue(
            physics::AddBody{{.shape = shape,
                              .mass = mass_,
                              .pose = {.position = physics::free_position(world, position_, radius),
                                       .orientation = {}},
                              .linear_velocity = velocity}});
    }
    ImGui::Separator();
    ImGui::Combo("Kind", &shower_kind_, "Spheres\0Boxes\0Mixed\0"); // the order of ShowerKind
    ImGui::SliderInt("Count", &shower_count_, 1, 500, "%d", clamped);
    if (ImGui::Button("Shower")) {
        constexpr float lowest = 4.0F;
        const float bottom = std::max(physics::highest_point(world) + 0.1F, lowest);
        for (const physics::BodyDef& body :
             physics::shower(static_cast<physics::ShowerKind>(shower_kind_),
                             std::min(shower_count_, room), pit_half_width, bottom, engine_)) {
            simulation.queue(physics::AddBody{body});
        }
    }
    ImGui::EndDisabled();
}

} // namespace impulse::app
