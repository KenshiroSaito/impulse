#pragma once

#include "app/scene.hpp"
#include "math/vec3.hpp"
#include "physics/rolling_stats.hpp"
#include "physics/simulation.hpp"
#include "physics/step_times.hpp"

#include <random>

struct GLFWwindow;

namespace impulse::app {

struct GlInfo {
    const char* version;
    const char* renderer;
    const char* glsl_version;
};

/// How long the last steps took, in milliseconds.
struct StepStats {
    physics::RollingStats total;
    physics::RollingStats broad_phase;
    physics::RollingStats narrow_phase;
    physics::RollingStats solver;
    physics::RollingStats integration;

    void add(const physics::StepTimes& times);
};

struct Timings {
    const StepStats& steps;
    bool slowed; // whether steps were dropped recently
};

/// The window with the controls. It changes the simulation only through commands.
class Panel {
public:
    /// Call once per frame between ImGui::NewFrame() and ImGui::Render().
    void draw(GLFWwindow* window, const GlInfo& gl, const Timings& timings,
              physics::Simulation& simulation);

    [[nodiscard]] bool paused() const { return paused_; }

    /// Whether the user has asked for a single step since the last call.
    bool take_step_request();

    [[nodiscard]] const DebugView& debug_view() const { return debug_view_; }

private:
    void draw_simulation(const Timings& timings, physics::Simulation& simulation);
    void draw_spawn(physics::Simulation& simulation);

    bool paused_ = false;
    bool step_requested_ = false;
    DebugView debug_view_;

    bool spawn_box_ = true;
    float radius_ = 0.4F;
    math::Vec3 size_{0.6F, 0.6F, 0.6F};
    float mass_ = 250.0F;
    math::Vec3 position_{0.0F, 4.0F, 0.0F};
    math::Vec3 velocity_{2.0F, 0.0F, 0.0F};
    int shower_count_ = 50;
    int shower_kind_ = 2;    // the index of a physics::ShowerKind
    std::mt19937 engine_{1}; // NOLINT(bugprone-random-generator-seed): runs are repeatable
};

} // namespace impulse::app
