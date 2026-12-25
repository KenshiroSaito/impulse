#include "app/scene.hpp"

#include "math/transform.hpp"
#include "math/vec3.hpp"

#include <array>
#include <cstddef>
#include <random>
#include <variant>

namespace impulse::app {

using math::Vec3;

namespace {

constexpr float pit_half_width = 3.0F;
constexpr float density = 1000.0F; // kg/m^3

/// The same numbers on every platform, unlike the standard distributions.
float random_number(std::mt19937& engine, float low, float high) {
    const float unit = static_cast<float>(engine() >> 8U) / 16777216.0F; // 24 bits
    return low + (high - low) * unit;
}

Vec3 body_color(std::size_t index) {
    constexpr std::array colors{Vec3{0.80F, 0.15F, 0.10F}, Vec3{0.10F, 0.35F, 0.75F},
                                Vec3{0.85F, 0.55F, 0.05F}, Vec3{0.15F, 0.50F, 0.20F},
                                Vec3{0.45F, 0.20F, 0.55F}, Vec3{0.75F, 0.75F, 0.72F}};
    return colors.at(index % colors.size());
}

/// The walls have no upper end in the simulation. Only their foot is drawn, to keep the view free.
void draw_pit(render::Renderer& renderer) {
    constexpr float height = 0.3F;
    constexpr float thickness = 0.15F;
    constexpr float center = pit_half_width + 0.5F * thickness;
    constexpr float length = 2.0F * (pit_half_width + thickness);
    constexpr Vec3 color{0.35F, 0.33F, 0.30F};
    for (const float side : {-center, center}) {
        renderer.draw_box({.position = {side, 0.5F * height, 0.0F}, .orientation = {}},
                          {thickness, height, length}, color);
        renderer.draw_box({.position = {0.0F, 0.5F * height, side}, .orientation = {}},
                          {length, height, thickness}, color);
    }
}

void draw_cross(render::Renderer& renderer, const Vec3& position, const Vec3& color) {
    constexpr float size = 0.06F;
    for (const Vec3& arm :
         {Vec3{size, 0.0F, 0.0F}, Vec3{0.0F, size, 0.0F}, Vec3{0.0F, 0.0F, size}}) {
        renderer.draw_line(position - arm, position + arm, color);
    }
}

} // namespace

physics::World make_scene() {
    physics::World world;
    world.add_plane({.normal = {0.0F, 1.0F, 0.0F}, .offset = 0.0F});
    world.add_plane({.normal = {1.0F, 0.0F, 0.0F}, .offset = -pit_half_width});
    world.add_plane({.normal = {-1.0F, 0.0F, 0.0F}, .offset = -pit_half_width});
    world.add_plane({.normal = {0.0F, 0.0F, 1.0F}, .offset = -pit_half_width});
    world.add_plane({.normal = {0.0F, 0.0F, -1.0F}, .offset = -pit_half_width});

    // Layers of 4 x 4 spheres, one metre apart so that they do not overlap at the start.
    constexpr int per_row = 4;
    constexpr int layers = 5;
    // The scene must be the same in every run.
    std::mt19937 engine; // NOLINT(bugprone-random-generator-seed)
    for (int layer = 0; layer < layers; ++layer) {
        for (int row = 0; row < per_row; ++row) {
            for (int column = 0; column < per_row; ++column) {
                const float radius = random_number(engine, 0.2F, 0.45F);
                const float shift_x = random_number(engine, -0.05F, 0.05F);
                const float shift_z = random_number(engine, -0.05F, 0.05F);
                const Vec3 position{static_cast<float>(column) - 1.5F + shift_x,
                                    static_cast<float>(layer) + 2.0F,
                                    static_cast<float>(row) - 1.5F + shift_z};
                const float volume = 4.18879F * radius * radius * radius;
                world.add_body({.shape = physics::Sphere{.radius = radius},
                                .mass = density * volume,
                                .pose = {.position = position, .orientation = {}},
                                .linear_velocity = {},
                                .angular_velocity = {}});
            }
        }
    }
    return world;
}

void draw_world(render::Renderer& renderer, const physics::World& world, float alpha) {
    renderer.draw_ground();
    draw_pit(renderer);
    for (std::size_t i = 0; i < world.bodies().size(); ++i) {
        const physics::RigidBody& body = world.bodies()[i];
        const math::Transform pose = math::interpolate(body.previous_pose, body.pose, alpha);
        if (const auto* sphere = std::get_if<physics::Sphere>(&body.shape)) {
            renderer.draw_sphere(pose, sphere->radius, body_color(i));
        } else {
            renderer.draw_box(pose, std::get<physics::Box>(body.shape).size, body_color(i));
        }
    }
}

void draw_debug(render::Renderer& renderer, const physics::World& world, float alpha,
                const DebugView& view) {
    constexpr Vec3 point_color{1.0F, 0.9F, 0.1F};
    constexpr Vec3 normal_color{0.1F, 1.0F, 0.9F};
    constexpr Vec3 velocity_color{1.0F, 0.1F, 0.6F};
    constexpr float normal_length = 0.3F;    // metres
    constexpr float velocity_seconds = 0.1F; // the arrow shows the distance covered in this time

    for (const physics::Contact& contact : world.contacts()) {
        const Vec3& position = contact.point.position;
        if (view.contact_points) {
            draw_cross(renderer, position, point_color);
        }
        if (view.contact_normals) {
            renderer.draw_line(position, position + contact.point.normal * normal_length,
                               normal_color);
        }
    }
    if (view.velocities) {
        for (const physics::RigidBody& body : world.bodies()) {
            const Vec3 position =
                math::lerp(body.previous_pose.position, body.pose.position, alpha);
            renderer.draw_line(position, position + body.linear_velocity * velocity_seconds,
                               velocity_color);
        }
    }
}

} // namespace impulse::app
