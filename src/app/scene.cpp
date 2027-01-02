#include "app/scene.hpp"

#include "math/aabb.hpp"
#include "math/transform.hpp"
#include "math/vec3.hpp"
#include "physics/spawn.hpp"

#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <numbers>
#include <random>
#include <variant>

namespace impulse::app {

using math::Vec3;

namespace {

Vec3 body_color(std::size_t index) {
    constexpr std::array colors{Vec3{0.80F, 0.15F, 0.10F}, Vec3{0.10F, 0.35F, 0.75F},
                                Vec3{0.85F, 0.55F, 0.05F}, Vec3{0.15F, 0.50F, 0.20F},
                                Vec3{0.45F, 0.20F, 0.55F}, Vec3{0.75F, 0.75F, 0.72F}};
    return colors.at(index % colors.size());
}

/// Neighbouring numbers get very different hues.
Vec3 distinct_color(std::uint32_t number) {
    // Multiples of the golden ratio are spread evenly around the circle of hues.
    const float hue = static_cast<float>(number * 2654435769U >> 8U) / 16777216.0F;
    const auto channel = [&](float offset) {
        const float wave =
            0.5F + 0.5F * std::cos(2.0F * std::numbers::pi_v<float> * (hue - offset));
        return 0.05F + 0.75F * wave * wave;
    };
    return {channel(0.0F), channel(1.0F / 3.0F), channel(2.0F / 3.0F)};
}

/// Points with the same feature keep their color, so a point that jumps to another feature
/// flickers.
Vec3 feature_color(std::uint32_t feature) {
    constexpr std::array colors{Vec3{1.0F, 0.9F, 0.1F}, Vec3{1.0F, 0.3F, 0.1F},
                                Vec3{0.2F, 1.0F, 0.2F}, Vec3{0.2F, 0.6F, 1.0F},
                                Vec3{1.0F, 0.3F, 1.0F}, Vec3{0.1F, 1.0F, 0.9F},
                                Vec3{1.0F, 1.0F, 1.0F}, Vec3{0.6F, 0.4F, 1.0F}};
    return colors.at(feature * 2654435769U >> 29U); // the top 3 bits mix all bits of the feature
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

void draw_edges(render::Renderer& renderer, const math::Aabb& box, const Vec3& color) {
    const Vec3& low = box.min;
    const Vec3& high = box.max;
    for (const float a : {0.0F, 1.0F}) {
        for (const float b : {0.0F, 1.0F}) {
            const float x = std::lerp(low.x, high.x, a);
            const float y = std::lerp(low.y, high.y, b);
            const float other_y = std::lerp(low.y, high.y, a);
            const float z = std::lerp(low.z, high.z, b);
            renderer.draw_line({low.x, other_y, z}, {high.x, other_y, z}, color);
            renderer.draw_line({x, low.y, z}, {x, high.y, z}, color);
            renderer.draw_line({x, y, low.z}, {x, y, high.z}, color);
        }
    }
}

} // namespace

physics::World make_scene() {
    physics::World world;
    physics::add_pit(world, pit_half_width);

    // The scene must be the same in every run.
    std::mt19937 engine; // NOLINT(bugprone-random-generator-seed)
    for (const physics::BodyDef& body :
         physics::shower(physics::ShowerKind::mixed, 80, pit_half_width, 1.0F, engine)) {
        world.add_body(body);
    }
    return world;
}

void draw_world(render::Renderer& renderer, const physics::World& world, float alpha,
                const DebugView& view) {
    constexpr float dimming = 0.3F;
    renderer.draw_ground();
    draw_pit(renderer);
    for (std::size_t i = 0; i < world.bodies().size(); ++i) {
        const physics::RigidBody& body = world.bodies()[i];
        const math::Transform pose = math::interpolate(body.previous_pose, body.pose, alpha);
        const Vec3 color = (view.islands ? distinct_color(world.islands()[i]) : body_color(i)) *
                           (body.asleep ? dimming : 1.0F);
        if (const auto* sphere = std::get_if<physics::Sphere>(&body.shape)) {
            renderer.draw_sphere(pose, sphere->radius, color);
        } else {
            renderer.draw_box(pose, std::get<physics::Box>(body.shape).size, color);
        }
    }
}

void draw_debug(render::Renderer& renderer, const physics::World& world, float alpha,
                const DebugView& view) {
    constexpr Vec3 normal_color{0.1F, 1.0F, 0.9F};
    constexpr Vec3 velocity_color{1.0F, 0.1F, 0.6F};
    constexpr Vec3 box_color{1.0F, 0.9F, 0.3F};
    constexpr float normal_length = 0.3F;    // metres
    constexpr float velocity_seconds = 0.1F; // the arrow shows the distance covered in this time

    for (const physics::Contact& contact : world.contacts()) {
        const Vec3& position = contact.point.position;
        if (view.contact_points) {
            draw_cross(renderer, position, feature_color(contact.point.feature));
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
    if (view.bounding_boxes) {
        for (const physics::RigidBody& body : world.bodies()) {
            const math::Transform pose = math::interpolate(body.previous_pose, body.pose, alpha);
            draw_edges(renderer, physics::bounding_box(body.shape, pose), box_color);
        }
    }
    if (view.tree) {
        for (const physics::AabbTree::Level& level : world.tree().levels()) {
            draw_edges(renderer, level.box,
                       distinct_color(static_cast<std::uint32_t>(level.depth)));
        }
    }
}

} // namespace impulse::app
