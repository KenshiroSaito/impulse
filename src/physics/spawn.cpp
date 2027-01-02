#include "physics/spawn.hpp"

#include <algorithm>
#include <cassert>
#include <cmath>
#include <cstddef>
#include <utility>

namespace impulse::physics {

using math::Vec3;

namespace {

/// The standard distributions differ between platforms, unlike the engine itself.
float random_number(std::mt19937& engine, float low, float high) {
    const float unit = static_cast<float>(engine() >> 8U) / 16777216.0F; // 24 bits
    return low + (high - low) * unit;
}

math::Quaternion random_rotation(std::mt19937& engine) {
    // A random point in the unit ball of four dimensions points in every direction equally often.
    while (true) {
        const float x = random_number(engine, -1.0F, 1.0F);
        const float y = random_number(engine, -1.0F, 1.0F);
        const float z = random_number(engine, -1.0F, 1.0F);
        const float w = random_number(engine, -1.0F, 1.0F);
        const math::Quaternion q{x, y, z, w};
        const float size = math::length(q);
        if (size > 0.1F && size <= 1.0F) {
            return math::normalize(q);
        }
    }
}

constexpr float density = 1000.0F; // kg/m^3, like water

BodyDef cube_at(float x, int row, float edge) {
    return {.shape = Box{.size = {edge, edge, edge}},
            .mass = density * edge * edge * edge,
            .pose = {.position = {x, edge * (0.5F + static_cast<float>(row)), 0.0F},
                     .orientation = {}}};
}

constexpr float max_radius = 0.45F; // of the spheres around the bodies of a shower
constexpr float max_shift = 0.04F;  // bodies in cells of 1 m stay apart

BodyDef random_body(ShowerKind kind, std::mt19937& engine) {
    const bool box = kind == ShowerKind::boxes || (kind == ShowerKind::mixed && engine() % 2 == 0);
    if (box) {
        constexpr float min_edge = 0.25F;
        constexpr float max_edge = 0.51F; // the diagonal is at most 2 max_radius
        const float x = random_number(engine, min_edge, max_edge);
        const float y = random_number(engine, min_edge, max_edge);
        const float z = random_number(engine, min_edge, max_edge);
        return {.shape = Box{.size = {x, y, z}},
                .mass = density * x * y * z,
                .pose = {.position = {}, .orientation = random_rotation(engine)}};
    }
    const float radius = random_number(engine, 0.2F, max_radius);
    const float volume = 4.18879F * radius * radius * radius; // 4/3 pi r^3
    return {.shape = Sphere{.radius = radius}, .mass = density * volume};
}

} // namespace

void add_pit(World& world, float half_width) {
    world.add_plane({.normal = {0.0F, 1.0F, 0.0F}, .offset = 0.0F});
    world.add_plane({.normal = {1.0F, 0.0F, 0.0F}, .offset = -half_width});
    world.add_plane({.normal = {-1.0F, 0.0F, 0.0F}, .offset = -half_width});
    world.add_plane({.normal = {0.0F, 0.0F, 1.0F}, .offset = -half_width});
    world.add_plane({.normal = {0.0F, 0.0F, -1.0F}, .offset = -half_width});
}

std::vector<BodyDef> shower(ShowerKind kind, int count, float half_width, float bottom,
                            std::mt19937& engine) {
    assert(half_width >= 1.0F);
    const int per_row = static_cast<int>(2.0F * half_width);
    const float first = 0.5F - 0.5F * static_cast<float>(per_row);
    std::vector<Vec3> cells;
    for (int row = 0; row < per_row; ++row) {
        for (int column = 0; column < per_row; ++column) {
            cells.push_back(
                {first + static_cast<float>(column), 0.0F, first + static_cast<float>(row)});
        }
    }

    std::vector<BodyDef> bodies;
    std::size_t next = 0;
    float height = bottom + max_radius;
    for (int i = 0; i < count; ++i) {
        // Takes the cells of each layer in a random order, so that a few bodies are spread out.
        const std::size_t other = next + engine() % (cells.size() - next);
        std::swap(cells[next], cells[other]);
        const float shift_x = random_number(engine, -max_shift, max_shift);
        const float shift_z = random_number(engine, -max_shift, max_shift);
        BodyDef body = random_body(kind, engine);
        body.pose.position = cells[next] + Vec3{shift_x, height, shift_z};
        bodies.push_back(body);
        ++next;
        if (next == cells.size()) {
            next = 0;
            height += 1.0F;
        }
    }
    return bodies;
}

std::vector<BodyDef> tower(int count, float edge) {
    std::vector<BodyDef> bodies;
    bodies.reserve(static_cast<std::size_t>(count));
    for (int row = 0; row < count; ++row) {
        bodies.push_back(cube_at(0.0F, row, edge));
    }
    return bodies;
}

std::vector<BodyDef> pyramid(int base, float edge) {
    const float spacing = 1.05F * edge; // neighbours do not touch
    std::vector<BodyDef> bodies;
    for (int row = 0; row < base; ++row) {
        const int count = base - row;
        for (int i = 0; i < count; ++i) {
            const float column = static_cast<float>(i) - 0.5F * static_cast<float>(count - 1);
            bodies.push_back(cube_at(spacing * column, row, edge));
        }
    }
    return bodies;
}

float highest_point(const World& world) {
    float highest = 0.0F;
    for (const RigidBody& body : world.bodies()) {
        highest = std::max(highest, body.pose.position.y + bounding_radius(body.shape));
    }
    return highest;
}

Vec3 free_position(const World& world, const Vec3& wanted, float radius) {
    constexpr float gap = 0.001F;
    Vec3 position = wanted;
    for (const Plane& plane : world.planes()) {
        const float distance = signed_distance(plane, position);
        position += plane.normal * std::max(radius + gap - distance, 0.0F);
    }
    // Rising above one body can lead into another, but never back into an earlier one.
    bool moved = true;
    while (moved) {
        moved = false;
        for (const RigidBody& body : world.bodies()) {
            const Vec3 offset = position - body.pose.position;
            const float reach = radius + bounding_radius(body.shape);
            const float sideways = offset.x * offset.x + offset.z * offset.z;
            if (sideways < reach * reach &&
                std::abs(offset.y) < std::sqrt(reach * reach - sideways)) {
                position.y = body.pose.position.y + std::sqrt(reach * reach - sideways) + gap;
                moved = true;
            }
        }
    }
    return position;
}

float safe_speed(const World& world, const Shape& shape) {
    constexpr float margin = 0.99F;
    float smallest = inner_radius(shape);
    for (const RigidBody& body : world.bodies()) {
        smallest = std::min(smallest, inner_radius(body.shape));
    }
    return margin * smallest / world.settings().time_step;
}

} // namespace impulse::physics
