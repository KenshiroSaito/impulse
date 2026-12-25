#include "physics/spawn.hpp"

#include <algorithm>
#include <cassert>
#include <cmath>
#include <cstddef>
#include <utility>
#include <variant>

namespace impulse::physics {

using math::Vec3;

namespace {

/// The standard distributions differ between platforms, unlike the engine itself.
float random_number(std::mt19937& engine, float low, float high) {
    const float unit = static_cast<float>(engine() >> 8U) / 16777216.0F; // 24 bits
    return low + (high - low) * unit;
}

} // namespace

std::vector<BodyDef> sphere_shower(int count, float half_width, float bottom,
                                   std::mt19937& engine) {
    assert(half_width >= 1.0F);
    constexpr float density = 1000.0F; // kg/m^3, like water
    constexpr float min_radius = 0.2F;
    constexpr float max_radius = 0.45F;
    constexpr float max_shift = 0.04F; // spheres in cells of 1 m stay apart

    const int per_row = static_cast<int>(2.0F * half_width);
    const float first = 0.5F - 0.5F * static_cast<float>(per_row);
    std::vector<Vec3> cells;
    for (int row = 0; row < per_row; ++row) {
        for (int column = 0; column < per_row; ++column) {
            cells.push_back(
                {first + static_cast<float>(column), 0.0F, first + static_cast<float>(row)});
        }
    }

    std::vector<BodyDef> spheres;
    std::size_t next = 0;
    float height = bottom + max_radius;
    for (int i = 0; i < count; ++i) {
        // Takes the cells of each layer in a random order, so that a few spheres are spread out.
        const std::size_t other = next + engine() % (cells.size() - next);
        std::swap(cells[next], cells[other]);
        const float radius = random_number(engine, min_radius, max_radius);
        const float shift_x = random_number(engine, -max_shift, max_shift);
        const float shift_z = random_number(engine, -max_shift, max_shift);
        const float volume = 4.18879F * radius * radius * radius; // 4/3 pi r^3
        spheres.push_back({.shape = Sphere{.radius = radius},
                           .mass = density * volume,
                           .pose = {.position = cells[next] + Vec3{shift_x, height, shift_z},
                                    .orientation = {}}});
        ++next;
        if (next == cells.size()) {
            next = 0;
            height += 1.0F;
        }
    }
    return spheres;
}

float highest_point(const World& world) {
    float highest = 0.0F;
    for (const RigidBody& body : world.bodies()) {
        if (const auto* sphere = std::get_if<Sphere>(&body.shape)) {
            highest = std::max(highest, body.pose.position.y + sphere->radius);
        }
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
    // Rising above one sphere can lead into another, but never back into an earlier one.
    bool moved = true;
    while (moved) {
        moved = false;
        for (const RigidBody& body : world.bodies()) {
            const auto* sphere = std::get_if<Sphere>(&body.shape);
            if (sphere == nullptr) {
                continue;
            }
            const Vec3 offset = position - body.pose.position;
            const float reach = radius + sphere->radius;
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

float safe_speed(const World& world, float radius) {
    constexpr float margin = 0.99F;
    float smallest = radius;
    for (const RigidBody& body : world.bodies()) {
        if (const auto* sphere = std::get_if<Sphere>(&body.shape)) {
            smallest = std::min(smallest, sphere->radius);
        }
    }
    return margin * smallest / world.settings().time_step;
}

} // namespace impulse::physics
