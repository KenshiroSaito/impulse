#pragma once

#include "../math/math_test_support.hpp"
#include "physics/world.hpp"

#include <span>
#include <variant>

namespace impulse::test {

/// Three doubles, so that sums over bodies do not add rounding errors of their own.
struct Sum {
    double x = 0.0;
    double y = 0.0;
    double z = 0.0;

    void add(const math::Vec3& v, double scale) {
        x += static_cast<double>(v.x) * scale;
        y += static_cast<double>(v.y) * scale;
        z += static_cast<double>(v.z) * scale;
    }
};

inline double distance(const Sum& a, const Sum& b) {
    return std::hypot(a.x - b.x, a.y - b.y, a.z - b.z);
}

inline double squared(const math::Vec3& v) {
    Sum s;
    s.add(v, 1.0);
    return s.x * s.x + s.y * s.y + s.z * s.z;
}

/// Of the bodies that are not static.
struct Totals {
    Sum momentum;
    Sum angular_momentum; // about the origin
    double kinetic_energy = 0.0;
};

inline Totals totals(std::span<const physics::RigidBody> bodies) {
    Totals result;
    for (const physics::RigidBody& body : bodies) {
        if (body.is_static()) {
            continue;
        }
        const double mass = 1.0 / static_cast<double>(body.inverse_mass);
        // In body space, where the inertia is diagonal.
        const math::Vec3 spin =
            math::rotate(math::conjugate(body.pose.orientation), body.angular_velocity);
        const math::Vec3 local{spin.x / body.inverse_inertia.x, spin.y / body.inverse_inertia.y,
                               spin.z / body.inverse_inertia.z};
        result.momentum.add(body.linear_velocity, mass);
        result.angular_momentum.add(math::cross(body.pose.position, body.linear_velocity), mass);
        result.angular_momentum.add(math::rotate(body.pose.orientation, local), 1.0);
        result.kinetic_energy += 0.5 * (mass * squared(body.linear_velocity) +
                                        static_cast<double>(math::dot(spin, local)));
    }
    return result;
}

/// A square pit around the origin.
inline void add_pit(physics::World& world, float half_width) {
    world.add_plane({.normal = {0.0F, 1.0F, 0.0F}, .offset = 0.0F});
    world.add_plane({.normal = {1.0F, 0.0F, 0.0F}, .offset = -half_width});
    world.add_plane({.normal = {-1.0F, 0.0F, 0.0F}, .offset = -half_width});
    world.add_plane({.normal = {0.0F, 0.0F, 1.0F}, .offset = -half_width});
    world.add_plane({.normal = {0.0F, 0.0F, -1.0F}, .offset = -half_width});
}

/// Random spheres that do not overlap, in layers of 4 x 4 above a pit with a half width of 2 m.
inline physics::World sphere_pit(int count, std::uint32_t seed) {
    physics::World world;
    add_pit(world, 2.0F);
    Random random(seed);
    for (int i = 0; i < count; ++i) {
        const float radius = random.number(0.2F, 0.45F);
        const math::Vec3 jitter = random.vector(0.04F);
        const int layer = i / 16;
        const math::Vec3 cell{static_cast<float>(i % 4), static_cast<float>(layer),
                              static_cast<float>(i / 4 % 4)};
        world.add_body({.shape = physics::Sphere{.radius = radius},
                        .mass = 4000.0F * radius * radius * radius,
                        .pose = {.position = cell + math::Vec3{-1.5F, 0.5F, -1.5F} + jitter,
                                 .orientation = {}},
                        .angular_velocity = random.vector(3.0F)});
    }
    return world;
}

/// Keeps bodies at rest awake, to test how still the solver holds them.
inline void disable_sleeping(physics::World& world) {
    physics::WorldSettings settings = world.settings();
    settings.sleeping = false;
    world.set_settings(settings);
}

inline void run(physics::World& world, int steps) {
    for (int i = 0; i < steps; ++i) {
        world.step();
    }
}

} // namespace impulse::test
