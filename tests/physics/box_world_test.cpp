#include "physics/simulation.hpp"
#include "physics/world.hpp"
#include "physics_test_support.hpp"

#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>

#include <algorithm>
#include <cmath>

using namespace impulse::physics;
using Catch::Matchers::WithinAbs;
using impulse::math::Quaternion;
using impulse::math::Vec3;
using impulse::test::Random;
using impulse::test::run;

namespace {

BodyDef box_at(const Vec3& position, const Vec3& size, const Quaternion& orientation = {}) {
    return {.shape = Box{.size = size},
            .mass = 1000.0F * size.x * size.y * size.z,
            .pose = {.position = position, .orientation = orientation}};
}

/// The lengths of the edges in the order of how upright they are; the first is the height.
float height_of(const RigidBody& body) {
    const Vec3 size = std::get<Box>(body.shape).size;
    const auto rotation = to_mat3(body.pose.orientation);
    return std::abs(rotation(1, 0)) * size.x + std::abs(rotation(1, 1)) * size.y +
           std::abs(rotation(1, 2)) * size.z;
}

} // namespace

TEST_CASE("A box dropped flat comes to rest", "[box_world]") {
    World world;
    world.add_plane({});
    world.add_body(box_at({0.0F, 2.0F, 0.0F}, {1.0F, 0.6F, 0.8F}));
    run(world, 300);
    for (int i = 0; i < 600; ++i) {
        world.step();
        const RigidBody& body = world.bodies()[0];
        REQUIRE(std::abs(body.pose.position.y - 0.3F) <= ContactSolver::slop + 1e-4F);
        REQUIRE(length(body.linear_velocity) < 1e-3F);
        REQUIRE(length(body.angular_velocity) < 1e-3F);
    }
}

TEST_CASE("A tumbling box comes to rest on one of its faces", "[box_world]") {
    Random random(1);
    for (int i = 0; i < 50; ++i) {
        World world;
        world.add_plane({});
        const Vec3 size{random.number(0.4F, 1.0F), random.number(0.4F, 1.0F),
                        random.number(0.4F, 1.0F)};
        BodyDef box = box_at({0.0F, 2.0F, 0.0F}, size, random.rotation());
        box.linear_velocity = random.vector(2.0F);
        box.angular_velocity = random.vector(5.0F);
        world.add_body(box);
        run(world, 600);
        const RigidBody& body = world.bodies()[0];
        REQUIRE(length(body.linear_velocity) < 1e-3F);
        REQUIRE(length(body.angular_velocity) < 1e-3F);
        REQUIRE(world.contacts().size() == 4);
        const float height = height_of(body);
        REQUIRE(std::abs(body.pose.position.y - 0.5F * height) <= ContactSolver::slop + 1e-4F);
        REQUIRE(std::min({std::abs(height - size.x), std::abs(height - size.y),
                          std::abs(height - size.z)}) <= 1e-2F);
    }
}

TEST_CASE("Friction holds a box on a slope up to the friction angle", "[box_world]") {
    // tan(angle) is 0.5 on this slope.
    const float hypotenuse = std::sqrt(1.25F);
    const Plane slope{.normal = {0.5F / hypotenuse, 1.0F / hypotenuse, 0.0F}, .offset = 0.0F};
    const Vec3 downhill{1.0F / hypotenuse, -0.5F / hypotenuse, 0.0F};
    const Quaternion orientation =
        impulse::math::from_axis_angle({0.0F, 0.0F, 1.0F}, -std::atan(0.5F));
    const auto speed_after_one_second = [&](float friction) {
        World world;
        WorldSettings settings;
        settings.friction = friction;
        world.set_settings(settings);
        world.add_plane(slope);
        world.add_body(box_at(slope.normal * 0.25F, {1.0F, 0.5F, 1.0F}, orientation));
        run(world, 60);
        return dot(world.bodies()[0].linear_velocity, downhill);
    };
    CHECK_THAT(speed_after_one_second(0.55F), WithinAbs(0.0, 1e-3));
    // It slides with g (sin(angle) - mu cos(angle)).
    const float expected = 9.81F * (0.5F - 0.3F) / hypotenuse;
    CHECK_THAT(speed_after_one_second(0.3F), WithinAbs(static_cast<double>(expected), 0.02));
}

TEST_CASE("Colliding boxes conserve momentum and hardly ever gain energy", "[box_world]") {
    Random random(2);
    int impacts = 0;
    int gains = 0;
    for (int i = 0; i < 300; ++i) {
        World world;
        WorldSettings settings;
        settings.gravity = {};
        settings.restitution = random.number(0.0F, 1.0F);
        world.set_settings(settings);
        for (const float side : {-1.0F, 1.0F}) {
            const Vec3 size{random.number(0.4F, 1.0F), random.number(0.4F, 1.0F),
                            random.number(0.4F, 1.0F)};
            BodyDef box = box_at(Vec3{side * 1.5F, 0.0F, 0.0F} + random.vector(0.2F), size,
                                 random.rotation());
            box.linear_velocity = {-side * 3.0F, 0.0F, 0.0F};
            box.angular_velocity = random.vector(2.0F);
            world.add_body(box);
        }
        auto before = impulse::test::totals(world.bodies());
        for (int step = 0; step < 60; ++step) {
            world.step();
            const auto after = impulse::test::totals(world.bodies());
            const double mass = 1.0 / static_cast<double>(world.bodies()[0].inverse_mass);
            REQUIRE(distance(before.momentum, after.momentum) <= 1e-5 * mass);
            // Known limits of the method: restitution together with friction, and corrections that
            // turn a body, can add a little energy.
            REQUIRE(after.kinetic_energy <= before.kinetic_energy * 1.15);
            gains += after.kinetic_energy > before.kinetic_energy * 1.001 ? 1 : 0;
            impacts += world.contacts().empty() ? 0 : 1;
            before = after;
        }
    }
    CHECK(impacts > 200);
    CHECK(gains * 100 < impacts);
}

TEST_CASE("Boxes and spheres stay inside a pit", "[box_world]") {
    World world;
    impulse::test::add_pit(world, 2.0F);
    Random random(3);
    for (int i = 0; i < 48; ++i) {
        const int layer = i / 16;
        const Vec3 cell{static_cast<float>(i % 4) - 1.5F, static_cast<float>(layer) + 0.6F,
                        static_cast<float>(i / 4 % 4) - 1.5F};
        if (i % 2 == 0) {
            const Vec3 size{random.number(0.3F, 0.55F), random.number(0.3F, 0.55F),
                            random.number(0.3F, 0.55F)};
            world.add_body(box_at(cell, size, random.rotation()));
        } else {
            world.add_body({.shape = Sphere{.radius = 0.35F},
                            .mass = 180.0F,
                            .pose = {.position = cell, .orientation = {}}});
        }
    }
    run(world, 600);
    for (const RigidBody& body : world.bodies()) {
        for (const Plane& plane : world.planes()) {
            const Manifold manifold = collide(body.shape, body.pose, plane);
            for (const ContactPoint& point : manifold.points()) {
                REQUIRE(point.depth <= 0.03F);
            }
        }
        REQUIRE(length(body.linear_velocity) < 1.0F);
    }
}

TEST_CASE("A fast box does not pass through another one", "[box_world]") {
    constexpr float seconds = 1.0F / 60.0F;
    for (int phase = 0; phase < 50; ++phase) {
        World world;
        WorldSettings settings;
        settings.gravity = {};
        settings.restitution = 0.0F;
        world.set_settings(settings);
        world.add_body(box_at({}, {0.4F, 1.0F, 1.0F}));
        BodyDef fast =
            box_at({-1.0F - 0.004F * static_cast<float>(phase), 0.0F, 0.0F}, {0.4F, 0.4F, 0.4F});
        fast.linear_velocity = {0.99F * 0.2F / seconds, 0.0F, 0.0F}; // half its size per step
        world.add_body(fast);
        run(world, 60);
        REQUIRE(world.bodies()[0].pose.position.x - world.bodies()[1].pose.position.x >= 0.39F);
    }
}

TEST_CASE("Boxes are simulated deterministically", "[box_world][determinism]") {
    const auto simulate = [] {
        World world;
        impulse::test::add_pit(world, 2.0F);
        Random random(4);
        for (int i = 0; i < 32; ++i) {
            const Vec3 position{static_cast<float>(i % 3) - 1.0F,
                                0.6F + static_cast<float>(i) * 0.4F,
                                static_cast<float>(i % 2) - 0.5F};
            world.add_body(box_at(position, {0.5F, 0.4F, 0.6F}, random.rotation()));
        }
        run(world, 300);
        return state_hash(world);
    };
    CHECK(simulate() == simulate());
}
