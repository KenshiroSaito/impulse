#include "physics/spawn.hpp"
#include "physics/world.hpp"
#include "physics_test_support.hpp"

#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <random>
#include <span>
#include <vector>

using namespace impulse::physics;
using Catch::Matchers::WithinAbs;
using impulse::math::Quaternion;
using impulse::math::Vec3;
using impulse::test::disable_sleeping;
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

/// The largest horizontal movement of any body at any time within `steps`.
float largest_drift(World& world, int steps) {
    const std::vector<RigidBody> start(world.bodies().begin(), world.bodies().end());
    float largest = 0.0F;
    for (int step = 0; step < steps; ++step) {
        world.step();
        for (std::size_t i = 0; i < start.size(); ++i) {
            const Vec3 moved = world.bodies()[i].pose.position - start[i].pose.position;
            largest = std::max(largest, std::hypot(moved.x, moved.z));
        }
    }
    return largest;
}

/// Without sleeping, which would hide small movements.
World world_with(std::span<const BodyDef> bodies) {
    World world;
    disable_sleeping(world);
    world.add_plane({});
    for (const BodyDef& body : bodies) {
        world.add_body(body);
    }
    return world;
}

} // namespace

TEST_CASE("A tower of ten boxes stands", "[box_world][stacking]") {
    // Boxes that touch exactly, overlap a little or fall a little, straight or placed carelessly.
    for (const float gap : {0.0F, 0.005F, 0.02F, -0.004F}) {
        for (std::uint32_t seed = 0; seed < 4; ++seed) {
            const float carelessness = seed == 0 ? 0.0F : 0.001F;
            Random random(seed);
            std::vector<BodyDef> bodies = tower(10, 1.0F);
            for (std::size_t i = 0; i < bodies.size(); ++i) {
                const Vec3 shift = random.vector(carelessness);
                const float turn = random.number(-carelessness, carelessness);
                bodies[i].pose.position += {shift.x, gap * static_cast<float>(i + 1), shift.z};
                bodies[i].pose.orientation =
                    impulse::math::from_axis_angle({0.0F, 1.0F, 0.0F}, turn);
            }
            World world = world_with(bodies);
            CAPTURE(gap, seed);
            CHECK(largest_drift(world, 600) < 0.01F);
        }
    }
}

TEST_CASE("Towers of smaller boxes stand", "[box_world][stacking]") {
    // Rounding puts the boxes of 0.4 m slightly apart. The seed 17 once fell because of corners
    // that had lost contact.
    for (const float edge : {0.25F, 0.4F, 0.5F}) {
        for (const std::uint32_t seed : {0U, 1U, 17U}) {
            Random random(seed);
            std::vector<BodyDef> bodies = tower(10, edge);
            for (BodyDef& body : bodies) {
                const Vec3 shift = random.vector(seed == 0 ? 0.0F : 0.001F * edge);
                body.pose.position += {shift.x, 0.0F, shift.z};
            }
            World world = world_with(bodies);
            CAPTURE(edge, seed);
            CHECK(largest_drift(world, 600) < 0.01F);
        }
    }
}

TEST_CASE("A pyramid of 21 boxes stands", "[box_world][stacking]") {
    World world = world_with(pyramid(6, 1.0F));
    REQUIRE(world.bodies().size() == 21);
    CHECK(largest_drift(world, 1200) < 0.01F);
    for (const RigidBody& body : world.bodies()) {
        CHECK(length(body.linear_velocity) < 1e-3F);
    }
}

TEST_CASE("A pile of boxes comes to rest", "[box_world][stacking]") {
    World world;
    disable_sleeping(world);
    impulse::test::add_pit(world, 2.0F);
    std::mt19937 engine; // NOLINT(bugprone-random-generator-seed): the test must be repeatable
    for (const BodyDef& body : shower(ShowerKind::boxes, 100, 2.0F, 0.1F, engine)) {
        world.add_body(body);
    }
    run(world, 600);
    for (const RigidBody& body : world.bodies()) {
        CHECK(length(body.linear_velocity) < 0.01F);
    }
}

TEST_CASE("A tower keeps its impulses while it slides fast", "[box_world][stacking]") {
    // It moves 0.2 m per step, much more than the distance between two points that count as one.
    for (std::uint32_t seed = 1; seed <= 4; ++seed) {
        Random random(seed);
        std::vector<BodyDef> bodies = tower(5, 1.0F);
        for (BodyDef& body : bodies) {
            body.pose.orientation =
                impulse::math::from_axis_angle({0.0F, 1.0F, 0.0F}, random.number(-1e-3F, 1e-3F));
            body.angular_velocity = {0.0F, random.number(-0.01F, 0.01F), 0.0F};
            body.linear_velocity = {12.0F, 0.0F, 0.0F};
        }
        World world = world_with(bodies);
        WorldSettings settings;
        settings.sleeping = false;
        settings.friction = 0.0F;
        world.set_settings(settings);
        run(world, 30);
        for (int step = 0; step < 60; ++step) {
            world.step();
            for (const RigidBody& body : world.bodies()) {
                // Starting from zero leaves the boxes sinking into each other.
                REQUIRE(std::abs(body.linear_velocity.y) < 2e-3F);
            }
        }
    }
}

TEST_CASE("A tower keeps its impulses while it spins fast", "[box_world][stacking]") {
    // The corners move 0.1 m per step, so contacts must be recognised by their features.
    std::vector<BodyDef> bodies;
    for (int i = 0; i < 5; ++i) {
        const float width = 1.0F - 0.1F * static_cast<float>(i);
        bodies.push_back(box_at({0.0F, 0.5F + static_cast<float>(i), 0.0F}, {width, 1.0F, width}));
        bodies.back().angular_velocity = {0.0F, 10.0F, 0.0F};
    }
    World world = world_with(bodies);
    WorldSettings settings;
    settings.sleeping = false;
    settings.friction = 0.0F;
    world.set_settings(settings);
    run(world, 60);
    for (const RigidBody& body : world.bodies()) {
        CHECK(std::abs(body.linear_velocity.y) < 1e-3F);
    }
}

TEST_CASE("The ground carries the weight of a tower", "[box_world][stacking]") {
    World world = world_with(tower(10, 1.0F));
    run(world, 300);
    float impulse = 0.0F;
    for (const Contact& contact : world.contacts()) {
        impulse += contact.body_b == no_body ? contact.normal_impulse : 0.0F;
    }
    const WorldSettings& settings = world.settings();
    const float weight = 10.0F * 1000.0F * -settings.gravity.y;
    CHECK_THAT(impulse, Catch::Matchers::WithinRel(weight * settings.time_step, 1e-3F));
}

TEST_CASE("A tower survives a change of the time step", "[box_world][stacking]") {
    World world = world_with(tower(10, 1.0F));
    run(world, 300);
    WorldSettings settings = world.settings();
    settings.time_step *= 0.25F;
    world.set_settings(settings);
    world.step();
    for (const RigidBody& body : world.bodies()) {
        // With impulses for the old time step, the boxes would jump.
        CHECK(length(body.linear_velocity) < 5e-3F);
    }
}

TEST_CASE("A perfectly elastic box that lands flat keeps its height", "[box_world]") {
    World world;
    WorldSettings settings;
    settings.sleeping = false;
    settings.restitution = 1.0F;
    world.set_settings(settings);
    world.add_plane({});
    world.add_body(box_at({0.0F, 3.0F, 0.0F}, {1.0F, 1.0F, 1.0F}));
    float highest = 0.0F;
    for (int step = 0; step < 3600; ++step) {
        world.step();
        highest = step >= 3400 ? std::max(highest, world.bodies()[0].pose.position.y) : 0.0F;
    }
    CHECK_THAT(highest, WithinAbs(3.0, 0.05));
}

TEST_CASE("A box dropped flat comes to rest", "[box_world]") {
    World world;
    disable_sleeping(world);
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
        disable_sleeping(world);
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
        // Three corners are enough. The fourth can stay above the ground by less than the slop.
        REQUIRE(world.contacts().size() >= 3);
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
        settings.sleeping = false;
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
        settings.sleeping = false;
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
        settings.sleeping = false;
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
