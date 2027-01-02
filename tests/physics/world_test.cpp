#include "physics/world.hpp"
#include "physics_test_support.hpp"

#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>

#include <algorithm>
#include <chrono>
#include <cmath>

using namespace impulse::physics;
using Catch::Matchers::WithinAbs;
using Catch::Matchers::WithinRel;
using impulse::math::Transform;
using impulse::math::Vec3;
using impulse::test::disable_sleeping;
using impulse::test::Random;
using impulse::test::run;
using impulse::test::totals;

namespace {

BodyDef sphere_at(const Vec3& position, const Vec3& velocity = {}, float radius = 0.5F,
                  float mass = 1.0F) {
    return {.shape = Sphere{.radius = radius},
            .mass = mass,
            .pose = {.position = position, .orientation = {}},
            .linear_velocity = velocity,
            .angular_velocity = {}};
}

WorldSettings settings(const Vec3& gravity, float restitution, float friction,
                       float time_step = 1.0F / 60.0F) {
    return {.gravity = gravity,
            .restitution = restitution,
            .friction = friction,
            .time_step = time_step,
            .sleeping = false};
}

constexpr Vec3 earth{0.0F, -9.81F, 0.0F};

float height(const World& world) {
    return world.bodies()[0].pose.position.y;
}

} // namespace

TEST_CASE("Free fall follows semi-implicit Euler", "[world]") {
    World world;
    world.add_body(sphere_at({0.0F, 100.0F, 0.0F}, {2.0F, 0.0F, 0.0F}));
    run(world, 60);
    const RigidBody& body = world.bodies()[0];
    // The velocity changes first, so n steps fall g dt^2 n (n + 1) / 2.
    CHECK_THAT(body.pose.position.y, WithinAbs(100.0 - 9.81 * 61.0 / 120.0, 1e-3));
    CHECK_THAT(body.linear_velocity.y, WithinAbs(-9.81, 1e-4));
    CHECK_THAT(body.pose.position.x, WithinAbs(2.0, 1e-4));
}

TEST_CASE("The previous pose is the pose one step earlier", "[world]") {
    World world;
    world.add_body(sphere_at({}, {1.0F, 0.0F, 0.0F}));
    world.step();
    const Transform before = world.bodies()[0].pose;
    world.step();
    CHECK(world.bodies()[0].previous_pose == before);
    CHECK(world.bodies()[0].pose != before);
}

TEST_CASE("A static body is not moved by gravity or impacts", "[world]") {
    World world;
    world.add_body(sphere_at({}, {}, 1.0F, 0.0F));
    world.add_body(sphere_at({0.1F, 3.0F, 0.0F}));
    const Transform before = world.bodies()[0].pose;
    float lowest = 3.0F;
    for (int i = 0; i < 120; ++i) {
        world.step();
        const Vec3 position = world.bodies()[1].pose.position;
        lowest = std::min(lowest, length(position));
    }
    CHECK(world.bodies()[0].pose == before);
    CHECK(lowest > 1.4F); // the other sphere did hit it and went around it
    CHECK(world.bodies()[1].pose.position.x > 1.0F);
}

TEST_CASE("A sphere at rest on the ground stays there", "[world]") {
    World world;
    disable_sleeping(world);
    world.add_plane({});
    world.add_body(sphere_at({0.0F, 0.5F, 0.0F}));
    for (int i = 0; i < 600; ++i) {
        world.step();
        REQUIRE(std::abs(height(world) - 0.5F) <= ContactSolver::slop);
        REQUIRE(length(world.bodies()[0].linear_velocity) < 1e-3F);
    }
}

TEST_CASE("A dropped sphere comes to rest", "[world]") {
    World world;
    disable_sleeping(world);
    world.add_plane({});
    world.add_body(sphere_at({0.0F, 3.0F, 0.0F}));
    run(world, 300);
    for (int i = 0; i < 600; ++i) {
        world.step();
        // The last overlap approaches the slop without reaching it exactly.
        REQUIRE(std::abs(height(world) - 0.5F) <= ContactSolver::slop + 1e-5F);
        REQUIRE(length(world.bodies()[0].linear_velocity) < 1e-3F);
    }
}

TEST_CASE("Elastic collisions conserve momentum and energy", "[world]") {
    Random random(1);
    int impacts = 0;
    for (int i = 0; i < impulse::test::random_cases; ++i) {
        const bool head_on = i % 4 == 0;
        const float radius_a = random.number(0.2F, 1.0F);
        const float radius_b = random.number(0.2F, 1.0F);
        const float reach = radius_a + radius_b;
        const Vec3 direction = random.unit_vector();
        const Vec3 side = cross(direction, random.unit_vector());
        const Vec3 offset = head_on ? Vec3{} : side * (0.9F * reach);
        const float approach = random.number(4.0F, 10.0F);
        const float mass_a = random.number(0.5F, 5.0F);
        const float mass_b = random.number(0.5F, 5.0F);
        World world;
        world.set_settings(settings({}, 1.0F, 0.0F));
        world.add_body(sphere_at(direction * -(reach + 0.5F) + offset, direction * approach,
                                 radius_a, mass_a));
        world.add_body(sphere_at({}, {}, radius_b, mass_b));

        const auto before = totals(world.bodies());
        int contacts = 0;
        for (int step = 0; step < 120; ++step) {
            world.step();
            contacts += static_cast<int>(world.contacts().size());
        }
        const auto after = totals(world.bodies());
        const double size = std::hypot(before.momentum.x, before.momentum.y, before.momentum.z);
        REQUIRE(distance(before.momentum, after.momentum) <= 1e-4 * size);
        REQUIRE(std::abs(after.kinetic_energy - before.kinetic_energy) <=
                1e-4 * before.kinetic_energy);
        if (contacts > 0) {
            ++impacts;
            const Vec3 relative =
                world.bodies()[1].linear_velocity - world.bodies()[0].linear_velocity;
            // An elastic collision keeps the relative speed.
            REQUIRE_THAT(length(relative), WithinRel(approach, 1e-4F));
            if (head_on) {
                REQUIRE(dot(relative, direction) > 0.0F);
            }
        }
    }
    CHECK(impacts > 900);
}

TEST_CASE("A perfectly elastic ball keeps its height", "[world]") {
    for (const float time_step : {1.0F / 30.0F, 1.0F / 60.0F, 1.0F / 240.0F}) {
        World world;
        world.set_settings(settings(earth, 1.0F, 0.0F, time_step));
        world.add_plane({});
        world.add_body(sphere_at({0.0F, 2.5F, 0.0F}));
        // One minute is about 47 bounces.
        float highest = 0.0F;
        const int steps = static_cast<int>(std::lround(60.0F / time_step));
        for (int i = 0; i < steps; ++i) {
            world.step();
            if (i > steps - steps / 20) {
                highest = std::max(highest, height(world));
            }
        }
        CHECK_THAT(highest, WithinAbs(2.5, 0.01));
    }
}

TEST_CASE("Slow impacts do not bounce", "[world]") {
    const auto rebound = [](float speed) {
        World world;
        world.set_settings(settings({}, 1.0F, 0.0F));
        world.add_plane({});
        world.add_body(sphere_at({0.0F, 0.501F, 0.0F}, {0.0F, -speed, 0.0F}));
        run(world, 5);
        return world.bodies()[0].linear_velocity.y;
    };
    CHECK_THAT(rebound(0.99F), WithinAbs(0.0, 1e-6));
    CHECK_THAT(rebound(1.01F), WithinAbs(1.01, 1e-6));
}

TEST_CASE("Friction turns sliding into rolling", "[world]") {
    // Theory for a solid sphere that starts at speed v without spin: it rolls at 5/7 v after the
    // time 2/7 v / (mu g). With v = 7 and mu = 0.5 that is 5 m/s after 0.41 s.
    World world;
    world.set_settings(settings(earth, 0.0F, 0.5F));
    world.add_plane({});
    world.add_body(sphere_at({0.0F, 0.5F, 0.0F}, {7.0F, 0.0F, 0.0F}));
    run(world, 15);
    CHECK_THAT(world.bodies()[0].linear_velocity.x, WithinAbs(7.0 - 0.5 * 9.81 * 0.25, 0.1));
    run(world, 285);
    CHECK_THAT(world.bodies()[0].linear_velocity.x, WithinAbs(5.0, 0.01));
    CHECK_THAT(world.bodies()[0].angular_velocity.z, WithinAbs(-10.0, 0.02));
}

TEST_CASE("A sphere rolls down a slope at 5/7 g sin(angle)", "[world]") {
    World world;
    world.set_settings(settings(earth, 0.0F, 0.5F));
    const Plane slope{.normal = {0.6F, 0.8F, 0.0F}, .offset = 0.0F};
    const Vec3 downhill{0.8F, -0.6F, 0.0F};
    world.add_plane(slope);
    world.add_body(sphere_at(slope.normal * 0.5F));
    run(world, 60);
    CHECK_THAT(dot(world.bodies()[0].linear_velocity, downhill),
               WithinRel(5.0F / 7.0F * 9.81F * 0.6F, 1e-3F));
    CHECK_THAT(signed_distance(slope, world.bodies()[0].pose.position), WithinAbs(0.5, 0.006));
}

TEST_CASE("A fast sphere does not pass through another one", "[world]") {
    // Displacements up to the smaller radius per step, for every place where the sphere can be when
    // it reaches the target.
    const float time_step = 1.0F / 60.0F;
    for (const float target_radius : {0.25F, 0.5F, 2.0F}) {
        for (const float target_mass : {0.0F, 1.0F}) {
            for (int phase = 0; phase < 50; ++phase) {
                const float radius = 0.25F;
                const float step_length = 0.999F * radius;
                const float gap = 0.5F + step_length * static_cast<float>(phase) / 50.0F;
                World world;
                world.set_settings(settings({}, 0.0F, 0.0F, time_step));
                world.add_body(sphere_at({}, {}, target_radius, target_mass));
                world.add_body(sphere_at({-(radius + target_radius + gap), 0.0F, 0.0F},
                                         {step_length / time_step, 0.0F, 0.0F}, radius));
                run(world, 60);
                const float separation =
                    world.bodies()[0].pose.position.x - world.bodies()[1].pose.position.x;
                REQUIRE(separation >= radius + target_radius - 0.01F);
                REQUIRE(world.bodies()[1].linear_velocity.x <
                        0.6F * step_length / time_step); // it did hit the target
            }
        }
    }
}

TEST_CASE("Inside the tunnelling envelope only grazing contacts are missed", "[world]") {
    // A sphere on a straight path is inside the other for a chord of the path. When the chord is
    // shorter than one step the contact can be missed. With equal radii r and steps of length r the
    // overlap there is less than 2r - sqrt(4 - 1/4) r = 0.064 r.
    const float time_step = 1.0F / 60.0F;
    float deepest_miss = 0.0F;
    for (int row = 0; row < 200; ++row) {
        const float offset = 2.0F * static_cast<float>(row) / 200.0F;
        for (int phase = 0; phase < 20; ++phase) {
            World world;
            world.set_settings(settings({}, 0.0F, 0.0F, time_step));
            world.add_body(sphere_at({}, {}, 1.0F, 0.0F));
            world.add_body(sphere_at({-3.0F - static_cast<float>(phase) / 20.0F, offset, 0.0F},
                                     {0.999F / time_step, 0.0F, 0.0F}, 1.0F));
            bool touched = false;
            for (int step = 0; step < 10; ++step) {
                world.step();
                touched = touched || !world.contacts().empty();
            }
            if (!touched) {
                deepest_miss = std::max(deepest_miss, 2.0F - offset);
            }
        }
    }
    CHECK(deepest_miss <= 0.064F);
    CHECK(deepest_miss > 0.0F);
}

TEST_CASE("A sphere at 100 m/s does not pass through the ground", "[world]") {
    for (const float time_step : {1.0F / 30.0F, 1.0F / 60.0F, 1.0F / 240.0F}) {
        for (int phase = 0; phase < 50; ++phase) {
            World world;
            world.set_settings(settings(earth, 0.0F, 0.5F, time_step));
            world.add_plane({});
            world.add_body(sphere_at({0.0F, 5.0F + 0.07F * static_cast<float>(phase), 0.0F},
                                     {0.0F, -100.0F, 0.0F}, 0.1F));
            run(world, static_cast<int>(std::lround(3.0F / time_step)));
            REQUIRE(std::abs(height(world) - 0.1F) <= ContactSolver::slop + 1e-4F);
        }
    }
}

TEST_CASE("Spheres stay inside a pit", "[world]") {
    World world = impulse::test::sphere_pit(48, 1);
    run(world, 600);
    for (const RigidBody& body : world.bodies()) {
        const float radius = std::get<Sphere>(body.shape).radius;
        for (const Plane& plane : world.planes()) {
            REQUIRE(signed_distance(plane, body.pose.position) >= radius - 0.02F);
        }
        REQUIRE(length(body.linear_velocity) < 0.5F);
    }
}

TEST_CASE("The phases of a step are timed", "[world]") {
    World world = impulse::test::sphere_pit(48, 1);
    run(world, 120);
    const auto start = std::chrono::steady_clock::now();
    world.step();
    const std::chrono::duration<float, std::milli> elapsed =
        std::chrono::steady_clock::now() - start;
    const StepTimes& times = world.step_times();
    CHECK(times.broad_phase > 0.0F);
    CHECK(times.narrow_phase > 0.0F);
    CHECK(times.solver > 0.0F);
    CHECK(times.integration > 0.0F);
    CHECK(times.total() <= elapsed.count() * 1.001F);
}

TEST_CASE("A step of a sleeping world takes no time", "[world][sleeping]") {
    World world;
    world.add_plane({});
    world.add_body(sphere_at({0.0F, 0.5F, 0.0F}));
    run(world, 120);
    REQUIRE(world.bodies()[0].asleep);
    CHECK(world.step_times().total() == 0.0F);
}

TEST_CASE("Contacts with planes name the plane", "[world]") {
    World world;
    add_pit(world, 2.0F);
    world.add_body(sphere_at({1.5F, 0.5F, -1.5F})); // in a corner
    world.step();
    REQUIRE(world.contacts().size() == 3);
    for (const Contact& contact : world.contacts()) {
        CHECK(contact.body_b == no_body);
        CHECK(world.planes()[contact.plane].normal == contact.point.normal);
    }
}

TEST_CASE("Contacts are ordered by body ID, planes first", "[world]") {
    World world = impulse::test::sphere_pit(48, 2);
    std::size_t most = 0;
    for (int i = 0; i < 120; ++i) {
        world.step();
        const auto key = [](const Contact& contact) {
            return std::pair{contact.body_a, contact.body_b == no_body ? 0U : contact.body_b};
        };
        REQUIRE(std::ranges::is_sorted(world.contacts(), {}, key));
        most = std::max(most, world.contacts().size());
    }
    CHECK(most > 48);
}
