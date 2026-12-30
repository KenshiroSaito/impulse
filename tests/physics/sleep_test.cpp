#include "physics/islands.hpp"
#include "physics/spawn.hpp"
#include "physics/world.hpp"
#include "physics_test_support.hpp"

#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <iterator>
#include <random>
#include <vector>

using namespace impulse::physics;
using Catch::Matchers::WithinAbs;
using impulse::math::Vec3;
using impulse::test::Random;
using impulse::test::run;

namespace {

/// Two towers that do not touch each other: the bodies 0 to 9 and 10 to 19.
World two_towers() {
    World world;
    world.add_plane({});
    for (const float x : {0.0F, 5.0F}) {
        for (BodyDef body : tower(10, 1.0F)) {
            body.pose.position.x += x;
            world.add_body(body);
        }
    }
    return world;
}

std::ptrdiff_t asleep_in(const World& world, std::size_t first, std::size_t count) {
    return std::ranges::count_if(world.bodies().subspan(first, count), &RigidBody::asleep);
}

BodyDef sphere_at(const Vec3& position, const Vec3& velocity = {}, float mass = 100.0F) {
    return {.shape = Sphere{.radius = 0.3F},
            .mass = mass,
            .pose = {.position = position, .orientation = {}},
            .linear_velocity = velocity};
}

Contact touch(BodyId a, BodyId b) {
    Contact contact;
    contact.body_a = a;
    contact.body_b = b;
    return contact;
}

float top_drift(const World& world) {
    const Vec3 top = world.bodies()[9].pose.position;
    return std::hypot(top.x, top.z);
}

} // namespace

TEST_CASE("Islands are the bodies that touch directly or through others", "[islands]") {
    std::vector<RigidBody> bodies(8, make_body({}));
    bodies[4] = make_body({.shape = Box{}, .mass = 0.0F});
    std::vector<BodyId> islands;
    // 5-6-1 and 0-3 through 7. The static body 4 touches 2, 3 and 5, and 2 and 0 touch a plane.
    find_islands(bodies,
                 std::vector{touch(0, no_body), touch(0, 7), touch(1, 6), touch(2, no_body),
                             touch(2, 4), touch(3, 4), touch(3, 7), touch(4, 5), touch(5, 6)},
                 islands);
    CHECK(islands == std::vector<BodyId>{0, 1, 2, 0, 4, 1, 1, 0});
    find_islands(bodies, {}, islands);
    CHECK(islands == std::vector<BodyId>{0, 1, 2, 3, 4, 5, 6, 7});
}

TEST_CASE("Islands do not depend on the order of the contacts", "[islands]") {
    Random random(1);
    std::mt19937 engine; // NOLINT(bugprone-random-generator-seed): the test must be repeatable
    for (int i = 0; i < 200; ++i) {
        const std::vector<RigidBody> bodies(40, make_body({}));
        std::vector<Contact> contacts;
        for (int j = 0; j < 30; ++j) {
            const auto a = static_cast<BodyId>(engine() % 39);
            contacts.push_back(touch(a, static_cast<BodyId>(a + 1 + engine() % (39 - a))));
        }
        // Spreads the smallest ID along the contacts until nothing changes.
        std::vector<BodyId> expected(40);
        for (BodyId id = 0; id < 40; ++id) {
            expected[id] = id;
        }
        for (int round = 0; round < 40; ++round) {
            for (const Contact& contact : contacts) {
                const BodyId smallest =
                    std::min(expected[contact.body_a], expected[contact.body_b]);
                expected[contact.body_a] = smallest;
                expected[contact.body_b] = smallest;
            }
        }
        std::vector<BodyId> islands;
        find_islands(bodies, contacts, islands);
        REQUIRE(islands == expected);
    }
}

TEST_CASE("A tower of ten boxes falls asleep within three seconds", "[sleeping]") {
    // Exactly placed, or a little apart so that the boxes fall first.
    for (const float gap : {0.0F, 0.02F}) {
        World world;
        world.add_plane({});
        for (BodyDef body : tower(10, 1.0F)) {
            body.pose.position.y += gap * (body.pose.position.y + 0.5F);
            world.add_body(body);
        }
        int steps = 0;
        while (asleep_in(world, 0, 10) == 0 && steps < 1000) {
            world.step();
            ++steps;
        }
        CAPTURE(gap, steps);
        CHECK(steps <= 180);
        CHECK(steps >= 30); // the delay of half a second
        CHECK(asleep_in(world, 0, 10) == 10);
        CHECK(top_drift(world) < 0.01F);
    }
}

TEST_CASE("Sleeping bodies stay exactly where they are", "[sleeping]") {
    World world = two_towers();
    run(world, 180);
    REQUIRE(asleep_in(world, 0, 20) == 20);
    const auto hash = state_hash(world);
    const std::size_t contacts = world.contacts().size();
    CHECK(contacts == 80);
    // While everything sleeps, and while something else moves.
    run(world, 60);
    CHECK(state_hash(world) == hash);
    world.add_body(sphere_at({-20.0F, 0.3F, 0.0F}, {-3.0F, 0.0F, 0.0F}));
    run(world, 60);
    CHECK(asleep_in(world, 0, 20) == 20);
    CHECK(world.contacts().size() == contacts + 1);
    for (const RigidBody& body : world.bodies().first(20)) {
        CHECK(body.pose == body.previous_pose);
        CHECK(body.linear_velocity == Vec3{});
        CHECK(body.angular_velocity == Vec3{});
    }
}

TEST_CASE("Pushing the bottom box wakes its whole tower and no other", "[sleeping]") {
    for (const BodyId pushed : {0U, 5U, 9U}) { // and the same for other boxes
        World world = two_towers();
        run(world, 180);
        REQUIRE(asleep_in(world, 0, 20) == 20);
        world.apply_impulse(pushed, {1.0F, 0.0F, 0.0F}, world.bodies()[pushed].pose.position);
        world.step();
        CAPTURE(pushed);
        CHECK(asleep_in(world, 0, 10) == 0);
        CHECK(asleep_in(world, 10, 10) == 10);
        CHECK(world.contacts().size() == 80);

        // The impulses were kept, so the tower goes on standing and falls asleep again.
        float fastest = 0.0F;
        for (int i = 0; i < 25; ++i) {
            world.step();
            for (const RigidBody& body : world.bodies()) {
                fastest = std::max(fastest, length(body.linear_velocity));
            }
        }
        CHECK(fastest < 1.5e-3F);
        CHECK(asleep_in(world, 0, 10) == 0);
        run(world, 30);
        CHECK(asleep_in(world, 0, 20) == 20);
        CHECK(top_drift(world) < 0.01F);
    }
}

TEST_CASE("A strong push moves a sleeping body", "[sleeping]") {
    World world = two_towers();
    run(world, 180);
    REQUIRE(asleep_in(world, 0, 20) == 20);
    // Friction would stop the top box after 2.5 m, so it falls off its tower.
    const RigidBody& top = world.bodies()[9];
    world.apply_impulse(9, {0.0F, 0.0F, 5.0F / top.inverse_mass}, top.pose.position);
    run(world, 300);
    CHECK(top.pose.position.y < 2.0F);
    CHECK(world.bodies()[19].pose.position.y > 9.4F);
}

TEST_CASE("An impulse changes the velocities of the body it is applied to", "[world]") {
    Random random(2);
    World world;
    world.add_body({.shape = Box{.size = {1.0F, 2.0F, 3.0F}},
                    .mass = 4.0F,
                    .pose = {.position = {1.0F, 2.0F, 3.0F}, .orientation = random.rotation()}});
    world.add_body({.shape = Box{}, .mass = 0.0F});
    const auto before = impulse::test::totals(world.bodies());
    const Vec3 impulse{3.0F, -1.0F, 2.0F};
    const Vec3 point{1.5F, 2.5F, 2.0F};
    world.apply_impulse(0, impulse, point);
    world.apply_impulse(1, impulse, point);
    const auto after = impulse::test::totals(world.bodies());
    impulse::test::Sum momentum = before.momentum;
    momentum.add(impulse, 1.0);
    impulse::test::Sum angular_momentum = before.angular_momentum;
    angular_momentum.add(cross(point, impulse), 1.0);
    CHECK(distance(after.momentum, momentum) <= 1e-5);
    CHECK(distance(after.angular_momentum, angular_momentum) <= 1e-4);
    CHECK(world.bodies()[1].linear_velocity == Vec3{});
}

TEST_CASE("A moving body wakes the island that it touches", "[sleeping]") {
    World world = two_towers();
    run(world, 180);
    REQUIRE(asleep_in(world, 0, 20) == 20);
    World awake = world;
    impulse::test::disable_sleeping(awake);
    for (World* each : {&world, &awake}) {
        each->add_body(sphere_at({-3.0F, 10.3F, 0.0F}, {5.0F, 0.0F, 0.0F}));
    }
    int steps = 0;
    while (asleep_in(world, 0, 10) == 10 && steps < 120) {
        world.step();
        awake.step();
        ++steps;
        const Vec3 gap = world.bodies()[20].pose.position - world.bodies()[9].pose.position;
        REQUIRE((asleep_in(world, 0, 10) == 0 || gap.x < -0.75F));
    }
    CHECK(asleep_in(world, 0, 10) == 0);
    CHECK(asleep_in(world, 10, 10) == 10);
    // The top box reacts as if it had never slept.
    const Vec3 velocity = world.bodies()[9].linear_velocity;
    CHECK(velocity.x > 0.1F);
    CHECK(length(velocity - awake.bodies()[9].linear_velocity) < 1e-3F);
}

TEST_CASE("One moving body keeps its island awake", "[sleeping]") {
    BodyDef support{.shape = Box{.size = {4.0F, 1.0F, 4.0F}}, .mass = 1000.0F};
    support.pose.position = {0.0F, 0.5F, 0.0F};
    BodyDef spinning = sphere_at({0.0F, 1.3F, 0.0F});
    spinning.angular_velocity = {0.0F, 1.0F, 0.0F}; // nothing slows a spin about this axis
    for (const bool support_first : {true, false}) {
        World world;
        world.add_plane({});
        world.add_body(support_first ? support : spinning);
        world.add_body(support_first ? spinning : support);
        world.add_body(sphere_at({5.0F, 0.3F, 0.0F}));
        run(world, 300);
        CHECK_FALSE(world.bodies()[0].asleep);
        CHECK_FALSE(world.bodies()[1].asleep);
        CHECK(world.bodies()[2].asleep);
    }
}

TEST_CASE("Only bodies below the speed limit fall asleep", "[sleeping]") {
    const auto falls_asleep = [](const Vec3& velocity, const Vec3& spin) {
        World world;
        WorldSettings settings;
        settings.gravity = {};
        world.set_settings(settings);
        BodyDef body = sphere_at({}, velocity);
        body.angular_velocity = spin;
        world.add_body(body);
        run(world, 120);
        return world.bodies()[0].asleep;
    };
    constexpr float limit = World::still_speed;
    CHECK(falls_asleep({0.9F * limit, 0.0F, 0.0F}, {}));
    CHECK_FALSE(falls_asleep({1.1F * limit, 0.0F, 0.0F}, {}));
    CHECK(falls_asleep({}, {0.0F, 0.9F * limit / 0.3F, 0.0F})); // the radius is 0.3 m
    CHECK_FALSE(falls_asleep({}, {0.0F, 1.1F * limit / 0.3F, 0.0F}));
}

TEST_CASE("Changing the settings wakes everything", "[sleeping]") {
    World world = two_towers();
    run(world, 180);
    REQUIRE(asleep_in(world, 0, 20) == 20);
    WorldSettings settings;
    settings.gravity = {0.0F, 1.0F, 0.0F};
    world.set_settings(settings);
    run(world, 60);
    for (const RigidBody& body : world.bodies()) {
        CHECK(body.linear_velocity.y > 0.5F);
    }
}

TEST_CASE("Without sleeping nothing falls asleep", "[sleeping]") {
    World world = two_towers();
    run(world, 180);
    REQUIRE(asleep_in(world, 0, 20) == 20);
    impulse::test::disable_sleeping(world);
    CHECK(asleep_in(world, 0, 20) == 0);
    run(world, 300);
    CHECK(asleep_in(world, 0, 20) == 0);
    CHECK(top_drift(world) < 0.01F);
}

TEST_CASE("New planes and static bodies wake everything", "[sleeping]") {
    for (const bool plane : {true, false}) {
        World world;
        world.add_plane({});
        world.add_body(sphere_at({0.0F, 0.3F, 0.0F}));
        run(world, 120);
        REQUIRE(world.bodies()[0].asleep);
        // Either one overlaps the sphere and pushes it out.
        if (plane) {
            world.add_plane({.normal = {1.0F, 0.0F, 0.0F}, .offset = -0.2F});
        } else {
            world.add_body({.shape = Sphere{.radius = 1.0F},
                            .mass = 0.0F,
                            .pose = {.position = {-1.2F, 0.3F, 0.0F}, .orientation = {}}});
        }
        run(world, 120);
        CHECK_THAT(world.bodies()[0].pose.position.x,
                   WithinAbs(0.1 - static_cast<double>(ContactSolver::slop), 2e-3));
    }
}

TEST_CASE("Kept contacts are the same as new ones", "[sleeping][determinism]") {
    World world;
    impulse::test::add_pit(world, 2.0F);
    std::mt19937 engine; // NOLINT(bugprone-random-generator-seed): the test must be repeatable
    const std::vector<BodyDef> bodies = shower(ShowerKind::mixed, 60, 2.0F, 0.1F, engine);
    int mixed_steps = 0;
    for (int step = 0; step < 900; ++step) {
        // One after the other, so that islands fall asleep and wake up again.
        if (step % 15 == 0) {
            world.add_body(bodies[static_cast<std::size_t>(step) / 15]);
        }
        world.step();
        const auto asleep = asleep_in(world, 0, world.bodies().size());
        mixed_steps += asleep > 0 && asleep < std::ssize(world.bodies()) ? 1 : 0;

        // Contacts belong to the poses before the bodies moved.
        std::size_t next = 0;
        const auto expect = [&](BodyId a, BodyId b, std::uint32_t plane, const Manifold& manifold) {
            for (const ContactPoint& point : manifold.points()) {
                REQUIRE(next < world.contacts().size());
                const Contact& contact = world.contacts()[next++];
                REQUIRE(contact.body_a == a);
                REQUIRE(contact.body_b == b);
                REQUIRE(contact.plane == plane);
                REQUIRE(contact.point.position == point.position);
                REQUIRE(contact.point.feature == point.feature);
            }
        };
        for (BodyId a = 0; a < world.bodies().size(); ++a) {
            const RigidBody& body_a = world.bodies()[a];
            for (std::uint32_t plane = 0; plane < world.planes().size(); ++plane) {
                expect(a, no_body, plane,
                       collide(body_a.shape, body_a.previous_pose, world.planes()[plane]));
            }
            for (BodyId b = a + 1; b < world.bodies().size(); ++b) {
                const RigidBody& body_b = world.bodies()[b];
                expect(a, b, 0,
                       collide(body_a.shape, body_a.previous_pose, body_b.shape,
                               body_b.previous_pose));
            }
        }
        REQUIRE(next == world.contacts().size());
    }
    CHECK(mixed_steps > 100);
}

TEST_CASE("Sleeping is deterministic", "[sleeping][determinism]") {
    const auto simulate = [] {
        World world = two_towers();
        run(world, 180);
        world.apply_impulse(3, {4000.0F, 0.0F, 500.0F}, world.bodies()[3].pose.position);
        run(world, 300);
        return state_hash(world);
    };
    CHECK(simulate() == simulate());
}
