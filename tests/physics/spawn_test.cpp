#include "physics/spawn.hpp"
#include "physics_test_support.hpp"

#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>

#include <cmath>
#include <random>
#include <variant>
#include <vector>

using namespace impulse::physics;
using Catch::Matchers::WithinAbs;
using Catch::Matchers::WithinRel;
using impulse::math::Vec3;

namespace {

BodyDef sphere_at(const Vec3& position, float radius) {
    return {.shape = Sphere{.radius = radius},
            .mass = 1.0F,
            .pose = {.position = position, .orientation = {}}};
}

std::vector<BodyDef> seeded_shower(ShowerKind kind, int count, std::uint32_t seed) {
    std::mt19937 engine(seed);
    return shower(kind, count, 3.0F, 4.0F, engine);
}

} // namespace

TEST_CASE("A shower has separate bodies above its bottom and inside the pit", "[spawn]") {
    for (const ShowerKind kind : {ShowerKind::spheres, ShowerKind::boxes, ShowerKind::mixed}) {
        const auto bodies = seeded_shower(kind, 100, 1);
        REQUIRE(bodies.size() == 100);
        std::size_t boxes = 0;
        for (std::size_t i = 0; i < bodies.size(); ++i) {
            const Vec3 position = bodies[i].pose.position;
            const float radius = bounding_radius(bodies[i].shape);
            boxes += std::holds_alternative<Box>(bodies[i].shape) ? 1U : 0U;
            REQUIRE(position.y - radius >= 4.0F);
            REQUIRE(std::abs(position.x) + radius <= 3.0F);
            REQUIRE(std::abs(position.z) + radius <= 3.0F);
            REQUIRE_THAT(length(bodies[i].pose.orientation), WithinAbs(1.0, 1e-6));
            for (std::size_t j = 0; j < i; ++j) {
                REQUIRE(length(position - bodies[j].pose.position) >
                        radius + bounding_radius(bodies[j].shape));
            }
        }
        if (kind == ShowerKind::mixed) {
            CHECK(boxes > 30);
            CHECK(boxes < 70);
        } else {
            CHECK(boxes == (kind == ShowerKind::boxes ? 100U : 0U));
        }
    }
}

TEST_CASE("The bodies of a shower have the density of water", "[spawn]") {
    for (const BodyDef& body : seeded_shower(ShowerKind::mixed, 100, 1)) {
        float volume = 0.0F;
        if (const auto* box = std::get_if<Box>(&body.shape)) {
            volume = box->size.x * box->size.y * box->size.z;
        } else {
            volume = 4.18879F * std::pow(std::get<Sphere>(body.shape).radius, 3.0F);
        }
        REQUIRE_THAT(body.mass / volume, WithinRel(1000.0F, 1e-4F));
    }
}

TEST_CASE("A shower depends only on the state of the engine", "[spawn]") {
    const auto pose = [](int count, std::uint32_t seed, std::size_t index) {
        return seeded_shower(ShowerKind::mixed, count, seed)[index].pose;
    };
    CHECK(pose(1, 1, 0) == pose(50, 1, 0));
    CHECK(pose(50, 1, 49) == pose(50, 1, 49));
    CHECK(pose(1, 1, 0) != pose(1, 2, 0));
    CHECK(seeded_shower(ShowerKind::mixed, 0, 1).empty());
}

TEST_CASE("highest_point is the top of the highest sphere", "[spawn]") {
    World world;
    CHECK(highest_point(world) == 0.0F);
    world.add_body(sphere_at({0.0F, 3.0F, 0.0F}, 0.5F));
    world.add_body(sphere_at({0.0F, 2.5F, 9.0F}, 1.5F));
    CHECK(highest_point(world) == 4.0F);
}

TEST_CASE("free_position keeps a place that is free", "[spawn]") {
    World world;
    impulse::test::add_pit(world, 2.0F);
    world.add_body(sphere_at({0.0F, 1.0F, 0.0F}, 0.5F));
    const Vec3 wanted{1.2F, 1.0F, 0.0F};
    CHECK(free_position(world, wanted, 0.5F) == wanted);
}

TEST_CASE("free_position moves out of planes and above spheres", "[spawn]") {
    World world;
    impulse::test::add_pit(world, 2.0F);
    // A tower without room for another sphere between the two.
    world.add_body(sphere_at({1.5F, 2.0F, 0.0F}, 0.5F));
    world.add_body(sphere_at({1.5F, 0.5F, 0.0F}, 0.5F));
    const Vec3 position = free_position(world, {7.0F, -3.0F, 0.0F}, 0.5F);
    CHECK_THAT(position.x, WithinAbs(1.5, 0.002));
    CHECK_THAT(position.y, WithinAbs(3.0, 0.003));

    const BodyId added = world.add_body(sphere_at(position, 0.5F));
    world.step();
    for (const Contact& contact : world.contacts()) {
        CHECK((contact.body_a != added && contact.body_b != added));
    }
}

TEST_CASE("Spheres spawned at the same place never overlap", "[spawn]") {
    World world;
    impulse::test::add_pit(world, 2.0F);
    impulse::test::Random random(1);
    for (int i = 0; i < 50; ++i) {
        const float radius = random.number(0.1F, 1.0F);
        world.add_body(sphere_at(free_position(world, random.vector(2.0F), radius), radius));
    }
    world.step();
    CHECK(world.contacts().empty());
}

TEST_CASE("safe_speed covers less than the smallest inner radius per step", "[spawn]") {
    World world;
    WorldSettings settings;
    settings.time_step = 1.0F / 100.0F;
    world.set_settings(settings);
    const Shape large = Sphere{.radius = 0.5F};
    CHECK_THAT(safe_speed(world, large), WithinRel(49.5F, 1e-5F));
    world.add_body(sphere_at({}, 0.2F));
    CHECK_THAT(safe_speed(world, large), WithinRel(19.8F, 1e-5F));
    CHECK_THAT(safe_speed(world, Sphere{.radius = 0.1F}), WithinRel(9.9F, 1e-5F));
    // A thin box can be passed most easily through its narrow side.
    CHECK_THAT(safe_speed(world, Box{.size = {2.0F, 0.1F, 1.0F}}), WithinRel(4.95F, 1e-5F));
    world.add_body({.shape = Box{.size = {2.0F, 0.1F, 1.0F}}, .mass = 1.0F});
    CHECK_THAT(safe_speed(world, large), WithinRel(4.95F, 1e-5F));
}

TEST_CASE("A tower and a pyramid stand on the ground without gaps", "[spawn]") {
    const std::vector<BodyDef> boxes = tower(3, 0.5F);
    REQUIRE(boxes.size() == 3);
    CHECK(boxes[0].pose.position == impulse::math::Vec3{0.0F, 0.25F, 0.0F});
    CHECK(boxes[2].pose.position == impulse::math::Vec3{0.0F, 1.25F, 0.0F});
    CHECK(boxes[0].mass == 125.0F);

    const std::vector<BodyDef> wall = pyramid(3, 1.0F);
    REQUIRE(wall.size() == 6);
    CHECK(wall[0].pose.position.x == -wall[2].pose.position.x);
    CHECK(wall[1].pose.position.x - wall[0].pose.position.x > 1.0F); // side by side
    CHECK(wall[3].pose.position.y == 1.5F);
    CHECK(wall[5].pose.position == impulse::math::Vec3{0.0F, 2.5F, 0.0F});
}
