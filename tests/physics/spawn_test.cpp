#include "physics/spawn.hpp"
#include "physics_test_support.hpp"

#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>

#include <cmath>
#include <random>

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

std::vector<BodyDef> shower(int count, std::uint32_t seed) {
    std::mt19937 engine(seed);
    return sphere_shower(count, 3.0F, 4.0F, engine);
}

} // namespace

TEST_CASE("A shower has separate spheres above its bottom and inside the pit", "[spawn]") {
    const auto spheres = shower(100, 1);
    REQUIRE(spheres.size() == 100);
    for (std::size_t i = 0; i < spheres.size(); ++i) {
        const Vec3 position = spheres[i].pose.position;
        const float radius = std::get<Sphere>(spheres[i].shape).radius;
        REQUIRE(position.y - radius >= 4.0F);
        REQUIRE(std::abs(position.x) + radius <= 3.0F);
        REQUIRE(std::abs(position.z) + radius <= 3.0F);
        REQUIRE_THAT(spheres[i].mass / (radius * radius * radius), WithinRel(4188.79F, 1e-4F));
        for (std::size_t j = 0; j < i; ++j) {
            const float other = std::get<Sphere>(spheres[j].shape).radius;
            REQUIRE(length(position - spheres[j].pose.position) > radius + other);
        }
    }
}

TEST_CASE("A shower depends only on the state of the engine", "[spawn]") {
    CHECK(shower(1, 1)[0].pose == shower(50, 1)[0].pose);
    CHECK(shower(50, 1)[49].pose == shower(50, 1)[49].pose);
    CHECK(shower(1, 1)[0].pose != shower(1, 2)[0].pose);
    CHECK(shower(0, 1).empty());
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

TEST_CASE("safe_speed covers less than the smallest radius per step", "[spawn]") {
    World world;
    WorldSettings settings;
    settings.time_step = 1.0F / 100.0F;
    world.set_settings(settings);
    CHECK_THAT(safe_speed(world, 0.5F), WithinRel(49.5F, 1e-5F));
    world.add_body(sphere_at({}, 0.2F));
    CHECK_THAT(safe_speed(world, 0.5F), WithinRel(19.8F, 1e-5F));
    CHECK_THAT(safe_speed(world, 0.1F), WithinRel(9.9F, 1e-5F));
}
