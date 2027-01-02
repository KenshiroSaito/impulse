#include "physics/broad_phase.hpp"
#include "physics_test_support.hpp"

#include <catch2/catch_test_macros.hpp>
#include <catch2/generators/catch_generators.hpp>
#include <catch2/generators/catch_generators_range.hpp>

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <random>
#include <span>
#include <vector>

using namespace impulse::physics;
using impulse::math::Vec3;
using impulse::test::Random;

namespace {

/// Compares every body with every other one.
std::vector<BodyPair> brute_force(std::span<const RigidBody> bodies) {
    std::vector<BodyPair> pairs;
    for (BodyId a = 0; a < bodies.size(); ++a) {
        for (BodyId b = a + 1; b < bodies.size(); ++b) {
            if ((bodies[a].is_active() || bodies[b].is_active()) &&
                overlaps(bounding_box(bodies[a].shape, bodies[a].pose),
                         bounding_box(bodies[b].shape, bodies[b].pose))) {
                pairs.push_back({.a = a, .b = b});
            }
        }
    }
    return pairs;
}

RigidBody random_body(Random& random, float half_width) {
    BodyDef def;
    if (random.number(0.0F, 1.0F) < 0.5F) {
        def.shape = Sphere{.radius = random.number(0.05F, 1.0F)};
    } else {
        def.shape = Box{.size = {random.number(0.1F, 2.0F), random.number(0.1F, 2.0F),
                                 random.number(0.1F, 2.0F)}};
    }
    def.mass = random.number(0.0F, 1.0F) < 0.1F ? 0.0F : 1.0F;
    def.pose = {.position = random.vector(half_width), .orientation = random.rotation()};
    return make_body(def);
}

} // namespace

TEST_CASE("The broad phase finds the same pairs as brute force", "[broad_phase]") {
    const auto seed = GENERATE(Catch::Generators::range(0U, 8U));
    Random random(seed);
    const float half_width = random.number(2.0F, 8.0F);
    const float step = random.number(0.001F, 0.2F); // below and above the margin
    BroadPhase broad_phase;
    std::vector<RigidBody> bodies;
    std::size_t pairs = 0;
    for (int i = 0; i < 200; ++i) {
        if (i % 10 == 0 && i < 150) {
            for (int added = 0; added < 15; ++added) {
                bodies.push_back(random_body(random, half_width));
            }
        }
        for (RigidBody& body : bodies) {
            const float choice = random.number(0.0F, 1.0F);
            if (choice < 0.02F) {
                body.asleep = !body.asleep;
            }
            if (!body.is_active()) {
                continue;
            }
            body.pose.position += random.vector(step);
            if (choice > 0.5F) {
                body.pose.orientation = impulse::math::normalize(body.pose.orientation +
                                                                 random.rotation() * (step * 0.5F));
            }
            if (choice > 0.995F) {
                body.pose.position = random.vector(half_width);
            }
        }
        const std::span<const BodyPair> found = broad_phase.find_pairs(bodies);
        REQUIRE(std::ranges::equal(found, brute_force(bodies)));
        pairs += found.size();
    }
    CHECK(pairs > 1000);
}

TEST_CASE("The broad phase can start again with other bodies", "[broad_phase]") {
    Random random(1);
    BroadPhase broad_phase;
    for (const std::size_t count : {50U, 0U, 20U, 80U}) {
        std::vector<RigidBody> bodies(count);
        std::ranges::generate(bodies, [&] { return random_body(random, 2.0F); });
        CHECK(std::ranges::equal(broad_phase.find_pairs(bodies), brute_force(bodies)));
        broad_phase.clear();
    }
}

TEST_CASE("A cleared world behaves like a new one", "[world][broad_phase]") {
    std::mt19937 engine; // NOLINT(bugprone-random-generator-seed): the test must be repeatable
    const std::vector<BodyDef> bodies = shower(ShowerKind::mixed, 60, 2.0F, 0.5F, engine);
    World used;
    World fresh;
    add_pit(used, 2.0F);
    add_pit(fresh, 2.0F);
    for (const BodyDef& body : shower(ShowerKind::mixed, 100, 2.0F, 0.5F, engine)) {
        used.add_body(body);
    }
    impulse::test::run(used, 120);
    used.clear_bodies();
    for (const BodyDef& body : bodies) {
        used.add_body(body);
        fresh.add_body(body);
    }
    impulse::test::run(used, 300);
    impulse::test::run(fresh, 300);
    CHECK(state_hash(used) == state_hash(fresh));
}
