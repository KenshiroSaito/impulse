#include "physics/raycast.hpp"

#include "physics_test_support.hpp"

#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>

#include <algorithm>
#include <cmath>
#include <vector>

using namespace impulse::physics;
using Catch::Matchers::WithinAbs;
using impulse::math::Vec3;
using impulse::test::Random;

namespace {

RigidBody body_at(const Vec3& position, const Shape& shape) {
    return make_body({.shape = shape, .pose = {.position = position, .orientation = {}}});
}

/// How far a point is outside the surface of a body; negative inside.
float outside(const RigidBody& body, const Vec3& point) {
    const Vec3 local = rotate(conjugate(body.pose.orientation), point - body.pose.position);
    if (const auto* sphere = std::get_if<Sphere>(&body.shape)) {
        return length(local) - sphere->radius;
    }
    const Vec3 half = std::get<Box>(body.shape).size * 0.5F;
    return std::max(
        {std::abs(local.x) - half.x, std::abs(local.y) - half.y, std::abs(local.z) - half.z});
}

} // namespace

TEST_CASE("A ray hits the nearest body in front of it", "[raycast]") {
    const std::vector<RigidBody> bodies{
        body_at({0.0F, 0.0F, -9.0F}, Sphere{.radius = 1.0F}),
        body_at({0.0F, 0.0F, -5.0F}, Box{.size = {1.0F, 1.0F, 2.0F}}),
        body_at({0.0F, 0.0F, 3.0F}, Sphere{.radius = 1.0F}),
        body_at({0.0F, 0.0F, 6.0F}, Box{}),
        body_at({0.0F, 0.0F, -7.5F}, Box{}),
    };
    const auto hit = raycast(bodies, {}, {0.0F, 0.0F, -1.0F});
    REQUIRE(hit.has_value());
    CHECK(hit.value_or(RayHit{}).body == 1);
    CHECK_THAT(hit.value_or(RayHit{}).point.z, WithinAbs(-4.0, 1e-6));
    CHECK_FALSE(raycast(bodies, {}, {0.0F, 1.0F, 0.0F}).has_value());
    // Along a face, just inside and just outside.
    CHECK(raycast(bodies, {0.49F, -5.0F, -5.0F}, {0.0F, 1.0F, 0.0F}).has_value());
    CHECK_FALSE(raycast(bodies, {0.51F, -5.0F, -5.0F}, {0.0F, 1.0F, 0.0F}).has_value());
}

TEST_CASE("A ray does not hit the body that it starts in", "[raycast]") {
    const std::vector<RigidBody> bodies{body_at({}, Sphere{.radius = 1.0F}), body_at({}, Box{})};
    CHECK_FALSE(raycast(bodies, {}, {1.0F, 0.0F, 0.0F}).has_value());
}

TEST_CASE("Rays agree with small steps along them", "[raycast]") {
    Random random(1);
    int hits = 0;
    for (int i = 0; i < 1000; ++i) {
        const Vec3 position = random.vector(1.0F);
        RigidBody body = i % 2 == 0 ? body_at(position, Sphere{.radius = random.number(0.3F, 1.0F)})
                                    : body_at(position, Box{.size = {random.number(0.3F, 2.0F),
                                                                     random.number(0.3F, 2.0F),
                                                                     random.number(0.3F, 2.0F)}});
        body.pose.orientation = random.rotation();
        const Vec3 origin = random.unit_vector() * 5.0F;
        const Vec3 direction = normalize(random.vector(1.0F) - origin);
        float deepest = 1.0F;
        float first = 0.0F;
        for (int step = 0; step < 1000 && deepest > 0.0F; ++step) {
            first = 0.01F * static_cast<float>(step);
            deepest = std::min(deepest, outside(body, origin + direction * first));
        }
        const auto hit = raycast({&body, 1}, origin, direction);
        if (hit) {
            ++hits;
            REQUIRE_THAT(outside(body, hit->point), WithinAbs(0.0, 1e-5));
            REQUIRE(deepest < 0.01F);
            // The steps can miss a corner that the ray only grazes.
            REQUIRE((deepest > 0.0F || std::abs(length(hit->point - origin) - first) <= 0.011F));
        } else {
            REQUIRE(deepest > -1e-5F);
        }
    }
    CHECK(hits > 300);
    CHECK(hits < 900);
}
