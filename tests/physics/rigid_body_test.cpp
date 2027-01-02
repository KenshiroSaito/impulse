#include "../math/math_test_support.hpp"
#include "physics/rigid_body.hpp"

#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>

#include <cmath>

using namespace impulse::physics;
using impulse::math::Mat3;
using impulse::math::Quaternion;
using impulse::math::Transform;
using impulse::math::Vec3;
using impulse::test::difference;
using impulse::test::Random;

TEST_CASE("A solid sphere has the inertia 2/5 m r^2", "[rigid_body]") {
    CHECK(difference(inertia(Sphere{.radius = 0.5F}, 10.0F), Vec3{1.0F, 1.0F, 1.0F}) <= 1e-6F);
}

TEST_CASE("A solid box has the inertia m/12 (b^2 + c^2) about each axis", "[rigid_body]") {
    const Vec3 expected{13.0F, 10.0F, 5.0F};
    CHECK(difference(inertia(Box{.size = {1.0F, 2.0F, 3.0F}}, 12.0F), expected) <= 1e-5F);
}

TEST_CASE("make_body inverts mass and inertia", "[rigid_body]") {
    const RigidBody body = make_body({.shape = Box{.size = {1.0F, 2.0F, 3.0F}}, .mass = 12.0F});
    CHECK_FALSE(body.is_static());
    CHECK_THAT(body.inverse_mass, Catch::Matchers::WithinRel(1.0F / 12.0F, 1e-6F));
    CHECK(difference(body.inverse_inertia, Vec3{1.0F / 13.0F, 0.1F, 0.2F}) <= 1e-6F);
}

TEST_CASE("The bounding box of a sphere ignores its orientation", "[rigid_body]") {
    Random random(1);
    const Transform pose{.position = {1.0F, 2.0F, 3.0F}, .orientation = random.rotation()};
    const impulse::math::Aabb box = bounding_box(Sphere{.radius = 0.5F}, pose);
    CHECK(box.min == Vec3{0.5F, 1.5F, 2.5F});
    CHECK(box.max == Vec3{1.5F, 2.5F, 3.5F});
}

TEST_CASE("The bounding box of a box is the smallest one around its corners", "[rigid_body]") {
    Random random(1);
    for (int i = 0; i < impulse::test::random_cases; ++i) {
        const Box shape{.size = {random.number(0.1F, 2.0F), random.number(0.1F, 2.0F),
                                 random.number(0.1F, 2.0F)}};
        const Transform pose{.position = random.vector(5.0F), .orientation = random.rotation()};
        impulse::math::Aabb corners{.min = {INFINITY, INFINITY, INFINITY},
                                    .max = {-INFINITY, -INFINITY, -INFINITY}};
        for (const float x : {-0.5F, 0.5F}) {
            for (const float y : {-0.5F, 0.5F}) {
                for (const float z : {-0.5F, 0.5F}) {
                    const Vec3 corner{x * shape.size.x, y * shape.size.y, z * shape.size.z};
                    const Vec3 point =
                        pose.position + impulse::math::rotate(pose.orientation, corner);
                    corners = merge(corners, {.min = point, .max = point});
                }
            }
        }
        const impulse::math::Aabb box = bounding_box(shape, pose);
        REQUIRE(difference(box.min, corners.min) <= 2e-6F);
        REQUIRE(difference(box.max, corners.max) <= 2e-6F);
    }
}

TEST_CASE("A body with mass 0 is static", "[rigid_body]") {
    const RigidBody body = make_body({.shape = Sphere{}, .mass = 0.0F});
    CHECK(body.is_static());
    CHECK(body.inverse_inertia == Vec3{});
    CHECK(world_inverse_inertia(body) == Mat3{});
}

TEST_CASE("The world inertia turns with the body", "[rigid_body]") {
    Random random(1);
    for (int i = 0; i < impulse::test::random_cases; ++i) {
        const Quaternion orientation = random.rotation();
        const RigidBody body = make_body({.shape = Box{.size = {1.0F, 2.0F, 3.0F}},
                                          .mass = 12.0F,
                                          .pose = {.position = {}, .orientation = orientation}});
        // Going to body space, dividing by the inertia there and coming back must be the same.
        const Vec3 torque = random.vector(5.0F);
        const Vec3 local = rotate(conjugate(orientation), torque);
        const Vec3 expected =
            rotate(orientation, Vec3{local.x / 13.0F, local.y / 10.0F, local.z / 5.0F});
        REQUIRE(difference(world_inverse_inertia(body) * torque, expected) <= 2e-6F);
    }
}

TEST_CASE("integrate turns about the world axis by speed times time", "[rigid_body]") {
    Random random(2);
    for (int i = 0; i < 100; ++i) {
        const Vec3 axis = random.unit_vector();
        const Quaternion start = random.rotation();
        Transform pose{.position = {}, .orientation = start};
        for (int step = 0; step < 60; ++step) {
            pose = integrate(pose, {}, axis * 2.0F, 1.0F / 60.0F);
        }
        // The spec's first-order formula turns by 2 atan(w dt / 2) per step, slightly less than w
        // dt.
        const float turned = 60.0F * 2.0F * std::atan(1.0F / 60.0F);
        const Quaternion expected = from_axis_angle(axis, turned) * start;
        REQUIRE(difference(pose.orientation, expected) <= 2e-6F);
    }
}

TEST_CASE("The orientation stays unit length", "[rigid_body]") {
    Transform pose;
    for (int step = 0; step < 10'000; ++step) {
        pose = integrate(pose, {}, {30.0F, -20.0F, 10.0F}, 1.0F / 30.0F);
        REQUIRE(std::abs(length(pose.orientation) - 1.0F) <= 2e-7F);
    }
}
