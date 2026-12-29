#include "physics/contact_solver.hpp"
#include "physics_test_support.hpp"

#include <catch2/catch_test_macros.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <vector>

using namespace impulse::physics;
using impulse::math::Vec3;
using impulse::test::Random;
using impulse::test::totals;

namespace {

struct Pair {
    std::array<RigidBody, 2> bodies;
    Contact contact;
};

/// Two spinning spheres that touch without overlapping and move towards each other.
Pair random_impact(Random& random) {
    const float radius_a = random.number(0.2F, 1.0F);
    const float radius_b = random.number(0.2F, 1.0F);
    const Vec3 normal = random.unit_vector();
    const Vec3 center_b = random.vector(1.0F);
    const Vec3 center_a = center_b + normal * (radius_a + radius_b);
    const auto body = [&](float radius, const Vec3& center, const Vec3& velocity) {
        return make_body({.shape = Sphere{.radius = radius},
                          .mass = random.number(0.5F, 5.0F),
                          .pose = {.position = center, .orientation = {}},
                          .linear_velocity = velocity,
                          .angular_velocity = random.vector(10.0F)});
    };
    const float approach = random.number(2.0F, 8.0F);
    const Vec3 sideways = random.vector(5.0F);
    const Vec3 tangential = sideways - normal * dot(sideways, normal);
    return {
        .bodies = {body(radius_a, center_a, tangential - normal * approach),
                   body(radius_b, center_b, {})},
        .contact = {
            .body_a = 0,
            .body_b = 1,
            .point = {.position = center_b + normal * radius_b, .normal = normal, .depth = 0.0F}}};
}

void solve(Pair& pair, float restitution, float friction) {
    ContactSolver solver;
    const std::array contacts{pair.contact};
    solver.prepare(pair.bodies, contacts,
                   {.restitution = restitution, .friction = friction, .time_step = 1.0F / 60.0F});
    solver.solve(pair.bodies);
}

Vec3 contact_velocity(const Pair& pair) {
    const auto at_contact = [&](const RigidBody& body) {
        return body.linear_velocity +
               cross(body.angular_velocity, pair.contact.point.position - body.pose.position);
    };
    return at_contact(pair.bodies[0]) - at_contact(pair.bodies[1]);
}

} // namespace

TEST_CASE("Restitution is the ratio of the speeds along the normal", "[contact_solver]") {
    Random random(1);
    for (const float restitution : {0.0F, 0.5F, 1.0F}) {
        for (int i = 0; i < 300; ++i) {
            Pair pair = random_impact(random);
            const Vec3 normal = pair.contact.point.normal;
            const float before = dot(contact_velocity(pair), normal);
            solve(pair, restitution, 0.5F);
            const float after = dot(contact_velocity(pair), normal);
            REQUIRE(std::abs(after + restitution * before) <= 1e-5F);
        }
    }
}

TEST_CASE("Friction conserves both momenta and never adds energy", "[contact_solver]") {
    Random random(2);
    for (int i = 0; i < impulse::test::random_cases; ++i) {
        Pair pair = random_impact(random);
        const auto before = totals(pair.bodies);
        const float restitution = random.number(0.0F, 1.0F);
        const float friction = random.number(0.0F, 1.5F);
        solve(pair, restitution, friction);
        const auto after = totals(pair.bodies);
        REQUIRE(distance(before.momentum, after.momentum) <= 5e-5);
        REQUIRE(distance(before.angular_momentum, after.angular_momentum) <= 5e-5);
        REQUIRE(after.kinetic_energy <= before.kinetic_energy * (1.0 + 1e-6));
    }
}

TEST_CASE("Friction stops sliding, or reaches its limit against the motion", "[contact_solver]") {
    Random random(3);
    int sliding = 0;
    for (int i = 0; i < impulse::test::random_cases; ++i) {
        Pair pair = random_impact(random);
        const Vec3 normal = pair.contact.point.normal;
        const Vec3 velocity = contact_velocity(pair);
        const Vec3 slip = velocity - normal * dot(velocity, normal);
        const Vec3 velocity_before = pair.bodies[0].linear_velocity;
        const float friction = random.number(0.05F, 0.6F);
        solve(pair, 0.3F, friction);

        const Vec3 impulse =
            (pair.bodies[0].linear_velocity - velocity_before) / pair.bodies[0].inverse_mass;
        const float normal_impulse = dot(impulse, normal);
        const Vec3 friction_impulse = impulse - normal * normal_impulse;
        const float ratio = length(friction_impulse) / normal_impulse;
        const Vec3 velocity_after = contact_velocity(pair);
        const float slip_after = length(velocity_after - normal * dot(velocity_after, normal));

        REQUIRE(ratio <= friction + 1e-4F);
        if (slip_after > 1e-3F) {
            ++sliding;
            REQUIRE(ratio >= friction - 1e-4F);
            REQUIRE(dot(normalize(friction_impulse), normalize(slip)) <= -0.999F);
        }
    }
    CHECK(sliding > 100);
    CHECK(sliding < impulse::test::random_cases - 100);
}

TEST_CASE("Impulses between boxes conserve both momenta", "[contact_solver]") {
    Random random(5);
    int impacts = 0;
    for (int i = 0; i < 2'000; ++i) {
        std::array<RigidBody, 2> bodies;
        for (RigidBody& body : bodies) {
            const float x = random.number(0.4F, 1.0F);
            const float y = random.number(0.4F, 1.0F);
            const float z = random.number(0.4F, 1.0F);
            const Vec3 position = random.vector(0.6F);
            const Vec3 velocity = random.vector(3.0F);
            const Vec3 spin = random.vector(5.0F);
            body = make_body({.shape = Box{.size = {x, y, z}},
                              .mass = random.number(0.5F, 5.0F),
                              .pose = {.position = position, .orientation = random.rotation()},
                              .linear_velocity = velocity,
                              .angular_velocity = spin});
        }
        const Manifold manifold =
            collide(bodies[0].shape, bodies[0].pose, bodies[1].shape, bodies[1].pose);
        std::vector<Contact> contacts;
        for (const ContactPoint& point : manifold.points()) {
            contacts.push_back({.body_a = 0, .body_b = 1, .plane = 0, .point = point});
        }
        impacts += contacts.empty() ? 0 : 1;
        const bool plain = i % 2 == 0; // without restitution and friction
        const auto before = totals(bodies);
        ContactSolver solver;
        solver.prepare(bodies, contacts,
                       {.restitution = plain ? 0.0F : 0.5F,
                        .friction = plain ? 0.0F : 0.5F,
                        .time_step = 1.0F / 60.0F});
        solver.solve(bodies);
        const auto after = totals(bodies);
        REQUIRE(distance(before.momentum, after.momentum) <= 5e-5);
        REQUIRE(distance(before.angular_momentum, after.angular_momentum) <= 5e-5);
        if (plain) {
            REQUIRE(after.kinetic_energy <= before.kinetic_energy * (1.0 + 1e-5));
        }
    }
    CHECK(impacts > 500);
}

TEST_CASE("Separating bodies are left alone", "[contact_solver]") {
    Random random(4);
    Pair pair = random_impact(random);
    for (RigidBody& body : pair.bodies) {
        body.linear_velocity = -body.linear_velocity;
    }
    const auto before = pair.bodies;
    solve(pair, 1.0F, 1.0F);
    for (std::size_t i = 0; i < before.size(); ++i) {
        CHECK(pair.bodies[i].linear_velocity == before[i].linear_velocity);
        CHECK(pair.bodies[i].angular_velocity == before[i].angular_velocity);
    }
}

TEST_CASE("Correction removes part of the overlap beyond the slop", "[contact_solver]") {
    constexpr float seconds = 1.0F / 60.0F;
    constexpr float depth = 0.105F;
    std::array bodies{make_body({.shape = Sphere{}, .mass = 1.0F}),
                      make_body({.shape = Sphere{}, .mass = 3.0F})};
    const Vec3 up{0.0F, 1.0F, 0.0F};
    const std::array contacts{
        Contact{.body_a = 0, .body_b = 1, .point = {.position = {}, .normal = up, .depth = depth}}};
    ContactSolver solver;
    solver.prepare(bodies, contacts, {.restitution = 1.0F, .friction = 1.0F, .time_step = seconds});
    solver.solve(bodies);

    const Vec3 moved_a = solver.correction(0).linear * seconds;
    const Vec3 moved_b = solver.correction(1).linear * seconds;
    CHECK(impulse::test::difference(moved_a, up * 0.015F) <= 1e-6F); // the lighter body moves more
    CHECK(impulse::test::difference(moved_b, up * -0.005F) <= 1e-6F);
    CHECK(bodies[0].linear_velocity == Vec3{}); // no kinetic energy is added
    CHECK(bodies[1].linear_velocity == Vec3{});
}

TEST_CASE("The solver keeps impulses that are already right", "[contact_solver]") {
    // A box on a slope: the normal impulses hold it up and friction keeps it from sliding.
    constexpr float seconds = 1.0F / 60.0F;
    const Vec3 normal = normalize(Vec3{0.3F, 1.0F, 0.1F});
    const RigidBody resting = make_body({.shape = Box{}, .mass = 2.0F});
    std::vector<Contact> contacts;
    for (const float x : {-0.5F, 0.5F}) {
        for (const float z : {-0.5F, 0.5F}) {
            contacts.push_back(
                {.body_a = 0, .point = {.position = {x, -0.5F, z}, .normal = normal}});
        }
    }
    const ContactSolver::Parameters parameters{
        .restitution = 0.0F, .friction = 0.8F, .time_step = seconds};
    const Vec3 gravity{0.0F, -9.81F * seconds, 0.0F};
    const auto step = [&] {
        std::array bodies{resting};
        ContactSolver solver;
        solver.prepare(bodies, contacts, parameters);
        bodies[0].linear_velocity = gravity;
        solver.solve(bodies);
        solver.store_impulses(contacts);
        return length(bodies[0].linear_velocity) + length(bodies[0].angular_velocity);
    };
    for (int i = 0; i < 100; ++i) {
        step();
    }
    CHECK(step() <= 1e-5F);

    Vec3 total;
    const std::vector<Contact> before = contacts;
    step();
    for (std::size_t i = 0; i < contacts.size(); ++i) {
        const Contact& contact = contacts[i];
        CHECK(std::abs(contact.normal_impulse - before[i].normal_impulse) <= 1e-5F);
        CHECK(impulse::test::difference(contact.friction_impulse, before[i].friction_impulse) <=
              1e-5F);
        CHECK(std::abs(dot(contact.friction_impulse, normal)) <= 1e-6F);
        total += normal * contact.normal_impulse + contact.friction_impulse;
    }
    CHECK(impulse::test::difference(total, gravity * -2.0F) <= 1e-5F);
}

TEST_CASE("A gap closes but does not turn into an overlap", "[contact_solver]") {
    constexpr float seconds = 1.0F / 60.0F;
    std::array bodies{make_body({.shape = Sphere{}, .mass = 1.0F})};
    const Vec3 up{0.0F, 1.0F, 0.0F};
    const std::array contacts{
        Contact{.body_a = 0, .point = {.position = {}, .normal = up, .depth = -0.001F}}};
    ContactSolver solver;
    for (const float speed : {0.03F, 0.9F}) {
        bodies[0].linear_velocity = up * -speed;
        solver.prepare(bodies, contacts, {.time_step = seconds});
        solver.solve(bodies);
        CHECK(impulse::test::difference(bodies[0].linear_velocity,
                                        up * -std::min(speed, 0.001F / seconds)) <= 1e-6F);
    }
}
