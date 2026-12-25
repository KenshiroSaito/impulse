#include "../math/math_test_support.hpp"
#include "physics/collision.hpp"

#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>

#include <optional>

using namespace impulse::physics;
using Catch::Matchers::WithinAbs;
using impulse::math::Vec3;
using impulse::test::difference;
using impulse::test::Random;

namespace {

/// Fails the test if there is no contact.
ContactPoint require_contact(const std::optional<ContactPoint>& contact) {
    REQUIRE(contact.has_value());
    return contact.value_or(ContactPoint{});
}

} // namespace

TEST_CASE("signed_distance is negative on the solid side", "[collision]") {
    const Plane plane{.normal = {1.0F, 0.0F, 0.0F}, .offset = 2.0F};
    CHECK(signed_distance(plane, {5.0F, 7.0F, -3.0F}) == 3.0F);
    CHECK(signed_distance(plane, {-1.0F, 7.0F, -3.0F}) == -3.0F);
}

TEST_CASE("Overlapping spheres touch halfway through the overlap", "[collision]") {
    const ContactPoint contact =
        require_contact(collide_spheres({3.0F, 0.0F, 0.0F}, 1.0F, {0.0F, 0.0F, 0.0F}, 2.5F));
    CHECK(contact.normal == Vec3{1.0F, 0.0F, 0.0F});
    CHECK(contact.depth == 0.5F);
    CHECK(contact.position == Vec3{2.25F, 0.0F, 0.0F});
}

TEST_CASE("Separate spheres do not touch", "[collision]") {
    CHECK_FALSE(collide_spheres({3.01F, 0.0F, 0.0F}, 1.0F, {}, 2.0F).has_value());
    // The boxes around these spheres overlap.
    CHECK_FALSE(collide_spheres({1.9F, 1.9F, 0.0F}, 1.0F, {}, 1.0F).has_value());
}

TEST_CASE("Spheres that just touch are in contact", "[collision]") {
    const ContactPoint contact =
        require_contact(collide_spheres({0.0F, 3.0F, 0.0F}, 1.0F, {}, 2.0F));
    CHECK(contact.depth == 0.0F);
}

TEST_CASE("Spheres with the same centre are separated upwards", "[collision]") {
    const ContactPoint contact =
        require_contact(collide_spheres({1.0F, 2.0F, 3.0F}, 0.5F, {1.0F, 2.0F, 3.0F}, 1.0F));
    CHECK(contact.normal == Vec3{0.0F, 1.0F, 0.0F});
    CHECK(contact.depth == 1.5F);
}

TEST_CASE("Swapping two spheres only reverses the normal", "[collision]") {
    Random random(1);
    int contacts = 0;
    for (int i = 0; i < impulse::test::random_cases; ++i) {
        const Vec3 a = random.vector(1.0F);
        const Vec3 b = random.vector(1.0F);
        const float radius_a = random.number(0.1F, 1.0F);
        const float radius_b = random.number(0.1F, 1.0F);
        const auto ab = collide_spheres(a, radius_a, b, radius_b);
        const auto ba = collide_spheres(b, radius_b, a, radius_a);
        REQUIRE(ab.has_value() == ba.has_value());
        if (ab.has_value()) {
            ++contacts;
            const ContactPoint first = require_contact(ab);
            const ContactPoint second = require_contact(ba);
            REQUIRE(first.normal == -second.normal);
            REQUIRE(first.depth == second.depth);
            REQUIRE(difference(first.position, second.position) <= 1e-6F);
        }
    }
    CHECK(contacts > 100);
}

TEST_CASE("A sphere touches a tilted plane at its deepest point", "[collision]") {
    const Plane plane{.normal = {0.6F, 0.8F, 0.0F}, .offset = 1.0F};
    const Vec3 center = plane.normal * 1.3F + Vec3{0.8F, -0.6F, 0.0F} * 4.0F;
    const ContactPoint contact = require_contact(collide_sphere_plane(center, 0.5F, plane));
    CHECK(contact.normal == plane.normal);
    CHECK_THAT(contact.depth, WithinAbs(0.2, 1e-6));
    CHECK(difference(contact.position, center - plane.normal * 0.5F) <= 1e-6F);
}

TEST_CASE("A plane is solid however deep the sphere is", "[collision]") {
    const Plane ground;
    CHECK_FALSE(collide_sphere_plane({0.0F, 0.51F, 0.0F}, 0.5F, ground).has_value());
    CHECK(collide_sphere_plane({0.0F, 0.5F, 0.0F}, 0.5F, ground).has_value());
    const ContactPoint contact =
        require_contact(collide_sphere_plane({0.0F, -20.0F, 0.0F}, 0.5F, ground));
    CHECK(contact.depth == 20.5F);
    CHECK(contact.normal == Vec3{0.0F, 1.0F, 0.0F});
}
