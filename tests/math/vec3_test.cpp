#include "math/vec3.hpp"

#include "math_test_support.hpp"

#include <catch2/catch_test_macros.hpp>
#include <glm/geometric.hpp>

using namespace impulse::math;
using namespace impulse::test;

TEST_CASE("Vec3 arithmetic matches glm", "[math][vec3]") {
    Random random(1);
    float worst = 0.0F;
    for (int i = 0; i < random_cases; ++i) {
        const Vec3 a = random.vector(10.0F);
        const Vec3 b = random.vector(10.0F);
        const float s = random.number(0.5F, 2.0F);
        const glm::vec3 ga = to_glm(a);
        const glm::vec3 gb = to_glm(b);
        Vec3 sum = a;
        sum += b;
        Vec3 rest = a;
        rest -= b;
        Vec3 scaled = a;
        scaled *= s;
        worst = std::max({worst, difference(a + b, ga + gb), difference(sum, ga + gb),
                          difference(a - b, ga - gb), difference(rest, ga - gb),
                          difference(-a, -ga), difference(a * s, ga * s), difference(s * a, ga * s),
                          difference(scaled, ga * s), difference(a / s, ga / s),
                          difference(lerp(a, b, s), ga * (1.0F - s) + gb * s)});
    }
    CHECK(worst <= 1e-5F);
}

TEST_CASE("Vec3 products and lengths match glm", "[math][vec3]") {
    Random random(2);
    float worst = 0.0F;
    float worst_unit = 0.0F;
    for (int i = 0; i < random_cases; ++i) {
        const Vec3 a = random.vector(10.0F);
        const Vec3 b = random.vector(10.0F);
        worst = std::max({worst, difference(dot(a, b), glm::dot(to_glm(a), to_glm(b))),
                          difference(cross(a, b), glm::cross(to_glm(a), to_glm(b))),
                          difference(length(a), glm::length(to_glm(a)))});
        const Vec3 direction = random.unit_vector() * random.number(0.01F, 100.0F);
        worst_unit = std::max({worst_unit,
                               difference(normalize(direction), glm::normalize(to_glm(direction))),
                               difference(length(normalize(direction)), 1.0F)});
    }
    CHECK(worst <= 5e-5F);
    CHECK(worst_unit <= 5e-7F);
}

TEST_CASE("The cross product is right-handed", "[math][vec3]") {
    CHECK(cross({1, 0, 0}, {0, 1, 0}) == Vec3{0, 0, 1});
    CHECK(cross({0, 1, 0}, {0, 0, 1}) == Vec3{1, 0, 0});
}

TEST_CASE("normalize_or handles vectors without a direction", "[math][vec3]") {
    const Vec3 fallback{0, 1, 0};
    CHECK(normalize_or({}, fallback) == fallback);
    CHECK(normalize_or({1e-7F, 0, 0}, fallback) == fallback);
    CHECK(normalize_or({0, 0, -4}, fallback) == Vec3{0, 0, -1});
}
