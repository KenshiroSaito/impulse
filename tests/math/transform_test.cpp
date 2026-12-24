#include "math/transform.hpp"

#include "math_test_support.hpp"

#include <catch2/catch_test_macros.hpp>
#include <glm/ext/matrix_transform.hpp>
#include <glm/gtc/quaternion.hpp>

using namespace impulse::math;
using namespace impulse::test;

TEST_CASE("Transform matches glm", "[math][transform]") {
    Random random(12);
    float worst = 0.0F;
    for (int i = 0; i < random_cases; ++i) {
        const Transform a{.position = random.vector(5.0F), .orientation = random.rotation()};
        const Transform b{.position = random.vector(5.0F), .orientation = random.rotation()};
        const Vec3 p = random.vector(5.0F);
        const glm::mat4 ga = glm::translate(glm::mat4(1.0F), to_glm(a.position)) *
                             glm::mat4_cast(to_glm(a.orientation));
        const glm::mat4 gb = glm::translate(glm::mat4(1.0F), to_glm(b.position)) *
                             glm::mat4_cast(to_glm(b.orientation));
        worst = std::max(
            {worst, difference(to_mat4(a), ga), difference(to_mat4(a * b), ga * gb),
             difference(transform_point(a, p), glm::vec3(ga * glm::vec4(to_glm(p), 1.0F))),
             difference(transform_direction(a, p), glm::vec3(ga * glm::vec4(to_glm(p), 0.0F)))});
    }
    CHECK(worst <= 1e-5F);
}

TEST_CASE("Transform inverse undoes the transform", "[math][transform]") {
    Random random(13);
    float worst = 0.0F;
    for (int i = 0; i < random_cases; ++i) {
        const Transform a{.position = random.vector(5.0F), .orientation = random.rotation()};
        const Vec3 p = random.vector(5.0F);
        worst = std::max({worst, difference(transform_point(inverse(a), transform_point(a, p)), p),
                          difference(to_mat4(inverse(a) * a), Mat4::identity())});
    }
    CHECK(worst <= 1e-5F);
}

TEST_CASE("Transform interpolation blends position and orientation", "[math][transform]") {
    const Vec3 axis{0, 1, 0};
    const Transform a{.position = {0, 0, 0}, .orientation = from_axis_angle(axis, 0.0F)};
    const Transform b{.position = {4, 0, -2}, .orientation = from_axis_angle(axis, 1.0F)};
    CHECK(difference(to_mat4(interpolate(a, b, 0.0F)), to_mat4(a)) <= 1e-6F);
    CHECK(difference(to_mat4(interpolate(a, b, 1.0F)), to_mat4(b)) <= 1e-6F);
    const Transform quarter = interpolate(a, b, 0.25F);
    CHECK(difference(quarter.position, Vec3{1, 0, -0.5F}) <= 1e-6F);
    CHECK(difference(quarter.orientation, from_axis_angle(axis, 0.25F)) <= 1e-6F);
}
