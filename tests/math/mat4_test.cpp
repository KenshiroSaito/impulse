#include "math/mat4.hpp"

#include "math_test_support.hpp"

#include <catch2/catch_test_macros.hpp>
#include <glm/ext/matrix_clip_space.hpp>
#include <glm/ext/matrix_transform.hpp>

using namespace impulse::math;
using namespace impulse::test;

TEST_CASE("Mat4 is stored column by column", "[math][mat4]") {
    const Mat4 m = Mat4::translation({5, 6, 7});
    CHECK(m.data()[12] == 5.0F);
    CHECK(m.data()[13] == 6.0F);
    CHECK(m.data()[14] == 7.0F);
    CHECK(m(0, 3) == 5.0F);
    CHECK(Mat4::identity() == Mat4::scaling({1, 1, 1}));
}

TEST_CASE("Mat4 construction and product match glm", "[math][mat4]") {
    Random random(5);
    float worst = 0.0F;
    for (int i = 0; i < random_cases; ++i) {
        const Mat4 a = random.matrix4(2.0F);
        const Mat4 b = random.matrix4(2.0F);
        const Vec3 v = random.vector(2.0F);
        const glm::mat4 one(1.0F);
        worst = std::max({worst, difference(a * b, to_glm(a) * to_glm(b)),
                          difference(Mat4::translation(v), glm::translate(one, to_glm(v))),
                          difference(Mat4::scaling(v), glm::scale(one, to_glm(v)))});
    }
    CHECK(worst <= 1e-5F);
}

TEST_CASE("look_at matches glm", "[math][mat4]") {
    Random random(6);
    float worst = 0.0F;
    for (int i = 0; i < random_cases; ++i) {
        const Vec3 eye = random.vector(10.0F);
        const Vec3 up{0, 1, 0};
        const Vec3 direction = random.unit_vector();
        if (std::abs(dot(direction, up)) > 0.99F) {
            continue;
        }
        const Vec3 target = eye + direction * 5.0F;
        worst = std::max(worst, difference(look_at(eye, target, up),
                                           glm::lookAtRH(to_glm(eye), to_glm(target), to_glm(up))));
    }
    CHECK(worst <= 5e-5F);
}

// The zero-to-one variant is in projection_zero_to_one_test.cpp.
TEST_CASE("perspective_opengl matches glm", "[math][mat4]") {
    Random random(7);
    float worst = 0.0F;
    for (int i = 0; i < random_cases; ++i) {
        const Perspective view{.vertical_fov = random.number(0.5F, 2.0F),
                               .aspect_ratio = random.number(0.5F, 2.5F),
                               .near_distance = random.number(0.05F, 1.0F),
                               .far_distance = random.number(50.0F, 1000.0F)};
        worst = std::max(worst,
                         difference(perspective_opengl(view),
                                    glm::perspectiveRH_NO(view.vertical_fov, view.aspect_ratio,
                                                          view.near_distance, view.far_distance)));
    }
    CHECK(worst <= 1e-5F);
}

TEST_CASE("The projections map the near and far planes to their depth range", "[math][mat4]") {
    const Perspective view{
        .vertical_fov = 1.0F, .aspect_ratio = 1.5F, .near_distance = 0.1F, .far_distance = 100.0F};
    const auto depth_at = [](const Mat4& m, float distance) {
        const float z = -distance; // the camera looks along -Z
        return (m(2, 2) * z + m(2, 3)) / (m(3, 2) * z + m(3, 3));
    };
    CHECK(difference(depth_at(perspective_opengl(view), 0.1F), -1.0F) <= 1e-5F);
    CHECK(difference(depth_at(perspective_opengl(view), 100.0F), 1.0F) <= 1e-5F);
    CHECK(difference(depth_at(perspective_zero_to_one(view), 0.1F), 0.0F) <= 1e-5F);
    CHECK(difference(depth_at(perspective_zero_to_one(view), 100.0F), 1.0F) <= 1e-5F);
}
