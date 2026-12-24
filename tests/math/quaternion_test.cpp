#include "math/quaternion.hpp"

#include "math_test_support.hpp"

#include <catch2/catch_test_macros.hpp>
#include <glm/gtc/quaternion.hpp>

#include <numbers>

using namespace impulse::math;
using namespace impulse::test;

namespace {
constexpr float pi = std::numbers::pi_v<float>;
}

TEST_CASE("Quaternion fields are in the order x, y, z, w", "[math][quaternion]") {
    const Quaternion q{1, 2, 3, 4};
    CHECK(q.x == 1.0F);
    CHECK(q.w == 4.0F);
    CHECK(Quaternion{} == Quaternion{0, 0, 0, 1});
    CHECK(rotate(Quaternion::identity(), {1, 2, 3}) == Vec3{1, 2, 3});
}

TEST_CASE("Quaternion operations match glm", "[math][quaternion]") {
    Random random(9);
    float worst = 0.0F;
    for (int i = 0; i < random_cases; ++i) {
        const Quaternion a = random.rotation();
        const Quaternion b = random.rotation();
        const Vec3 v = random.vector(1.0F);
        const Vec3 axis = random.unit_vector();
        const float angle = random.number(-6.0F, 6.0F);
        const glm::quat ga = to_glm(a);
        const glm::quat gb = to_glm(b);
        worst = std::max(
            {worst, difference(a * b, ga * gb), difference(a + b, ga + gb),
             difference(dot(a, b), glm::dot(ga, gb)), difference(conjugate(a), glm::conjugate(ga)),
             difference(rotate(a, v), ga * to_glm(v)), difference(to_mat3(a), glm::mat3_cast(ga)),
             difference(normalize(a * 3.0F), glm::normalize(ga * 3.0F)),
             difference(from_axis_angle(axis, angle), glm::angleAxis(angle, to_glm(axis)))});
    }
    CHECK(worst <= 2e-6F);
}

TEST_CASE("Quaternion rotations are consistent", "[math][quaternion]") {
    // A quarter turn about Y takes +Z to +X in a right-handed system.
    CHECK(difference(rotate(from_axis_angle({0, 1, 0}, pi / 2), {0, 0, 1}), Vec3{1, 0, 0}) <=
          1e-6F);

    Random random(10);
    float worst = 0.0F;
    for (int i = 0; i < random_cases; ++i) {
        const Quaternion a = random.rotation();
        const Quaternion b = random.rotation();
        const Vec3 v = random.vector(1.0F);
        worst = std::max({worst, difference(rotate(a * b, v), rotate(a, rotate(b, v))),
                          difference(rotate(conjugate(a), rotate(a, v)), v),
                          difference(to_mat3(a) * v, rotate(a, v))});
    }
    CHECK(worst <= 2e-6F);
}

TEST_CASE("slerp matches glm", "[math][quaternion]") {
    Random random(11);
    float worst = 0.0F;
    float worst_length = 0.0F;
    for (int i = 0; i < random_cases; ++i) {
        const Quaternion a = random.rotation();
        const Quaternion b = random.rotation(); // half of the pairs need the sign flip
        const float t = random.number(0.0F, 1.0F);
        const Quaternion ours = slerp(a, b, t);
        worst = std::max(worst, difference(ours, glm::slerp(to_glm(a), to_glm(b), t)));
        worst_length = std::max(worst_length, difference(length(ours), 1.0F));
    }
    CHECK(worst <= 2e-6F);
    CHECK(worst_length <= 5e-7F);
}

TEST_CASE("slerp is accurate for nearly equal rotations", "[math][quaternion]") {
    const Vec3 axis = normalize(Vec3{1, 2, 3});
    float worst = 0.0F;
    // These angles lie on both sides of the switch to linear interpolation (about 0.063 rad).
    for (const float angle : {0.0F, 1e-6F, 1e-3F, 0.03F, 0.06F, 0.07F, 0.2F}) {
        for (const float t : {0.0F, 0.25F, 0.5F, 0.9F, 1.0F}) {
            worst = std::max(worst, difference(slerp(Quaternion{}, from_axis_angle(axis, angle), t),
                                               from_axis_angle(axis, angle * t)));
        }
    }
    CHECK(worst <= 2e-6F);
}

TEST_CASE("slerp takes the shorter arc", "[math][quaternion]") {
    const Quaternion a = from_axis_angle({0, 0, 1}, 0.2F);
    const Quaternion b = from_axis_angle({0, 0, 1}, 0.8F);
    CHECK(difference(slerp(a, b * -1.0F, 0.5F), from_axis_angle({0, 0, 1}, 0.5F)) <= 1e-6F);
}
