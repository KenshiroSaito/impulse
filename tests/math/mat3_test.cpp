#include "math/mat3.hpp"

#include "math_test_support.hpp"

#include <catch2/catch_test_macros.hpp>
#include <glm/matrix.hpp>

using namespace impulse::math;
using namespace impulse::test;

TEST_CASE("Mat3 is stored column by column", "[math][mat3]") {
    const Mat3 m = Mat3::from_columns({1, 2, 3}, {4, 5, 6}, {7, 8, 9});
    CHECK(m.elements == std::array<float, 9>{1, 2, 3, 4, 5, 6, 7, 8, 9});
    CHECK(m(0, 1) == 4.0F);
    CHECK(m(2, 0) == 3.0F);
    CHECK(m.column(1) == Vec3{4, 5, 6});
    CHECK(Mat3::diagonal({2, 3, 4}) * Vec3{1, 1, 1} == Vec3{2, 3, 4});
}

TEST_CASE("Mat3 operations match glm", "[math][mat3]") {
    Random random(3);
    float worst = 0.0F;
    for (int i = 0; i < random_cases; ++i) {
        const Mat3 a = random.matrix3(2.0F);
        const Mat3 b = random.matrix3(2.0F);
        const Vec3 v = random.vector(2.0F);
        const float s = random.number(-2.0F, 2.0F);
        const glm::mat3 ga = to_glm(a);
        const glm::mat3 gb = to_glm(b);
        worst = std::max({worst, difference(a * b, ga * gb), difference(a * v, ga * to_glm(v)),
                          difference(a + b, ga + gb), difference(a * s, ga * s),
                          difference(transpose(a), glm::transpose(ga)),
                          difference(determinant(a), glm::determinant(ga))});
    }
    CHECK(worst <= 1e-5F);
}

TEST_CASE("Mat3 inverse matches glm and undoes the matrix", "[math][mat3]") {
    Random random(4);
    float worst_glm = 0.0F;
    float worst_identity = 0.0F;
    int checked = 0;
    while (checked < random_cases) {
        const Mat3 m = random.matrix3(1.0F);
        if (std::abs(determinant(m)) < 0.1F) {
            continue; // badly conditioned
        }
        ++checked;
        worst_glm = std::max(worst_glm, difference(inverse(m), glm::inverse(to_glm(m))));
        worst_identity = std::max({worst_identity, difference(m * inverse(m), Mat3::identity()),
                                   difference(inverse(m) * m, Mat3::identity())});
    }
    CHECK(worst_glm <= 5e-5F);
    CHECK(worst_identity <= 1e-5F);
}
