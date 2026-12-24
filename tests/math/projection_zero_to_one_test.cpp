// glm::perspective changes its meaning with this macro. No other test file may call it: the linker
// would keep only one of the two versions of the same function.
#define GLM_FORCE_DEPTH_ZERO_TO_ONE

#include "math/mat4.hpp"

#include "math_test_support.hpp"

#include <catch2/catch_test_macros.hpp>
#include <glm/ext/matrix_clip_space.hpp>

using namespace impulse::math;
using namespace impulse::test;

TEST_CASE("perspective_zero_to_one matches glm", "[math][mat4]") {
    Random random(8);
    float worst = 0.0F;
    for (int i = 0; i < random_cases; ++i) {
        const Perspective view{.vertical_fov = random.number(0.5F, 2.0F),
                               .aspect_ratio = random.number(0.5F, 2.5F),
                               .near_distance = random.number(0.05F, 1.0F),
                               .far_distance = random.number(50.0F, 1000.0F)};
        worst =
            std::max(worst, difference(perspective_zero_to_one(view),
                                       glm::perspective(view.vertical_fov, view.aspect_ratio,
                                                        view.near_distance, view.far_distance)));
    }
    CHECK(worst <= 1e-5F);
}
