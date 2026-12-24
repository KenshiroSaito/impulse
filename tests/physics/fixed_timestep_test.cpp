#include "physics/fixed_timestep.hpp"

#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>

#include <cstdlib>

using Catch::Matchers::WithinAbs;
using impulse::physics::FixedTimestep;

namespace {
/// A frame that lasts the given number of steps.
double frames_of(const FixedTimestep& timestep, double steps) {
    return steps * static_cast<double>(timestep.step());
}
} // namespace

TEST_CASE("FixedTimestep carries the remainder to the next frame", "[physics][timestep]") {
    FixedTimestep timestep;
    CHECK(timestep.step() == 1.0F / 60.0F);
    CHECK(timestep.advance(0.0) == 0);
    CHECK(timestep.alpha() == 0.0F);
    CHECK(timestep.advance(frames_of(timestep, 0.75)) == 0);
    CHECK_THAT(timestep.alpha(), WithinAbs(0.75, 1e-6));
    CHECK(timestep.advance(frames_of(timestep, 0.75)) == 1);
    CHECK_THAT(timestep.alpha(), WithinAbs(0.5, 1e-6));
    CHECK(timestep.advance(frames_of(timestep, 2.75)) == 3);
    CHECK_THAT(timestep.alpha(), WithinAbs(0.25, 1e-6));
    CHECK_FALSE(timestep.slowed());
}

TEST_CASE("FixedTimestep keeps real time at any frame rate", "[physics][timestep]") {
    for (const int frames_per_second : {24, 60, 100, 120, 144, 1000}) {
        FixedTimestep timestep;
        int steps = 0;
        for (int frame = 0; frame < frames_per_second * 100; ++frame) {
            steps += timestep.advance(1.0 / frames_per_second);
            REQUIRE(timestep.alpha() >= 0.0F);
            REQUIRE(timestep.alpha() <= 1.0F);
        }
        INFO("frames per second: " << frames_per_second);
        CHECK(std::abs(steps - 6000) <= 1);
    }
}

TEST_CASE("FixedTimestep drops the time beyond the step limit", "[physics][timestep]") {
    FixedTimestep timestep;
    CHECK(timestep.advance(frames_of(timestep, 8.5)) == 8);
    CHECK_FALSE(timestep.slowed());

    CHECK(timestep.advance(frames_of(timestep, 9.0)) == 8);
    CHECK(timestep.slowed());
    CHECK_THAT(timestep.alpha(), WithinAbs(0.5, 1e-5));

    CHECK(timestep.advance(3600.0) == 8); // for example after the computer slept
    CHECK(timestep.slowed());
    CHECK(timestep.advance(frames_of(timestep, 1.0)) <= 2); // nothing is left to catch up on
    CHECK_FALSE(timestep.slowed());
}

TEST_CASE("FixedTimestep limits the step and keeps alpha when it changes", "[physics][timestep]") {
    FixedTimestep timestep;
    timestep.advance(frames_of(timestep, 0.75));
    timestep.set_step(1.0F / 120.0F);
    CHECK(timestep.step() == 1.0F / 120.0F);
    CHECK_THAT(timestep.alpha(), WithinAbs(0.75, 1e-6));
    CHECK(timestep.advance(frames_of(timestep, 0.5)) == 1);

    timestep.set_step(1.0F);
    CHECK(timestep.step() == FixedTimestep::max_step);
    timestep.set_step(0.0F);
    CHECK(timestep.step() == FixedTimestep::min_step);
}
