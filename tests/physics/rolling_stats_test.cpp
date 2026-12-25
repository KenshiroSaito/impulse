#include "physics/rolling_stats.hpp"

#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>

using Catch::Matchers::WithinRel;
using impulse::physics::RollingStats;

TEST_CASE("RollingStats is 0 without values", "[rolling_stats]") {
    const RollingStats stats;
    CHECK(stats.mean() == 0.0F);
    CHECK(stats.max() == 0.0F);
}

TEST_CASE("RollingStats counts only the values that were added", "[rolling_stats]") {
    RollingStats stats;
    stats.add(1.0F);
    stats.add(4.0F);
    stats.add(1.0F);
    CHECK_THAT(stats.mean(), WithinRel(2.0F, 1e-6F));
    CHECK(stats.max() == 4.0F);
}

TEST_CASE("RollingStats forgets everything but the last 120 values", "[rolling_stats]") {
    RollingStats stats;
    stats.add(1000.0F);
    for (int i = 0; i < 119; ++i) {
        stats.add(2.0F);
    }
    CHECK(stats.max() == 1000.0F);
    stats.add(2.0F);
    CHECK(stats.max() == 2.0F);
    CHECK_THAT(stats.mean(), WithinRel(2.0F, 1e-6F));
}
