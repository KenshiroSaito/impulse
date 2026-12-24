#include "math/aabb.hpp"

#include <catch2/catch_test_macros.hpp>

using namespace impulse::math;

namespace {
constexpr Aabb unit{.min = {0, 0, 0}, .max = {1, 1, 1}};

constexpr Aabb moved(const Vec3& offset) {
    return {.min = unit.min + offset, .max = unit.max + offset};
}
} // namespace

TEST_CASE("Aabb overlap needs all three axes", "[math][aabb]") {
    CHECK(overlaps(unit, unit));
    CHECK(overlaps(unit, moved({0.5F, 0.5F, 0.5F})));
    for (const Vec3& axis : {Vec3{1, 0, 0}, Vec3{0, 1, 0}, Vec3{0, 0, 1}}) {
        CHECK(overlaps(unit, moved(axis))); // touching
        CHECK_FALSE(overlaps(unit, moved(axis * 1.5F)));
        CHECK_FALSE(overlaps(unit, moved(axis * -1.5F)));
    }
}

TEST_CASE("Aabb containment", "[math][aabb]") {
    CHECK(contains(unit, Vec3{0.5F, 0.5F, 0.5F}));
    CHECK(contains(unit, Vec3{1, 0, 1}));
    CHECK_FALSE(contains(unit, Vec3{0.5F, 0.5F, 1.1F}));
    CHECK(contains(unit, unit));
    CHECK(contains(expand(unit, 0.1F), unit));
    CHECK_FALSE(contains(unit, moved({0.1F, 0, 0})));
    CHECK_FALSE(contains(unit, moved({-0.1F, 0, 0})));
}

TEST_CASE("Aabb merge, expand, center and half extents", "[math][aabb]") {
    const Aabb a{.min = {-1, 0, 2}, .max = {1, 4, 3}};
    const Aabb b{.min = {0, -2, 1}, .max = {5, 1, 6}};
    CHECK(merge(a, b) == Aabb{.min = {-1, -2, 1}, .max = {5, 4, 6}});
    CHECK(merge(a, b) == merge(b, a));
    CHECK(expand(a, 0.5F) == Aabb{.min = {-1.5F, -0.5F, 1.5F}, .max = {1.5F, 4.5F, 3.5F}});
    CHECK(center(a) == Vec3{0, 2, 2.5F});
    CHECK(half_extents(a) == Vec3{1, 2, 0.5F});
}
