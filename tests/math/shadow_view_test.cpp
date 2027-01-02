#include "math/shadow_view.hpp"

#include "math_test_support.hpp"

#include <catch2/catch_test_macros.hpp>

#include <algorithm>
#include <cmath>
#include <cstddef>

using namespace impulse::math;
using namespace impulse::test;

namespace {

constexpr int resolution = 1024;

Vec3 project(const ShadowView& view, const Vec3& point) {
    const Mat4& m = view.view_projection;
    const auto row = [&](std::size_t i) {
        return m(i, 0) * point.x + m(i, 1) * point.y + m(i, 2) * point.z + m(i, 3);
    };
    CHECK(row(3) == 1.0F);
    return {row(0), row(1), row(2)};
}

Vec3 random_light(Random& random) {
    Vec3 to_light = random.unit_vector();
    while (std::abs(to_light.y) > 0.99F) {
        to_light = random.unit_vector();
    }
    return to_light;
}

Aabb random_box(Random& random) {
    const Vec3 center = random.vector(10.0F);
    const Vec3 half{random.number(0.1F, 20.0F), random.number(0.1F, 20.0F),
                    random.number(0.1F, 20.0F)};
    return {.min = center - half, .max = center + half};
}

} // namespace

TEST_CASE("A shadow view contains the whole box and wastes little", "[math][shadow_view]") {
    Random random(1);
    for (int i = 0; i < 200; ++i) {
        const Aabb box = random_box(random);
        // With few texels, moving the map onto the grid matters more.
        const int texels = i % 2 == 0 ? resolution : 16;
        const ShadowView view = fit_shadow_view(random_light(random), box, texels);
        Aabb seen{.min = {INFINITY, INFINITY, INFINITY}, .max = {-INFINITY, -INFINITY, -INFINITY}};
        for (const float x : {box.min.x, box.max.x}) {
            for (const float y : {box.min.y, box.max.y}) {
                for (const float z : {box.min.z, box.max.z}) {
                    const Vec3 corner = project(view, {x, y, z});
                    seen = merge(seen, {.min = corner, .max = corner});
                }
            }
        }
        const Aabb clip_space = expand({.min = {-1, -1, -1}, .max = {1, 1, 1}}, 1e-5F);
        REQUIRE(contains(clip_space, seen));
        // The texels grow in steps of 2^(1/4) = 1.19, and one of them may be needed for the grid.
        REQUIRE(std::max(seen.max.x - seen.min.x, seen.max.y - seen.min.y) >=
                2.0F / 1.2F * 15.0F / 16.0F);
        REQUIRE(seen.max.z - seen.min.z >= 1.999F);
    }
}

TEST_CASE("Things nearer to the light have a smaller depth", "[math][shadow_view]") {
    Random random(2);
    const Vec3 to_light = random_light(random);
    const ShadowView view = fit_shadow_view(to_light, random_box(random), resolution);
    const Vec3 point = random.vector(5.0F);
    const Vec3 far = project(view, point);
    const Vec3 near = project(view, point + to_light);
    CHECK(near.z < far.z);
    // They cast their shadow on the same place.
    CHECK(difference(near.x, far.x) <= 1e-5F);
    CHECK(difference(near.y, far.y) <= 1e-5F);
}

TEST_CASE("The texels of a shadow view have the given size", "[math][shadow_view]") {
    const Vec3 to_light = normalize(Vec3{1, 1, 0});
    const Aabb box{.min = {-3, 0, -3}, .max = {3, 2, 3}};
    const ShadowView view = fit_shadow_view(to_light, box, resolution);
    // Perpendicular to the light, so its length is not shortened.
    const Vec3 texel{0.0F, 0.0F, view.texel_size};
    const Vec3 step = project(view, texel) - project(view, {});
    CHECK(difference(length(Vec3{step.x, step.y, 0.0F}), 2.0F / resolution) <= 1e-7F);
}

TEST_CASE("Small changes of the box do not shift the shadow map by parts of a texel",
          "[math][shadow_view]") {
    Random random(3);
    const Vec3 to_light = random_light(random);
    const Aabb box{.min = {-3, 0, -3}, .max = {3, 2, 3}};
    const ShadowView first = fit_shadow_view(to_light, box, resolution);
    const Vec3 point{0.5F, 0.25F, -0.75F};
    int moved = 0;
    for (int i = 0; i < 200; ++i) {
        const Aabb changed{.min = box.min + random.vector(0.02F),
                           .max = box.max + random.vector(0.02F)};
        const ShadowView view = fit_shadow_view(to_light, changed, resolution);
        REQUIRE(view.texel_size == first.texel_size);
        const Vec3 shift =
            (project(view, point) - project(first, point)) * (static_cast<float>(resolution) / 2);
        REQUIRE(difference(shift.x, std::round(shift.x)) <= 1e-3F);
        REQUIRE(difference(shift.y, std::round(shift.y)) <= 1e-3F);
        moved += std::round(shift.x) != 0.0F ? 1 : 0;
    }
    CHECK(moved > 10);
}

TEST_CASE("A shadow view of a single point is finite", "[math][shadow_view]") {
    const Aabb point{.min = {1, 2, 3}, .max = {1, 2, 3}};
    const ShadowView view = fit_shadow_view(normalize(Vec3{1, 1, 0}), point, resolution);
    CHECK(view.texel_size > 0.0F);
    CHECK(std::isfinite(project(view, point.min).z));
}
