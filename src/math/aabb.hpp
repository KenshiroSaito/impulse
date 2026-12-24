#pragma once

#include "math/vec3.hpp"

#include <algorithm>

namespace impulse::math {

/// An axis-aligned bounding box. Every component of `min` is at most that of `max`.
struct Aabb {
    Vec3 min;
    Vec3 max;

    /// Exact comparison.
    constexpr bool operator==(const Aabb&) const = default;
};

constexpr Vec3 center(const Aabb& box) {
    return (box.min + box.max) * 0.5F;
}

constexpr Vec3 half_extents(const Aabb& box) {
    return (box.max - box.min) * 0.5F;
}

/// Boxes that only touch overlap.
constexpr bool overlaps(const Aabb& a, const Aabb& b) {
    return a.min.x <= b.max.x && b.min.x <= a.max.x && a.min.y <= b.max.y && b.min.y <= a.max.y &&
           a.min.z <= b.max.z && b.min.z <= a.max.z;
}

/// The surface belongs to the box.
constexpr bool contains(const Aabb& box, const Vec3& point) {
    return overlaps(box, {.min = point, .max = point});
}

constexpr bool contains(const Aabb& outer, const Aabb& inner) {
    return contains(outer, inner.min) && contains(outer, inner.max);
}

/// The smallest box that contains both.
constexpr Aabb merge(const Aabb& a, const Aabb& b) {
    return {
        .min = {std::min(a.min.x, b.min.x), std::min(a.min.y, b.min.y), std::min(a.min.z, b.min.z)},
        .max = {std::max(a.max.x, b.max.x), std::max(a.max.y, b.max.y),
                std::max(a.max.z, b.max.z)}};
}

/// Moves every face outwards by `margin`.
constexpr Aabb expand(const Aabb& box, float margin) {
    const Vec3 offset{margin, margin, margin};
    return {.min = box.min - offset, .max = box.max + offset};
}

} // namespace impulse::math
