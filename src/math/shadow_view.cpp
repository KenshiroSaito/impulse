#include "math/shadow_view.hpp"

#include <algorithm>
#include <cassert>
#include <cmath>
#include <cstddef>

namespace impulse::math {

ShadowView fit_shadow_view(const Vec3& to_light, const Aabb& box, int resolution) {
    assert(resolution > 1);
    // The light looks along -Z from far away, so its position does not matter.
    const Mat4 rotation = look_at({}, -to_light, {0.0F, 1.0F, 0.0F});
    const auto row = [&](std::size_t i) {
        return Vec3{rotation(i, 0), rotation(i, 1), rotation(i, 2)};
    };
    // How far the box reaches from its centre along an axis of the light.
    const auto reach = [&](const Vec3& axis) {
        const Vec3 half = half_extents(box);
        return std::abs(axis.x) * half.x + std::abs(axis.y) * half.y + std::abs(axis.z) * half.z;
    };
    const Vec3 middle{dot(row(0), center(box)), dot(row(1), center(box)), dot(row(2), center(box))};
    const Vec3 half{reach(row(0)), reach(row(1)), reach(row(2))};

    constexpr float smallest = 1e-3F; // metres, for a box without a size
    constexpr float steps_per_doubling = 4.0F;
    const float width = std::max({2.0F * half.x, 2.0F * half.y, smallest});
    // Moving the map onto the grid takes up to one texel.
    const float needed = width / static_cast<float>(resolution - 1);
    const float texel =
        std::exp2(std::ceil(std::log2(needed) * steps_per_doubling) / steps_per_doubling);
    const float left = std::floor((middle.x - half.x) / texel) * texel;
    const float bottom = std::floor((middle.y - half.y) / texel) * texel;

    const float scale = 2.0F / (texel * static_cast<float>(resolution));
    const float half_depth = std::max(half.z, smallest);
    // Things near the light have a large Z in its view, and a small depth.
    const Mat4 projection =
        Mat4::from_affine(Mat3::diagonal({scale, scale, -1.0F / half_depth}),
                          {-1.0F - left * scale, -1.0F - bottom * scale, middle.z / half_depth});
    return {.view_projection = projection * rotation, .texel_size = texel};
}

} // namespace impulse::math
