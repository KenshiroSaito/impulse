#include "physics/collision.hpp"

namespace impulse::physics {

using math::Vec3;

std::optional<ContactPoint> collide_spheres(const Vec3& center_a, float radius_a,
                                            const Vec3& center_b, float radius_b) {
    const Vec3 offset = center_a - center_b;
    const float reach = radius_a + radius_b;
    if (math::length_squared(offset) > reach * reach) {
        return std::nullopt;
    }
    const Vec3 normal = math::normalize_or(offset, {0.0F, 1.0F, 0.0F});
    const float depth = reach - math::length(offset);
    if (depth < 0.0F) { // rounding can make the two comparisons disagree
        return std::nullopt;
    }
    return ContactPoint{.position = center_a - normal * (radius_a - 0.5F * depth),
                        .normal = normal,
                        .depth = depth};
}

std::optional<ContactPoint> collide_sphere_plane(const Vec3& center, float radius,
                                                 const Plane& plane) {
    const float depth = radius - signed_distance(plane, center);
    if (depth < 0.0F) {
        return std::nullopt;
    }
    return ContactPoint{
        .position = center - plane.normal * radius, .normal = plane.normal, .depth = depth};
}

} // namespace impulse::physics
