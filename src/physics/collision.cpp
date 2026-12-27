#include "physics/collision.hpp"

#include <algorithm>
#include <cmath>
#include <variant>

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

std::optional<ContactPoint> collide_sphere_box(const Vec3& center, float radius,
                                               const math::Transform& box_pose,
                                               const Vec3& box_size) {
    const Vec3 half = box_size * 0.5F;
    const Vec3 local =
        math::rotate(math::conjugate(box_pose.orientation), center - box_pose.position);
    const Vec3 nearest{std::clamp(local.x, -half.x, half.x), std::clamp(local.y, -half.y, half.y),
                       std::clamp(local.z, -half.z, half.z)};
    const float distance = math::length(local - nearest);
    if (distance > radius) {
        return std::nullopt;
    }

    Vec3 normal;
    float depth = 0.0F;
    if (distance > 1e-6F) {
        normal = (local - nearest) / distance;
        depth = radius - distance;
    } else {
        // The centre is inside the box. The nearest face is the shortest way out.
        const Vec3 inside{half.x - std::abs(local.x), half.y - std::abs(local.y),
                          half.z - std::abs(local.z)};
        if (inside.x <= inside.y && inside.x <= inside.z) {
            normal = {std::copysign(1.0F, local.x), 0.0F, 0.0F};
            depth = radius + inside.x;
        } else if (inside.y <= inside.z) {
            normal = {0.0F, std::copysign(1.0F, local.y), 0.0F};
            depth = radius + inside.y;
        } else {
            normal = {0.0F, 0.0F, std::copysign(1.0F, local.z)};
            depth = radius + inside.z;
        }
    }
    const Vec3 world_normal = math::rotate(box_pose.orientation, normal);
    return ContactPoint{.position = center - world_normal * (radius - 0.5F * depth),
                        .normal = world_normal,
                        .depth = depth};
}

Manifold collide(const Shape& shape_a, const math::Transform& pose_a, const Shape& shape_b,
                 const math::Transform& pose_b) {
    const auto* sphere_a = std::get_if<Sphere>(&shape_a);
    const auto* sphere_b = std::get_if<Sphere>(&shape_b);
    if (sphere_a == nullptr && sphere_b == nullptr) {
        return collide_boxes(pose_a, std::get<Box>(shape_a).size, pose_b,
                             std::get<Box>(shape_b).size);
    }
    std::optional<ContactPoint> point;
    if (sphere_a != nullptr && sphere_b != nullptr) {
        point =
            collide_spheres(pose_a.position, sphere_a->radius, pose_b.position, sphere_b->radius);
    } else if (sphere_a != nullptr) {
        point = collide_sphere_box(pose_a.position, sphere_a->radius, pose_b,
                                   std::get<Box>(shape_b).size);
    } else {
        point = collide_sphere_box(pose_b.position, sphere_b->radius, pose_a,
                                   std::get<Box>(shape_a).size);
        if (point.has_value()) {
            point->normal = -point->normal;
        }
    }
    Manifold manifold;
    if (point.has_value()) {
        manifold.add(*point);
    }
    return manifold;
}

Manifold collide(const Shape& shape, const math::Transform& pose, const Plane& plane) {
    if (const auto* box = std::get_if<Box>(&shape)) {
        return collide_box_plane(pose, box->size, plane);
    }
    Manifold manifold;
    if (const auto point =
            collide_sphere_plane(pose.position, std::get<Sphere>(shape).radius, plane)) {
        manifold.add(*point);
    }
    return manifold;
}

} // namespace impulse::physics
