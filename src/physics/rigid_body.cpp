#include "physics/rigid_body.hpp"

#include <algorithm>
#include <cassert>
#include <cmath>
#include <cstddef>

namespace impulse::physics {

using math::Mat3;
using math::Quaternion;
using math::Transform;
using math::Vec3;

RigidBody make_body(const BodyDef& def) {
    assert(def.mass >= 0.0F);
    RigidBody body{.shape = def.shape,
                   .pose = def.pose,
                   .previous_pose = def.pose,
                   .linear_velocity = def.linear_velocity,
                   .angular_velocity = def.angular_velocity,
                   .inverse_mass = 0.0F,
                   .inverse_inertia = {}};
    if (def.mass > 0.0F) {
        const Vec3 diagonal = inertia(def.shape, def.mass);
        body.inverse_mass = 1.0F / def.mass;
        body.inverse_inertia = {1.0F / diagonal.x, 1.0F / diagonal.y, 1.0F / diagonal.z};
    }
    return body;
}

float bounding_radius(const Shape& shape) {
    if (const auto* sphere = std::get_if<Sphere>(&shape)) {
        return sphere->radius;
    }
    return 0.5F * math::length(std::get<Box>(shape).size);
}

math::Aabb bounding_box(const Shape& shape, const Transform& pose) {
    Vec3 reach; // from the centre along each axis
    if (const auto* sphere = std::get_if<Sphere>(&shape)) {
        reach = {sphere->radius, sphere->radius, sphere->radius};
    } else {
        const Vec3 half = std::get<Box>(shape).size * 0.5F;
        const Mat3 rotation = math::to_mat3(pose.orientation);
        const auto along = [&](std::size_t axis) {
            return std::abs(rotation(axis, 0)) * half.x + std::abs(rotation(axis, 1)) * half.y +
                   std::abs(rotation(axis, 2)) * half.z;
        };
        reach = {along(0), along(1), along(2)};
    }
    return {.min = pose.position - reach, .max = pose.position + reach};
}

float inner_radius(const Shape& shape) {
    if (const auto* sphere = std::get_if<Sphere>(&shape)) {
        return sphere->radius;
    }
    const Vec3 size = std::get<Box>(shape).size;
    return 0.5F * std::min({size.x, size.y, size.z});
}

Vec3 inertia(const Shape& shape, float mass) {
    if (const auto* sphere = std::get_if<Sphere>(&shape)) {
        const float moment = 0.4F * mass * sphere->radius * sphere->radius;
        return {moment, moment, moment};
    }
    const Vec3 size = std::get<Box>(shape).size;
    const Vec3 squared{size.x * size.x, size.y * size.y, size.z * size.z};
    return Vec3{squared.y + squared.z, squared.x + squared.z, squared.x + squared.y} *
           (mass / 12.0F);
}

Mat3 world_inverse_inertia(const RigidBody& body) {
    const Mat3 rotation = math::to_mat3(body.pose.orientation);
    return rotation * Mat3::diagonal(body.inverse_inertia) * math::transpose(rotation);
}

Transform integrate(const Transform& pose, const Vec3& linear_velocity,
                    const Vec3& angular_velocity, float seconds) {
    const Quaternion spin{angular_velocity.x, angular_velocity.y, angular_velocity.z, 0.0F};
    return {.position = pose.position + linear_velocity * seconds,
            .orientation =
                math::normalize(pose.orientation + spin * pose.orientation * (0.5F * seconds))};
}

} // namespace impulse::physics
