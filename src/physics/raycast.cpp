#include "physics/raycast.hpp"

#include "math/quaternion.hpp"

#include <array>
#include <cmath>
#include <limits>
#include <utility>
#include <variant>

namespace impulse::physics {

using math::Vec3;

namespace {

constexpr float miss = std::numeric_limits<float>::infinity();

/// The distance along the ray to a sphere around the origin.
float distance_to(const Sphere& sphere, const Vec3& origin, const Vec3& direction) {
    const float along = -math::dot(origin, direction); // to the point nearest to the centre
    const Vec3 nearest = origin + direction * along;
    const float half_chord_squared = sphere.radius * sphere.radius - math::length_squared(nearest);
    if (half_chord_squared < 0.0F) {
        return miss;
    }
    const float distance = along - std::sqrt(half_chord_squared);
    return distance >= 0.0F ? distance : miss;
}

/// The distance along the ray to a box around the origin whose edges follow the axes.
float distance_to(const Box& box, const Vec3& origin, const Vec3& direction) {
    // The ray is inside the box while it is between all three pairs of faces.
    float enter = -miss;
    float leave = miss;
    const Vec3 half = box.size * 0.5F;
    for (const auto& [start, slope, limit] :
         {std::array{origin.x, direction.x, half.x}, std::array{origin.y, direction.y, half.y},
          std::array{origin.z, direction.z, half.z}}) {
        if (slope == 0.0F) {
            if (std::abs(start) > limit) {
                return miss;
            }
            continue;
        }
        float first = (-limit - start) / slope;
        float second = (limit - start) / slope;
        if (first > second) {
            std::swap(first, second);
        }
        enter = std::fmax(enter, first);
        leave = std::fmin(leave, second);
    }
    return enter >= 0.0F && enter <= leave ? enter : miss;
}

} // namespace

std::optional<RayHit> raycast(std::span<const RigidBody> bodies, const Vec3& origin,
                              const Vec3& direction) {
    float nearest = miss;
    RayHit hit;
    for (BodyId id = 0; id < bodies.size(); ++id) {
        const RigidBody& body = bodies[id];
        const math::Quaternion to_body = math::conjugate(body.pose.orientation);
        const Vec3 start = math::rotate(to_body, origin - body.pose.position);
        const Vec3 along = math::rotate(to_body, direction);
        const float distance = std::visit(
            [&](const auto& shape) { return distance_to(shape, start, along); }, body.shape);
        if (distance < nearest) {
            nearest = distance;
            hit = {.body = id, .point = origin + direction * distance};
        }
    }
    return nearest < miss ? std::optional(hit) : std::nullopt;
}

} // namespace impulse::physics
