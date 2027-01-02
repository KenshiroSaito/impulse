#pragma once

#include "math/aabb.hpp"
#include "math/mat3.hpp"
#include "math/transform.hpp"
#include "math/vec3.hpp"

#include <variant>

namespace impulse::physics {

struct Sphere {
    float radius = 0.5F;
};

struct Box {
    math::Vec3 size{1.0F, 1.0F, 1.0F}; // the lengths of the edges
};

using Shape = std::variant<Sphere, Box>;

/// What is needed to create a body.
struct BodyDef {
    Shape shape;
    float mass = 1.0F; // 0 makes the body static
    math::Transform pose{};
    math::Vec3 linear_velocity{};
    math::Vec3 angular_velocity{};
};

struct RigidBody {
    Shape shape;
    math::Transform pose;
    math::Transform previous_pose; // one step earlier, for interpolated drawing
    math::Vec3 linear_velocity;    // of the centre of mass
    math::Vec3 angular_velocity;   // in world space, radians per second
    float inverse_mass = 0.0F;     // 0 for a static body
    math::Vec3 inverse_inertia;    // the diagonal in body space, 0 for a static body
    bool asleep = false;           // at rest until something disturbs it
    float still_seconds = 0.0F;    // how long it has hardly moved, while awake

    [[nodiscard]] bool is_static() const { return inverse_mass == 0.0F; }
    /// Whether the body can move in the next step without being disturbed.
    [[nodiscard]] bool is_active() const { return !is_static() && !asleep; }
};

RigidBody make_body(const BodyDef& def);

/// The radius of the smallest sphere around the centre that contains the shape.
float bounding_radius(const Shape& shape);

/// The smallest box along the axes of the world that contains the shape.
math::Aabb bounding_box(const Shape& shape, const math::Transform& pose);

/// The radius of the largest sphere around the centre that fits into the shape.
float inner_radius(const Shape& shape);

/// The diagonal of the inertia tensor of a solid body about its centre.
math::Vec3 inertia(const Shape& shape, float mass);

/// R * I^-1 * R^T for the current orientation.
math::Mat3 world_inverse_inertia(const RigidBody& body);

/// Moves a pose with constant velocities for one step. The orientation stays unit length.
math::Transform integrate(const math::Transform& pose, const math::Vec3& linear_velocity,
                          const math::Vec3& angular_velocity, float seconds);

} // namespace impulse::physics
