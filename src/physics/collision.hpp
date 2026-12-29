#pragma once

#include "math/transform.hpp"
#include "math/vec3.hpp"
#include "physics/plane.hpp"
#include "physics/rigid_body.hpp"

#include <array>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>

namespace impulse::physics {

/// Where two shapes A and B touch or overlap.
struct ContactPoint {
    math::Vec3 position;
    math::Vec3 normal; // unit length, from B towards A
    /// How far the shapes overlap along the normal. It can be slightly negative, for a gap, if they
    /// touch at another point.
    float depth = 0.0F;
    /// Says which parts of the shapes touch, such as an edge of A and a face of B. It is different
    /// for each point of a manifold and stays the same while the shapes move a little.
    std::uint32_t feature = 0;
};

/// The points where two shapes touch. They all have the same normal.
class Manifold {
public:
    static constexpr std::size_t max_points = 4;

    /// There must be room for the point.
    void add(const ContactPoint& point) { points_.at(size_++) = point; }

    [[nodiscard]] bool empty() const { return size_ == 0; }

    [[nodiscard]] std::span<const ContactPoint> points() const& {
        return std::span(points_).first(size_);
    }
    /// A temporary manifold would be gone before a loop over its points starts.
    void points() const&& = delete;

private:
    std::array<ContactPoint, max_points> points_;
    std::size_t size_ = 0;
};

/// The position is halfway through the overlap. Spheres with the same centre are separated upwards.
std::optional<ContactPoint> collide_spheres(const math::Vec3& center_a, float radius_a,
                                            const math::Vec3& center_b, float radius_b);

/// The sphere is A and the plane is B. The position is the point of the sphere deepest in the
/// plane.
std::optional<ContactPoint> collide_sphere_plane(const math::Vec3& center, float radius,
                                                 const Plane& plane);

/// The sphere is A and the box is B.
std::optional<ContactPoint> collide_sphere_box(const math::Vec3& center, float radius,
                                               const math::Transform& box_pose,
                                               const math::Vec3& box_size);

/// The box is A and the plane is B. The positions are corners of the box.
Manifold collide_box_plane(const math::Transform& pose, const math::Vec3& size, const Plane& plane);

/// Boxes that touch with two faces, or with a face and an edge, have several contact points. Boxes
/// that touch with two edges have one. The positions are halfway through the overlap.
Manifold collide_boxes(const math::Transform& pose_a, const math::Vec3& size_a,
                       const math::Transform& pose_b, const math::Vec3& size_b);

Manifold collide(const Shape& shape_a, const math::Transform& pose_a, const Shape& shape_b,
                 const math::Transform& pose_b);
Manifold collide(const Shape& shape, const math::Transform& pose, const Plane& plane);

} // namespace impulse::physics
