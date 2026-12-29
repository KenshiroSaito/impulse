// The parts of collision.hpp that produce several contact points.

#include "physics/collision.hpp"

#include <algorithm>
#include <cassert>
#include <cmath>
#include <limits>

namespace impulse::physics {

using math::Transform;
using math::Vec3;

namespace {

struct OrientedBox {
    Vec3 center;
    std::array<Vec3, 3> axes;
    std::array<float, 3> half; // half the length along each axis
};

OrientedBox make_box(const Transform& pose, const Vec3& size) {
    const math::Mat3 rotation = math::to_mat3(pose.orientation);
    return {.center = pose.position,
            .axes = {rotation.column(0), rotation.column(1), rotation.column(2)},
            .half = {0.5F * size.x, 0.5F * size.y, 0.5F * size.z}};
}

/// How far the box extends from its centre along a unit vector.
float extent(const OrientedBox& box, const Vec3& direction) {
    return box.half[0] * std::abs(math::dot(box.axes[0], direction)) +
           box.half[1] * std::abs(math::dot(box.axes[1], direction)) +
           box.half[2] * std::abs(math::dot(box.axes[2], direction));
}

/// Directions and depths that differ by less than this are equally good and are taken in a fixed
/// order. Otherwise the choice, and with it the contact points, could change in every step for
/// boxes at rest. In metres.
constexpr float tolerance = 0.001F;

/// Four cuts of a square leave 8 corners. Rounding can make a line cross the outline more often,
/// but never more than once per corner, so each cut adds at most half as many corners again.
constexpr std::size_t max_corners = 20;

/// Keeps up to four of the points on the outline of a flat convex polygon: the outermost of the
/// deepest ones, up to the tolerance, and others that span a large area.
Manifold reduce(std::span<const ContactPoint> points) {
    Manifold manifold;
    if (points.size() <= Manifold::max_points) {
        for (const ContactPoint& point : points) {
            manifold.add(point);
        }
        return manifold;
    }

    std::uint32_t taken = 0; // one bit for each point
    const auto take_best = [&](const auto& score) -> const ContactPoint& {
        std::size_t best = points.size();
        float best_score = 0.0F;
        for (std::size_t i = 0; i < points.size(); ++i) {
            const float value = score(points[i]);
            if ((taken >> i & 1U) == 0 && (best == points.size() || value > best_score)) {
                best = i;
                best_score = value;
            }
        }
        taken |= 1U << best;
        manifold.add(points[best]);
        return points[best];
    };
    const Vec3 normal = points[0].normal;
    // Twice the area of a triangle, positive when its corners are counter-clockwise.
    const auto area = [&](const ContactPoint& p, const ContactPoint& q, const ContactPoint& r) {
        return math::dot(math::cross(q.position - p.position, r.position - p.position), normal);
    };

    const float deepest =
        std::ranges::max_element(points, {}, [](const ContactPoint& p) { return p.depth; })->depth;
    Vec3 center;
    for (const ContactPoint& p : points) {
        center += p.position / static_cast<float>(points.size());
    }
    // Points can lie between two corners, on an edge. Starting from one of them would lose a corner
    // and leave a stack without support there.
    const ContactPoint& first = take_best([&](const ContactPoint& p) {
        return p.depth >= deepest - tolerance ? math::length_squared(p.position - center) : -1.0F;
    });
    const ContactPoint& second = take_best(
        [&](const ContactPoint& p) { return math::length_squared(p.position - first.position); });
    const ContactPoint& third =
        take_best([&](const ContactPoint& p) { return std::abs(area(first, second, p)); });
    // The last point adds the largest triangle on the outside of the first three.
    const float side = area(first, second, third) > 0.0F ? -1.0F : 1.0F;
    take_best([&](const ContactPoint& p) {
        return std::max({side * area(first, second, p), side * area(second, third, p),
                         side * area(third, first, p)});
    });
    return manifold;
}

/// Collects the points where a flat face meets a surface.
class FaceContacts {
public:
    /// Points with a small gap count too. Without them, rounding errors would take away the support
    /// of some corners of a face at rest, and the body would tilt.
    void add(const ContactPoint& point) {
        if (point.depth >= -tolerance) {
            points_.at(size_++) = point;
        }
    }

    /// Empty unless at least one point touches.
    [[nodiscard]] Manifold manifold() const {
        const auto points = std::span(points_).first(size_);
        const bool touching =
            std::ranges::any_of(points, [](const ContactPoint& p) { return p.depth >= 0.0F; });
        return touching ? reduce(points) : Manifold{};
    }

private:
    std::array<ContactPoint, max_corners> points_;
    std::size_t size_ = 0;
};

/// A direction along which two boxes overlap least.
struct Axis {
    float separation = -std::numeric_limits<float>::infinity(); // negative when they overlap
    Vec3 normal;
    std::size_t index_a = 0;
    std::size_t index_b = 0;
};

/// The face of `reference` that `other` is furthest in front of. The normal points out of it.
Axis best_face(const OrientedBox& reference, const OrientedBox& other) {
    Axis best;
    for (std::size_t i = 0; i < 3; ++i) {
        const float offset = math::dot(reference.axes[i], other.center - reference.center);
        const float separation =
            std::abs(offset) - reference.half[i] - extent(other, reference.axes[i]);
        if (separation > best.separation) {
            best = {.separation = separation,
                    .normal = offset < 0.0F ? -reference.axes[i] : reference.axes[i],
                    .index_a = i};
        }
    }
    return best;
}

/// The best direction at right angles to an edge of each box. The normal points from B to A.
Axis best_edges(const OrientedBox& a, const OrientedBox& b) {
    Axis best;
    for (std::size_t i = 0; i < 3; ++i) {
        for (std::size_t j = 0; j < 3; ++j) {
            const Vec3 direction = math::cross(a.axes[i], b.axes[j]);
            const float size_squared = math::length_squared(direction);
            if (size_squared < 1e-6F) {
                continue; // parallel edges, for which the faces are enough
            }
            Vec3 normal = direction / std::sqrt(size_squared);
            const float offset = math::dot(normal, a.center - b.center);
            if (offset < 0.0F) {
                normal = -normal;
            }
            const float separation = std::abs(offset) - extent(a, normal) - extent(b, normal);
            if (separation > best.separation) {
                best = {.separation = separation, .normal = normal, .index_a = i, .index_b = j};
            }
        }
    }
    return best;
}

/// A corner of the polygon in which two faces overlap. It lies where two lines meet: 0 to 3 are the
/// edges of the incident face, 4 to 7 the edges of the reference face.
struct Corner {
    Vec3 position;
    std::uint32_t line_before = 0;
    std::uint32_t line_after = 0;
};

class Polygon {
public:
    void add(const Corner& corner) {
        assert(size_ < corners_.size());
        corners_[size_++] = corner;
    }
    [[nodiscard]] std::span<const Corner> corners() const {
        return std::span(corners_).first(size_);
    }

private:
    std::array<Corner, max_corners> corners_;
    std::size_t size_ = 0;
};

/// Removes the part of a polygon that is in front of a plane (Sutherland-Hodgman).
Polygon clip(const Polygon& polygon, const Plane& plane, std::uint32_t line) {
    Polygon result;
    const std::span<const Corner> corners = polygon.corners();
    for (std::size_t i = 0; i < corners.size(); ++i) {
        const Corner& corner = corners[i];
        const Corner& next = corners[(i + 1) % corners.size()];
        const float distance = signed_distance(plane, corner.position);
        const float next_distance = signed_distance(plane, next.position);
        if (distance <= 0.0F) {
            result.add(corner);
        }
        if ((distance <= 0.0F) != (next_distance <= 0.0F)) {
            const float t = distance / (distance - next_distance);
            const bool leaving = distance <= 0.0F;
            result.add({.position = math::lerp(corner.position, next.position, t),
                        .line_before = leaving ? corner.line_after : line,
                        .line_after = leaving ? line : corner.line_after});
        }
    }
    return result;
}

/// The face of the box that points most directly against a direction.
struct Face {
    std::size_t axis = 0;
    float sign = 1.0F;
};

Face opposing_face(const OrientedBox& box, const Vec3& direction) {
    Face face;
    float most = -1.0F;
    for (std::size_t i = 0; i < 3; ++i) {
        const float along = math::dot(box.axes[i], direction);
        if (std::abs(along) > most) {
            most = std::abs(along);
            face = {.axis = i, .sign = along > 0.0F ? -1.0F : 1.0F};
        }
    }
    return face;
}

Polygon outline(const OrientedBox& box, const Face& face) {
    const std::size_t u = (face.axis + 1) % 3;
    const std::size_t v = (face.axis + 2) % 3;
    const Vec3 center = box.center + box.axes[face.axis] * (face.sign * box.half[face.axis]);
    const Vec3 along_u = box.axes[u] * box.half[u];
    const Vec3 along_v = box.axes[v] * box.half[v];
    Polygon polygon;
    polygon.add({.position = center + along_u + along_v, .line_before = 3, .line_after = 0});
    polygon.add({.position = center - along_u + along_v, .line_before = 0, .line_after = 1});
    polygon.add({.position = center - along_u - along_v, .line_before = 1, .line_after = 2});
    polygon.add({.position = center + along_u - along_v, .line_before = 2, .line_after = 3});
    return polygon;
}

/// The contacts between a face of the reference box and the nearest face of the other box.
Manifold face_contacts(const OrientedBox& reference, const OrientedBox& incident, const Axis& axis,
                       bool reference_is_a) {
    const Face face = opposing_face(incident, axis.normal);
    Polygon polygon = outline(incident, face);
    for (std::uint32_t side = 0; side < 4; ++side) {
        const std::size_t index = (axis.index_a + 1 + side / 2) % 3;
        const Vec3 normal = side % 2 == 0 ? reference.axes[index] : -reference.axes[index];
        polygon = clip(polygon,
                       {.normal = normal,
                        .offset = math::dot(normal, reference.center) + reference.half[index]},
                       4 + side);
    }

    const bool positive = math::dot(axis.normal, reference.axes[axis.index_a]) > 0.0F;
    const std::uint32_t faces = (reference_is_a ? 0U : 1U) | (positive ? 2U : 0U) |
                                (face.sign > 0.0F ? 4U : 0U) |
                                static_cast<std::uint32_t>(axis.index_a * 3 + face.axis) << 3U;
    const Plane surface{.normal = axis.normal,
                        .offset = math::dot(axis.normal, reference.center) +
                                  reference.half[axis.index_a]};
    FaceContacts contacts;
    for (const Corner& corner : polygon.corners()) {
        const float depth = -signed_distance(surface, corner.position);
        contacts.add({.position = corner.position + axis.normal * (0.5F * depth),
                      .normal = reference_is_a ? -axis.normal : axis.normal,
                      .depth = depth,
                      .feature = faces | corner.line_before << 7U | corner.line_after << 10U});
    }
    return contacts.manifold();
}

/// The middle of the edge of a box that is parallel to one of its axes and furthest in a direction.
Vec3 furthest_edge(const OrientedBox& box, std::size_t axis, const Vec3& direction,
                   std::uint32_t& feature) {
    Vec3 middle = box.center;
    feature = static_cast<std::uint32_t>(axis);
    for (std::size_t k = 1; k < 3; ++k) {
        const std::size_t other = (axis + k) % 3;
        const bool positive = math::dot(box.axes[other], direction) > 0.0F;
        middle += box.axes[other] * (positive ? box.half[other] : -box.half[other]);
        feature |= (positive ? 1U : 0U) << (k + 1);
    }
    return middle;
}

Manifold edge_contact(const OrientedBox& a, const OrientedBox& b, const Axis& axis) {
    std::uint32_t feature_a = 0;
    std::uint32_t feature_b = 0;
    const Vec3 middle_a = furthest_edge(a, axis.index_a, -axis.normal, feature_a);
    const Vec3 middle_b = furthest_edge(b, axis.index_b, axis.normal, feature_b);

    // The nearest points of the lines through the two edges.
    const Vec3& along_a = a.axes[axis.index_a];
    const Vec3& along_b = b.axes[axis.index_b];
    const Vec3 offset = middle_a - middle_b;
    const float cosine = math::dot(along_a, along_b);
    const float offset_a = math::dot(offset, along_a);
    const float offset_b = math::dot(offset, along_b);
    const float sine_squared = 1.0F - cosine * cosine; // not 0, see best_edges()
    const Vec3 point_a = middle_a + along_a * ((cosine * offset_b - offset_a) / sine_squared);
    const Vec3 point_b = middle_b + along_b * ((offset_b - cosine * offset_a) / sine_squared);

    constexpr std::uint32_t edges = 1U << 13U; // no feature of a face has this bit
    Manifold manifold;
    manifold.add({.position = (point_a + point_b) * 0.5F,
                  .normal = axis.normal,
                  .depth = -axis.separation,
                  .feature = edges | feature_a | feature_b << 4U});
    return manifold;
}

} // namespace

Manifold collide_boxes(const Transform& pose_a, const Vec3& size_a, const Transform& pose_b,
                       const Vec3& size_b) {
    const OrientedBox a = make_box(pose_a, size_a);
    const OrientedBox b = make_box(pose_b, size_b);
    const Axis face_a = best_face(a, b);
    if (face_a.separation > 0.0F) {
        return {};
    }
    const Axis face_b = best_face(b, a);
    if (face_b.separation > 0.0F) {
        return {};
    }
    const Axis edges = best_edges(a, b);
    if (edges.separation > 0.0F) {
        return {};
    }

    const bool reference_is_a = face_b.separation <= face_a.separation + tolerance;
    const Axis& face = reference_is_a ? face_a : face_b;
    if (edges.separation <= face.separation + tolerance) {
        const Manifold manifold =
            reference_is_a ? face_contacts(a, b, face, true) : face_contacts(b, a, face, false);
        if (!manifold.empty()) {
            return manifold;
        }
        // Only edges overlap, and by less than the tolerance.
    }
    if (std::isinf(edges.separation)) {
        return {}; // parallel boxes that touch by no more than a rounding error
    }
    return edge_contact(a, b, edges);
}

Manifold collide_box_plane(const Transform& pose, const Vec3& size, const Plane& plane) {
    const OrientedBox box = make_box(pose, size);
    FaceContacts contacts;
    for (std::uint32_t corner = 0; corner < 8; ++corner) {
        Vec3 position = box.center;
        for (std::size_t i = 0; i < 3; ++i) {
            const bool positive = (corner >> i & 1U) != 0;
            position += box.axes[i] * (positive ? box.half[i] : -box.half[i]);
        }
        contacts.add({.position = position,
                      .normal = plane.normal,
                      .depth = -signed_distance(plane, position),
                      .feature = corner});
    }
    return contacts.manifold();
}

} // namespace impulse::physics
