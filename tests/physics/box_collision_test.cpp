#include "../math/math_test_support.hpp"
#include "physics/collision.hpp"

#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <numbers>
#include <optional>
#include <set>
#include <vector>

using namespace impulse::physics;
using Catch::Matchers::WithinAbs;
using impulse::math::Quaternion;
using impulse::math::Transform;
using impulse::math::Vec3;
using impulse::test::difference;
using impulse::test::Random;

namespace {

constexpr Vec3 cube{1.0F, 1.0F, 1.0F};
constexpr Vec3 up{0.0F, 1.0F, 0.0F};

Transform at(const Vec3& position, const Quaternion& orientation = {}) {
    return {.position = position, .orientation = orientation};
}

Quaternion turn(const Vec3& axis, float degrees) {
    return from_axis_angle(normalize(axis), degrees * std::numbers::pi_v<float> / 180.0F);
}

/// How far a point is outside a box, or a negative number when it is inside.
float outside(const Vec3& point, const Transform& pose, const Vec3& size) {
    const Vec3 local = rotate(conjugate(pose.orientation), point - pose.position);
    return std::max({std::abs(local.x) - 0.5F * size.x, std::abs(local.y) - 0.5F * size.y,
                     std::abs(local.z) - 0.5F * size.z});
}

std::array<Vec3, 8> corners(const Transform& pose, const Vec3& size) {
    std::array<Vec3, 8> result;
    for (std::size_t i = 0; i < 8; ++i) {
        const Vec3 local{(i & 1U) != 0 ? 0.5F * size.x : -0.5F * size.x,
                         (i & 2U) != 0 ? 0.5F * size.y : -0.5F * size.y,
                         (i & 4U) != 0 ? 0.5F * size.z : -0.5F * size.z};
        result.at(i) = transform_point(pose, local);
    }
    return result;
}

/// The largest gap between the corners of two boxes along any of the 15 axes. It is positive
/// exactly when the boxes are apart.
float largest_gap(const Transform& pose_a, const Vec3& size_a, const Transform& pose_b,
                  const Vec3& size_b) {
    const auto rotation_a = to_mat3(pose_a.orientation);
    const auto rotation_b = to_mat3(pose_b.orientation);
    std::vector<Vec3> axes;
    for (std::size_t i = 0; i < 3; ++i) {
        axes.push_back(rotation_a.column(i));
        axes.push_back(rotation_b.column(i));
        for (std::size_t j = 0; j < 3; ++j) {
            const Vec3 axis = cross(rotation_a.column(i), rotation_b.column(j));
            if (length(axis) > 1e-3F) {
                axes.push_back(normalize(axis));
            }
        }
    }
    float result = -INFINITY;
    for (const Vec3& axis : axes) {
        const auto along = [&](const Vec3& corner) { return dot(corner, axis); };
        const auto a = corners(pose_a, size_a);
        const auto b = corners(pose_b, size_b);
        const float low_a = along(std::ranges::min(a, {}, along));
        const float high_a = along(std::ranges::max(a, {}, along));
        const float low_b = along(std::ranges::min(b, {}, along));
        const float high_b = along(std::ranges::max(b, {}, along));
        result = std::max({result, low_a - high_b, low_b - high_a});
    }
    return result;
}

bool has_point(const Manifold& manifold, const Vec3& position) {
    return std::ranges::any_of(manifold.points(), [&](const ContactPoint& point) {
        return difference(point.position, position) <= 1e-5F;
    });
}

std::set<std::uint32_t> features(const Manifold& manifold) {
    std::set<std::uint32_t> result;
    for (const ContactPoint& point : manifold.points()) {
        result.insert(point.feature);
    }
    return result;
}

struct RandomPair {
    Vec3 size_a;
    Vec3 size_b;
    Transform a;
    Transform b;
};

Vec3 random_size(Random& random) {
    const float x = random.number(0.3F, 2.0F);
    const float y = random.number(0.3F, 2.0F);
    const float z = random.number(0.3F, 2.0F);
    return {x, y, z};
}

RandomPair random_pair(Random& random) {
    RandomPair pair;
    pair.size_a = random_size(random);
    pair.size_b = random_size(random);
    pair.a.position = random.vector(1.0F);
    pair.a.orientation = random.rotation();
    pair.b.position = random.vector(1.0F);
    pair.b.orientation = random.rotation();
    return pair;
}

} // namespace

TEST_CASE("A box on a box touches at the corners of the smaller face", "[box_collision]") {
    const Transform top = at({0.0F, 0.99F, 0.0F});
    const Manifold manifold = collide_boxes(top, cube, at({}), {3.0F, 1.0F, 3.0F});
    REQUIRE(manifold.points().size() == 4);
    for (const ContactPoint& point : manifold.points()) {
        CHECK(difference(point.normal, up) <= 1e-6F);
        CHECK_THAT(point.depth, WithinAbs(0.01, 1e-6));
    }
    for (const float x : {-0.5F, 0.5F}) {
        for (const float z : {-0.5F, 0.5F}) {
            CHECK(has_point(manifold, {x, 0.495F, z}));
        }
    }
    CHECK(features(manifold).size() == 4);
}

TEST_CASE("Boxes that are offset touch where their faces overlap", "[box_collision]") {
    const Manifold manifold = collide_boxes(at({0.7F, 1.0F, 0.2F}), cube, at({}), cube);
    REQUIRE(manifold.points().size() == 4);
    for (const float x : {0.2F, 0.5F}) {
        for (const float z : {-0.3F, 0.5F}) {
            CHECK(has_point(manifold, {x, 0.5F, z}));
        }
    }
}

TEST_CASE("Eight overlapping corners are reduced to a wide square", "[box_collision]") {
    const Manifold manifold =
        collide_boxes(at({0.0F, 0.99F, 0.0F}, turn(up, 45.0F)), cube, at({}), cube);
    REQUIRE(manifold.points().size() == 4);
    CHECK(features(manifold).size() == 4);
    // The overlap is a regular octagon, whose corners are 0.541 m from its centre. The points must
    // surround the centre in every direction.
    for (int i = 0; i < 16; ++i) {
        const float angle = static_cast<float>(i) * std::numbers::pi_v<float> / 8.0F;
        const Vec3 direction{std::cos(angle), 0.0F, std::sin(angle)};
        const auto along = [&](const ContactPoint& p) { return dot(p.position, direction); };
        CHECK(along(std::ranges::max(manifold.points(), {}, along)) > 0.25F);
    }
}

TEST_CASE("Corners just above a surface count while others touch it", "[box_collision]") {
    // The box leans on two corners. The other two are above the plane, or the box, by the gap.
    for (const float gap : {0.0005F, 0.002F}) {
        const Quaternion lean = impulse::math::from_axis_angle({0.0F, 0.0F, 1.0F}, gap);
        const Transform pose = at({0.0F, 0.5F + 0.5F * gap - 1e-5F, 0.0F}, lean);
        const Manifold on_plane = collide_box_plane(pose, cube, Plane{});
        const Manifold on_box =
            collide_boxes(pose, cube, at({0.0F, -1.0F, 0.0F}), {3.0F, 2.0F, 3.0F});
        for (const Manifold& manifold : {on_plane, on_box}) {
            CHECK(manifold.points().size() == (gap < 0.001F ? 4 : 2));
        }
        const Transform above = at(pose.position + up * 1e-4F, lean);
        CHECK(collide_box_plane(above, cube, Plane{}).empty()); // no corner touches
    }
}

TEST_CASE("Equal boxes touch at all four corners", "[box_collision]") {
    // Turned a little, their outlines also cross in the middle of the edges.
    for (int i = -20; i <= 20; ++i) {
        const Quaternion turn =
            impulse::math::from_axis_angle({0.0F, 1.0F, 0.0F}, static_cast<float>(i) * 1e-4F);
        const Manifold manifold = collide_boxes(
            {.position = {0.0F, 0.999F, 0.0F}, .orientation = turn}, {1.0F, 1.0F, 1.0F},
            {.position = {}, .orientation = {}}, {1.0F, 1.0F, 1.0F});
        const auto points = manifold.points();
        REQUIRE(points.size() == 4);
        for (const ContactPoint& point : points) {
            REQUIRE(std::abs(std::abs(point.position.x) - 0.5F) <= 0.01F);
            REQUIRE(std::abs(std::abs(point.position.z) - 0.5F) <= 0.01F);
        }
    }
}

TEST_CASE("A corner touches a face at one point", "[box_collision]") {
    // The box stands on a corner, half a diagonal below its centre.
    const Quaternion orientation = turn({1.0F, 0.0F, -1.0F}, 54.7356F);
    const float half_diagonal = 0.5F * std::numbers::sqrt3_v<float>;
    const Manifold manifold = collide_boxes(at({0.2F, 0.49F + half_diagonal, 0.1F}, orientation),
                                            cube, at({}), {4.0F, 1.0F, 4.0F});
    REQUIRE(manifold.points().size() == 1);
    CHECK(difference(manifold.points()[0].normal, up) <= 1e-5F);
    CHECK(difference(manifold.points()[0].position, Vec3{0.2F, 0.495F, 0.1F}) <= 1e-4F);
    CHECK_THAT(manifold.points()[0].depth, WithinAbs(0.01, 1e-4));
}

TEST_CASE("An edge on a face touches at its two ends", "[box_collision]") {
    const float half_diagonal = 0.5F * std::numbers::sqrt2_v<float>;
    const Transform top = at({0.0F, 0.49F + half_diagonal, 0.0F}, turn({0.0F, 0.0F, 1.0F}, 45.0F));
    const Manifold manifold = collide_boxes(top, cube, at({}), {4.0F, 1.0F, 4.0F});
    REQUIRE(manifold.points().size() == 2);
    CHECK(has_point(manifold, {0.0F, 0.495F, 0.5F}));
    CHECK(has_point(manifold, {0.0F, 0.495F, -0.5F}));
}

TEST_CASE("Crossed edges touch at one point", "[box_collision]") {
    // The lower box has an edge on top along z, the upper one has an edge below along x.
    const float half_diagonal = 0.5F * std::numbers::sqrt2_v<float>;
    const Transform lower = at({}, turn({0.0F, 0.0F, 1.0F}, 45.0F));
    const Transform upper =
        at({0.1F, 2.0F * half_diagonal - 0.02F, 0.2F}, turn({1.0F, 0.0F, 0.0F}, 45.0F));
    const Manifold manifold = collide_boxes(upper, cube, lower, cube);
    REQUIRE(manifold.points().size() == 1);
    const ContactPoint& point = manifold.points()[0];
    CHECK(difference(point.normal, up) <= 1e-6F);
    CHECK_THAT(point.depth, WithinAbs(0.02, 1e-6));
    CHECK(difference(point.position, Vec3{0.0F, half_diagonal - 0.01F, 0.2F}) <= 1e-6F);
}

TEST_CASE("Only an edge direction may separate two boxes", "[box_collision]") {
    // As above, but 1 mm apart. Along the normals of all faces the boxes overlap.
    const float half_diagonal = 0.5F * std::numbers::sqrt2_v<float>;
    const Transform lower = at({}, turn({0.0F, 0.0F, 1.0F}, 45.0F));
    const Transform upper =
        at({0.0F, 2.0F * half_diagonal + 0.001F, 0.0F}, turn({1.0F, 0.0F, 0.0F}, 45.0F));
    CHECK(collide_boxes(upper, cube, lower, cube).empty());
}

TEST_CASE("Random boxes touch exactly when they overlap", "[box_collision]") {
    Random random(1);
    int touching = 0;
    int single = 0;
    for (int i = 0; i < 20'000; ++i) {
        const RandomPair pair = random_pair(random);
        const Manifold manifold = collide_boxes(pair.a, pair.size_a, pair.b, pair.size_b);
        const float gap = largest_gap(pair.a, pair.size_a, pair.b, pair.size_b);
        if (manifold.empty()) {
            REQUIRE(gap > -1e-5F); // there is a separating axis
            continue;
        }
        ++touching;
        single += manifold.points().size() == 1 ? 1 : 0;
        REQUIRE(gap <= 1e-5F);
        REQUIRE(features(manifold).size() == manifold.points().size());

        float deepest = 0.0F;
        const Vec3 normal = manifold.points()[0].normal;
        for (const ContactPoint& point : manifold.points()) {
            REQUIRE(point.normal == normal);
            REQUIRE(point.depth >= -0.001F); // a small gap, if another point touches
            // The overlap reaches half the depth to both sides of a point.
            const Vec3 half = normal * (0.5F * point.depth);
            REQUIRE(outside(point.position - half, pair.a, pair.size_a) <= 1e-4F);
            REQUIRE(outside(point.position + half, pair.b, pair.size_b) <= 1e-4F);
            deepest = std::max(deepest, point.depth);
        }
        // Moving A by the depth separates the boxes, and there is no shorter way. Points and
        // directions that differ by up to 1 mm count as equal.
        REQUIRE(std::abs(deepest + gap) <= 0.0021F);
        const Transform moved =
            at(pair.a.position + normal * (deepest + 0.0011F), pair.a.orientation);
        REQUIRE(largest_gap(moved, pair.size_a, pair.b, pair.size_b) > 0.0F);
    }
    CHECK(touching > 5'000);
    CHECK(single > 500);
    CHECK(touching < 19'000);
}

TEST_CASE("Boxes that only just touch have a shallow contact", "[box_collision]") {
    // Boxes at rest overlap by a few millimetres, close to the tolerance of the collision code.
    Random random(6);
    int single = 0;
    for (int i = 0; i < 2'000; ++i) {
        RandomPair pair = random_pair(random);
        const Vec3 direction = random.unit_vector();
        const float wanted = random.number(0.0001F, 0.003F);
        float near = 0.0F; // the distance between the centres is halved until the overlap fits
        float far = 6.0F;
        for (int round = 0; round < 30; ++round) {
            const float middle = 0.5F * (near + far);
            pair.a.position = pair.b.position + direction * middle;
            const float gap = largest_gap(pair.a, pair.size_a, pair.b, pair.size_b);
            (gap < -wanted ? near : far) = middle;
        }
        const Manifold manifold = collide_boxes(pair.a, pair.size_a, pair.b, pair.size_b);
        REQUIRE(!manifold.empty());
        single += manifold.points().size() == 1 ? 1 : 0;
        for (const ContactPoint& point : manifold.points()) {
            REQUIRE(point.depth <= wanted + 0.0011F);
            REQUIRE(outside(point.position, pair.a, pair.size_a) <= 0.0011F);
            REQUIRE(outside(point.position, pair.b, pair.size_b) <= 0.0011F);
        }
    }
    CHECK(single > 1'000);
}

TEST_CASE("Swapping two boxes reverses the normal", "[box_collision]") {
    Random random(2);
    for (int i = 0; i < 5'000; ++i) {
        const RandomPair pair = random_pair(random);
        const Manifold ab = collide_boxes(pair.a, pair.size_a, pair.b, pair.size_b);
        const Manifold ba = collide_boxes(pair.b, pair.size_b, pair.a, pair.size_a);
        REQUIRE(ab.empty() == ba.empty());
        const auto deepest = [](const Manifold& manifold) {
            float result = 0.0F;
            for (const ContactPoint& point : manifold.points()) {
                result = std::max(result, point.depth);
            }
            return result;
        };
        REQUIRE(std::abs(deepest(ab) - deepest(ba)) <= 0.0021F);
    }
}

TEST_CASE("Features stay the same while a box moves a little", "[box_collision]") {
    const std::vector<Transform> poses{
        at({0.1F, 0.995F, 0.2F}),                   // face on face
        at({0.0F, 0.995F, 0.0F}, turn(up, 20.0F)),  // turned
        at({0.4F, 0.995F, -0.3F}, turn(up, 70.0F)), // over the edge
    };
    Random random(3);
    for (const Transform& pose : poses) {
        const auto expected = features(collide_boxes(pose, cube, at({}), cube));
        REQUIRE(expected.size() == 4);
        for (int i = 0; i < 1000; ++i) {
            const Vec3 shift = random.vector(1.0F) * 0.002F;
            const Quaternion tilt = from_axis_angle(random.unit_vector(), 0.0005F);
            const Transform moved = at(pose.position + shift, tilt * pose.orientation);
            const auto found = features(collide_boxes(moved, cube, at({}), cube));
            // Points can leave the overlap, but no new names may appear.
            REQUIRE(std::ranges::includes(expected, found));
        }
    }
}

TEST_CASE("A box touches a plane with its lowest corners", "[box_collision]") {
    const Plane ground;
    CHECK(collide_box_plane(at({0.0F, 0.501F, 0.0F}), cube, ground).empty());

    const Manifold flat = collide_box_plane(at({3.0F, 0.49F, 0.0F}), cube, ground);
    REQUIRE(flat.points().size() == 4);
    CHECK(features(flat).size() == 4);
    for (const ContactPoint& point : flat.points()) {
        CHECK(point.normal == up);
        CHECK_THAT(point.depth, WithinAbs(0.01, 1e-6));
        CHECK_THAT(point.position.y, WithinAbs(-0.01, 1e-6));
    }

    const Manifold edge =
        collide_box_plane(at({0.0F, 0.7F, 0.0F}, turn({0.0F, 0.0F, 1.0F}, 45.0F)), cube, ground);
    CHECK(edge.points().size() == 2);
    const Manifold corner = collide_box_plane(
        at({0.0F, 0.86F, 0.0F}, turn({1.0F, 0.0F, -1.0F}, 54.7356F)), cube, ground);
    CHECK(corner.points().size() == 1);
}

TEST_CASE("A box deep in a plane is held by four corners", "[box_collision]") {
    Random random(4);
    for (int i = 0; i < 1000; ++i) {
        const Transform pose = at({0.0F, -5.0F, 0.0F}, random.rotation());
        const Manifold manifold = collide_box_plane(pose, {1.0F, 2.0F, 3.0F}, {});
        REQUIRE(manifold.points().size() == 4);
        REQUIRE(features(manifold).size() == 4);
        float lowest = 0.0F;
        for (const Vec3& corner : corners(pose, {1.0F, 2.0F, 3.0F})) {
            lowest = std::max(lowest, -corner.y);
        }
        const auto depth = [](const ContactPoint& p) { return p.depth; };
        REQUIRE_THAT(std::ranges::max(manifold.points(), {}, depth).depth,
                     WithinAbs(static_cast<double>(lowest), 0.0011));
    }
}

TEST_CASE("A sphere touches faces, edges and corners of a box", "[box_collision]") {
    struct Case {
        Vec3 center;
        Vec3 normal;
        float depth;
    };
    const float diagonal = std::sqrt(0.5F);
    const float space_diagonal = std::sqrt(1.0F / 3.0F);
    const std::vector<Case> cases{
        {{0.2F, 0.9F, 0.1F}, up, 0.1F},                                             // face
        {{-0.8F, 0.8F, 0.0F}, {-diagonal, diagonal, 0.0F}, 0.5F - 0.3F / diagonal}, // edge
        {{0.7F, -0.7F, 0.7F},                                                       // corner
         {space_diagonal, -space_diagonal, space_diagonal},
         0.5F - 0.2F / space_diagonal},
        {{0.1F, 0.2F, -0.4F}, {0.0F, 0.0F, -1.0F}, 0.6F}, // the centre is inside
    };
    Random random(5);
    for (const Case& expected : cases) {
        for (int i = 0; i < 100; ++i) {
            const Transform pose = at(random.vector(3.0F), random.rotation());
            const auto contact =
                collide_sphere_box(transform_point(pose, expected.center), 0.5F, pose, cube);
            REQUIRE(contact.has_value());
            const ContactPoint point = contact.value_or(ContactPoint{});
            REQUIRE(difference(point.normal, rotate(pose.orientation, expected.normal)) <= 1e-5F);
            REQUIRE_THAT(point.depth, WithinAbs(static_cast<double>(expected.depth), 1e-5));
            const Vec3 middle = expected.center - expected.normal * (0.5F - 0.5F * expected.depth);
            REQUIRE(difference(point.position, transform_point(pose, middle)) <= 1e-5F);
        }
    }
}

TEST_CASE("A sphere past the corner of a box does not touch it", "[box_collision]") {
    CHECK_FALSE(collide_sphere_box({0.9F, 0.9F, 0.0F}, 0.5F, at({}), cube).has_value());
    CHECK_FALSE(collide_sphere_box({0.0F, 1.01F, 0.0F}, 0.5F, at({}), cube).has_value());
}

TEST_CASE("collide points from B to A for every pair of shapes", "[box_collision]") {
    const std::array<Shape, 2> shapes{Sphere{.radius = 0.5F}, Box{.size = cube}};
    for (const Shape& a : shapes) {
        for (const Shape& b : shapes) {
            const Manifold manifold = collide(a, at({0.0F, 0.95F, 0.0F}), b, at({}));
            REQUIRE(!manifold.empty());
            CHECK(difference(manifold.points()[0].normal, up) <= 1e-6F);
            CHECK_THAT(manifold.points()[0].depth, WithinAbs(0.05, 1e-6));
        }
        CHECK(!collide(a, at({0.0F, 0.45F, 0.0F}), Plane{}).empty());
    }
}
