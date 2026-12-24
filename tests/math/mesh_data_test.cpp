#include "math/mesh_data.hpp"

#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>

#include <algorithm>
#include <cmath>
#include <numbers>

using namespace impulse::math;
using Catch::Matchers::WithinRel;

namespace {

struct MeshSummary {
    float area = 0.0F;
    float volume = 0.0F; // positive when closed and facing outwards
    bool faces_match_normals = true;
};

MeshSummary summarize(const MeshData& mesh) {
    REQUIRE(mesh.indices.size() % 3 == 0);
    REQUIRE(std::ranges::max(mesh.indices) < mesh.vertices.size());
    MeshSummary summary;
    for (std::size_t i = 0; i < mesh.indices.size(); i += 3) {
        const Vertex& a = mesh.vertices[mesh.indices[i]];
        const Vertex& b = mesh.vertices[mesh.indices[i + 1]];
        const Vertex& c = mesh.vertices[mesh.indices[i + 2]];
        const Vec3 face = cross(b.position - a.position, c.position - a.position);
        summary.area += length(face) / 2;
        summary.volume += dot(a.position, cross(b.position, c.position)) / 6;
        for (const Vertex* corner : {&a, &b, &c}) {
            summary.faces_match_normals &= dot(face, corner->normal) > 0.0F;
        }
    }
    return summary;
}

bool normals_have_unit_length(const MeshData& mesh) {
    return std::ranges::all_of(mesh.vertices, [](const Vertex& vertex) {
        return std::abs(length(vertex.normal) - 1.0F) < 1e-6F;
    });
}

} // namespace

TEST_CASE("The box mesh is a closed unit cube", "[math][mesh]") {
    const MeshData mesh = make_box();
    const MeshSummary summary = summarize(mesh);
    CHECK(mesh.indices.size() == 36);
    CHECK(normals_have_unit_length(mesh));
    CHECK(summary.faces_match_normals);
    CHECK_THAT(summary.area, WithinRel(6.0F, 1e-5F));
    CHECK_THAT(summary.volume, WithinRel(1.0F, 1e-5F));
}

TEST_CASE("The sphere mesh is a closed unit sphere", "[math][mesh]") {
    const MeshData mesh = make_sphere(32, 64);
    const MeshSummary summary = summarize(mesh);
    CHECK(normals_have_unit_length(mesh)); // the positions are the same vectors
    CHECK(summary.faces_match_normals);
    CHECK_THAT(summary.area, WithinRel(4 * std::numbers::pi_v<float>, 0.01F));
    CHECK_THAT(summary.volume, WithinRel(4 * std::numbers::pi_v<float> / 3, 0.01F));

    // The smallest allowed sphere is two pyramids with triangular bases.
    const MeshSummary smallest = summarize(make_sphere(2, 3));
    CHECK(smallest.faces_match_normals);
    CHECK(smallest.volume > 0.0F);
}

TEST_CASE("The plane mesh faces up", "[math][mesh]") {
    const MeshData mesh = make_plane();
    const MeshSummary summary = summarize(mesh);
    CHECK(summary.faces_match_normals);
    CHECK_THAT(summary.area, WithinRel(1.0F, 1e-5F));
    CHECK(mesh.vertices.front().normal == Vec3{0, 1, 0});
}
