#include "math/mesh_data.hpp"

#include <array>
#include <cassert>
#include <cmath>
#include <numbers>

namespace impulse::math {

namespace {

/// Adds a square with sides of length 1. `u` cross `v` is the normal.
void add_square(MeshData& mesh, const Vec3& center, const Vec3& u, const Vec3& v) {
    const auto first = static_cast<std::uint32_t>(mesh.vertices.size());
    const Vec3 normal = cross(u, v);
    const Vec3 half_u = u * 0.5F;
    const Vec3 half_v = v * 0.5F;
    mesh.vertices.push_back({center - half_u - half_v, normal});
    mesh.vertices.push_back({center + half_u - half_v, normal});
    mesh.vertices.push_back({center + half_u + half_v, normal});
    mesh.vertices.push_back({center - half_u + half_v, normal});
    mesh.indices.insert(mesh.indices.end(),
                        {first, first + 1, first + 2, first, first + 2, first + 3});
}

} // namespace

MeshData make_box() {
    constexpr Vec3 x{1.0F, 0.0F, 0.0F};
    constexpr Vec3 y{0.0F, 1.0F, 0.0F};
    constexpr Vec3 z{0.0F, 0.0F, 1.0F};
    MeshData mesh;
    // For each axis, the other two in the order that makes their cross product point along it.
    constexpr std::array<std::array<Vec3, 3>, 3> faces{{{x, y, z}, {y, z, x}, {z, x, y}}};
    for (const auto& [normal, u, v] : faces) {
        add_square(mesh, normal * 0.5F, u, v);
        add_square(mesh, normal * -0.5F, v, u);
    }
    return mesh;
}

MeshData make_sphere(std::uint32_t rings, std::uint32_t segments) {
    assert(rings >= 2 && segments >= 3);
    constexpr float pi = std::numbers::pi_v<float>;
    MeshData mesh;
    const auto add_vertex = [&mesh](const Vec3& p) { mesh.vertices.push_back({p, p}); };

    // The north pole, then the circles between the bands from north to south, then the south pole.
    add_vertex({0.0F, 1.0F, 0.0F});
    for (std::uint32_t ring = 1; ring < rings; ++ring) {
        const float polar = pi * static_cast<float>(ring) / static_cast<float>(rings);
        for (std::uint32_t segment = 0; segment < segments; ++segment) {
            const float around =
                2.0F * pi * static_cast<float>(segment) / static_cast<float>(segments);
            add_vertex({std::sin(polar) * std::cos(around), std::cos(polar),
                        std::sin(polar) * std::sin(around)});
        }
    }
    add_vertex({0.0F, -1.0F, 0.0F});

    const auto on_circle = [segments](std::uint32_t circle, std::uint32_t segment) {
        return 1 + circle * segments + segment % segments;
    };
    const auto south_pole = static_cast<std::uint32_t>(mesh.vertices.size() - 1);
    const std::uint32_t last_circle = rings - 2;
    for (std::uint32_t segment = 0; segment < segments; ++segment) {
        mesh.indices.insert(mesh.indices.end(),
                            {0, on_circle(0, segment + 1), on_circle(0, segment)});
        for (std::uint32_t circle = 0; circle < last_circle; ++circle) {
            const std::uint32_t a = on_circle(circle, segment);
            const std::uint32_t b = on_circle(circle + 1, segment);
            const std::uint32_t c = on_circle(circle + 1, segment + 1);
            const std::uint32_t d = on_circle(circle, segment + 1);
            mesh.indices.insert(mesh.indices.end(), {a, d, c, a, c, b});
        }
        mesh.indices.insert(mesh.indices.end(), {south_pole, on_circle(last_circle, segment),
                                                 on_circle(last_circle, segment + 1)});
    }
    return mesh;
}

MeshData make_plane() {
    MeshData mesh;
    add_square(mesh, {}, {0.0F, 0.0F, 1.0F}, {1.0F, 0.0F, 0.0F});
    return mesh;
}

} // namespace impulse::math
