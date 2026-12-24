#pragma once

#include "math/vec3.hpp"

#include <cstdint>
#include <vector>

namespace impulse::math {

struct Vertex {
    Vec3 position;
    Vec3 normal;
};

/// Triangles whose corners run counter-clockwise when seen from outside.
struct MeshData {
    std::vector<Vertex> vertices;
    std::vector<std::uint32_t> indices;
};

/// A cube with sides of length 1, centred on the origin.
MeshData make_box();

/// A sphere of radius 1 around the origin, with `rings` bands from pole to pole (at least 2) and
/// `segments` around the Y axis (at least 3).
MeshData make_sphere(std::uint32_t rings, std::uint32_t segments);

/// A square with sides of length 1 in the XZ plane, facing +Y.
MeshData make_plane();

} // namespace impulse::math
