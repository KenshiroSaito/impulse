#pragma once

#include "math/aabb.hpp"
#include "math/mat4.hpp"
#include "math/vec3.hpp"

namespace impulse::math {

/// How a directional light sees a scene.
struct ShadowView {
    Mat4 view_projection; // to OpenGL clip space, with parallel rays
    float texel_size;     // in metres, the same along both sides of the shadow map
};

/// Fits a square shadow map with `resolution` texels along each side around a box. `to_light` has
/// unit length and must not be vertical.
///
/// The size of a texel changes only in steps, and the texels lie on a grid that is fixed in the
/// world. The edges of shadows would otherwise flicker whenever the box changes a little.
ShadowView fit_shadow_view(const Vec3& to_light, const Aabb& box, int resolution);

} // namespace impulse::math
