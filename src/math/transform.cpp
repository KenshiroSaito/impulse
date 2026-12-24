#include "math/transform.hpp"

namespace impulse::math {

Transform operator*(const Transform& a, const Transform& b) {
    return {.position = transform_point(a, b.position),
            .orientation = a.orientation * b.orientation};
}

Transform inverse(const Transform& transform) {
    const Quaternion orientation = conjugate(transform.orientation);
    return {.position = -rotate(orientation, transform.position), .orientation = orientation};
}

Mat4 to_mat4(const Transform& transform) {
    return Mat4::from_affine(to_mat3(transform.orientation), transform.position);
}

} // namespace impulse::math
