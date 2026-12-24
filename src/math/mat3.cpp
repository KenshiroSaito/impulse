#include "math/mat3.hpp"

#include <cassert>

namespace impulse::math {

Mat3 inverse(const Mat3& m) {
    const Vec3 a = m.column(0);
    const Vec3 b = m.column(1);
    const Vec3 c = m.column(2);
    const float det = determinant(m);
    assert(det != 0.0F);
    // The rows of the inverse are the cross products of the columns, divided by the determinant.
    return transpose(Mat3::from_columns(cross(b, c), cross(c, a), cross(a, b))) * (1.0F / det);
}

} // namespace impulse::math
