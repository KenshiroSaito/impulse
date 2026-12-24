#pragma once

#include "math/vec3.hpp"

#include <array>
#include <cstddef>

namespace impulse::math {

/// A 3x3 matrix for column vectors, stored column by column like in OpenGL.
struct Mat3 {
    std::array<float, 9> elements{};

    static constexpr Mat3 diagonal(const Vec3& d) {
        return from_columns({d.x, 0.0F, 0.0F}, {0.0F, d.y, 0.0F}, {0.0F, 0.0F, d.z});
    }
    static constexpr Mat3 identity() { return diagonal({1.0F, 1.0F, 1.0F}); }
    static constexpr Mat3 from_columns(const Vec3& a, const Vec3& b, const Vec3& c) {
        return {{a.x, a.y, a.z, b.x, b.y, b.z, c.x, c.y, c.z}};
    }

    constexpr float& operator()(std::size_t row, std::size_t column) {
        return elements[column * 3 + row];
    }
    constexpr float operator()(std::size_t row, std::size_t column) const {
        return elements[column * 3 + row];
    }
    [[nodiscard]] constexpr Vec3 column(std::size_t index) const {
        return {(*this)(0, index), (*this)(1, index), (*this)(2, index)};
    }

    /// Exact comparison.
    constexpr bool operator==(const Mat3&) const = default;
};

constexpr Vec3 operator*(const Mat3& m, const Vec3& v) {
    return m.column(0) * v.x + m.column(1) * v.y + m.column(2) * v.z;
}

constexpr Mat3 operator*(const Mat3& a, const Mat3& b) {
    return Mat3::from_columns(a * b.column(0), a * b.column(1), a * b.column(2));
}

constexpr Mat3 operator*(const Mat3& m, float scale) {
    return Mat3::from_columns(m.column(0) * scale, m.column(1) * scale, m.column(2) * scale);
}

constexpr Mat3 operator+(const Mat3& a, const Mat3& b) {
    return Mat3::from_columns(a.column(0) + b.column(0), a.column(1) + b.column(1),
                              a.column(2) + b.column(2));
}

constexpr Mat3 transpose(const Mat3& m) {
    return Mat3::from_columns({m(0, 0), m(0, 1), m(0, 2)}, {m(1, 0), m(1, 1), m(1, 2)},
                              {m(2, 0), m(2, 1), m(2, 2)});
}

constexpr float determinant(const Mat3& m) {
    return dot(m.column(0), cross(m.column(1), m.column(2)));
}

/// The matrix must be invertible.
Mat3 inverse(const Mat3& m);

} // namespace impulse::math
