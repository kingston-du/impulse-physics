#pragma once

#include <cmath>

#include "math/Vec2.hpp"

namespace impulse {

// 2x2 matrix stored as two columns. Mostly used as a rotation matrix.
struct Mat22 {
    Vec2 col1{1.0f, 0.0f};
    Vec2 col2{0.0f, 1.0f};

    constexpr Mat22() = default;
    constexpr Mat22(Vec2 c1, Vec2 c2) : col1(c1), col2(c2) {}

    // rotation by angle radians (counter clockwise)
    explicit Mat22(float angle) {
        float c = std::cos(angle);
        float s = std::sin(angle);
        col1 = {c, s};
        col2 = {-s, c};
    }

    constexpr Mat22 transpose() const {
        return {{col1.x, col2.x}, {col1.y, col2.y}};
    }
};

constexpr Vec2 operator*(const Mat22& m, Vec2 v) {
    return {m.col1.x * v.x + m.col2.x * v.y, m.col1.y * v.x + m.col2.y * v.y};
}

constexpr Mat22 operator*(const Mat22& a, const Mat22& b) {
    return {a * b.col1, a * b.col2};
}

constexpr Mat22 mabs(const Mat22& m) {
    return {vabs(m.col1), vabs(m.col2)};
}

} // namespace impulse
