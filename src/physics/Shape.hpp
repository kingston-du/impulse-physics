#pragma once

#include <variant>

#include "math/Vec2.hpp"

namespace impulse {

struct Circle {
    float radius = 0.5f;
};

struct Box {
    Vec2 halfExtents{0.5f, 0.5f};
};

using Shape = std::variant<Circle, Box>;

} // namespace impulse
