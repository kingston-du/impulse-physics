#pragma once

#include "physics/Body.hpp"
#include "physics/Manifold.hpp"

namespace impulse {

// Narrow phase. Fills normal and contact points and returns true if the
// shapes overlap or touch. Does not set m.a / m.b, the caller does that.
bool collide(const Body& a, const Body& b, Manifold& m);

bool collideCircles(const Body& a, const Body& b, Manifold& m);
// a has to be the circle, b the box. normal points from circle to box.
bool collideCircleBox(const Body& circle, const Body& box, Manifold& m);

} // namespace impulse
