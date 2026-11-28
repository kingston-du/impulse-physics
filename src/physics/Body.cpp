#include "physics/Body.hpp"

#include <numbers>

namespace impulse {

Body::Body(const Shape& s, Vec2 pos, float density) : position(pos), shape(s) {
    setDensity(density);
}

void Body::setDensity(float density) {
    if (const auto* c = std::get_if<Circle>(&shape)) {
        float r2 = c->radius * c->radius;
        mass = std::numbers::pi_v<float> * r2 * density;
        // solid disk: I = 1/2 m r^2
        inertia = 0.5f * mass * r2;
    } else if (const auto* b = std::get_if<Box>(&shape)) {
        Vec2 h = b->halfExtents;
        mass = 4.0f * h.x * h.y * density;
        // rectangle: I = m (w^2 + h^2) / 12, with w = 2 hx and h = 2 hy
        inertia = mass * (h.x * h.x + h.y * h.y) / 3.0f;
    }

    invMass = mass > 0.0f ? 1.0f / mass : 0.0f;
    invInertia = inertia > 0.0f ? 1.0f / inertia : 0.0f;
}

void Body::applyImpulse(Vec2 impulse, Vec2 contactVector) {
    velocity += invMass * impulse;
    angularVelocity += invInertia * cross(contactVector, impulse);
}

} // namespace impulse
