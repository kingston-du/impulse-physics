#include "physics/Collision.hpp"

#include <algorithm>

#include "math/Mat22.hpp"

namespace impulse {

bool collideCircles(const Body& a, const Body& b, Manifold& m) {
    float ra = std::get<Circle>(a.shape).radius;
    float rb = std::get<Circle>(b.shape).radius;

    Vec2 d = b.position - a.position;
    float distSq = lengthSq(d);
    float rsum = ra + rb;
    if (distSq > rsum * rsum) return false;

    float dist = std::sqrt(distSq);
    m.count = 1;
    if (dist > 1e-6f) {
        m.normal = d / dist;
    } else {
        // centers on top of each other, any direction works
        m.normal = {0.0f, 1.0f};
    }
    m.contacts[0].penetration = rsum - dist;
    // put the contact halfway through the overlap
    m.contacts[0].position = a.position + m.normal * (ra - 0.5f * m.contacts[0].penetration);
    return true;
}

bool collideCircleBox(const Body& circle, const Body& box, Manifold& m) {
    float r = std::get<Circle>(circle.shape).radius;
    Vec2 h = std::get<Box>(box.shape).halfExtents;

    // work in the box's local space where it's just an axis aligned box
    Mat22 rot(box.angle);
    Vec2 local = rot.transpose() * (circle.position - box.position);
    Vec2 clamped{std::clamp(local.x, -h.x, h.x), std::clamp(local.y, -h.y, h.y)};

    Vec2 nLocal;      // from the box toward the circle
    Vec2 pointLocal;  // contact point on the box surface
    float penetration;

    if (local != clamped) {
        // center is outside the box, closest point is the clamped one
        Vec2 diff = local - clamped;
        float d2 = lengthSq(diff);
        if (d2 > r * r) return false;
        float d = std::sqrt(d2);
        nLocal = diff / d;
        pointLocal = clamped;
        penetration = r - d;
    } else {
        // center is inside the box. push it out through the closest face.
        float dx = h.x - std::abs(local.x);
        float dy = h.y - std::abs(local.y);
        if (dx < dy) {
            float sx = local.x < 0.0f ? -1.0f : 1.0f;
            nLocal = {sx, 0.0f};
            pointLocal = {sx * h.x, local.y};
            penetration = r + dx;
        } else {
            float sy = local.y < 0.0f ? -1.0f : 1.0f;
            nLocal = {0.0f, sy};
            pointLocal = {local.x, sy * h.y};
            penetration = r + dy;
        }
    }

    m.count = 1;
    m.normal = -(rot * nLocal);
    m.contacts[0].position = box.position + rot * pointLocal;
    m.contacts[0].penetration = penetration;
    return true;
}

bool collide(const Body& a, const Body& b, Manifold& m) {
    bool aCircle = std::holds_alternative<Circle>(a.shape);
    bool bCircle = std::holds_alternative<Circle>(b.shape);
    if (aCircle && bCircle) return collideCircles(a, b, m);
    if (aCircle && !bCircle) return collideCircleBox(a, b, m);
    if (!aCircle && bCircle) {
        // same test with the roles swapped, then flip the normal so it
        // still points from a to b
        if (!collideCircleBox(b, a, m)) return false;
        m.normal = -m.normal;
        return true;
    }
    // TODO: box vs box
    return false;
}

} // namespace impulse
