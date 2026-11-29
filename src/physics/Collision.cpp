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

namespace {

struct Segment {
    Vec2 p[2];
};

// Keeps the part of the segment that's on the back side of the line
// dot(n, x) = offset. Returns how many points are left (0, 1 or 2).
int clipSegment(Segment& out, const Segment& in, Vec2 n, float offset) {
    int count = 0;
    float d0 = dot(n, in.p[0]) - offset;
    float d1 = dot(n, in.p[1]) - offset;

    if (d0 <= 0.0f) out.p[count++] = in.p[0];
    if (d1 <= 0.0f) out.p[count++] = in.p[1];

    // the points are on opposite sides, add the intersection
    if (d0 * d1 < 0.0f && count < 2) {
        float t = d0 / (d0 - d1);
        out.p[count++] = in.p[0] + t * (in.p[1] - in.p[0]);
    }
    return count;
}

// The edge of the incident box whose normal is most anti parallel to the
// reference face normal n.
Segment incidentEdge(Vec2 h, Vec2 pos, const Mat22& rot, Vec2 n) {
    // n in the incident box's frame, flipped to point into the box
    Vec2 nl = -(rot.transpose() * n);
    Vec2 a, b;
    if (std::abs(nl.x) > std::abs(nl.y)) {
        if (nl.x > 0.0f) { a = {h.x, -h.y}; b = {h.x, h.y}; }
        else             { a = {-h.x, h.y}; b = {-h.x, -h.y}; }
    } else {
        if (nl.y > 0.0f) { a = {h.x, h.y}; b = {-h.x, h.y}; }
        else             { a = {-h.x, -h.y}; b = {h.x, -h.y}; }
    }
    return {{pos + rot * a, pos + rot * b}};
}

} // namespace

bool collideBoxes(const Body& A, const Body& B, Manifold& m) {
    Vec2 hA = std::get<Box>(A.shape).halfExtents;
    Vec2 hB = std::get<Box>(B.shape).halfExtents;

    Mat22 rotA(A.angle), rotB(B.angle);
    Mat22 rotAT = rotA.transpose(), rotBT = rotB.transpose();

    Vec2 dp = B.position - A.position;
    Vec2 dA = rotAT * dp;     // B's center in A's frame
    Vec2 dB = rotBT * dp;     // same thing in B's frame

    Mat22 C = rotAT * rotB;   // B's axes in A's frame
    Mat22 absC = mabs(C);
    Mat22 absCT = absC.transpose();

    // separation along A's two axes and B's two axes. each is (distance
    // between centers projected on the axis) minus (both boxes' projected
    // radii). anything positive means we found a separating axis.
    Vec2 faceA = vabs(dA) - hA - absC * hB;
    if (faceA.x > 0.0f || faceA.y > 0.0f) return false;
    Vec2 faceB = vabs(dB) - absCT * hA - hB;
    if (faceB.x > 0.0f || faceB.y > 0.0f) return false;

    // pick the axis with the least penetration. the tolerances make it
    // prefer A's faces when it's close, otherwise the reference face can
    // flip back and forth between frames and stacks get jittery.
    enum Axis { FaceAX, FaceAY, FaceBX, FaceBY };
    const float relTol = 0.95f;
    const float absTol = 0.01f;

    Axis axis = FaceAX;
    float separation = faceA.x;
    Vec2 normal = dA.x > 0.0f ? rotA.col1 : -rotA.col1;

    if (faceA.y > relTol * separation + absTol * hA.y) {
        axis = FaceAY;
        separation = faceA.y;
        normal = dA.y > 0.0f ? rotA.col2 : -rotA.col2;
    }
    if (faceB.x > relTol * separation + absTol * hB.x) {
        axis = FaceBX;
        separation = faceB.x;
        normal = dB.x > 0.0f ? rotB.col1 : -rotB.col1;
    }
    if (faceB.y > relTol * separation + absTol * hB.y) {
        axis = FaceBY;
        separation = faceB.y;
        normal = dB.y > 0.0f ? rotB.col2 : -rotB.col2;
    }

    // set up the reference face (front) and its two side planes
    Vec2 frontNormal, sideNormal;
    float front, negSide, posSide;
    Segment incident;

    switch (axis) {
    case FaceAX: {
        frontNormal = normal;
        front = dot(A.position, frontNormal) + hA.x;
        sideNormal = rotA.col2;
        float side = dot(A.position, sideNormal);
        negSide = -side + hA.y;
        posSide = side + hA.y;
        incident = incidentEdge(hB, B.position, rotB, frontNormal);
        break;
    }
    case FaceAY: {
        frontNormal = normal;
        front = dot(A.position, frontNormal) + hA.y;
        sideNormal = rotA.col1;
        float side = dot(A.position, sideNormal);
        negSide = -side + hA.x;
        posSide = side + hA.x;
        incident = incidentEdge(hB, B.position, rotB, frontNormal);
        break;
    }
    case FaceBX: {
        frontNormal = -normal;
        front = dot(B.position, frontNormal) + hB.x;
        sideNormal = rotB.col2;
        float side = dot(B.position, sideNormal);
        negSide = -side + hB.y;
        posSide = side + hB.y;
        incident = incidentEdge(hA, A.position, rotA, frontNormal);
        break;
    }
    case FaceBY:
    default: {
        frontNormal = -normal;
        front = dot(B.position, frontNormal) + hB.y;
        sideNormal = rotB.col1;
        float side = dot(B.position, sideNormal);
        negSide = -side + hB.x;
        posSide = side + hB.x;
        incident = incidentEdge(hA, A.position, rotA, frontNormal);
        break;
    }
    }

    // clip the incident edge against both side planes of the reference face
    Segment clip1, clip2;
    if (clipSegment(clip1, incident, -sideNormal, negSide) < 2) return false;
    if (clipSegment(clip2, clip1, sideNormal, posSide) < 2) return false;

    // keep the points that are actually behind the reference face
    m.count = 0;
    m.normal = normal;
    for (const Vec2& p : clip2.p) {
        float sep = dot(frontNormal, p) - front;
        if (sep <= 0.0f) {
            ContactPoint& c = m.contacts[m.count++];
            c.penetration = -sep;
            // slide the point onto the reference face
            c.position = p - sep * frontNormal;
        }
    }
    return m.count > 0;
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
    return collideBoxes(a, b, m);
}

} // namespace impulse
