#include "physics/World.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>

#include "physics/Collision.hpp"

namespace impulse {

int World::addBody(const Body& body) {
    bodies_.push_back(body);
    return static_cast<int>(bodies_.size()) - 1;
}

void World::step(float dt) {
    auto t0 = std::chrono::steady_clock::now();

    findContacts();
    integrateForces(dt);
    solveVelocities();
    integrateVelocities(dt);
    correctPositions();
    if (useBounds) enforceBounds();

    auto t1 = std::chrono::steady_clock::now();
    stats_.stepMs = std::chrono::duration<double, std::milli>(t1 - t0).count();
    stats_.contactCount = static_cast<int>(contacts_.size());
}

void World::findContacts() {
    oldContacts_.swap(contacts_);
    contacts_.clear();
    broadPhase.findPairs(bodies_, pairs_);
    stats_.pairsTested = broadPhase.pairsTested();

    for (const BodyPair& p : pairs_) {
        Manifold m;
        if (collide(bodies_[p.a], bodies_[p.b], m)) {
            m.a = p.a;
            m.b = p.b;
            contacts_.push_back(m);
        }
    }
    if (warmStarting) matchOldContacts();
}

void World::matchOldContacts() {
    // both lists are sorted by (a, b) because the broad phase sorts its
    // pairs, so this is just a merge
    size_t j = 0;
    for (Manifold& m : contacts_) {
        while (j < oldContacts_.size() &&
               (oldContacts_[j].a < m.a || (oldContacts_[j].a == m.a && oldContacts_[j].b < m.b))) {
            ++j;
        }
        if (j == oldContacts_.size()) break;
        const Manifold& old = oldContacts_[j];
        if (old.a != m.a || old.b != m.b) continue;

        // same pair as last step. a contact point that barely moved is
        // probably the same contact, so it starts with last step's impulse.
        for (int i = 0; i < m.count; ++i) {
            ContactPoint& c = m.contacts[i];
            for (int k = 0; k < old.count; ++k) {
                if (lengthSq(c.position - old.contacts[k].position) < kMatchDistSq) {
                    c.normalImpulse = old.contacts[k].normalImpulse;
                    c.tangentImpulse = old.contacts[k].tangentImpulse;
                    break;
                }
            }
        }
    }
}

void World::integrateForces(float dt) {
    for (Body& b : bodies_) {
        if (b.isStatic()) continue;
        b.velocity += (gravity + b.invMass * b.force) * dt;
        b.angularVelocity += b.invInertia * b.torque * dt;
    }
}

void World::preStep() {
    // stuff that doesn't change during the iterations gets computed once
    for (Manifold& m : contacts_) {
        Body& A = bodies_[m.a];
        Body& B = bodies_[m.b];
        const Vec2 n = m.normal;
        const Vec2 t = cross(n, 1.0f);
        const float e = std::min(A.restitution, B.restitution);

        for (int i = 0; i < m.count; ++i) {
            ContactPoint& c = m.contacts[i];
            c.rA = c.position - A.position;
            c.rB = c.position - B.position;

            float rnA = cross(c.rA, n);
            float rnB = cross(c.rB, n);
            float kn = A.invMass + B.invMass + rnA * rnA * A.invInertia + rnB * rnB * B.invInertia;
            c.normalMass = kn > 0.0f ? 1.0f / kn : 0.0f;

            float rtA = cross(c.rA, t);
            float rtB = cross(c.rB, t);
            float kt = A.invMass + B.invMass + rtA * rtA * A.invInertia + rtB * rtB * B.invInertia;
            c.tangentMass = kt > 0.0f ? 1.0f / kt : 0.0f;

            // bounce is based on the closing speed before the solver runs,
            // otherwise later iterations would see an already fixed velocity
            Vec2 dv = (B.velocity + cross(B.angularVelocity, c.rB)) -
                      (A.velocity + cross(A.angularVelocity, c.rA));
            float vn = dot(dv, n);
            c.velocityBias = vn < -restitutionThreshold ? -e * vn : 0.0f;

            // warm start: apply last step's impulse right away so the
            // iterations start close to the answer instead of from zero
            if (warmStarting) {
                Vec2 P = n * c.normalImpulse + t * c.tangentImpulse;
                A.applyImpulse(-P, c.rA);
                B.applyImpulse(P, c.rB);
            } else {
                c.normalImpulse = 0.0f;
                c.tangentImpulse = 0.0f;
            }
        }
    }
}

void World::solveVelocities() {
    preStep();
    // sequential impulses: go over every contact a few times so the
    // impulses can propagate through stacks and piles
    for (int it = 0; it < iterations; ++it) {
        for (Manifold& m : contacts_) {
            solveContact(m);
        }
    }
}

void World::solveContact(Manifold& m) {
    Body& A = bodies_[m.a];
    Body& B = bodies_[m.b];
    const Vec2 n = m.normal;
    const Vec2 t = cross(n, 1.0f);
    const float mu = std::sqrt(A.friction * B.friction);

    for (int i = 0; i < m.count; ++i) {
        ContactPoint& c = m.contacts[i];

        // normal impulse
        Vec2 dv = (B.velocity + cross(B.angularVelocity, c.rB)) -
                  (A.velocity + cross(A.angularVelocity, c.rA));
        float vn = dot(dv, n);
        float dPn = c.normalMass * (-vn + c.velocityBias);

        // clamp the running total, not this iteration's piece. a single
        // iteration is allowed to pull back some of what earlier ones pushed,
        // the total just can't go negative (contacts only push).
        float old = c.normalImpulse;
        c.normalImpulse = std::max(old + dPn, 0.0f);
        dPn = c.normalImpulse - old;

        Vec2 Pn = n * dPn;
        A.applyImpulse(-Pn, c.rA);
        B.applyImpulse(Pn, c.rB);

        // friction impulse
        dv = (B.velocity + cross(B.angularVelocity, c.rB)) -
             (A.velocity + cross(A.angularVelocity, c.rA));
        float vt = dot(dv, t);
        float dPt = c.tangentMass * (-vt);

        // coulomb: total friction stays inside mu * total normal impulse
        float maxPt = mu * c.normalImpulse;
        old = c.tangentImpulse;
        c.tangentImpulse = std::clamp(old + dPt, -maxPt, maxPt);
        dPt = c.tangentImpulse - old;

        Vec2 Pt = t * dPt;
        A.applyImpulse(-Pt, c.rA);
        B.applyImpulse(Pt, c.rB);
    }
}

void World::integrateVelocities(float dt) {
    // semi implicit euler, this uses the velocity that was just updated
    for (Body& b : bodies_) {
        if (b.isStatic()) continue;
        b.position += b.velocity * dt;
        b.angle += b.angularVelocity * dt;
        b.force = {};
        b.torque = 0.0f;
    }
}

void World::correctPositions() {
    for (const Manifold& m : contacts_) {
        Body& A = bodies_[m.a];
        Body& B = bodies_[m.b];
        float invMassSum = A.invMass + B.invMass;
        if (invMassSum <= 0.0f) continue;

        float pen = 0.0f;
        for (int i = 0; i < m.count; ++i) pen = std::max(pen, m.contacts[i].penetration);

        float amount = std::max(pen - penetrationSlop, 0.0f) / invMassSum * correctionPercent;
        Vec2 correction = m.normal * amount;
        // heavier bodies move less
        A.position -= correction * A.invMass;
        B.position += correction * B.invMass;
    }
}

void World::enforceBounds() {
    for (Body& b : bodies_) {
        const auto* c = std::get_if<Circle>(&b.shape);
        if (!c) continue;
        float r = c->radius;
        float e = b.restitution;
        if (b.position.x - r < boundsMin.x && b.velocity.x < 0.0f) {
            b.position.x = boundsMin.x + r;
            b.velocity.x *= -e;
        }
        if (b.position.x + r > boundsMax.x && b.velocity.x > 0.0f) {
            b.position.x = boundsMax.x - r;
            b.velocity.x *= -e;
        }
        if (b.position.y - r < boundsMin.y && b.velocity.y < 0.0f) {
            b.position.y = boundsMin.y + r;
            b.velocity.y *= -e;
        }
        if (b.position.y + r > boundsMax.y && b.velocity.y > 0.0f) {
            b.position.y = boundsMax.y - r;
            b.velocity.y *= -e;
        }
    }
}

} // namespace impulse
