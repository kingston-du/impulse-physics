#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>

#include <algorithm>

#include "physics/Collision.hpp"

using namespace impulse;
using Catch::Matchers::WithinAbs;

namespace {
Body circleAt(float x, float y, float r) {
    return Body(Circle{r}, Vec2{x, y});
}
} // namespace

TEST_CASE("circle vs circle overlapping", "[collision][circle]") {
    Body a = circleAt(0.0f, 0.0f, 1.0f);
    Body b = circleAt(1.5f, 0.0f, 1.0f);
    Manifold m;
    REQUIRE(collide(a, b, m));
    REQUIRE(m.count == 1);
    REQUIRE_THAT(m.contacts[0].penetration, WithinAbs(0.5f, 1e-6));
    // normal should point from a to b
    REQUIRE_THAT(m.normal.x, WithinAbs(1.0f, 1e-6));
    REQUIRE_THAT(m.normal.y, WithinAbs(0.0f, 1e-6));
}

TEST_CASE("circle vs circle touching counts as contact", "[collision][circle]") {
    Body a = circleAt(0.0f, 0.0f, 1.0f);
    Body b = circleAt(0.0f, 2.0f, 1.0f);
    Manifold m;
    REQUIRE(collide(a, b, m));
    REQUIRE_THAT(m.contacts[0].penetration, WithinAbs(0.0f, 1e-6));
    REQUIRE_THAT(m.contacts[0].position.y, WithinAbs(1.0f, 1e-6));
}

TEST_CASE("circle vs circle separated", "[collision][circle]") {
    Body a = circleAt(0.0f, 0.0f, 1.0f);
    Body b = circleAt(3.0f, 1.0f, 1.0f);
    Manifold m;
    REQUIRE_FALSE(collide(a, b, m));
}

TEST_CASE("circle vs circle with same center does not produce NaN", "[collision][circle]") {
    Body a = circleAt(2.0f, 2.0f, 1.0f);
    Body b = circleAt(2.0f, 2.0f, 0.5f);
    Manifold m;
    REQUIRE(collide(a, b, m));
    REQUIRE_THAT(length(m.normal), WithinAbs(1.0f, 1e-6));
    REQUIRE_THAT(m.contacts[0].penetration, WithinAbs(1.5f, 1e-6));
}

namespace {
Body boxAt(float x, float y, float hx, float hy, float angle = 0.0f) {
    Body b(Box{{hx, hy}}, Vec2{x, y});
    b.angle = angle;
    return b;
}
} // namespace

TEST_CASE("circle vs box overlapping a face", "[collision][circlebox]") {
    Body c = circleAt(0.0f, 1.3f, 0.5f);
    Body b = boxAt(0.0f, 0.0f, 2.0f, 1.0f);
    Manifold m;
    REQUIRE(collide(c, b, m));
    REQUIRE(m.count == 1);
    REQUIRE_THAT(m.contacts[0].penetration, WithinAbs(0.2f, 1e-5));
    // circle is above the box, so circle -> box is straight down
    REQUIRE_THAT(m.normal.x, WithinAbs(0.0f, 1e-6));
    REQUIRE_THAT(m.normal.y, WithinAbs(-1.0f, 1e-6));

    // swapping the order flips the normal
    Manifold m2;
    REQUIRE(collide(b, c, m2));
    REQUIRE_THAT(m2.normal.y, WithinAbs(1.0f, 1e-6));
}

TEST_CASE("circle vs box touching and separated", "[collision][circlebox]") {
    Body b = boxAt(0.0f, 0.0f, 1.0f, 1.0f);
    Manifold m;

    Body touching = circleAt(1.5f, 0.0f, 0.5f);
    REQUIRE(collide(touching, b, m));
    REQUIRE_THAT(m.contacts[0].penetration, WithinAbs(0.0f, 1e-6));

    // near the corner: inside the AABB of the box + radius but not touching
    Body corner = circleAt(1.4f, 1.4f, 0.5f);
    REQUIRE_FALSE(collide(corner, b, m));
}

TEST_CASE("circle vs rotated box uses the box's local frame", "[collision][circlebox]") {
    // box rotated 45 degrees, so its corner points straight up at y = sqrt(2)
    Body b = boxAt(0.0f, 0.0f, 1.0f, 1.0f, 0.785398163f);
    Body c = circleAt(0.0f, 1.8f, 0.5f);
    Manifold m;
    REQUIRE(collide(c, b, m));
    REQUIRE_THAT(m.contacts[0].penetration, WithinAbs(0.5f - (1.8f - 1.41421356f), 1e-4));
}

TEST_CASE("circle center inside a box still gets pushed out", "[collision][circlebox]") {
    Body c = circleAt(0.8f, 0.0f, 0.25f);
    Body b = boxAt(0.0f, 0.0f, 1.0f, 2.0f);
    Manifold m;
    REQUIRE(collide(c, b, m));
    // closest face is +x, so the circle should leave that way (normal from
    // circle to box points -x)
    REQUIRE_THAT(m.normal.x, WithinAbs(-1.0f, 1e-6));
    REQUIRE_THAT(m.contacts[0].penetration, WithinAbs(0.25f + 0.2f, 1e-5));
}

TEST_CASE("box resting on box gives two contact points", "[collision][box]") {
    Body ground = boxAt(0.0f, 0.0f, 5.0f, 0.5f);
    Body top = boxAt(0.3f, 0.95f, 0.5f, 0.5f);
    Manifold m;
    REQUIRE(collide(ground, top, m));
    REQUIRE(m.count == 2);
    REQUIRE_THAT(m.normal.y, WithinAbs(1.0f, 1e-6));
    for (int i = 0; i < 2; ++i) {
        REQUIRE_THAT(m.contacts[i].penetration, WithinAbs(0.05f, 1e-5));
    }
    // contact points are at the bottom corners of the top box
    float xs[2] = {m.contacts[0].position.x, m.contacts[1].position.x};
    REQUIRE_THAT(std::min(xs[0], xs[1]), WithinAbs(-0.2f, 1e-5));
    REQUIRE_THAT(std::max(xs[0], xs[1]), WithinAbs(0.8f, 1e-5));
}

TEST_CASE("box corner hitting a box face gives one contact point", "[collision][box]") {
    Body ground = boxAt(0.0f, 0.0f, 5.0f, 0.5f);
    // diamond: bottom corner at y = 2 - sqrt(2) ~ 0.586, overlapping by ~0.0858
    Body diamond = boxAt(0.0f, 2.0f - 0.0858f, 1.0f, 1.0f, 0.785398163f);
    Manifold m;
    REQUIRE(collide(ground, diamond, m));
    REQUIRE(m.count == 1);
    REQUIRE_THAT(m.contacts[0].position.x, WithinAbs(0.0f, 1e-4));
}

TEST_CASE("box vs box touching and separated", "[collision][box]") {
    Body a = boxAt(0.0f, 0.0f, 1.0f, 1.0f);
    Manifold m;

    Body touching = boxAt(2.0f, 0.0f, 1.0f, 1.0f);
    REQUIRE(collide(a, touching, m));
    REQUIRE_THAT(m.contacts[0].penetration, WithinAbs(0.0f, 1e-6));

    Body apart = boxAt(2.5f, 0.3f, 1.0f, 1.0f);
    REQUIRE_FALSE(collide(a, apart, m));

    // AABBs overlap but a rotated box doesn't actually touch. SAT should
    // find the separating axis on the rotated box.
    Body rotated = boxAt(2.2f, 2.2f, 1.0f, 1.0f, 0.785398163f);
    REQUIRE_FALSE(collide(a, rotated, m));
}
