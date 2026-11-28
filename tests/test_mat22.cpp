#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>

#include <numbers>

#include "math/Mat22.hpp"

using namespace impulse;
using Catch::Matchers::WithinAbs;

TEST_CASE("rotation by 90 degrees turns x into y", "[mat22]") {
    Mat22 r(std::numbers::pi_v<float> / 2.0f);
    Vec2 v = r * Vec2{1.0f, 0.0f};
    REQUIRE_THAT(v.x, WithinAbs(0.0f, 1e-6));
    REQUIRE_THAT(v.y, WithinAbs(1.0f, 1e-6));
}

TEST_CASE("transpose of a rotation undoes it", "[mat22]") {
    Mat22 r(0.73f);
    Vec2 v{2.0f, -3.0f};
    Vec2 back = r.transpose() * (r * v);
    REQUIRE_THAT(back.x, WithinAbs(v.x, 1e-5));
    REQUIRE_THAT(back.y, WithinAbs(v.y, 1e-5));

    // R^T R should be the identity
    Mat22 id = r.transpose() * r;
    REQUIRE_THAT(id.col1.x, WithinAbs(1.0f, 1e-6));
    REQUIRE_THAT(id.col1.y, WithinAbs(0.0f, 1e-6));
    REQUIRE_THAT(id.col2.x, WithinAbs(0.0f, 1e-6));
    REQUIRE_THAT(id.col2.y, WithinAbs(1.0f, 1e-6));
}
