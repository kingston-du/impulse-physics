#include "app/Scenes.hpp"

namespace impulse {

float Scenes::rand(float lo, float hi) {
    // same LCG as the tests, keeps scenes repeatable
    seed_ = seed_ * 1664525u + 1013904223u;
    return lo + (hi - lo) * (static_cast<float>(seed_ >> 8) / static_cast<float>(1u << 24));
}

void Scenes::resetWorld(World& world) {
    world.clear();
    world.gravity = {0.0f, -9.81f};
    // real static boxes for the floor and walls now, not the bounds hack
    world.useBounds = false;
    toSpawn_ = 0;
    seed_ = 1;
}

void Scenes::addWalls(World& world) {
    const float t = 0.5f; // half thickness
    Body floor(Box{{size_.x * 0.5f, t}}, Vec2{size_.x * 0.5f, t}, 0.0f);
    Body left(Box{{t, size_.y * 0.5f}}, Vec2{t, size_.y * 0.5f}, 0.0f);
    Body right(Box{{t, size_.y * 0.5f}}, Vec2{size_.x - t, size_.y * 0.5f}, 0.0f);
    world.addBody(floor);
    world.addBody(left);
    world.addBody(right);
}

void Scenes::load(int id, World& world) {
    resetWorld(world);
    addWalls(world);
    current_ = id;

    switch (id) {
    case 0:
        // just the walls, used by --find-max
        break;
    case 2:
        // 2000 balls, dropped in a few at a time from the top
        toSpawn_ = 2000;
        break;
    case 5: {
        // stress test: fill most of the screen with small balls at once
        const float r = 0.25f;
        const float spacing = 2.0f * r + 0.05f;
        for (float y = 1.0f + r + 0.1f; y < size_.y - 2.0f; y += spacing) {
            for (float x = 1.0f + r + 0.1f; x < size_.x - 1.0f - r; x += spacing) {
                Body b(Circle{r}, Vec2{x, y});
                b.velocity = {rand(-1.0f, 1.0f), rand(-1.0f, 1.0f)};
                world.addBody(b);
            }
        }
        break;
    }
    default:
        current_ = 2;
        toSpawn_ = 2000;
        break;
    }
}

void Scenes::update(World& world) {
    if (toSpawn_ <= 0) return;
    for (int i = 0; i < 8 && toSpawn_ > 0; ++i, --toSpawn_) {
        Body b(Circle{rand(0.25f, 0.4f)}, Vec2{rand(1.5f, size_.x - 1.5f), size_.y - 1.0f});
        b.velocity = {rand(-2.0f, 2.0f), rand(-6.0f, -2.0f)};
        b.restitution = 0.3f;
        world.addBody(b);
    }
}

const char* Scenes::name() const {
    switch (current_) {
    case 0: return "empty";
    case 2: return "ball rain";
    case 5: return "stress test";
    default: return "?";
    }
}

} // namespace impulse
