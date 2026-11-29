# Impulse

![demo](docs/demo.gif)

Impulse is a 2D rigid body physics engine I wrote from scratch in C++20. It simulates circles and rotating boxes with gravity, restitution, and Coulomb friction, using a fixed 120 Hz timestep, SAT collision detection, and an iterative sequential impulse solver (the same basic approach Box2D uses). A spatial hash broad phase keeps it fast with thousands of bodies, and a 21 box pyramid sits completely still until you knock it over. raylib is only used to open a window, read input and draw things. All of the physics code is mine.

## Features

- Fixed timestep loop at 120 Hz, decoupled from rendering
- Semi-implicit Euler integration for position and rotation
- Narrow phase for circle vs circle, circle vs box, and box vs box (SAT on the face normals, then clipping to get 1 or 2 contact points)
- Sequential impulse solver with restitution, friction, and angular terms, 10 iterations per step
- Accumulated impulse clamping and warm starting, which is what lets box stacks stay still
- Positional correction with slop so things don't sink into each other
- Uniform spatial hash grid broad phase, with a brute force mode to compare against
- Mouse: left click spawns a circle, right click spawns a box, drag before letting go to throw it
- Scenes: `1` pyramid, `2` ball rain (2,000 balls), `3` Newton's cradle, `4` dominoes, `5` stress test
- Keys: `F1` contact points and normals, `F2` broad phase grid, `F3` grid vs brute force, `Space` pause, `.` single step, `B` cannonball, `R` restart
- Headless benchmark that prints CSV
- 27 unit tests covering the math, every collision pair, momentum and energy conservation, determinism, and pyramid stability, run in GitHub Actions on Linux

## How it works

Every physics step (1/120 s) goes through the same pipeline:

```
  bodies
    |
    v
  broad phase       spatial hash: which pairs are close enough to bother checking?
    |
    v
  narrow phase      exact shape test for each candidate pair -> contact manifolds
    |               (match contacts with last step's for warm starting)
    v
  integrate forces  v += (gravity + F/m) * dt,  w += (torque / I) * dt
    |
    v
  pre-step          per contact: effective masses, restitution target,
    |               apply last step's impulses (warm start)
    v
  solve contacts    sequential impulses, 10 passes over every contact
    |
    v
  integrate vel.    x += v * dt,  angle += w * dt  (new v, so it's semi-implicit)
    |
    v
  fix overlap       push bodies apart by whatever penetration is left past the slop
```

**The solver.** For each contact point the solver looks at how fast the two bodies are moving toward each other at that point (including the spin, which is where the `r x n` and inverse inertia terms come in). It applies an impulse along the normal that cancels that speed, plus some bounce based on restitution, and then a friction impulse along the tangent. The problem is that fixing one contact messes up the ones next to it. A box at the bottom of a pyramid has boxes pushing on it from above and the ground pushing from below. So instead of solving all of that at once, the solver just loops over every contact 10 times, and each pass the impulses get closer to agreeing with each other. That's sequential impulses.

Two details made a huge difference for stacking:

1. **Clamping the accumulated impulse instead of each piece.** Contacts can only push, never pull, so the impulse has to stay positive. If you clamp each iteration's impulse on its own, the solver can't take back an overshoot from an earlier pass. Clamping the running total lets it correct itself. Friction works the same way, the total friction impulse stays inside `mu * normal impulse`.
2. **Warm starting.** Each step, contacts that line up with a contact from the previous step start with that step's impulse already applied. A resting box needs about the same impulse every frame, so the solver starts almost at the answer. Without it, my pyramid slowly crept sideways (about 10 cm after 10 seconds). With it the boxes move less than a millimeter, and there's a test for that.

**Box vs box.** It checks the 4 face normals (2 per box) as separating axes. If any of them separates the boxes there's no collision. Otherwise the axis with the least overlap gives the reference face. The edge of the other box that faces it the most is the incident edge, and that edge gets clipped against the sides of the reference face. Whatever's left behind the reference face becomes the contact points, so a box lying flat gets 2 points and a box landing on its corner gets 1. The axis choice is biased a bit toward the first box's faces so the reference face doesn't flip back and forth between frames, which otherwise causes jitter.

**Broad phase.** Each body's bounding box gets hashed into grid cells about 2x the average body size, and only pairs that share a cell get tested. Instead of a `std::unordered_map` of vectors it counting-sorts the (cell, body) entries into one flat array, which is a lot nicer for the cache. A pair that spans several cells only gets reported from the cell holding the corner of the overlap region, so there's no set needed to remove duplicates. Pairs get sorted at the end so grid mode and brute force mode feed the solver in exactly the same order, and the simulation comes out bit-identical either way (also tested).

Bodies live in one `std::vector<Body>` and everything else (pairs, manifolds) refers to them by index, so the data stays contiguous.

## Benchmarks

Measured with `./build/bench` in a Release build on an Apple M3. The scene is a pile of circles falling into a box. Each row is the average over 300 steps after letting it settle for 1 second.

| Bodies | Brute force step (ms) | Grid step (ms) | Speedup | Pairs tested (brute) | Pairs tested (grid) |
|-------:|------:|------:|------:|-----------:|-------:|
| 500    | 0.28  | 0.16  | 1.7x  | 124,750    | 3,013  |
| 1,000  | 0.73  | 0.33  | 2.2x  | 499,500    | 7,624  |
| 2,000  | 2.36  | 0.65  | 3.6x  | 1,999,000  | 16,596 |
| 5,000  | 12.69 | 1.47  | 8.6x  | 12,497,500 | 39,886 |

![benchmark chart](docs/bench.svg)

At small counts the solver is most of the cost so the grid doesn't help that much, but brute force grows with n² and falls apart past a couple thousand bodies. At 5,000 bodies the grid tests about 300x fewer pairs.

With rendering on and physics at 120 Hz, the demo app holds 60 FPS up to around **4,400 bodies** (three runs gave 4,258, 4,443 and 4,628). `./build/impulse --find-max` measures this by adding a row of balls every half second until the average frame time goes over 16.7 ms.

## Building

You need CMake 3.20+ and a C++20 compiler. raylib 5.5 and Catch2 get downloaded by CMake, so there's nothing else to install (on Linux you'll need the usual X11/OpenGL dev packages for raylib, see the CI file).

```bash
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build -j
./build/impulse
```

Tests: `ctest --test-dir build`. Benchmark: `./build/bench`. To redo the chart: `./build/bench > docs/bench.csv && python3 scripts/plot_bench.py docs/bench.csv docs/bench.svg`. The GIF up top came from `./build/impulse --demo --record frames --frames 600` and ffmpeg.

## What I'd do next

- **Continuous collision detection.** Right now a small fast object can move past a thin one in a single step and never register a hit (tunneling). Substepping helps a bit, but the real fix is a time of impact solve for fast bodies.
- **Joints and constraints.** Hinges, distance joints, ropes. The solver already works in terms of impulses on constraints, so this mostly means new constraint types. It would also let me make a real Newton's cradle instead of one lying on the floor.
- **Sleeping and islands.** Bodies that stop moving could stop being simulated, and splitting contacts into islands would make it easy to solve them on multiple threads.
- **3D.** Quaternions for orientation, a full 3x3 inertia tensor, and GJK/EPA instead of SAT since there are way too many axes to check for general convex shapes.

## References

- Erin Catto's GDC talks, especially "Fast and Simple Physics using Sequential Impulses" (2006) and "Understanding Constraints" (2014)
- [Box2D Lite](https://github.com/erincatto/box2d-lite), which I read a lot while working on the solver and the box clipping
- Glenn Fiedler, [Fix Your Timestep!](https://gafferongames.com/post/fix_your_timestep/)
- Christer Ericson, *Real-Time Collision Detection*
- Randy Gaul's "How to Create a Custom 2D Physics Engine" series
