# simple-physics-engine

A 3D physics engine, and the small game engine around it, written from scratch in C++20. The aim is something simple enough to read in one sitting: rigid bodies, collisions, a fixed-step loop, a viewer to watch it work.

## Status

Working: maths (Vec3, Quat, Mat3), rigid bodies and a fixed-step world, collision detection (spheres, oriented boxes, planes; sweep-and-prune broadphase), and collision response (sequential impulses with friction, restitution and warm starting). A stack of 5 boxes stands for 10 seconds; 10 boxes also stand.

Not yet: debug viewer and demos, joints, the game-engine layer, general convex shapes.

Work is tracked on the GitHub Project: https://github.com/users/dpeck12/projects/4

## Layout

- `include/spe/` public headers: `math.hpp`, `shapes.hpp`, `world.hpp`, `collision.hpp`, `contact.hpp`
- `src/` implementation: `world.cpp` (bodies, step), `collision.cpp` (broadphase, narrowphase), `solver.cpp` (contact solver)
- `tests/` tests with a tiny built-in harness (no dependencies)

## Build and test

CMake, C++20. On Windows the new test exe may be blocked by the machine's security policy, so tests also run under WSL:

```
wsl -d Ubuntu -- bash /mnt/c/Users/DanPeck/simple-physics-engine/scripts/test-wsl.sh
```

## Rules

- Fixed timestep, `double` precision, no fast-math, no clock or random reads: the same inputs give bit-identical results.
- A contact normal points from body A to body B. Contact depth is positive.
