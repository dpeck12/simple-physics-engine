# simple-physics-engine

A 3D physics engine, and the small game engine around it, written from scratch in C++20. The aim is something simple enough to read in one sitting: rigid bodies, collisions, a fixed-step loop, a viewer to watch it work.

## Status

Working: maths (Vec3, Quat, Mat3), rigid bodies and a fixed-step world, collision detection (spheres, oriented boxes, planes; sweep-and-prune broadphase), and collision response (sequential impulses with friction, restitution and warm starting). A stack of 5 boxes stands for 10 seconds; 10 boxes also stand.

Also working: a browser viewer with six demo scenes (see below).

Not yet: joints, the game-engine layer, general convex shapes.

## Viewer and demos

Open `viewer/index.html` in a browser (double-click it; no server or install needed). Pick a scene, drag to orbit, scroll to zoom, scrub the timeline. Tick "contacts" to see contact points and normals in red. Scenes: bouncing balls, box pyramid, pyramid hit by a heavy ball, ramp with friction, ball chain (a cradle without joints), mixed drop into a pit.

The viewer plays back recorded runs. To re-record after changing the engine or a scene (`demos/scenes.cpp`):

```
wsl -d Ubuntu -- bash -c "bash /mnt/c/Users/DanPeck/simple-physics-engine/scripts/test-wsl.sh && ~/spe-build/spe_record /mnt/c/Users/DanPeck/simple-physics-engine/viewer/data"
```

The recorded files in `viewer/data/` are committed so the viewer works straight away.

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
