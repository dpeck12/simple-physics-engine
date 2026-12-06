# simple-physics-engine

A 3D physics engine, and the small game engine around it, written from scratch in C++20. The aim is something simple enough to read in one sitting: rigid bodies, collisions, a fixed-step loop, a viewer to watch it work.

## Status

Working: maths (Vec3, Quat, Mat3), rigid bodies and a fixed-step world, collision detection (spheres, oriented boxes, planes; sweep-and-prune broadphase), and collision response (sequential impulses with friction, restitution and warm starting). A stack of 5 boxes stands for 10 seconds; 10 boxes also stand.

Also working: joints (pins, rigid rods, springs) and a browser viewer with ten demo scenes (see below).

Also working: a thin game layer for the browser (`engine/`) and a playable sandbox (`game/`), with the engine compiled to WebAssembly (`engine/spe_wasm.js`, committed). Tested under Node, including all four sandbox scenes on the real WebAssembly. **Not yet looked at in a real browser** (no screenshot checks yet).

Not yet: general convex shapes, hinge limits and motors.

## Browser game layer

`engine/engine.js` is one plain script with: a fixed-timestep loop (physics at 120 Hz, drawing at the screen's rate, blended between states), keyboard and pointer input (mouse, touch, pen), an orbit camera, a small software 3D canvas renderer, entities, a drag-and-throw tool, and a `Game` that ties them together. The physics runs in WebAssembly through the C interface in `include/spe/capi.h`.

```
// one-time: install the compiler toolchain into ~/emsdk (no admin rights; remove with rm -rf ~/emsdk)
wsl -d Ubuntu -- bash /mnt/c/Users/<you>/simple-physics-engine/scripts/setup-emsdk-wsl.sh
// build the engine to engine/spe_wasm.js (one self-contained file)
wsl -d Ubuntu -- bash /mnt/c/Users/<you>/simple-physics-engine/scripts/build-wasm-wsl.sh
// then open game/index.html in a browser (double-click)
// JavaScript tests (no build needed; the WebAssembly test is skipped until spe_wasm.js exists):
cd engine; node --test test/
```

**Topple** (`game/topple.html`) is a small game on the same layer: knock a structure down with a limited number of cannonballs, 5 levels, up to 3 stars each (spare shots). Tap or click to fire at that spot, drag to look around. Rules and levels are in `game/topple.js`; a bot in `engine/test/topple.test.js` checks that every level can be won.

Sandbox controls: drag a block or ball to move and throw it; drag empty space to look around; wheel zooms; B box, S ball, X shoot, R reset, Space pause, C contacts.

Scenes in the browser use the engine live (you can pick things up), unlike the recorded playback in `viewer/`. The renderer code is a copy of the viewer's, adapted; they could share it later.

## Joints

- `addBallSocket(a, b, worldAnchor)`: a pin; the point stays shared, the bodies rotate freely about it.
- `addDistance(a, b, anchorA, anchorB)`: a rigid rod at the current distance.
- `addSpring(a, b, anchorA, anchorB, rest, frequencyHz, dampingRatio)`: a spring-damper. Oscillates at the given frequency whatever the masses; stable at any stiffness.
- Hang something from the world with a static body (`makeStatic`) as one end. Jointed bodies ignore each other's collisions unless `collideConnected` is set.
- Joints share the contact solver, so they stack with collisions. Fast whipping chains drift a little at a 120 Hz step (a 0.4 m link can be 5 cm out at about 10 m/s); a smaller step tightens it.

## Viewer and demos

Open `viewer/index.html` in a browser (double-click it; no server or install needed). Pick a scene, drag to orbit, scroll to zoom, scrub the timeline. Tick "contacts" to see contact points and normals in red. Scenes: bouncing balls, box pyramid, pyramid hit by a heavy ball, ramp with friction, ball chain (no joints), mixed drop into a pit, Newton's cradle, chain and wrecking ball, springs, rope bridge. Joints are drawn as dots (pins), lines (rods) and zigzags (springs).

The viewer plays back recorded runs. To re-record after changing the engine or a scene (`demos/scenes.cpp`):

```
wsl -d Ubuntu -- bash -c "bash /mnt/c/Users/<you>/simple-physics-engine/scripts/test-wsl.sh && ~/spe-build/spe_record /mnt/c/Users/<you>/simple-physics-engine/viewer/data"
```

The recorded files in `viewer/data/` are committed so the viewer works straight away.

Work is tracked on the GitHub Project: https://github.com/users/dpeck12/projects/4

## Layout

- `include/spe/` public headers: `math.hpp`, `shapes.hpp`, `world.hpp`, `collision.hpp`, `contact.hpp`
- `src/` implementation: `world.cpp` (bodies, step), `collision.cpp` (broadphase, narrowphase), `solver.cpp` (contact solver)
- `tests/` tests with a tiny built-in harness (no dependencies)

## Speed

Roughly 150 to 270 steps per second with 500 bodies and 77 to 130 with 1000 (120 Hz step, one core, laptop). Details, method and ideas: [docs/benchmarks.md](docs/benchmarks.md). Run it with `scripts/bench-wsl.sh`.

## Build and test

CMake, C++20. On Windows the new test exe may be blocked by the machine's security policy, so tests also run under WSL:

```
wsl -d Ubuntu -- bash /mnt/c/Users/<you>/simple-physics-engine/scripts/test-wsl.sh
```

## Rules

- Fixed timestep, `double` precision, no fast-math, no clock or random reads: the same inputs give bit-identical results.
- A contact normal points from body A to body B. Contact depth is positive.

## Licence

MIT, see [LICENSE](LICENSE).
