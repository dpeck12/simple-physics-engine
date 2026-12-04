'use strict';
const test = require('node:test');
const assert = require('node:assert/strict');
const SPE = require('../engine.js');
const { MockPhysics } = require('./mock-physics.js');

const near = (a, b, tol = 1e-9, msg) => assert.ok(Math.abs(a - b) <= tol, `${msg || ''} expected ${a} to be within ${tol} of ${b}`);

// ------------------------------------------------------------------ FixedLoop

test('FixedLoop: two steps per 60 Hz frame at 120 Hz, exactly, over ten seconds', () => {
  const loop = new SPE.FixedLoop({ hz: 120 });
  let total = 0;
  for (let i = 0; i < 600; i++) total += loop.advance(1 / 60);
  assert.equal(total, 1200);
});

test('FixedLoop: uneven frames still add up to the right number of steps', () => {
  const loop = new SPE.FixedLoop({ hz: 120 });
  let total = 0;
  for (let i = 0; i < 100; i++) total += loop.advance(0.01);  // 1 second in 10 ms frames
  assert.ok(Math.abs(total - 120) <= 1, `got ${total}`);
});

test('FixedLoop: alpha is the leftover fraction of a step', () => {
  const loop = new SPE.FixedLoop({ hz: 100 });
  assert.equal(loop.advance(0.015), 1);
  near(loop.alpha, 0.5, 1e-9);
  assert.equal(loop.advance(0.005), 1);  // leftover 0.005 + 0.005 = one more step
  near(loop.alpha, 0, 1e-9);
});

test('FixedLoop: a very slow frame is capped and the backlog is dropped', () => {
  const loop = new SPE.FixedLoop({ hz: 120, maxSteps: 8 });
  assert.equal(loop.advance(5), 8);
  assert.equal(loop.alpha, 0);
  assert.equal(loop.advance(1 / 120), 1);  // back to normal straight away
});

test('FixedLoop: zero or negative time gives no steps', () => {
  const loop = new SPE.FixedLoop();
  assert.equal(loop.advance(0), 0);
  assert.equal(loop.advance(-1), 0);
});

// ------------------------------------------------------------------ Input

test('Input: a key is "pressed" for one frame and held until released', () => {
  const input = new SPE.Input();
  input.keyDown('KeyB');
  assert.ok(input.wasPressed('KeyB') && input.isDown('KeyB'));
  input.endFrame();
  assert.ok(!input.wasPressed('KeyB') && input.isDown('KeyB'));
  input.keyDown('KeyB', true);  // auto-repeat does not count
  assert.ok(!input.wasPressed('KeyB'));
  input.keyUp('KeyB');
  assert.ok(input.wasReleased('KeyB') && !input.isDown('KeyB'));
  input.endFrame();
  assert.ok(!input.wasReleased('KeyB'));
});

test('Input: pointer edges, movement and wheel are cleared each frame', () => {
  const input = new SPE.Input();
  input.pointerDown(10, 20);
  input.pointerMove(15, 30);
  input.addWheel(100);
  assert.ok(input.pointer.pressed && input.pointer.down);
  assert.deepEqual([input.pointer.x, input.pointer.y, input.pointer.dx, input.pointer.dy, input.wheel], [15, 30, 5, 10, 100]);
  input.endFrame();
  assert.ok(!input.pointer.pressed && input.pointer.down);
  assert.deepEqual([input.pointer.dx, input.pointer.dy, input.wheel], [0, 0, 0]);
  input.pointerUp(15, 30);
  assert.ok(input.pointer.released && !input.pointer.down);
});

test('Input: attach wires DOM events to the low-level methods and detach removes them', () => {
  const listeners = {};
  const win = { addEventListener: (k, f) => (listeners['w' + k] = f), removeEventListener: (k) => delete listeners['w' + k] };
  const canvas = { addEventListener: (k, f) => (listeners['c' + k] = f), removeEventListener: (k) => delete listeners['c' + k],
    getBoundingClientRect: () => ({ left: 100, top: 50 }), setPointerCapture() {} };
  const input = new SPE.Input();
  input.attach(canvas, win);
  listeners.wkeydown({ code: 'Space', repeat: false, target: { tagName: 'BODY' } });
  assert.ok(input.wasPressed('Space'));
  listeners.wkeydown({ code: 'KeyX', repeat: false, target: { tagName: 'INPUT' } });  // typing in a box: ignored
  assert.ok(!input.isDown('KeyX'));
  listeners.cpointerdown({ clientX: 130, clientY: 90, pointerId: 1 });
  assert.deepEqual([input.pointer.x, input.pointer.y], [30, 40]);  // relative to the canvas
  listeners.wblur();
  assert.ok(!input.isDown('Space'));
  input.detach();
  assert.equal(Object.keys(listeners).length, 0);
});

// ------------------------------------------------------------------ Camera

test('Camera: the centre pixel looks at the target and project() is the inverse of screenRay()', () => {
  const cam = new SPE.Camera({ target: [1, 2, 3], distance: 10, yaw: 0.7, pitch: 0.3 });
  cam.width = 800; cam.height = 600;
  const ray = cam.screenRay(400, 300);
  const toTarget = [1 - ray.origin[0], 2 - ray.origin[1], 3 - ray.origin[2]];
  const l = Math.hypot(...toTarget);
  for (let i = 0; i < 3; i++) near(ray.dir[i], toTarget[i] / l, 1e-9);
  near(Math.hypot(...ray.dir), 1, 1e-12);

  for (const [x, y] of [[100, 80], [650, 420], [400, 300]]) {
    const r = cam.screenRay(x, y);
    const p = [r.origin[0] + r.dir[0] * 7, r.origin[1] + r.dir[1] * 7, r.origin[2] + r.dir[2] * 7];
    const s = cam.project(p);
    near(s.x, x, 1e-6); near(s.y, y, 1e-6);
  }
});

test('Camera: points behind the camera do not project', () => {
  const cam = new SPE.Camera({ target: [0, 0, 0], distance: 5, yaw: 0, pitch: 0 });
  assert.equal(cam.project([0, 0, 50]), null);  // the camera sits on +z looking at the origin
});

test('Camera: orbit clamps pitch and zoom clamps distance', () => {
  const cam = new SPE.Camera();
  cam.orbit(0, 100000);
  assert.ok(cam.pitch <= 1.45);
  cam.orbit(0, -100000);
  assert.ok(cam.pitch >= -0.2);
  cam.zoom(-1e6); assert.equal(cam.distance, 3);
  cam.zoom(1e6); assert.equal(cam.distance, 120);
});

// ------------------------------------------------------------------ Entity

test('Entity: pose blends between the previous and latest state', () => {
  const e = new SPE.Entity(0, 'box', { half: [1, 1, 1], mass: 1, pose: [0, 0, 0, 1, 0, 0, 0] });
  e.prev = [0, 0, 0, 1, 0, 0, 0];
  e.curr = [2, 4, 0, Math.cos(0.5), 0, Math.sin(0.5), 0];
  const mid = e.pose(0.5);
  assert.deepEqual(mid.p, [1, 2, 0]);
  near(Math.hypot(...mid.q), 1, 1e-12);
  assert.deepEqual(e.pose(0).p, [0, 0, 0]);
  assert.deepEqual(e.pose(1).p, [2, 4, 0]);
});

test('nlerp takes the short way round for opposite-sign quaternions', () => {
  const q = SPE.nlerp([1, 0, 0, 0], [-1, 0, 0, 0], 0.5);  // the same rotation written two ways
  near(Math.abs(q[0]), 1, 1e-12);
});

// ------------------------------------------------------------------ Game

function makeGame() {
  const physics = new MockPhysics();
  const game = new SPE.Game({ physics, hz: 100, camera: { target: [0, 1, 0], distance: 10, yaw: 0, pitch: 0 } });
  game.camera.width = 800; game.camera.height = 600;
  return { game, physics };
}

test('Game: update runs the right number of fixed steps, hooks in order, and syncs entities', () => {
  const { game, physics } = makeGame();
  const ball = game.addSphere({ radius: 0.5, position: [0, 5, 0] });
  const order = [];
  game.onUpdate = () => order.push('update');
  game.onFixedUpdate = () => order.push('fixed');
  const real = physics.step.bind(physics);
  physics.step = dt => { order.push('step'); real(dt); };
  assert.equal(game.update(0.035), 3);
  assert.deepEqual(order, ['update', 'fixed', 'step', 'fixed', 'step', 'fixed', 'step']);
  assert.equal(ball.curr[1], physics.bodies[0].p[1]);          // synced to the latest
  assert.ok(ball.prev[1] > ball.curr[1]);                       // previous state kept, it was higher
  near(game.loop.alpha, 0.5, 1e-6);
});

test('Game: paused means no physics steps but the frame still runs', () => {
  const { game, physics } = makeGame();
  game.addSphere({ position: [0, 5, 0] });
  let frames = 0;
  game.onUpdate = () => frames++;
  game.paused = true;
  assert.equal(game.update(0.1), 0);
  assert.equal(physics.stepCount, 0);
  assert.equal(frames, 1);
});

test('Game: load() clears entities, resets physics and calls the builder', () => {
  const { game, physics } = makeGame();
  game.addBox({ position: [0, 1, 0] });
  game.addSphere({ position: [1, 1, 0] });
  assert.equal(game.entities.length, 2);
  let built = 0;
  game.load(g => { built++; g.addPlane({}); });
  assert.equal(physics.resets, 1);
  assert.equal(built, 1);
  assert.equal(game.entities.length, 1);
  assert.equal(game.entities[0].kind, 'plane');
  assert.equal(game.stats.bodies, 1);
});

test('Game: dragging a sphere pulls it towards the pointer', () => {
  const { game, physics } = makeGame();
  const ball = game.addSphere({ radius: 0.5, mass: 2, position: [0, 1, 0] });
  game.input.pointerDown(400, 300);  // the centre of the screen: straight at the ball
  game.update(0.01);
  assert.ok(game.grab.active, 'the ball was grabbed');
  game.input.pointerMove(550, 300);  // drag right on screen
  game.update(0.01);
  const forces = physics.log.filter(x => x === 'force:0').length;
  assert.ok(forces > 0, 'a force was applied');
  // The last force points along the camera's right-hand direction.
  const right = game.camera.basis().right;
  const f = physics.forces.length ? physics.forces[physics.forces.length - 1].f : null;
  // forces are cleared by step(); re-apply once to inspect
  game.grab.applyForce();
  const last = physics.forces[physics.forces.length - 1].f;
  assert.ok(last[0] * right[0] + last[1] * right[1] + last[2] * right[2] > 0, 'force points right on screen');
  assert.equal(f === null || Array.isArray(f), true);
  game.input.pointerUp(550, 300);
  game.update(0.01);
  assert.equal(game.grab.active, null);
  assert.ok(ball);
});

test('Game: pressing on empty space orbits the camera instead of grabbing', () => {
  const { game } = makeGame();
  game.addSphere({ radius: 0.5, position: [50, 1, 0] });  // nowhere near the pointer
  const yaw = game.camera.yaw;
  game.input.pointerDown(400, 300);
  game.update(0.01);
  game.input.pointerMove(460, 300);
  game.update(0.01);
  assert.equal(game.grab.active, null);
  assert.notEqual(game.camera.yaw, yaw);
});

test('Game: the wheel zooms and defaultControls can be switched off', () => {
  const { game } = makeGame();
  const d = game.camera.distance;
  game.input.addWheel(200);
  game.update(0.01);
  assert.ok(game.camera.distance > d);
  game.defaultControls = false;
  const d2 = game.camera.distance;
  game.input.addWheel(200);
  game.update(0.01);
  assert.equal(game.camera.distance, d2);
});

test('Game: the grab spring settles on the target instead of oscillating forever (critically damped)', () => {
  // Simulate the spring law directly: unit mass at rest, target 1 m away, no gravity.
  const physics = new MockPhysics();
  physics.setGravity(0, 0, 0);
  const id = physics.addSphere(1, 0.5, [0, 0, 0]);
  const grab = new SPE.GrabTool(physics, { frequency: 3, maxAcceleration: 1e9 });
  const entity = new SPE.Entity(id, 'sphere', { radius: 0.5, mass: 1, pose: [0, 0, 0, 1, 0, 0, 0] });
  grab.begin(entity, [0, 0, 0], [0, 0, 1]);
  grab.active.target = [1, 0, 0];
  let overshoot = 0;
  for (let i = 0; i < 600; i++) {
    grab.applyForce();
    const f = physics.forces[physics.forces.length - 1].f;
    const b = physics.bodies[0];
    for (let k = 0; k < 3; k++) { b.v[k] += f[k] * 0.005; b.p[k] += b.v[k] * 0.005; }
    physics.forces = [];
    overshoot = Math.max(overshoot, b.p[0] - 1);
  }
  near(physics.bodies[0].p[0], 1, 1e-3);
  assert.ok(overshoot < 0.02, `overshoot ${overshoot}`);
});

// ------------------------------------------------------------------ Renderer (against a stub canvas)

function stubCanvas() {
  const calls = {};
  const ctx = new Proxy({}, {
    get: (t, k) => {
      if (k === 'createRadialGradient') return () => ({ addColorStop() {} });
      return (...args) => { calls[k] = (calls[k] || 0) + 1; };
    },
    set: () => true,
  });
  return { canvas: { clientWidth: 640, clientHeight: 480, width: 0, height: 0, getContext: () => ctx }, calls };
}

test('CanvasRenderer: draws boxes, spheres, planes, joints, contacts and the grab line without errors', () => {
  const { canvas, calls } = stubCanvas();
  const cam = new SPE.Camera({ target: [0, 1, 0], distance: 12, yaw: 0.5, pitch: 0.4 });
  const r = new SPE.CanvasRenderer(canvas, cam);
  const ents = [
    new SPE.Entity(0, 'plane', { normal: [0, 1, 0], pose: [0, 0, 0, 1, 0, 0, 0] }),
    new SPE.Entity(1, 'box', { half: [0.5, 0.5, 0.5], mass: 1, pose: [0, 0.5, 0, 1, 0, 0, 0] }),
    new SPE.Entity(2, 'sphere', { radius: 0.5, mass: 1, pose: [2, 0.5, 0, 1, 0, 0, 0] }),
  ];
  r.draw(ents, { alpha: 1 });
  // The ground quad, three visible faces of the box, and the sphere.
  assert.equal(calls.fill, 5);
  assert.equal(cam.width, 640);
  assert.equal(cam.height, 480);

  r.draw(ents, {
    alpha: 1,
    contacts: new Float64Array([0, 0, 0, 0, 1, 0]),
    joints: [{ kind: 'pin', points: [0, 3, 0, 0, 3, 0] }, { kind: 'rod', points: [0, 3, 0, 1, 2, 0] }, { kind: 'spring', points: [0, 3, 0, 2, 1, 0] }],
    grab: { from: [0, 0.5, 0], to: [1, 1, 0] },
  });
  // Second draw: another 5 for the shapes, plus a dot each for the pin, the contact and the grab point.
  assert.equal(calls.fill, 5 + 5 + 3);
});

// ------------------------------------------------------------------ PhysicsWorld (against a fake module)

test('PhysicsWorld: reads state, contacts, joints and ray results from the module memory', () => {
  const heap = new Float64Array(4096);
  const m = {
    HEAPF64: heap,
    _spe_world_create: () => 7,
    _spe_world_destroy: () => {},
    _spe_body_count: () => 2,
    _spe_state: () => 8 * 100,           // byte offset: element 100
    _spe_contact_count: () => 3,
    _spe_contacts: () => 8 * 500,
    _spe_joint_count: () => 1,
    _spe_joint_points: () => 8 * 900,
    _spe_raycast: (w, ox, oy, oz, dx, dy, dz, max) => (ox === 0 ? 1 : 0),
    _spe_ray_result: () => 8 * 1000,
    _spe_add_sphere: (w, mass, r, x, y, z) => 4,
    _spe_step: () => {},
  };
  for (let i = 0; i < 26; i++) heap[100 + i] = i;
  heap.set([1, 5, 10, 11, 12, 0, 1, 0], 1000);
  const p = new SPE.PhysicsWorld(m);
  assert.equal(p.addSphere(1, 0.5, [0, 0, 0]), 4);
  const s = p.state();
  assert.equal(s.length, 26);
  assert.equal(s[13], 13);
  assert.equal(p.contacts().length, 18);
  assert.equal(p.jointPoints().length, 6);
  const hit = p.raycast([0, 0, 0], [0, 0, 1]);
  assert.deepEqual(hit, { body: 1, distance: 5, point: [10, 11, 12], normal: [0, 1, 0] });
  assert.equal(p.raycast([1, 0, 0], [0, 0, 1]), null);
});

// ------------------------------------------------------------------ real WebAssembly build (skipped until it exists)

let wasmFactory = null;
try { wasmFactory = require('../spe_wasm.js'); } catch (e) { /* not built yet */ }

test('WebAssembly: a ball dropped on the ground comes to rest, and picking finds it', { skip: !wasmFactory && 'engine/spe_wasm.js not built (run scripts/build-wasm-wsl.sh)' }, async () => {
  const mod = await wasmFactory();
  const p = new SPE.PhysicsWorld(mod);
  p.addPlane([0, 0, 0], [0, 1, 0]);
  const ball = p.addSphere(1, 0.5, [0, 3, 0]);
  for (let i = 0; i < 360; i++) p.step(1 / 120);
  near(p.state()[ball * 13 + 1], 0.5, 0.01);
  assert.equal(p.contacts().length, 6);
  const hit = p.raycast([0, 5, 0], [0, -1, 0]);
  assert.equal(hit.body, ball);
  near(hit.distance, 4.0, 0.02);  // from y=5 down to the top of the resting ball (y=1)
});
