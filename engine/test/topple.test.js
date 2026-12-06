'use strict';
const test = require('node:test');
const assert = require('node:assert/strict');
const SPE = require('../engine.js');
const { MockPhysics } = require('./mock-physics.js');
const { levels, isDown, Topple, handleInput } = require('../../game/topple.js');

let wasmFactory = null;
try { wasmFactory = require('../spe_wasm.js'); } catch (e) { /* not built */ }
const skip = !wasmFactory && 'engine/spe_wasm.js not built';

async function makeGame() {
  const physics = new SPE.PhysicsWorld(await wasmFactory());
  const game = new SPE.Game({ physics, hz: 120 });
  game.defaultControls = false;
  return { game, topple: new Topple(game) };
}
// Run frames of 1/60 s; at each time in `shots` (seconds), fire at the given world point from the camera.
function run(game, topple, seconds, shots = []) {
  let next = 0;
  for (let f = 0; f < seconds * 60; f++) {
    const t = f / 60;
    while (next < shots.length && t >= shots[next].at) {
      const eye = game.camera.basis().eye, p = shots[next].point;
      const d = [p[0] - eye[0], p[1] - eye[1], p[2] - eye[2]], len = Math.hypot(...d);
      topple.shoot(eye, d.map(v => v / len));
      next++;
    }
    game.update(1 / 60);
    topple.update(1 / 60);
  }
}

test('isDown: dropped or slid far counts, small wobble does not', () => {
  assert.equal(isDown([0, 2, 0], [0.1, 1.9, 0.1]), false);
  assert.equal(isDown([0, 2, 0], [0, 1.4, 0]), true);
  assert.equal(isDown([0, 0.5, 0], [1.5, 0.5, 0]), true);
  assert.equal(isDown([0, 0.5, 0], [0.8, 0.5, 0.8]), false);  // 1.13 away: not yet
  assert.equal(isDown([0, 0.5, 0], [0.9, 0.5, 0.9]), true);    // 1.27 away
});

for (let i = 0; i < levels.length; i++) {
  test(`level ${i + 1} (${levels[i].name}) stands untouched for 8 seconds`, { skip }, async () => {
    const { game, topple } = await makeGame();
    topple.load(i);
    run(game, topple, 8);
    assert.equal(topple.knocked, 0, `${topple.knocked} of ${topple.total} blocks fell on their own`);
    assert.equal(topple.status, 'playing');
  });
}

test('a shot at a wall knocks some blocks down, and a straight shot is not pulled down by gravity', { skip }, async () => {
  const { game, topple } = await makeGame();
  topple.load(0);
  run(game, topple, 4, [{ at: 0.1, point: [0, 1.5, 0] }]);
  assert.ok(topple.knocked >= 3, `knocked ${topple.knocked}`);
  assert.equal(topple.shotsLeft, 4);
});

test('the same shots give the same result (deterministic)', { skip }, async () => {
  const results = [];
  for (let k = 0; k < 2; k++) {
    const { game, topple } = await makeGame();
    topple.load(2);
    run(game, topple, 5, [{ at: 0.1, point: [0, 1, 0] }]);
    results.push(topple.blocks.map(b => b.entity.curr.join(',')).join('|'));
  }
  assert.equal(results[0], results[1]);
});

test('shots are limited, and shooting too fast is refused', { skip }, async () => {
  const { game, topple } = await makeGame();
  topple.load(1);
  const eye = game.camera.basis().eye;
  const dir = [0, 0, -1];
  assert.equal(topple.shoot(eye, dir), true);
  assert.equal(topple.shoot(eye, dir), false);  // same instant
  for (let i = 0; i < topple.level.shots - 1; i++) { run(game, topple, 0.5); topple.shoot(eye, dir); }
  assert.equal(topple.shotsLeft, 0);
  run(game, topple, 0.5);
  assert.equal(topple.shoot(eye, dir), false);
});

test('using every shot and missing loses after the wait; stars are 0 until won', { skip }, async () => {
  const { game, topple } = await makeGame();
  topple.load(1);
  const away = [[30, 20, 30]];
  for (let i = 0; i < topple.level.shots; i++) run(game, topple, 0.4, [{ at: 0, point: away[0] }]);
  assert.equal(topple.shotsLeft, 0);
  assert.equal(topple.status, 'playing');
  run(game, topple, 7);
  assert.equal(topple.status, 'lost');
  assert.equal(topple.stars, 0);
});

// A bot proves each level can be won: greedy search over aim points, replaying from scratch each time
// (the engine is deterministic, so a replay is exact). Shots are spaced 3 s apart.
async function bestAims(levelIndex) {
  const level = levels[levelIndex];
  const pts = level.blocks().map(b => b.position);
  const lo = [0, 1, 2].map(a => Math.min(...pts.map(p => p[a]))), hi = [0, 1, 2].map(a => Math.max(...pts.map(p => p[a])));
  const candidates = [];
  for (const fx of [0.1, 0.3, 0.5, 0.7, 0.9]) for (const fy of [0.2, 0.5, 0.8]) candidates.push([lo[0] + (hi[0] - lo[0]) * fx, lo[1] + (hi[1] - lo[1]) * fy, 0]);
  const chosen = [];
  let last = null;
  for (let s = 0; s < level.shots; s++) {
    let best = null;
    for (const c of candidates) {
      const { game, topple } = await makeGame();
      topple.load(levelIndex);
      const plan = [...chosen, c].map((point, i) => ({ at: i * 3, point }));
      run(game, topple, plan.length * 3 + 3, plan);
      if (!best || topple.knocked > best.knocked) best = { knocked: topple.knocked, point: c, topple, total: topple.total };
    }
    chosen.push(best.point);
    last = best;
    if (best.knocked / best.total >= (level.winFraction || 0.8)) break;
  }
  return { shotsUsed: chosen.length, knocked: last.knocked, total: last.total, level: level.shots, need: level.winFraction || 0.8 };
}

for (let i = 0; i < levels.length; i++) {
  test(`bot can clear level ${i + 1} (${levels[i].name}) within its shots`, { skip, timeout: 240000 }, async () => {
    const r = await bestAims(i);
    console.log(`  level ${i + 1}: ${r.knocked}/${r.total} down using ${r.shotsUsed} of ${r.level} shots`);
    assert.ok(r.knocked / r.total >= r.need, `only ${r.knocked}/${r.total}`);
  });
}

test('input: a tap shoots, a drag orbits and does not shoot', () => {
  const physics = new MockPhysics();
  const game = new SPE.Game({ physics });
  game.defaultControls = false;
  const topple = new Topple(game);
  game.camera.width = 800; game.camera.height = 600;
  const yaw = game.camera.yaw;
  game.input.pointerDown(400, 300); handleInput(game, topple); game.update(1 / 60);
  game.input.pointerUp(402, 301); handleInput(game, topple); game.update(1 / 60);
  assert.equal(topple.shotsLeft, topple.level.shots - 1);
  assert.equal(game.camera.yaw, yaw);
  topple.time += 1;
  game.input.pointerDown(400, 300); handleInput(game, topple); game.update(1 / 60);
  game.input.pointerMove(460, 300); handleInput(game, topple); game.update(1 / 60);
  game.input.pointerUp(460, 300); handleInput(game, topple); game.update(1 / 60);
  assert.equal(topple.shotsLeft, topple.level.shots - 1);
  assert.notEqual(game.camera.yaw, yaw);
});
