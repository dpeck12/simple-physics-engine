// Topple: knock the structure down with a limited number of cannonballs. Built on engine/engine.js.
// This file holds the levels, scoring and input handling; game/topple-page.js wires it to the page.
(function (root) {
  'use strict';
  const palette = ['#e8743b', '#3fa7d6', '#59c98f', '#f2c14e', '#b06ee0', '#ee6c8b', '#7bc0ff', '#9bd36b'];
  const GRAVITY = 9.81;

  // ---------------------------------------------------------------- levels
  // Each level: name, shots, camera, and blocks() -> [{ size, position, mass, orientation? } | { radius, position, mass }]
  const levels = [
    {
      name: 'The wall', shots: 5,
      camera: { target: [0, 1.4, 0], distance: 14, yaw: 0.35, pitch: 0.22 },
      blocks() {
        const out = [];
        for (let k = 0; k < 4; k++) {
          const n = k % 2 ? 4 : 5;
          for (let i = 0; i < n; i++) out.push({ size: [1.2, 0.6, 0.7], position: [(i - (n - 1) / 2) * 1.2, 0.3 + 0.6 * k, 0], mass: 1 });
        }
        return out;
      },
    },
    {
      name: 'The tower', shots: 4,
      camera: { target: [0, 3, 0], distance: 15, yaw: 0.35, pitch: 0.2 },
      blocks() {
        const out = [];
        for (let k = 0; k < 8; k++) out.push({ size: [0.9, 0.9, 0.9], position: [0.05 * Math.sin(k * 2.1), 0.45 + 0.9 * k, 0.05 * Math.cos(k * 1.7)], mass: 1 });
        return out;
      },
    },
    {
      name: 'The pyramid', shots: 5, winFraction: 0.5,
      camera: { target: [0, 1.4, 0], distance: 13, yaw: 0.5, pitch: 0.28 },
      blocks() {
        const out = [], layers = 3;
        for (let k = 0; k < layers; k++) {
          const n = layers - k;
          for (let i = 0; i < n; i++) for (let j = 0; j < n; j++) out.push({ size: [1, 1, 1], position: [i - (n - 1) / 2, 0.5 + k, j - (n - 1) / 2], mass: 1 });
        }
        return out;
      },
    },
    {
      name: 'Twin towers', shots: 5,
      camera: { target: [0, 2.5, 0], distance: 16, yaw: 0.3, pitch: 0.2 },
      blocks() {
        const out = [];
        for (const x of [-2, 2]) for (let k = 0; k < 5; k++) out.push({ size: [0.8, 0.8, 0.8], position: [x, 0.4 + 0.8 * k, 0], mass: 1 });
        out.push({ size: [5.2, 0.3, 1.2], position: [0, 4.15, 0], mass: 2 });
        for (const x of [-0.9, 0.9]) out.push({ size: [0.8, 0.8, 0.8], position: [x, 4.7, 0], mass: 1 });
        return out;
      },
    },
    {
      name: 'The fortress', shots: 6, winFraction: 0.6,
      camera: { target: [0, 1.8, 0], distance: 15, yaw: 0.45, pitch: 0.25 },
      blocks() {
        const out = [];
        for (let k = 0; k < 3; k++) for (let i = 0; i < 3; i++) for (let j = 0; j < 3; j++)
          out.push({ size: [1, 1, 1], position: [i - 1, 0.5 + k, j - 1], mass: 1.5 });
        out.push({ radius: 0.5, position: [0, 3.5, 0], mass: 1 });
        return out;
      },
    },
  ];

  // ---------------------------------------------------------------- scoring
  // A block counts as down once it has dropped well below where it started or slid well away from it.
  function isDown(start, now) {
    const dx = now[0] - start[0], dz = now[2] - start[2];
    return now[1] < start[1] - 0.45 || Math.hypot(dx, dz) > 1.2;
  }

  // ---------------------------------------------------------------- the game
  class Topple {
    // game: an SPE.Game. Takes over game.onFixedUpdate.
    constructor(game, { winFraction = 0.8, winHold = 1.0, loseWait = 6 } = {}) {
      this.game = game;
      this.winFraction = winFraction;  // default; a level can set its own
      this.winHold = winHold;
      this.loseWait = loseWait;
      this.levelIndex = 0;
      game.onFixedUpdate = dt => this._fixed(dt);
      this.load(0);
    }

    load(index) {
      this.levelIndex = (index + levels.length) % levels.length;
      const level = levels[this.levelIndex];
      this.level = level;
      this.status = 'playing';            // 'playing' | 'won' | 'lost'
      this.shotsLeft = level.shots;
      this.time = 0;
      this.lastShotAt = -Infinity;
      this.holdTimer = 0;
      this.blocks = [];                   // { entity, start }
      this.balls = [];                    // { entity, age }
      let c = 0;
      this.game.load(g => {
        g.addPlane({ friction: 0.6 });
        for (const b of level.blocks()) {
          const color = palette[c++ % palette.length];
          const entity = b.radius ? g.addSphere({ radius: b.radius, mass: b.mass, position: b.position, color, restitution: 0.1 })
            : g.addBox({ size: b.size, mass: b.mass, position: b.position, color, friction: 0.6 });
          this.blocks.push({ entity, start: b.position.slice() });
        }
      });
      const cam = this.game.camera, spec = level.camera;
      Object.assign(cam, spec, { target: spec.target.slice() });
      this.knocked = 0;
    }
    restart() { this.load(this.levelIndex); }
    next() { this.load(this.levelIndex + 1); }

    get total() { return this.blocks.length; }
    get fraction() { return this.total ? this.knocked / this.total : 0; }
    // 3 stars: won with two or more shots to spare, 2: one spare, 1: used them all.
    get stars() { return this.status !== 'won' ? 0 : this.shotsLeft >= 2 ? 3 : this.shotsLeft === 1 ? 2 : 1; }

    // Fire a ball along a ray (unit direction). Returns false when the shot is not allowed.
    shoot(origin, dir, speed = 22) {
      if (this.status !== 'playing' || this.shotsLeft <= 0 || this.time - this.lastShotAt < 0.3) return false;
      const g = this.game;
      const pos = [origin[0] + dir[0] * 1.5, origin[1] + dir[1] * 1.5, origin[2] + dir[2] * 1.5];
      const entity = g.addSphere({ radius: 0.4, mass: 3, position: pos, color: '#f5f5f5', restitution: 0.2 });
      g.physics.setVelocity(entity.body, dir.map(v => v * speed));
      this.balls.push({ entity, age: 0 });
      this.shotsLeft--;
      this.lastShotAt = this.time;
      return true;
    }

    // Balls fly straight for their first moments (gravity cancelled), then fall like anything else.
    _fixed(dt) {
      for (const b of this.balls) {
        b.age += dt;
        if (b.age < 0.8) this.game.physics.applyForce(b.entity.body, [0, GRAVITY * b.entity.mass, 0]);
      }
    }

    // Once per frame, after the game's own update.
    update(frameSeconds) {
      if (this.game.paused) return;
      this.time += frameSeconds;
      let n = 0;
      for (const b of this.blocks) if (isDown(b.start, b.entity.curr)) n++;
      this.knocked = n;
      if (this.status !== 'playing') return;
      this.holdTimer = this.fraction >= (this.level.winFraction || this.winFraction) ? this.holdTimer + frameSeconds : 0;
      if (this.holdTimer >= this.winHold) this.status = 'won';
      else if (this.shotsLeft === 0 && this.time - this.lastShotAt >= this.loseWait) this.status = 'lost';
    }
  }

  // ---------------------------------------------------------------- input
  // Press and release without moving: shoot along the ray through the pointer. Drag: look around. Wheel: zoom.
  // Call once per frame, before game.update (the game must have defaultControls off).
  function handleInput(game, topple, tapSlop = 8) {
    const p = game.input.pointer, cam = game.camera;
    if (game.input.wheel) cam.zoom(game.input.wheel);
    if (p.pressed) { topple._press = { x: p.x, y: p.y, moved: 0 }; }
    if (p.down && topple._press) { topple._press.moved += Math.abs(p.dx) + Math.abs(p.dy); cam.orbit(p.dx, p.dy); }
    if (p.released && topple._press) {
      topple._press.moved += Math.abs(p.dx) + Math.abs(p.dy);
      if (topple._press.moved <= tapSlop) { const ray = cam.screenRay(p.x, p.y); topple.shoot(ray.origin, ray.dir); }
      topple._press = null;
    }
  }

  const api = { levels, isDown, Topple, handleInput, GRAVITY };
  if (typeof module === 'object' && module.exports) module.exports = api;
  else root.TOPPLE = api;
})(typeof window !== 'undefined' ? window : globalThis);
