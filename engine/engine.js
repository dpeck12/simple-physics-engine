// A thin browser game layer around the physics engine (compiled to WebAssembly).
//
//   FixedLoop      fixed-timestep accumulator (physics at a steady rate, drawing at the screen's rate)
//   Input          keyboard and pointer (mouse, touch, pen) with "pressed this frame" edges
//   Camera         orbit camera: projection and screen rays
//   CanvasRenderer draws entities with a small software 3D renderer (no libraries)
//   PhysicsWorld   a JS wrapper over the C interface (spe_*) in the WebAssembly module
//   GrabTool       pick up and throw bodies with the pointer (a spring on the grabbed point)
//   Game           owns all of the above, the entity list, and the frame loop
//
// Plain script (no modules) so index.html works from file://. In Node: const SPE = require('./engine.js').
(function (root, factory) {
  const api = factory();
  if (typeof module === 'object' && module.exports) module.exports = api;
  else root.SPE = Object.assign(root.SPE || {}, api);
})(typeof self !== 'undefined' ? self : globalThis, function () {
  'use strict';

  // ------------------------------------------------------------------ vector and quaternion helpers (arrays)
  const sub = (a, b) => [a[0] - b[0], a[1] - b[1], a[2] - b[2]];
  const add = (a, b) => [a[0] + b[0], a[1] + b[1], a[2] + b[2]];
  const mul = (a, s) => [a[0] * s, a[1] * s, a[2] * s];
  const dot = (a, b) => a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
  const cross = (a, b) => [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]];
  const len = a => Math.hypot(a[0], a[1], a[2]);
  const norm = a => { const l = len(a) || 1; return [a[0] / l, a[1] / l, a[2] / l]; };

  // Rotation matrix columns (the body's local axes in world space) from a quaternion [w, x, y, z].
  function axesOf(q) {
    const [w, x, y, z] = q;
    return [
      [1 - 2 * (y * y + z * z), 2 * (x * y + w * z), 2 * (x * z - w * y)],
      [2 * (x * y - w * z), 1 - 2 * (x * x + z * z), 2 * (y * z + w * x)],
      [2 * (x * z + w * y), 2 * (y * z - w * x), 1 - 2 * (x * x + y * y)],
    ];
  }
  const rotate = (q, v) => { const a = axesOf(q); return add(add(mul(a[0], v[0]), mul(a[1], v[1])), mul(a[2], v[2])); };
  const rotateInverse = (q, v) => { const a = axesOf(q); return [dot(a[0], v), dot(a[1], v), dot(a[2], v)]; };

  // Blend two quaternions (normalised lerp, taking the short way round).
  function nlerp(a, b, t) {
    const s = a[0] * b[0] + a[1] * b[1] + a[2] * b[2] + a[3] * b[3] < 0 ? -1 : 1;
    const q = [0, 0, 0, 0];
    for (let i = 0; i < 4; i++) q[i] = a[i] * (1 - t) + b[i] * s * t;
    const l = Math.hypot(q[0], q[1], q[2], q[3]) || 1;
    return q.map(v => v / l);
  }

  // ------------------------------------------------------------------ fixed timestep
  class FixedLoop {
    // hz: physics steps per second. maxSteps: most steps in one frame; beyond that the backlog is dropped
    // so a slow frame cannot snowball into ever more work ("spiral of death").
    constructor({ hz = 120, maxSteps = 8 } = {}) {
      this.dt = 1 / hz;
      this.maxSteps = maxSteps;
      this.accumulator = 0;
    }
    // Feed the real time that passed; returns how many fixed steps to run now.
    advance(frameSeconds) {
      this.accumulator += Math.max(0, frameSeconds);
      let steps = 0;
      while (this.accumulator >= this.dt - 1e-9 && steps < this.maxSteps) {
        this.accumulator -= this.dt;
        steps++;
      }
      if (this.accumulator < 0) this.accumulator = 0;
      if (this.accumulator >= this.dt - 1e-9) this.accumulator = 0;  // hit maxSteps: drop the backlog
      return steps;
    }
    // How far between the last two physics states the screen should draw, 0 to 1.
    get alpha() { return Math.min(1, this.accumulator / this.dt); }
    reset() { this.accumulator = 0; }
  }

  // ------------------------------------------------------------------ input
  class Input {
    constructor() {
      this.keys = new Set();
      this.pressed = new Set();
      this.released = new Set();
      this.pointer = { x: 0, y: 0, dx: 0, dy: 0, down: false, pressed: false, released: false };
      this.wheel = 0;
      this._detach = null;
    }
    isDown(code) { return this.keys.has(code); }
    wasPressed(code) { return this.pressed.has(code); }
    wasReleased(code) { return this.released.has(code); }

    // Low-level events (the DOM listeners call these; tests call them directly).
    keyDown(code, repeat = false) {
      if (repeat || this.keys.has(code)) return;
      this.keys.add(code);
      this.pressed.add(code);
    }
    keyUp(code) {
      if (!this.keys.has(code)) return;
      this.keys.delete(code);
      this.released.add(code);
    }
    pointerDown(x, y) {
      this.pointer.x = x; this.pointer.y = y;
      this.pointer.down = true; this.pointer.pressed = true;
    }
    pointerMove(x, y) {
      this.pointer.dx += x - this.pointer.x;
      this.pointer.dy += y - this.pointer.y;
      this.pointer.x = x; this.pointer.y = y;
    }
    pointerUp(x, y) {
      this.pointerMove(x, y);
      this.pointer.down = false; this.pointer.released = true;
    }
    addWheel(dy) { this.wheel += dy; }

    // Call once per frame, after the game has looked at the input.
    endFrame() {
      this.pressed.clear();
      this.released.clear();
      this.pointer.pressed = false;
      this.pointer.released = false;
      this.pointer.dx = 0;
      this.pointer.dy = 0;
      this.wheel = 0;
    }

    // Connect to the page: pointer events on the canvas, keys on the window.
    attach(canvas, win = window) {
      const pos = e => { const r = canvas.getBoundingClientRect(); return [e.clientX - r.left, e.clientY - r.top]; };
      const typing = e => /^(INPUT|SELECT|TEXTAREA)$/.test(e.target && e.target.tagName);
      const on = {
        keydown: e => { if (!typing(e)) this.keyDown(e.code, e.repeat); },
        keyup: e => this.keyUp(e.code),
        blur: () => { for (const k of [...this.keys]) this.keyUp(k); },
      };
      const onCanvas = {
        pointerdown: e => { canvas.setPointerCapture && canvas.setPointerCapture(e.pointerId); this.pointerDown(...pos(e)); },
        pointermove: e => this.pointerMove(...pos(e)),
        pointerup: e => this.pointerUp(...pos(e)),
        pointercancel: e => this.pointerUp(...pos(e)),
        wheel: e => { e.preventDefault(); this.addWheel(e.deltaY); },
      };
      for (const [k, f] of Object.entries(on)) win.addEventListener(k, f);
      for (const [k, f] of Object.entries(onCanvas)) canvas.addEventListener(k, f, k === 'wheel' ? { passive: false } : undefined);
      this._detach = () => {
        for (const [k, f] of Object.entries(on)) win.removeEventListener(k, f);
        for (const [k, f] of Object.entries(onCanvas)) canvas.removeEventListener(k, f);
      };
    }
    detach() { if (this._detach) this._detach(); this._detach = null; }
  }

  // ------------------------------------------------------------------ camera
  class Camera {
    constructor({ target = [0, 2, 0], distance = 15, yaw = 0.6, pitch = 0.4 } = {}) {
      this.target = target.slice();
      this.distance = distance;
      this.yaw = yaw;
      this.pitch = pitch;
      this.width = 800;
      this.height = 600;
    }
    orbit(dx, dy) {
      this.yaw -= dx * 0.008;
      this.pitch = Math.max(-0.2, Math.min(1.45, this.pitch + dy * 0.008));
    }
    zoom(wheelDelta) { this.distance = Math.max(3, Math.min(120, this.distance * Math.exp(wheelDelta * 0.001))); }

    basis() {
      const cp = Math.cos(this.pitch), sp = Math.sin(this.pitch);
      const eye = add(this.target, [this.distance * cp * Math.sin(this.yaw), this.distance * sp, this.distance * cp * Math.cos(this.yaw)]);
      const fwd = norm(sub(this.target, eye));
      const right = norm(cross(fwd, [0, 1, 0]));
      const up = cross(right, fwd);
      return { eye, fwd, right, up, f: Math.min(this.width, this.height * 1.4) * 1.15 };
    }
    // World point to screen pixels (null if behind the camera).
    project(p, b = this.basis()) {
      const v = sub(p, b.eye);
      const z = dot(v, b.fwd);
      if (z < 0.15) return null;
      return { x: this.width / 2 + b.f * dot(v, b.right) / z, y: this.height / 2 - b.f * dot(v, b.up) / z, z };
    }
    // The ray through a screen pixel: { origin, dir } (dir is unit length).
    screenRay(x, y) {
      const b = this.basis();
      const d = add(add(b.fwd, mul(b.right, (x - this.width / 2) / b.f)), mul(b.up, -(y - this.height / 2) / b.f));
      return { origin: b.eye, dir: norm(d) };
    }
  }

  // ------------------------------------------------------------------ entities
  // A drawable thing tied to one physics body. Keeps the last two states so drawing can blend between them.
  class Entity {
    constructor(body, kind, opts) {
      this.body = body;
      this.kind = kind;  // 'sphere' | 'box' | 'plane'
      this.radius = opts.radius || 0;
      this.half = opts.half || [0, 0, 0];
      this.normal = opts.normal || [0, 1, 0];
      this.color = opts.color || '#e8743b';
      this.mass = opts.mass || 0;
      this.isStatic = !(this.mass > 0);
      this.curr = opts.pose.slice();
      this.prev = opts.pose.slice();
    }
    // Interpolated pose: { p: [x,y,z], q: [w,x,y,z] }. alpha 0 is the previous step, 1 the latest.
    pose(alpha = 1) {
      const a = this.prev, b = this.curr;
      return {
        p: [a[0] + (b[0] - a[0]) * alpha, a[1] + (b[1] - a[1]) * alpha, a[2] + (b[2] - a[2]) * alpha],
        q: nlerp([a[3], a[4], a[5], a[6]], [b[3], b[4], b[5], b[6]], alpha),
      };
    }
  }

  // ------------------------------------------------------------------ physics wrapper
  // Wraps the WebAssembly module (built by scripts/build-wasm-wsl.sh) behind plain methods.
  class PhysicsWorld {
    constructor(module) {
      this.m = module;
      this.w = module._spe_world_create();
    }
    reset() { this.m._spe_world_destroy(this.w); this.w = this.m._spe_world_create(); }
    destroy() { this.m._spe_world_destroy(this.w); this.w = 0; }

    _heap() { return this.m.HEAPF64 || new Float64Array(this.m.wasmMemory.buffer); }
    _read(ptr, count) { const h = this._heap(); const o = ptr / 8; return h.subarray(o, o + count); }

    setGravity(x, y, z) { this.m._spe_set_gravity(this.w, x, y, z); }
    step(dt) { this.m._spe_step(this.w, dt); }

    addSphere(mass, radius, p) { return this.m._spe_add_sphere(this.w, mass, radius, p[0], p[1], p[2]); }
    addBox(mass, size, p) { return this.m._spe_add_box(this.w, mass, size[0], size[1], size[2], p[0], p[1], p[2]); }
    addPlane(point, normal) { return this.m._spe_add_plane(this.w, point[0], point[1], point[2], normal[0], normal[1], normal[2]); }
    addAnchor(p) { return this.m._spe_add_anchor(this.w, p[0], p[1], p[2]); }
    bodyCount() { return this.m._spe_body_count(this.w); }

    setMaterial(body, friction, restitution) { this.m._spe_set_material(this.w, body, friction, restitution); }
    setDamping(body, linear, angular) { this.m._spe_set_damping(this.w, body, linear, angular); }
    setPosition(body, p) { this.m._spe_set_position(this.w, body, p[0], p[1], p[2]); }
    setOrientation(body, q) { this.m._spe_set_orientation(this.w, body, q[0], q[1], q[2], q[3]); }
    setVelocity(body, v) { this.m._spe_set_velocity(this.w, body, v[0], v[1], v[2]); }
    setAngularVelocity(body, v) { this.m._spe_set_angular_velocity(this.w, body, v[0], v[1], v[2]); }
    applyForce(body, f) { this.m._spe_apply_force(this.w, body, f[0], f[1], f[2]); }
    applyForceAt(body, f, p) { this.m._spe_apply_force_at(this.w, body, f[0], f[1], f[2], p[0], p[1], p[2]); }

    addBallSocket(a, b, p) { return this.m._spe_add_ball_socket(this.w, a, b, p[0], p[1], p[2]); }
    addDistance(a, b, pa, pb) { return this.m._spe_add_distance(this.w, a, b, pa[0], pa[1], pa[2], pb[0], pb[1], pb[2]); }
    addSpring(a, b, pa, pb, rest, hz, damping) {
      return this.m._spe_add_spring(this.w, a, b, pa[0], pa[1], pa[2], pb[0], pb[1], pb[2], rest, hz, damping);
    }
    jointCount() { return this.m._spe_joint_count(this.w); }
    // Joint ends in world space, 6 numbers per joint.
    jointPoints() { return this._read(this.m._spe_joint_points(this.w), this.jointCount() * 6); }

    // 13 numbers per body: position(3), orientation(4: w x y z), velocity(3), angular velocity(3).
    state() { return this._read(this.m._spe_state(this.w), this.bodyCount() * 13); }
    // 6 numbers per contact point: point(3), normal(3).
    contacts() { return this._read(this.m._spe_contacts(this.w), this.m._spe_contact_count(this.w) * 6); }

    raycast(origin, dir, maxDistance = 1000) {
      const hit = this.m._spe_raycast(this.w, origin[0], origin[1], origin[2], dir[0], dir[1], dir[2], maxDistance);
      if (!hit) return null;
      const r = this._read(this.m._spe_ray_result(this.w), 8);
      return { body: r[0], distance: r[1], point: [r[2], r[3], r[4]], normal: [r[5], r[6], r[7]] };
    }
    kineticEnergy() { return this.m._spe_kinetic_energy(this.w); }
  }

  // ------------------------------------------------------------------ grab tool
  // Hold a body by the point you clicked: a critically damped spring pulls that point towards the pointer's
  // target in the plane facing the camera. Let go while moving and the body keeps its speed (a throw).
  class GrabTool {
    // frequency: how fast the held point catches up with the pointer, in Hz. maxAcceleration caps the pull so
    // a far-off pointer cannot fling things at absurd speeds.
    constructor(physics, { frequency = 3, maxAcceleration = 700 } = {}) {
      this.physics = physics;
      this.omega = 2 * Math.PI * frequency;  // rad/s
      this.maxAcceleration = maxAcceleration;
      this.active = null;  // { entity, local, plane: { point, normal }, target }
    }
    begin(entity, hitPoint, cameraForward) {
      if (!entity || entity.isStatic) return false;
      const s = this.physics.state();
      const o = entity.body * 13;
      const pos = [s[o], s[o + 1], s[o + 2]], q = [s[o + 3], s[o + 4], s[o + 5], s[o + 6]];
      this.active = {
        entity,
        local: rotateInverse(q, sub(hitPoint, pos)),
        plane: { point: hitPoint.slice(), normal: cameraForward.slice() },
        target: hitPoint.slice(),
      };
      return true;
    }
    // Move the target to where the pointer ray crosses the drag plane.
    setTarget(ray) {
      if (!this.active) return;
      const { point, normal } = this.active.plane;
      const denom = dot(ray.dir, normal);
      if (Math.abs(denom) < 1e-6) return;
      const t = dot(sub(point, ray.origin), normal) / denom;
      if (t > 0) this.active.target = add(ray.origin, mul(ray.dir, t));
    }
    // Call before every physics step (forces are cleared after each step).
    applyForce() {
      const a = this.active;
      if (!a) return;
      const s = this.physics.state();
      const o = a.entity.body * 13;
      const pos = [s[o], s[o + 1], s[o + 2]], q = [s[o + 3], s[o + 4], s[o + 5], s[o + 6]];
      const vel = [s[o + 7], s[o + 8], s[o + 9]], w = [s[o + 10], s[o + 11], s[o + 12]];
      const r = rotate(q, a.local);
      const point = add(pos, r);
      const pointVel = add(vel, cross(w, r));
      // Critically damped spring: a = omega^2 * error - 2 * omega * velocity, scaled by mass.
      let acc = sub(mul(sub(a.target, point), this.omega * this.omega), mul(pointVel, 2 * this.omega));
      const l = len(acc);
      if (l > this.maxAcceleration) acc = mul(acc, this.maxAcceleration / l);
      this.physics.applyForceAt(a.entity.body, mul(acc, a.entity.mass), point);
      a.point = point;
    }
    end() { this.active = null; }
    // For drawing: the held point and where it is being pulled to.
    visual() { return this.active && this.active.point ? { from: this.active.point, to: this.active.target } : null; }
  }

  // ------------------------------------------------------------------ renderer
  const CUBE = [[-1, -1, -1], [1, -1, -1], [1, 1, -1], [-1, 1, -1], [-1, -1, 1], [1, -1, 1], [1, 1, 1], [-1, 1, 1]];
  const FACES = [[0, 1, 2, 3], [4, 5, 6, 7], [0, 1, 5, 4], [3, 2, 6, 7], [0, 3, 7, 4], [1, 2, 6, 5]];
  const LIGHT = norm([0.4, 1, 0.6]);
  const hexToRgb = h => { const n = parseInt(h.slice(1), 16); return [(n >> 16) & 255, (n >> 8) & 255, n & 255]; };
  const shade = (rgb, k) => `rgb(${Math.round(rgb[0] * k)},${Math.round(rgb[1] * k)},${Math.round(rgb[2] * k)})`;

  class CanvasRenderer {
    constructor(canvas, camera) {
      this.canvas = canvas;
      this.ctx = canvas.getContext('2d');
      this.camera = camera;
      this.theme = { panel: '#1b2029', line: '#2b3342', staticColor: '#6b7587' };
    }
    resize() {
      const dpr = (typeof window !== 'undefined' && window.devicePixelRatio) || 1;
      const w = this.canvas.clientWidth || 800, h = this.canvas.clientHeight || 600;
      if (this.canvas.width !== Math.round(w * dpr) || this.canvas.height !== Math.round(h * dpr)) {
        this.canvas.width = Math.round(w * dpr);
        this.canvas.height = Math.round(h * dpr);
      }
      this.ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
      this.camera.width = w;
      this.camera.height = h;
    }

    // options: { alpha, contacts: Float64Array|null, joints: [{kind, points}]|null, grab: {from,to}|null }
    draw(entities, options = {}) {
      this.resize();
      const ctx = this.ctx, cam = this.camera, b = cam.basis();
      const alpha = options.alpha === undefined ? 1 : options.alpha;
      ctx.clearRect(0, 0, cam.width, cam.height);

      for (const e of entities) if (e.kind === 'plane') this._plane(e, b);

      const items = [];
      for (const e of entities) {
        if (e.kind === 'plane') continue;
        const pose = e.pose(alpha);
        const rgb = hexToRgb(e.isStatic ? this.theme.staticColor : e.color);
        if (e.kind === 'box') this._box(items, b, e, pose, rgb);
        else if (e.kind === 'sphere') this._sphere(items, b, e, pose, rgb);
      }
      items.sort((x, y) => y.depth - x.depth);
      for (const it of items) it.draw();

      if (options.joints) this._joints(options.joints, b);
      if (options.contacts) this._contacts(options.contacts, b);
      if (options.grab) {
        const f = cam.project(options.grab.from, b), t = cam.project(options.grab.to, b);
        if (f && t) {
          ctx.strokeStyle = '#7bc0ff'; ctx.lineWidth = 2;
          ctx.beginPath(); ctx.moveTo(f.x, f.y); ctx.lineTo(t.x, t.y); ctx.stroke();
          ctx.fillStyle = '#7bc0ff'; ctx.beginPath(); ctx.arc(f.x, f.y, 4, 0, Math.PI * 2); ctx.fill();
        }
      }
    }

    _box(items, b, e, pose, rgb) {
      const ctx = this.ctx, cam = this.camera, ax = axesOf(pose.q), h = e.half;
      const corners = CUBE.map(s => add(pose.p, add(add(mul(ax[0], s[0] * h[0]), mul(ax[1], s[1] * h[1])), mul(ax[2], s[2] * h[2]))));
      for (const f of FACES) {
        const pts = f.map(i => corners[i]);
        const center = mul(add(add(pts[0], pts[1]), add(pts[2], pts[3])), 0.25);
        let n = norm(cross(sub(pts[1], pts[0]), sub(pts[3], pts[0])));
        if (dot(n, sub(center, pose.p)) < 0) n = mul(n, -1);
        if (dot(n, sub(b.eye, center)) <= 0) continue;
        const proj = pts.map(v => cam.project(v, b));
        if (proj.some(v => !v)) continue;
        const k = 0.42 + 0.58 * Math.max(0, dot(n, LIGHT));
        items.push({ depth: len(sub(center, b.eye)), draw: () => {
          ctx.beginPath(); ctx.moveTo(proj[0].x, proj[0].y);
          for (let i = 1; i < 4; i++) ctx.lineTo(proj[i].x, proj[i].y);
          ctx.closePath(); ctx.fillStyle = shade(rgb, k); ctx.fill();
          ctx.strokeStyle = 'rgba(0,0,0,0.25)'; ctx.lineWidth = 1; ctx.stroke();
        } });
      }
    }

    _sphere(items, b, e, pose, rgb) {
      const ctx = this.ctx, cam = this.camera;
      const pr = cam.project(pose.p, b);
      if (!pr) return;
      const r = e.radius * b.f / pr.z;
      const mark = add(pose.p, mul(axesOf(pose.q)[0], e.radius));
      const mp = cam.project(mark, b);
      const front = mp && dot(sub(mark, pose.p), sub(b.eye, pose.p)) > 0;
      items.push({ depth: len(sub(pose.p, b.eye)), draw: () => {
        const g = ctx.createRadialGradient(pr.x - r * 0.35, pr.y - r * 0.4, r * 0.1, pr.x, pr.y, r);
        g.addColorStop(0, shade(rgb, 1)); g.addColorStop(1, shade(rgb, 0.45));
        ctx.beginPath(); ctx.arc(pr.x, pr.y, r, 0, Math.PI * 2); ctx.fillStyle = g; ctx.fill();
        if (front) { ctx.beginPath(); ctx.arc(mp.x, mp.y, Math.max(2, r * 0.12), 0, Math.PI * 2); ctx.fillStyle = 'rgba(255,255,255,0.9)'; ctx.fill(); }
      } });
    }

    _plane(e, b) {
      const ctx = this.ctx, cam = this.camera, n = e.normal, p = e.curr.slice(0, 3);
      const helper = Math.abs(n[0]) < 0.9 ? [1, 0, 0] : [0, 1, 0];
      const u = norm(cross(n, helper)), v = cross(n, u);
      const ext = 30, step = 2;
      const t = sub(cam.target, mul(n, dot(sub(cam.target, p), n)));
      const cu = Math.round(dot(sub(t, p), u) / step) * step, cv = Math.round(dot(sub(t, p), v) / step) * step;
      const at = (i, j) => add(p, add(mul(u, cu + i), mul(v, cv + j)));
      const quad = [at(-ext, -ext), at(ext, -ext), at(ext, ext), at(-ext, ext)].map(x => cam.project(x, b));
      if (quad.every(Boolean)) {
        ctx.beginPath(); ctx.moveTo(quad[0].x, quad[0].y); for (let i = 1; i < 4; i++) ctx.lineTo(quad[i].x, quad[i].y);
        ctx.closePath(); ctx.fillStyle = this.theme.panel; ctx.fill();
      }
      ctx.strokeStyle = this.theme.line; ctx.lineWidth = 1;
      for (let i = -ext; i <= ext; i += step) {
        for (const [p0, p1] of [[at(i, -ext), at(i, ext)], [at(-ext, i), at(ext, i)]]) {
          const a = cam.project(p0, b), c = cam.project(p1, b);
          if (a && c) { ctx.beginPath(); ctx.moveTo(a.x, a.y); ctx.lineTo(c.x, c.y); ctx.stroke(); }
        }
      }
    }

    _joints(joints, b) {
      const ctx = this.ctx, cam = this.camera;
      ctx.lineWidth = 2;
      for (const { kind, points } of joints) {
        const a = cam.project([points[0], points[1], points[2]], b), c = cam.project([points[3], points[4], points[5]], b);
        if (!a || !c) continue;
        ctx.strokeStyle = ctx.fillStyle = kind === 'spring' ? '#f2c14e' : '#d8dee9';
        if (kind === 'pin') { ctx.beginPath(); ctx.arc(a.x, a.y, 3.5, 0, Math.PI * 2); ctx.fill(); continue; }
        ctx.beginPath(); ctx.moveTo(a.x, a.y);
        if (kind === 'spring') {
          const dx = c.x - a.x, dy = c.y - a.y, l = Math.hypot(dx, dy) || 1, nx = -dy / l, ny = dx / l, n = 12;
          for (let k = 1; k < n; k++) ctx.lineTo(a.x + dx * k / n + nx * (k % 2 ? 1 : -1) * Math.min(9, l * 0.08), a.y + dy * k / n + ny * (k % 2 ? 1 : -1) * Math.min(9, l * 0.08));
        }
        ctx.lineTo(c.x, c.y); ctx.stroke();
      }
    }

    _contacts(c, b) {
      const ctx = this.ctx, cam = this.camera;
      ctx.strokeStyle = ctx.fillStyle = '#ff4d4d'; ctx.lineWidth = 2;
      for (let i = 0; i < c.length; i += 6) {
        const p = [c[i], c[i + 1], c[i + 2]];
        const a = cam.project(p, b), e = cam.project(add(p, mul([c[i + 3], c[i + 4], c[i + 5]], 0.4)), b);
        if (!a) continue;
        if (e) { ctx.beginPath(); ctx.moveTo(a.x, a.y); ctx.lineTo(e.x, e.y); ctx.stroke(); }
        ctx.beginPath(); ctx.arc(a.x, a.y, 3, 0, Math.PI * 2); ctx.fill();
      }
    }
  }

  // ------------------------------------------------------------------ the game
  class Game {
    // canvas may be null for headless use (tests): there is then no renderer and no input listeners.
    constructor({ canvas = null, physics, hz = 120, maxSteps = 8, camera = {} } = {}) {
      this.physics = physics;
      this.loop = new FixedLoop({ hz, maxSteps });
      this.input = new Input();
      this.camera = new Camera(camera);
      this.renderer = canvas ? new CanvasRenderer(canvas, this.camera) : null;
      this.grab = new GrabTool(physics);
      this.entities = [];
      this.byBody = new Map();
      this.paused = false;
      this.showContacts = true;
      this.showJoints = true;
      this.defaultControls = true;  // drag bodies with the pointer, orbit with empty space, wheel zooms
      this.onFixedUpdate = null;    // (dt) before every physics step: apply forces here
      this.onUpdate = null;         // (frameSeconds) once per frame, after input, before physics
      this.stats = { fps: 0, stepMs: 0, steps: 0, bodies: 0, contacts: 0 };
      this._running = false;
      this._orbiting = false;
      this._jointKinds = [];
      if (canvas) this.input.attach(canvas);
    }

    // ---- building a scene
    _register(entity) { this.entities.push(entity); this.byBody.set(entity.body, entity); return entity; }
    _pose(id) { const s = this.physics.state(), o = id * 13; return Array.from(s.subarray(o, o + 7)); }

    addSphere({ radius = 0.5, mass = 1, position = [0, 0, 0], color, friction, restitution, damping } = {}) {
      const id = this.physics.addSphere(mass, radius, position);
      this._material(id, friction, restitution, damping);
      return this._register(new Entity(id, 'sphere', { radius, mass, color, pose: this._pose(id) }));
    }
    addBox({ size = [1, 1, 1], mass = 1, position = [0, 0, 0], orientation, color, friction, restitution, damping } = {}) {
      const id = this.physics.addBox(mass, size, position);
      if (orientation) this.physics.setOrientation(id, orientation);
      this._material(id, friction, restitution, damping);
      return this._register(new Entity(id, 'box', { half: size.map(v => v / 2), mass, color, pose: this._pose(id) }));
    }
    addPlane({ point = [0, 0, 0], normal = [0, 1, 0], friction, restitution } = {}) {
      const id = this.physics.addPlane(point, normal);
      this._material(id, friction, restitution);
      return this._register(new Entity(id, 'plane', { normal, mass: 0, pose: this._pose(id) }));
    }
    // A joint: its two ends are drawn if showJoints is on. kind: 'pin' | 'rod' | 'spring'.
    addPin(a, b, point) { this._jointKinds[this.physics.addBallSocket(a, b, point)] = 'pin'; }
    addRod(a, b, pa, pb) { this._jointKinds[this.physics.addDistance(a, b, pa, pb)] = 'rod'; }
    addSpring(a, b, pa, pb, rest, hz, damping) { this._jointKinds[this.physics.addSpring(a, b, pa, pb, rest, hz, damping)] = 'spring'; }
    _material(id, friction, restitution, damping) {
      if (friction !== undefined || restitution !== undefined) this.physics.setMaterial(id, friction === undefined ? 0.5 : friction, restitution || 0);
      if (damping) this.physics.setDamping(id, damping[0], damping[1]);
    }

    // Throw everything away and build a new scene: build(game) adds the entities.
    load(build) {
      this.grab.end();
      this.physics.reset();
      this.entities = [];
      this.byBody.clear();
      this._jointKinds = [];
      this.loop.reset();
      if (build) build(this);
      this.stats.bodies = this.physics.bodyCount();
    }

    // ---- per-frame work
    // Copy the latest physics state into the entities, keeping the previous one for interpolation.
    _sync() {
      const s = this.physics.state();
      for (const e of this.entities) {
        if (e.isStatic) continue;
        const o = e.body * 13;
        const t = e.prev; e.prev = e.curr; e.curr = t;
        for (let i = 0; i < 7; i++) e.curr[i] = s[o + i];
      }
    }

    // One frame of game logic and physics (no drawing). Returns the number of physics steps taken.
    update(frameSeconds) {
      if (this.defaultControls) this._controls();
      if (this.onUpdate) this.onUpdate(frameSeconds);
      let steps = 0;
      const h = this.loop.dt;
      if (!this.paused) {
        steps = this.loop.advance(frameSeconds);
        const t0 = typeof performance !== 'undefined' ? performance.now() : 0;
        for (let i = 0; i < steps; i++) {
          if (this.onFixedUpdate) this.onFixedUpdate(h);
          this.grab.applyForce();
          this.physics.step(h);
          this._sync();
        }
        if (steps > 0 && typeof performance !== 'undefined') this.stats.stepMs = (performance.now() - t0) / steps;
      }
      this.stats.steps = steps;
      this.stats.bodies = this.physics.bodyCount();
      this.input.endFrame();
      return steps;
    }

    _controls() {
      const p = this.input.pointer, cam = this.camera;
      if (this.input.wheel) cam.zoom(this.input.wheel);
      if (p.pressed) {
        const ray = cam.screenRay(p.x, p.y);
        const hit = this.physics.raycast(ray.origin, ray.dir, 1000);
        const entity = hit && this.byBody.get(hit.body);
        if (!(entity && this.grab.begin(entity, hit.point, cam.basis().fwd))) this._orbiting = true;
      }
      if (p.down) {
        if (this._orbiting) cam.orbit(p.dx, p.dy);
        else this.grab.setTarget(cam.screenRay(p.x, p.y));
      }
      if (p.released) { this.grab.end(); this._orbiting = false; }
    }

    render() {
      if (!this.renderer) return;
      const joints = [];
      if (this.showJoints) {
        const pts = this.physics.jointPoints();
        for (let i = 0; i < this._jointKinds.length; i++) joints.push({ kind: this._jointKinds[i], points: pts.subarray(i * 6, i * 6 + 6) });
      }
      this.renderer.draw(this.entities, {
        alpha: this.loop.alpha,
        contacts: this.showContacts ? this.physics.contacts() : null,
        joints: this.showJoints ? joints : null,
        grab: this.grab.visual(),
      });
      this.stats.contacts = this.physics.contacts().length / 6;
    }

    // ---- running in a page
    start() {
      if (this._running) return;
      this._running = true;
      let last = null;
      const tick = ts => {
        if (!this._running) return;
        const frame = last === null ? 0 : (ts - last) / 1000;
        last = ts;
        this.update(Math.min(frame, 0.25));
        this.render();
        if (frame > 0) this.stats.fps = this.stats.fps * 0.9 + (1 / frame) * 0.1;
        requestAnimationFrame(tick);
      };
      requestAnimationFrame(tick);
    }
    stop() { this._running = false; }
  }

  return { FixedLoop, Input, Camera, Entity, PhysicsWorld, GrabTool, CanvasRenderer, Game, nlerp, axesOf };
});
