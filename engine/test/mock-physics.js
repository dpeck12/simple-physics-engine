// A tiny stand-in for PhysicsWorld so the game layer can be tested without the WebAssembly build.
// Bodies fall under gravity and nothing collides. Spheres can be hit by rays.
'use strict';

class MockPhysics {
  constructor() {
    this.resets = 0;
    this.log = [];         // calls in order, e.g. 'step', 'force:3'
    this.forces = [];      // { body, f, p } applied since the last step
    this.stepCount = 0;
    this.bodies = [];      // { p, q, v, radius, mass }
    this.gravity = [0, -10, 0];
  }
  reset() { this.resets++; this.bodies = []; this.forces = []; this.log.push('reset'); }
  setGravity(x, y, z) { this.gravity = [x, y, z]; }
  _add(p, extra) { this.bodies.push({ p: p.slice(), q: [1, 0, 0, 0], v: [0, 0, 0], radius: 0, mass: 1, ...extra }); return this.bodies.length - 1; }
  addSphere(mass, radius, p) { return this._add(p, { mass, radius }); }
  addBox(mass, size, p) { return this._add(p, { mass }); }
  addPlane(point, normal) { return this._add(point, { mass: 0, plane: true }); }
  addAnchor(p) { return this._add(p, { mass: 0 }); }
  bodyCount() { return this.bodies.length; }
  setMaterial() {}
  setDamping() {}
  setPosition(i, p) { this.bodies[i].p = p.slice(); }
  setOrientation(i, q) { this.bodies[i].q = q.slice(); }
  setVelocity(i, v) { this.bodies[i].v = v.slice(); }
  setAngularVelocity() {}
  applyForce(i, f) { this.forces.push({ body: i, f: f.slice() }); this.log.push('force:' + i); }
  applyForceAt(i, f, p) { this.forces.push({ body: i, f: f.slice(), p: p.slice() }); this.log.push('force:' + i); }
  addBallSocket() { return this.jointCount_++ ; }
  addDistance() { return this.jointCount_++; }
  addSpring() { return this.jointCount_++; }
  get jointCount_() { return this._jc || 0; }
  set jointCount_(v) { this._jc = v; }
  jointCount() { return this._jc || 0; }
  jointPoints() { return new Float64Array(this.jointCount() * 6); }

  step(dt) {
    this.stepCount++;
    this.log.push('step');
    for (const b of this.bodies) {
      if (b.mass <= 0) continue;
      for (let i = 0; i < 3; i++) { b.v[i] += this.gravity[i] * dt; b.p[i] += b.v[i] * dt; }
    }
    this.forces = [];
  }
  state() {
    const s = new Float64Array(this.bodies.length * 13);
    this.bodies.forEach((b, i) => { s.set([...b.p, ...b.q, ...b.v, 0, 0, 0], i * 13); });
    return s;
  }
  contacts() { return new Float64Array(0); }
  raycast(o, d, max) {
    let best = null;
    this.bodies.forEach((b, i) => {
      if (!(b.radius > 0)) return;
      const oc = [o[0] - b.p[0], o[1] - b.p[1], o[2] - b.p[2]];
      const h = oc[0] * d[0] + oc[1] * d[1] + oc[2] * d[2];
      const c = oc[0] * oc[0] + oc[1] * oc[1] + oc[2] * oc[2] - b.radius * b.radius;
      const disc = h * h - c;
      if (disc < 0 || h > 0) return;
      const t = -h - Math.sqrt(disc);
      if (t < 0 || t > max || (best && t >= best.distance)) return;
      best = { body: i, distance: t, point: [o[0] + d[0] * t, o[1] + d[1] * t, o[2] + d[2] * t], normal: [0, 1, 0] };
    });
    return best;
  }
  kineticEnergy() { return 0; }
}

module.exports = { MockPhysics };
