// A small software 3D renderer for recorded scenes: orbit camera, painter's-algorithm faces,
// shaded spheres with a spin marker, contact points and normals. No libraries.
(() => {
  'use strict';
  const $ = id => document.getElementById(id);
  const canvas = $('view'), ctx = canvas.getContext('2d');
  const sceneSelect = $('scene'), playBtn = $('play'), scrub = $('scrub');

  // ---------------------------------------------------------------- vector helpers
  const sub = (a, b) => [a[0] - b[0], a[1] - b[1], a[2] - b[2]];
  const add = (a, b) => [a[0] + b[0], a[1] + b[1], a[2] + b[2]];
  const mul = (a, s) => [a[0] * s, a[1] * s, a[2] * s];
  const dot = (a, b) => a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
  const cross = (a, b) => [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]];
  const norm = a => { const l = Math.hypot(a[0], a[1], a[2]) || 1; return [a[0] / l, a[1] / l, a[2] / l]; };

  // Rotation matrix columns (the body's local axes in world space) from a quaternion [w, x, y, z].
  function axesOf(q) {
    const [w, x, y, z] = q;
    return [
      [1 - 2 * (y * y + z * z), 2 * (x * y + w * z), 2 * (x * z - w * y)],
      [2 * (x * y - w * z), 1 - 2 * (x * x + z * z), 2 * (y * z + w * x)],
      [2 * (x * z + w * y), 2 * (y * z - w * x), 1 - 2 * (x * x + y * y)],
    ];
  }

  // ---------------------------------------------------------------- state
  let scene = null, frame = 0, playing = true, lastTs = 0, acc = 0;
  let cam = { yaw: 0.6, pitch: 0.4, dist: 15, target: [0, 0, 0] };
  let lastContacts = [];
  const light = norm([0.4, 1, 0.6]);

  const palette = ['#e8743b', '#3fa7d6', '#59c98f', '#f2c14e', '#b06ee0', '#ee6c8b', '#7bc0ff', '#9bd36b'];
  const staticColor = '#6b7587';

  function hexToRgb(h) { const n = parseInt(h.slice(1), 16); return [(n >> 16) & 255, (n >> 8) & 255, n & 255]; }
  function shade(rgb, k) { return `rgb(${Math.round(rgb[0] * k)},${Math.round(rgb[1] * k)},${Math.round(rgb[2] * k)})`; }

  function selectScene(name) {
    scene = window.SPE_SCENES[name];
    frame = 0; acc = 0; lastContacts = [];
    cam = { yaw: scene.camera.yaw, pitch: scene.camera.pitch, dist: scene.camera.distance, target: scene.camera.target.slice() };
    scrub.max = scene.frames.length - 1;
    $('desc').textContent = scene.description;
    playing = true; playBtn.textContent = 'Pause';
  }

  // ---------------------------------------------------------------- camera
  function setup() {
    const dpr = window.devicePixelRatio || 1;
    const w = canvas.clientWidth, h = canvas.clientHeight;
    if (canvas.width !== Math.round(w * dpr) || canvas.height !== Math.round(h * dpr)) {
      canvas.width = Math.round(w * dpr); canvas.height = Math.round(h * dpr);
    }
    ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
    const cp = Math.cos(cam.pitch), sp = Math.sin(cam.pitch);
    const eye = add(cam.target, [cam.dist * cp * Math.sin(cam.yaw), cam.dist * sp, cam.dist * cp * Math.cos(cam.yaw)]);
    const fwd = norm(sub(cam.target, eye));
    const right = norm(cross(fwd, [0, 1, 0]));
    const up = cross(right, fwd);
    return { w, h, eye, fwd, right, up, f: Math.min(w, h * 1.4) * 1.15 };
  }
  function project(c, p) {
    const v = sub(p, c.eye);
    const z = dot(v, c.fwd);
    if (z < 0.15) return null;
    return { x: c.w / 2 + c.f * dot(v, c.right) / z, y: c.h / 2 - c.f * dot(v, c.up) / z, z };
  }

  // ---------------------------------------------------------------- drawing
  const CUBE = [[-1, -1, -1], [1, -1, -1], [1, 1, -1], [-1, 1, -1], [-1, -1, 1], [1, -1, 1], [1, 1, 1], [-1, 1, 1]];
  const FACES = [[0, 1, 2, 3], [4, 5, 6, 7], [0, 1, 5, 4], [3, 2, 6, 7], [0, 3, 7, 4], [1, 2, 6, 5]];

  function boxItems(c, items, shape, p, q, rgb, isStatic) {
    const ax = axesOf(q), h = shape.h;
    const corners = CUBE.map(s => add(p, add(add(mul(ax[0], s[0] * h[0]), mul(ax[1], s[1] * h[1])), mul(ax[2], s[2] * h[2]))));
    for (const f of FACES) {
      const pts = f.map(i => corners[i]);
      const center = mul(add(add(pts[0], pts[1]), add(pts[2], pts[3])), 0.25);
      let n = norm(cross(sub(pts[1], pts[0]), sub(pts[3], pts[0])));
      if (dot(n, sub(center, p)) < 0) n = mul(n, -1);  // outward
      if (dot(n, sub(c.eye, center)) <= 0) continue;   // back face
      const proj = pts.map(v => project(c, v));
      if (proj.some(v => !v)) continue;
      const k = 0.42 + 0.58 * Math.max(0, dot(n, light));
      const depth = Math.hypot(...sub(center, c.eye));
      items.push({ depth, draw: () => {
        ctx.beginPath(); ctx.moveTo(proj[0].x, proj[0].y);
        for (let i = 1; i < 4; i++) ctx.lineTo(proj[i].x, proj[i].y);
        ctx.closePath(); ctx.fillStyle = shade(rgb, k); ctx.fill();
        ctx.strokeStyle = isStatic || $('outline').checked ? 'rgba(0,0,0,0.45)' : 'rgba(0,0,0,0.18)'; ctx.lineWidth = 1; ctx.stroke();
      } });
    }
  }

  function sphereItem(c, items, shape, p, q, rgb) {
    const pr = project(c, p);
    if (!pr) return;
    const r = shape.r * c.f / pr.z;
    const ax = axesOf(q);
    // spin marker: where the body's local x axis meets the surface
    const mark = add(p, mul(ax[0], shape.r));
    const mp = project(c, mark);
    const markFront = mp && dot(sub(mark, p), sub(c.eye, p)) > 0;
    items.push({ depth: Math.hypot(...sub(p, c.eye)), draw: () => {
      const g = ctx.createRadialGradient(pr.x - r * 0.35, pr.y - r * 0.4, r * 0.1, pr.x, pr.y, r);
      g.addColorStop(0, shade(rgb, 1)); g.addColorStop(1, shade(rgb, 0.45));
      ctx.beginPath(); ctx.arc(pr.x, pr.y, r, 0, Math.PI * 2); ctx.fillStyle = g; ctx.fill();
      if ($('outline').checked) { ctx.strokeStyle = 'rgba(0,0,0,0.5)'; ctx.stroke(); }
      if (markFront) { ctx.beginPath(); ctx.arc(mp.x, mp.y, Math.max(2, r * 0.12), 0, Math.PI * 2); ctx.fillStyle = 'rgba(255,255,255,0.9)'; ctx.fill(); }
    } });
  }

  function drawPlane(c, shape, p) {
    const n = shape.n;
    const a = Math.abs(n[0]) < 0.9 ? [1, 0, 0] : [0, 1, 0];
    const u = norm(cross(n, a)), v = cross(n, u);
    const ext = 30, step = 2;
    // Centre the grid under the camera target so it always fills the view.
    const t = sub(cam.target, mul(n, dot(sub(cam.target, p), n)));
    const cu = Math.round(dot(sub(t, p), u) / step) * step, cv = Math.round(dot(sub(t, p), v) / step) * step;
    const at = (i, j) => add(p, add(mul(u, cu + i), mul(v, cv + j)));
    ctx.lineWidth = 1;
    const quad = [at(-ext, -ext), at(ext, -ext), at(ext, ext), at(-ext, ext)].map(x => project(c, x));
    if (quad.every(Boolean)) {
      ctx.beginPath(); ctx.moveTo(quad[0].x, quad[0].y); for (let i = 1; i < 4; i++) ctx.lineTo(quad[i].x, quad[i].y); ctx.closePath();
      ctx.fillStyle = getComputedStyle(document.body).getPropertyValue('--panel'); ctx.fill();
    }
    ctx.strokeStyle = getComputedStyle(document.body).getPropertyValue('--line');
    for (let i = -ext; i <= ext; i += step) {
      for (const [a0, a1] of [[at(i, -ext), at(i, ext)], [at(-ext, i), at(ext, i)]]) {
        const pa = project(c, a0), pb = project(c, a1);
        if (pa && pb) { ctx.beginPath(); ctx.moveTo(pa.x, pa.y); ctx.lineTo(pb.x, pb.y); ctx.stroke(); }
      }
    }
  }

  function render() {
    const c = setup();
    ctx.clearRect(0, 0, c.w, c.h);
    for (const s of scene.statics) if (s.t === 'plane') drawPlane(c, s, s.p);

    const items = [];
    scene.statics.forEach(s => {
      if (s.t === 'box') boxItems(c, items, s, s.p, s.q, hexToRgb(staticColor), true);
    });
    const fr = scene.frames[frame];
    scene.bodies.forEach((b, i) => {
      const d = fr.b[i], p = [d[0], d[1], d[2]], q = [d[3], d[4], d[5], d[6]];
      const rgb = hexToRgb(palette[i % palette.length]);
      if (b.t === 'box') boxItems(c, items, b, p, q, rgb, false);
      else if (b.t === 'sphere') sphereItem(c, items, b, p, q, rgb);
    });
    items.sort((a, b) => b.depth - a.depth);
    for (const it of items) it.draw();

    // Joints: a dot for a pin, a line for a rod, a zigzag for a spring (drawn over the bodies so they stay visible).
    if (fr.j) {
      ctx.lineWidth = 2;
      scene.joints.forEach((kind, i) => {
        const e = fr.j[i], p0 = [e[0], e[1], e[2]], p1 = [e[3], e[4], e[5]];
        const a = project(c, p0), b = project(c, p1);
        if (!a || !b) return;
        ctx.strokeStyle = kind === 'spring' ? '#f2c14e' : '#d8dee9';
        ctx.fillStyle = ctx.strokeStyle;
        if (kind === 'pin') {
          ctx.beginPath(); ctx.arc(a.x, a.y, 3.5, 0, Math.PI * 2); ctx.fill();
          return;
        }
        ctx.beginPath(); ctx.moveTo(a.x, a.y);
        if (kind === 'spring') {
          const dx = b.x - a.x, dy = b.y - a.y, len = Math.hypot(dx, dy) || 1, nx = -dy / len, ny = dx / len, n = 12;
          for (let k = 1; k < n; k++) { const t = k / n, off = (k % 2 ? 1 : -1) * Math.min(9, len * 0.08); ctx.lineTo(a.x + dx * t + nx * off, a.y + dy * t + ny * off); }
        }
        ctx.lineTo(b.x, b.y); ctx.stroke();
      });
    }

    if (fr.c) lastContacts = fr.c;
    if ($('contacts').checked) {
      for (const k of lastContacts) {
        const p = [k[0], k[1], k[2]], pr = project(c, p), pe = project(c, add(p, mul([k[3], k[4], k[5]], 0.4)));
        if (!pr) continue;
        if (pe) { ctx.beginPath(); ctx.moveTo(pr.x, pr.y); ctx.lineTo(pe.x, pe.y); ctx.strokeStyle = '#ff4d4d'; ctx.lineWidth = 2; ctx.stroke(); }
        ctx.beginPath(); ctx.arc(pr.x, pr.y, 3, 0, Math.PI * 2); ctx.fillStyle = '#ff4d4d'; ctx.fill();
      }
    }
    $('hud').textContent = scene.bodies.length + ' bodies, ' + lastContacts.length + ' contacts';
    $('time').textContent = (frame / scene.fps).toFixed(2) + ' s';
    scrub.value = frame;
  }

  // ---------------------------------------------------------------- loop
  function tick(ts) {
    const dt = Math.min(0.1, (ts - lastTs) / 1000 || 0);
    lastTs = ts;
    if (playing) {
      acc += dt * Number($('speed').value) * scene.fps;
      while (acc >= 1) { acc -= 1; if (frame < scene.frames.length - 1) frame++; else { playing = false; playBtn.textContent = 'Replay'; acc = 0; } }
    }
    render();
    requestAnimationFrame(tick);
  }

  // ---------------------------------------------------------------- controls
  let drag = null;
  canvas.addEventListener('pointerdown', e => { drag = { x: e.clientX, y: e.clientY }; canvas.setPointerCapture(e.pointerId); canvas.style.cursor = 'grabbing'; });
  canvas.addEventListener('pointerup', () => { drag = null; canvas.style.cursor = 'grab'; });
  canvas.addEventListener('pointermove', e => {
    if (!drag) return;
    cam.yaw -= (e.clientX - drag.x) * 0.008;
    cam.pitch = Math.max(-0.2, Math.min(1.4, cam.pitch + (e.clientY - drag.y) * 0.008));
    drag = { x: e.clientX, y: e.clientY };
  });
  canvas.addEventListener('wheel', e => { e.preventDefault(); cam.dist = Math.max(3, Math.min(80, cam.dist * Math.exp(e.deltaY * 0.001))); }, { passive: false });
  playBtn.onclick = () => {
    if (!playing && frame >= scene.frames.length - 1) frame = 0;
    playing = !playing; playBtn.textContent = playing ? 'Pause' : 'Play';
  };
  scrub.oninput = () => { frame = Number(scrub.value); playing = false; playBtn.textContent = 'Play'; };
  $('reset').onclick = () => { frame = 0; acc = 0; playing = true; playBtn.textContent = 'Pause'; };
  sceneSelect.onchange = () => selectScene(sceneSelect.value);
  window.addEventListener('keydown', e => { if (e.code === 'Space' && e.target === document.body) { e.preventDefault(); playBtn.click(); } });

  for (const n of window.SPE_SCENE_LIST) {
    const o = document.createElement('option'); o.value = n; o.textContent = window.SPE_SCENES[n].title; sceneSelect.appendChild(o);
  }
  const start = new URLSearchParams(location.search).get('scene');
  if (start && window.SPE_SCENES[start]) sceneSelect.value = start;
  selectScene(sceneSelect.value);
  const t = Number(new URLSearchParams(location.search).get('t'));  // ?t=2.5 jumps to a time and pauses (for screenshots)
  if (t > 0) { frame = Math.min(scene.frames.length - 1, Math.round(t * scene.fps)); playing = false; playBtn.textContent = 'Play'; }
  requestAnimationFrame(tick);
})();
