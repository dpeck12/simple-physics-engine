// A physics sandbox built on engine/engine.js: pick a scene, drag things about, spawn and shoot more.
(function () {
  'use strict';
  const $ = id => document.getElementById(id);
  const palette = ['#e8743b', '#3fa7d6', '#59c98f', '#f2c14e', '#b06ee0', '#ee6c8b', '#7bc0ff', '#9bd36b'];
  let colorIndex = 0;
  const nextColor = () => palette[colorIndex++ % palette.length];
  const axisAngle = (axis, a) => { const s = Math.sin(a / 2); return [Math.cos(a / 2), axis[0] * s, axis[1] * s, axis[2] * s]; };

  // ---------------------------------------------------------------- scenes
  const scenes = {
    pyramid: {
      camera: { target: [0, 2, 0], distance: 13, yaw: 0.7, pitch: 0.35 },
      build(g) {
        g.addPlane({});
        const layers = 4;
        for (let k = 0; k < layers; k++) {
          const n = layers - k;
          for (let i = 0; i < n; i++) for (let j = 0; j < n; j++)
            g.addBox({ size: [1, 1, 1], position: [i - (n - 1) / 2, 0.5 + k, j - (n - 1) / 2], color: nextColor() });
        }
        for (let i = 0; i < 3; i++) g.addSphere({ radius: 0.4, position: [-3 + i * 3, 6 + i, 4], color: nextColor(), restitution: 0.4 });
      },
    },
    cradle: {
      camera: { target: [0, 3, 0], distance: 15, yaw: 0.35, pitch: 0.2 },
      build(g) {
        g.addPlane({ point: [0, -2, 0] });
        const ceiling = g.physics.addAnchor([0, 0, 0]);
        const length = 4;
        for (let i = 0; i < 5; i++) {
          const angle = i === 0 ? -0.6 : 0;
          const anchor = [i - 2, 6, 0];
          const pos = [anchor[0] + length * Math.sin(angle), anchor[1] - length * Math.cos(angle), 0];
          const ball = g.addSphere({ radius: 0.5, position: pos, color: nextColor(), friction: 0, restitution: 1 });
          g.addRod(ceiling, ball.body, anchor, pos);
        }
      },
    },
    bridge: {
      camera: { target: [4, 3, 0], distance: 16, yaw: 0.7, pitch: 0.3 },
      build(g) {
        g.addPlane({});
        const posts = g.physics.addAnchor([0, 0, 0]);
        const n = 8, span = 7.6, sag = 0.6, top = 5;
        const v = [];
        for (let i = 0; i <= n; i++) v.push([span * i / n, top - sag * Math.sin(Math.PI * i / n), 0]);
        const planks = [];
        for (let i = 0; i < n; i++) {
          const d = [v[i + 1][0] - v[i][0], v[i + 1][1] - v[i][1]];
          const mid = [(v[i][0] + v[i + 1][0]) / 2, (v[i][1] + v[i + 1][1]) / 2, 0];
          const plank = g.addBox({ size: [1, 0.12, 1.2], position: mid, orientation: axisAngle([0, 0, 1], Math.atan2(d[1], d[0])), color: '#c79a5b', damping: [0.1, 0.3] });
          planks.push(plank.body);
        }
        for (let i = 0; i <= n; i++)
          for (const z of [-0.5, 0.5]) g.addPin(i === 0 ? posts : planks[i - 1], i === n ? posts : planks[i], [v[i][0], v[i][1], z]);
        g.addBox({ size: [1, 1, 1], mass: 2, position: [2.2, 8, 0.1], color: nextColor() });
        g.addBox({ size: [1, 1, 1], mass: 2, position: [5.2, 10, -0.1], color: nextColor() });
      },
    },
    springs: {
      camera: { target: [0, 4, 0], distance: 13, yaw: 0.3, pitch: 0.15 },
      build(g) {
        g.addPlane({});
        const beam = g.physics.addAnchor([0, 0, 0]);
        [0, 0.1, 0.5].forEach((zeta, i) => {
          const anchor = [-3 + 3 * i, 8, 0], pos = [anchor[0], 4.5, 0];
          const box = g.addBox({ size: [1, 1, 1], position: pos, color: nextColor() });
          g.addSpring(beam, box.body, anchor, [pos[0], pos[1] + 0.5, 0], 2, 1.0, zeta);
        });
      },
    },
  };

  // ---------------------------------------------------------------- page
  function showMessage(text) {
    const main = document.querySelector('main');
    main.replaceChildren();
    const box = document.createElement('div');
    box.id = 'msg';
    box.textContent = text;
    main.appendChild(box);
  }

  async function main() {
    if (typeof createSpeModule !== 'function') {
      showMessage('The physics engine has not been built for the browser yet. Run scripts/build-wasm-wsl.sh (it needs the Emscripten SDK; scripts/setup-emsdk-wsl.sh installs it), then reload this page.');
      return;
    }
    const module = await createSpeModule();
    const physics = new SPE.PhysicsWorld(module);
    const game = new SPE.Game({ canvas: $('view'), physics, hz: 120 });

    function loadScene(name) {
      const scene = scenes[name];
      colorIndex = 0;
      game.load(scene.build);
      Object.assign(game.camera, scene.camera, { target: scene.camera.target.slice() });
    }

    // Where the pointer's ray meets the ground (y = 0); falls back to the camera target.
    function groundPoint() {
      const p = game.input.pointer, ray = game.camera.screenRay(p.x, p.y);
      if (ray.dir[1] < -1e-3) { const t = -ray.origin[1] / ray.dir[1]; return [ray.origin[0] + ray.dir[0] * t, 0, ray.origin[2] + ray.dir[2] * t]; }
      return game.camera.target.slice();
    }
    const spawnBox = () => { const g = groundPoint(); game.addBox({ size: [1, 1, 1], position: [g[0], 6, g[2]], orientation: axisAngle([1, 1, 0], 0.4), color: nextColor() }); };
    const spawnBall = () => { const g = groundPoint(); game.addSphere({ radius: 0.45, position: [g[0], 6, g[2]], color: nextColor(), restitution: 0.4 }); };
    const shoot = () => {
      const b = game.camera.basis();
      const ball = game.addSphere({ radius: 0.4, mass: 4, position: b.eye.map((v, i) => v + b.fwd[i] * 2), color: '#ffffff' });
      physics.setVelocity(ball.body, b.fwd.map(v => v * 28));
    };
    const togglePause = () => { game.paused = !game.paused; $('pause').textContent = game.paused ? 'Resume (Space)' : 'Pause (Space)'; };

    $('scene').onchange = () => loadScene($('scene').value);
    $('box').onclick = spawnBox;
    $('ball').onclick = spawnBall;
    $('shoot').onclick = shoot;
    $('reset').onclick = () => loadScene($('scene').value);
    $('pause').onclick = togglePause;
    $('contacts').onchange = () => { game.showContacts = $('contacts').checked; };

    game.onUpdate = () => {
      const k = game.input;
      if (k.wasPressed('KeyB')) spawnBox();
      if (k.wasPressed('KeyS')) spawnBall();
      if (k.wasPressed('KeyX')) shoot();
      if (k.wasPressed('KeyR')) loadScene($('scene').value);
      if (k.wasPressed('Space')) togglePause();
      if (k.wasPressed('KeyC')) { game.showContacts = !game.showContacts; $('contacts').checked = game.showContacts; }
      const s = game.stats;
      $('hud').textContent = s.bodies + ' bodies, ' + Math.round(s.contacts) + ' contacts, ' + s.fps.toFixed(0) + ' fps, physics ' + s.stepMs.toFixed(2) + ' ms/step';
    };

    loadScene('pyramid');
    game.start();
    window.game = game;  // for poking at it from the console
  }

  if (typeof module === 'object' && module.exports) module.exports = { scenes };  // for the tests
  if (typeof document !== 'undefined') main().catch(e => showMessage('Something went wrong: ' + e.message));
})();
