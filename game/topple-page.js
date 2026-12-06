// Page wiring for Topple (game/topple.html). The game itself is in topple.js.
(function () {
  'use strict';
  const $ = id => document.getElementById(id);
  const KEY = 'topple-best-stars';

  function showMessage(text) {
    const main = document.querySelector('main');
    main.replaceChildren();
    const box = document.createElement('div');
    box.id = 'msg';
    box.textContent = text;
    main.appendChild(box);
  }
  function loadBest() { try { return JSON.parse(localStorage.getItem(KEY)) || {}; } catch (e) { return {}; } }
  function saveBest(best) { try { localStorage.setItem(KEY, JSON.stringify(best)); } catch (e) { /* private window: skip */ } }

  async function main() {
    if (typeof createSpeModule !== 'function') {
      showMessage('The physics engine has not been built for the browser yet. Run scripts/build-wasm-wsl.sh, then reload this page.');
      return;
    }
    const physics = new SPE.PhysicsWorld(await createSpeModule());
    const game = new SPE.Game({ canvas: $('view'), physics, hz: 120 });
    game.defaultControls = false;
    game.showContacts = false;
    const topple = new TOPPLE.Topple(game);
    const best = loadBest();
    let shownStatus = 'playing', shownShots = -1, shownLevel = -1;

    function starText(n) { return '★'.repeat(n) + '☆'.repeat(3 - n); }
    function refreshHud() {
      if (shownLevel !== topple.levelIndex) {
        shownLevel = topple.levelIndex;
        const b = best[topple.levelIndex] || 0;
        $('level').textContent = 'Level ' + (topple.levelIndex + 1) + ' of ' + TOPPLE.levels.length + ': ' + topple.level.name + (b ? '  ' + starText(b) : '');
        shownShots = -1;
      }
      if (shownShots !== topple.shotsLeft) {
        shownShots = topple.shotsLeft;
        const wrap = $('shots');
        wrap.replaceChildren();
        for (let i = 0; i < topple.level.shots; i++) {
          const d = document.createElement('span');
          d.className = 'ball' + (i >= topple.shotsLeft ? ' used' : '');
          wrap.appendChild(d);
        }
      }
      const need = Math.ceil((topple.level.winFraction || 0.8) * topple.total - 1e-9);
      $('knocked').textContent = topple.knocked + ' of ' + topple.total + ' down (need ' + need + ')';
    }
    function refreshOverlay() {
      if (topple.status === shownStatus) return;
      shownStatus = topple.status;
      const o = $('overlay');
      if (shownStatus === 'playing') { o.classList.remove('show'); return; }
      const won = shownStatus === 'won';
      $('result').textContent = won ? 'Level cleared' : 'Out of shots';
      $('stars').textContent = won ? starText(topple.stars) : '';
      $('detail').textContent = topple.knocked + ' of ' + topple.total + ' blocks down';
      $('next').style.display = won ? '' : 'none';
      if (won) {
        const old = best[topple.levelIndex] || 0;
        if (topple.stars > old) { best[topple.levelIndex] = topple.stars; saveBest(best); shownLevel = -1; }
      }
      o.classList.add('show');
    }
    const restart = () => { topple.restart(); shownStatus = 'playing'; $('overlay').classList.remove('show'); };
    const next = () => { topple.next(); shownStatus = 'playing'; $('overlay').classList.remove('show'); };
    $('restart').onclick = restart;
    $('retry').onclick = restart;
    $('next').onclick = next;

    // Input first (so a tap this frame fires this frame), then the game's frame, then our rules.
    const gameUpdate = game.update.bind(game);
    game.update = function (dt) {
      TOPPLE.handleInput(game, topple);
      const steps = gameUpdate(dt);
      topple.update(dt);
      return steps;
    };
    game.onUpdate = () => {
      const k = game.input;
      if (k.wasPressed('KeyR')) restart();
      if (k.wasPressed('KeyN') && topple.status === 'won') next();
      refreshHud();
      refreshOverlay();
    };

    game.start();
    window.game = game;  // for poking at it from the console
    window.topple = topple;
  }

  if (typeof document !== 'undefined') main().catch(e => showMessage('Something went wrong: ' + e.message));
})();
