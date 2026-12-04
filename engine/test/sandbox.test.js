'use strict';
const test = require('node:test');
const assert = require('node:assert/strict');
const SPE = require('../engine.js');
const { MockPhysics } = require('./mock-physics.js');
const { scenes } = require('../../game/sandbox.js');

// The sandbox scenes only use the public Game and PhysicsWorld API, so they can be built against the mock.
for (const [name, scene] of Object.entries(scenes)) {
  test(`sandbox scene "${name}" builds and runs a few seconds of frames`, () => {
    const physics = new MockPhysics();
    const game = new SPE.Game({ physics, hz: 120 });
    game.load(scene.build);
    assert.ok(game.entities.length > 1, 'has entities');
    assert.ok(game.entities.some(e => e.kind === 'plane'), 'has a ground plane');
    assert.ok(scene.camera.target.length === 3 && scene.camera.distance > 0);
    for (let i = 0; i < 180; i++) game.update(1 / 60);
    assert.ok(physics.stepCount >= 350 && physics.stepCount <= 370, `steps ${physics.stepCount}`);
    for (const e of game.entities) assert.ok(e.curr.every(Number.isFinite));
  });
}

test('sandbox scenes with joints register the joints (bridge: 18 pins, cradle: 5 rods, springs: 3)', () => {
  const counts = { bridge: 18, cradle: 5, springs: 3, pyramid: 0 };
  for (const [name, expected] of Object.entries(counts)) {
    const physics = new MockPhysics();
    const game = new SPE.Game({ physics });
    game.load(scenes[name].build);
    assert.equal(physics.jointCount(), expected, name);
  }
});
