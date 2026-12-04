#include "scenes.hpp"

#include <cmath>

namespace demo {

using namespace spe;

namespace {

constexpr Real kPi = 3.14159265358979323846;

// A tiny fixed-seed generator so "random" scenes are the same every time.
struct Lcg {
    unsigned state = 2463534242u;
    Real next() {  // [0, 1)
        state = state * 1664525u + 1013904223u;
        return static_cast<Real>(state >> 8) / static_cast<Real>(1 << 24);
    }
};

Scene bouncingBalls() {
    Scene s;
    s.name = "bouncing_balls";
    s.title = "Bouncing balls";
    s.description = "Seven bouncy balls dropped from different heights. Restitution 0.75: each bounce keeps about 56% of the height.";
    s.seconds = 8;
    s.camera = {{0, 2, 0}, 13, 0.6, 0.3};
    Body ground = makePlane({0, 0, 0}, {0, 1, 0});
    ground.restitution = 0.75;
    s.world.addBody(ground);
    for (int i = 0; i < 7; ++i) {
        Real r = 0.35 + 0.05 * (i % 3);
        Body b = makeSphere(1, r, {-3.0 + i, 2.0 + 0.9 * i, (i % 3 - 1) * 1.2});
        b.restitution = 0.75;
        s.world.addBody(b);
    }
    return s;
}

void buildPyramid(World& w, int layers) {
    w.addBody(makePlane({0, 0, 0}, {0, 1, 0}));
    for (int k = 0; k < layers; ++k) {
        int n = layers - k;
        for (int i = 0; i < n; ++i)
            for (int j = 0; j < n; ++j)
                w.addBody(makeBox(1, {1, 1, 1}, {i - (n - 1) / 2.0, 0.5 + k, j - (n - 1) / 2.0}));
    }
}

Scene pyramid() {
    Scene s;
    s.name = "pyramid";
    s.title = "Box pyramid";
    s.description = "Thirty boxes in four layers (4x4, 3x3, 2x2, 1) standing under gravity. Friction 0.5, nothing tied together.";
    s.seconds = 6;
    s.camera = {{0, 1.8, 0}, 11, 0.7, 0.35};
    buildPyramid(s.world, 4);
    return s;
}

Scene pyramidHit() {
    Scene s;
    s.name = "pyramid_hit";
    s.title = "Pyramid hit by a heavy ball";
    s.description = "The same pyramid, struck by a 30 kg ball at 16 m/s.";
    s.seconds = 6;
    s.camera = {{0, 1.8, 0}, 14, 0.9, 0.35};
    buildPyramid(s.world, 4);
    Body ball = makeSphere(30, 0.8, {-12, 1.6, 0.1});
    ball.velocity = {16, 1, 0};
    s.world.addBody(ball);
    return s;
}

Scene rampFriction() {
    Scene s;
    s.name = "ramp_friction";
    s.title = "Ramp and friction";
    s.description = "Four identical boxes on a 30 degree ramp with friction 0.3, 0.5, 0.65 and 0.8 (tan 30 = 0.577). The first two slide, the others hold.";
    s.seconds = 7;
    s.camera = {{0, -2, 0}, 26, -0.7, 0.3};
    const Real angle = kPi / 6;
    Vec3 n{-std::sin(angle), std::cos(angle), 0}, u{std::cos(angle), std::sin(angle), 0};
    Body ramp = makeStaticBox({30, 1, 8}, {0, 0, 0});
    ramp.orientation = Quat::fromAxisAngle({0, 0, 1}, angle);
    ramp.friction = 1;  // pair friction = sqrt(1 * box friction)
    s.world.addBody(ramp);
    s.world.addBody(makePlane({0, -9, 0}, {0, 1, 0}));
    const Real mu[4] = {0.3, 0.5, 0.65, 0.8};
    for (int i = 0; i < 4; ++i) {
        Body b = makeBox(1, {1, 1, 1}, n * 1.0 + u * 8.0 + Vec3{0, 0, -2.7 + 1.8 * i});
        b.orientation = Quat::fromAxisAngle({0, 0, 1}, angle);
        b.friction = mu[i] * mu[i];
        s.world.addBody(b);
    }
    return s;
}

Scene ballChain() {
    Scene s;
    s.name = "ball_chain";
    s.title = "Ball chain (cradle)";
    s.description = "No gravity, perfectly bouncy balls and walls. One ball hits a row of five; the impulse passes along the row and the far ball leaves.";
    s.seconds = 14;
    s.camera = {{0, 0, 0}, 20, 0.25, 0.3};
    s.world.gravity = {};
    Body wallL = makeStaticBox({1, 3, 3}, {-9, 0, 0}), wallR = makeStaticBox({1, 3, 3}, {9, 0, 0});
    wallL.restitution = wallR.restitution = 1;
    s.world.addBody(wallL);
    s.world.addBody(wallR);
    for (int i = 0; i < 5; ++i) {
        Body b = makeSphere(1, 0.5, {-2.0 + i, 0, 0});
        b.restitution = 1;
        s.world.addBody(b);
    }
    Body striker = makeSphere(1, 0.5, {-6, 0, 0});
    striker.restitution = 1;
    striker.velocity = {6, 0, 0};
    s.world.addBody(striker);
    return s;
}

Scene mixedDrop() {
    Scene s;
    s.name = "mixed_drop";
    s.title = "Mixed drop";
    s.description = "Fourteen boxes and balls of different sizes tumble into a walled pit.";
    s.seconds = 9;
    s.camera = {{0, 1.5, 0}, 13, 0.8, 0.55};
    s.world.addBody(makePlane({0, 0, 0}, {0, 1, 0}));
    s.world.addBody(makeStaticBox({0.4, 4, 7.2}, {-3.8, 2, 0}));
    s.world.addBody(makeStaticBox({0.4, 4, 7.2}, {3.8, 2, 0}));
    s.world.addBody(makeStaticBox({7.2, 4, 0.4}, {0, 2, -3.8}));
    s.world.addBody(makeStaticBox({7.2, 4, 0.4}, {0, 2, 3.8}));
    Lcg rng;
    for (int i = 0; i < 14; ++i) {
        Vec3 p{(rng.next() - 0.5) * 4.5, 1.5 + i * 0.9, (rng.next() - 0.5) * 4.5};
        Body b;
        if (i % 2 == 0) {
            b = makeBox(1, {0.6 + rng.next() * 0.8, 0.6 + rng.next() * 0.8, 0.6 + rng.next() * 0.8}, p);
        } else {
            b = makeSphere(1, 0.3 + rng.next() * 0.35, p);
        }
        b.orientation = Quat::fromAxisAngle({rng.next() - 0.5, rng.next() - 0.5, rng.next() - 0.5}, rng.next() * kPi);
        b.restitution = 0.2;
        s.world.addBody(b);
    }
    return s;
}

}  // namespace

std::vector<Scene> allScenes() {
    std::vector<Scene> v;
    v.push_back(bouncingBalls());
    v.push_back(pyramid());
    v.push_back(pyramidHit());
    v.push_back(rampFriction());
    v.push_back(ballChain());
    v.push_back(mixedDrop());
    return v;
}

}  // namespace demo
