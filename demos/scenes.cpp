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
    s.title = "Ball chain (no joints)";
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

Scene cradle() {
    Scene s;
    s.name = "cradle";
    s.title = "Newton's cradle";
    s.description = "Five bouncy balls on 4 m rods (distance joints). One is pulled back and released; the impulse passes through the row and the far ball swings out.";
    s.seconds = 12;
    s.camera = {{0, 3, 0}, 15, 0.35, 0.2};
    std::size_t ceiling = s.world.addBody(makeStatic({0, 0, 0}));
    const Real length = 4;
    for (int i = 0; i < 5; ++i) {
        Real angle = i == 0 ? -0.6 : 0;
        Vec3 anchor{i - 2.0, 6, 0};
        Vec3 pos = anchor + Vec3{length * std::sin(angle), -length * std::cos(angle), 0};
        Body b = makeSphere(1, 0.5, pos);
        b.restitution = 1;
        b.friction = 0;
        std::size_t id = s.world.addBody(b);
        s.world.addDistance(ceiling, id, anchor, pos);
    }
    return s;
}

Scene wreckingChain() {
    Scene s;
    s.name = "wrecking_chain";
    s.title = "Chain and wrecking ball";
    s.description = "A chain of ten links on pin joints with a 10 kg ball on the end, released from horizontal into a wall of boxes.";
    s.seconds = 8;
    s.camera = {{-1, 3, 0}, 16, 0.5, 0.25};
    s.world.addBody(makePlane({0, 0, 0}, {0, 1, 0}));
    std::size_t pivot = s.world.addBody(makeStatic({0, 6, 0}));
    std::size_t prev = pivot;
    Vec3 prevPos{0, 6, 0};
    for (int i = 1; i <= 10; ++i) {
        Vec3 pos{0.4 * i, 6, 0};
        Body link = makeSphere(0.3, 0.12, pos);
        link.angularDamping = 0.5;
        std::size_t id = s.world.addBody(link);
        s.world.addBallSocket(prev, id, (prevPos + pos) * 0.5 - (i == 1 ? Vec3{0.2, 0, 0} : Vec3{}));
        prev = id;
        prevPos = pos;
    }
    Body ball = makeSphere(10, 0.6, {4.6, 6, 0});
    ball.angularDamping = 0.5;
    std::size_t ballId = s.world.addBody(ball);
    s.world.addBallSocket(prev, ballId, {4.2, 6, 0});
    for (int col = 0; col < 2; ++col)
        for (int row = 0; row < 4; ++row)
            s.world.addBody(makeBox(1, {1, 1, 1}, {-1.8 - col * 1.0, 0.5 + row, 0}));
    return s;
}

Scene springs() {
    Scene s;
    s.name = "springs";
    s.title = "Springs";
    s.description = "Three identical boxes on springs of the same stiffness (1 Hz), released 1 m below rest with damping ratios 0, 0.1 and 0.5.";
    s.seconds = 8;
    s.camera = {{0, 4, 0}, 13, 0.3, 0.15};
    std::size_t beam = s.world.addBody(makeStatic({0, 0, 0}));
    const Real zeta[3] = {0, 0.1, 0.5};
    for (int i = 0; i < 3; ++i) {
        Vec3 anchor{-3.0 + 3.0 * i, 8, 0};
        Vec3 pos{anchor.x, 4.5, 0};
        Body b = makeBox(1, {1, 1, 1}, pos);
        std::size_t id = s.world.addBody(b);
        s.world.addSpring(beam, id, anchor, pos + Vec3{0, 0.5, 0}, 2, 1.0, zeta[i]);
    }
    s.world.addBody(makePlane({0, 0, 0}, {0, 1, 0}));
    return s;
}

Scene bridge() {
    Scene s;
    s.name = "bridge";
    s.title = "Rope bridge";
    s.description = "Eight planks joined by pairs of pin joints between two posts. Two boxes are dropped onto it.";
    s.seconds = 8;
    s.camera = {{4, 4, 0}, 16, 0.7, 0.3};
    s.world.addBody(makePlane({0, 0, 0}, {0, 1, 0}));
    std::size_t posts = s.world.addBody(makeStatic({0, 0, 0}));
    const int n = 8;
    const Real span = 7.6, sag = 0.6, top = 5;
    // Vertices of the bridge along a shallow arc; each plank spans two neighbouring vertices.
    Vec3 v[n + 1];
    for (int i = 0; i <= n; ++i) v[i] = {span * i / n, top - sag * std::sin(kPi * i / n), 0};
    std::size_t plank[n];
    for (int i = 0; i < n; ++i) {
        Vec3 d = v[i + 1] - v[i];
        Body b = makeBox(1, {1.0, 0.12, 1.2}, (v[i] + v[i + 1]) * 0.5);
        b.orientation = Quat::fromAxisAngle({0, 0, 1}, std::atan2(d.y, d.x));
        b.angularDamping = 0.3;
        b.linearDamping = 0.1;
        plank[i] = s.world.addBody(b);
    }
    for (int i = 0; i <= n; ++i) {
        for (Real z : {-0.5, 0.5}) {
            Vec3 at = v[i] + Vec3{0, 0, z};
            std::size_t a = i == 0 ? posts : plank[i - 1];
            std::size_t b = i == n ? posts : plank[i];
            s.world.addBallSocket(a, b, at);
        }
    }
    Body box1 = makeBox(2, {1, 1, 1}, {2.2, 8, 0.1});
    Body box2 = makeBox(2, {1, 1, 1}, {5.2, 10, -0.1});
    s.world.addBody(box1);
    s.world.addBody(box2);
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
    v.push_back(cradle());
    v.push_back(wreckingChain());
    v.push_back(springs());
    v.push_back(bridge());
    return v;
}

}  // namespace demo
