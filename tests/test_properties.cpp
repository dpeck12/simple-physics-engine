// Properties that must hold for any scene: replays are bit-identical, momentum is conserved,
// nothing leaves the world, nothing sinks into the floor, energy does not appear from nowhere.
#include <algorithm>
#include <cmath>
#include <cstring>

#include "../demos/scenes.hpp"
#include "spe/collision.hpp"
#include "test.hpp"

using namespace spe;

constexpr Real kDt = 1.0 / 120;
constexpr Real kPi = 3.14159265358979323846;

namespace {

struct Rng {
    unsigned state;
    explicit Rng(unsigned seed) : state(seed) {}
    Real next() {  // [0, 1)
        state = state * 1664525u + 1013904223u;
        return static_cast<Real>(state >> 8) / static_cast<Real>(1 << 24);
    }
    Real range(Real lo, Real hi) { return lo + (hi - lo) * next(); }
};

demo::Scene sceneNamed(const char* name) {
    for (demo::Scene& s : demo::allScenes())
        if (s.name == name) return std::move(s);
    return demo::Scene{};
}

bool sameBits(const World& a, const World& b) {
    if (a.bodyCount() != b.bodyCount()) return false;
    for (std::size_t i = 0; i < a.bodyCount(); ++i) {
        const Body& x = a.body(i);
        const Body& y = b.body(i);
        if (std::memcmp(&x.position, &y.position, sizeof(Vec3)) != 0) return false;
        if (std::memcmp(&x.orientation, &y.orientation, sizeof(Quat)) != 0) return false;
        if (std::memcmp(&x.velocity, &y.velocity, sizeof(Vec3)) != 0) return false;
        if (std::memcmp(&x.angularVelocity, &y.angularVelocity, sizeof(Vec3)) != 0) return false;
    }
    return true;
}

bool finite(const Vec3& v) { return std::isfinite(v.x) && std::isfinite(v.y) && std::isfinite(v.z); }

Vec3 totalMomentum(const World& w) {
    Vec3 p;
    for (std::size_t i = 0; i < w.bodyCount(); ++i)
        if (!w.body(i).isStatic()) p += w.body(i).velocity / w.body(i).inverseMass;
    return p;
}

// About the origin. Only valid for bodies with the same inertia about every axis (spheres).
Vec3 totalAngularMomentum(const World& w) {
    Vec3 l;
    for (std::size_t i = 0; i < w.bodyCount(); ++i) {
        const Body& b = w.body(i);
        if (b.isStatic()) continue;
        Real mass = 1 / b.inverseMass, inertia = 1 / b.inverseInertiaLocal.x;
        l += cross(b.position, b.velocity * mass) + b.angularVelocity * inertia;
    }
    return l;
}

// n non-overlapping spheres in a cube, with random velocities, in zero gravity.
World sphereCloud(int n, Real restitution, Real friction, unsigned seed) {
    World w;
    w.gravity = {};
    Rng rng(seed);
    std::vector<std::pair<Vec3, Real>> placed;
    while (static_cast<int>(placed.size()) < n) {
        Vec3 p{rng.range(-2.5, 2.5), rng.range(-2.5, 2.5), rng.range(-2.5, 2.5)};
        Real r = rng.range(0.3, 0.5);
        bool ok = true;
        for (const auto& q : placed) ok = ok && length(q.first - p) > q.second + r + 0.05;
        if (ok) placed.push_back({p, r});
    }
    for (const auto& [p, r] : placed) {
        Body b = makeSphere(r * r * r * 8, r, p);
        b.velocity = {rng.range(-2, 2), rng.range(-2, 2), rng.range(-2, 2)};
        b.angularVelocity = {rng.range(-3, 3), rng.range(-3, 3), rng.range(-3, 3)};
        b.restitution = restitution;
        b.friction = friction;
        w.addBody(b);
    }
    return w;
}

// A walled pit with n random boxes and spheres dropped in, random orientations.
World randomPile(int n, unsigned seed) {
    World w;
    w.addBody(makePlane({0, 0, 0}, {0, 1, 0}));
    w.addBody(makeStaticBox({1, 100, 12}, {-5.5, 50, 0}));
    w.addBody(makeStaticBox({1, 100, 12}, {5.5, 50, 0}));
    w.addBody(makeStaticBox({12, 100, 1}, {0, 50, -5.5}));
    w.addBody(makeStaticBox({12, 100, 1}, {0, 50, 5.5}));
    Rng rng(seed);
    for (int i = 0; i < n; ++i) {
        Vec3 p{rng.range(-4, 4), 1 + i * 0.6, rng.range(-4, 4)};
        Body b = i % 2 ? makeSphere(1, rng.range(0.3, 0.5), p)
                       : makeBox(1, {rng.range(0.5, 1), rng.range(0.5, 1), rng.range(0.5, 1)}, p);
        b.orientation = Quat::fromAxisAngle({rng.range(-1, 1), rng.range(-1, 1), rng.range(-1, 1)}, rng.range(0, kPi));
        w.addBody(b);
    }
    return w;
}

}  // namespace

// ------------------------------------------------------------------ replay

TEST(ten_thousand_step_replay_is_bit_identical_for_every_scene_with_contacts_and_joints) {
    for (const char* name : {"mixed_drop", "pyramid_hit", "bridge", "cradle", "wrecking_chain"}) {
        demo::Scene a = sceneNamed(name), b = sceneNamed(name);
        for (int i = 0; i < 10000; ++i) {
            a.world.step(kDt);
            b.world.step(kDt);
        }
        bool same = sameBits(a.world, b.world);
        if (!same) std::printf("    scene %s differs after 10000 steps\n", name);
        CHECK(same);
    }
}

TEST(a_copied_world_continues_exactly_like_the_original) {
    demo::Scene s = sceneNamed("pyramid_hit");
    for (int i = 0; i < 600; ++i) s.world.step(kDt);
    World copy = s.world;  // includes warm-start state and joint impulses
    for (int i = 0; i < 1000; ++i) {
        s.world.step(kDt);
        copy.step(kDt);
    }
    CHECK(sameBits(s.world, copy));
}

TEST(stepping_does_not_depend_on_what_happened_before_in_other_worlds) {
    // Two worlds interleaved must equal two worlds stepped one after the other (no hidden global state).
    World a1 = randomPile(40, 7), b1 = randomPile(40, 9);
    World a2 = a1, b2 = b1;
    for (int i = 0; i < 600; ++i) {
        a1.step(kDt);
        b1.step(kDt);
    }
    for (int i = 0; i < 600; ++i) a2.step(kDt);
    for (int i = 0; i < 600; ++i) b2.step(kDt);
    CHECK(sameBits(a1, a2));
    CHECK(sameBits(b1, b2));
}

// ------------------------------------------------------------------ conservation

TEST(momentum_and_angular_momentum_are_conserved_through_many_collisions) {
    World w = sphereCloud(80, 0.5, 0.5, 42);
    Vec3 p0 = totalMomentum(w), l0 = totalAngularMomentum(w);
    std::size_t manifolds = 0;
    for (int i = 0; i < 600; ++i) {
        w.step(kDt);
        manifolds += w.contacts().size();
    }
    CHECK(manifolds > 100);  // the cloud really did collide
    CHECK(length(totalMomentum(w) - p0) < 1e-9);
    CHECK(length(totalAngularMomentum(w) - l0) < 1e-8);
}

TEST(inelastic_collisions_only_lose_energy) {
    World w = sphereCloud(80, 0.5, 0.5, 5);
    Real e0 = w.kineticEnergy(), worstRise = 0, prev = e0;
    std::size_t manifolds = 0;
    for (int i = 0; i < 600; ++i) {
        w.step(kDt);
        manifolds += w.contacts().size();
        Real e = w.kineticEnergy();
        worstRise = std::max(worstRise, e - prev);
        prev = e;
    }
    CHECK(manifolds > 100);
    CHECK(prev < 0.8 * e0);  // clearly lost energy, not just equal
    CHECK(worstRise < 0.02 * e0);  // the positional push-out can add a little in one step, never much
}

TEST(elastic_frictionless_collisions_keep_the_energy) {
    World w = sphereCloud(80, 1.0, 0, 11);
    Real e0 = w.kineticEnergy();
    std::size_t manifolds = 0;
    for (int i = 0; i < 600; ++i) {
        w.step(kDt);
        manifolds += w.contacts().size();
    }
    CHECK(manifolds > 100);
    CHECK_NEAR(w.kineticEnergy(), e0, 0.05 * e0);
}

// ------------------------------------------------------------------ containment

TEST(nothing_leaves_the_pit_and_nothing_goes_non_finite_over_ten_thousand_steps) {
    demo::Scene s = sceneNamed("mixed_drop");
    bool contained = true;
    for (int i = 0; i < 10000; ++i) {
        s.world.step(kDt);
        if (i % 50 != 0) continue;
        for (std::size_t k = 0; k < s.world.bodyCount(); ++k) {
            const Body& b = s.world.body(k);
            if (b.isStatic()) continue;
            contained = contained && finite(b.position) && finite(b.velocity) && std::fabs(b.position.x) < 4 &&
                        std::fabs(b.position.z) < 4 && b.position.y > 0.1 && b.position.y < 20;
        }
    }
    CHECK(contained);
}

TEST(a_random_pile_settles_above_the_floor_without_sinking_in) {
    World w = randomPile(150, 2024);
    for (int i = 0; i < 12 * 120; ++i) w.step(kDt);
    Real lowest = 1e9, fastest = 0, deepest = 0;
    bool ok = true;
    for (std::size_t k = 0; k < w.bodyCount(); ++k) {
        const Body& b = w.body(k);
        if (b.isStatic()) continue;
        ok = ok && finite(b.position) && finite(b.velocity);
        lowest = std::min(lowest, b.position.y);
        fastest = std::max(fastest, length(b.velocity));
    }
    for (const Manifold& m : w.contacts())
        for (int i = 0; i < m.count; ++i) deepest = std::max(deepest, m.contacts[i].depth);
    CHECK(ok);
    CHECK(lowest > 0.2);      // smallest body half-size is 0.25 (box) or 0.3 (sphere), allow for slop
    CHECK(deepest < 0.05);    // the worst overlap anywhere in the pile
    CHECK(fastest < 1.0);     // it has come to rest
}

TEST(a_pile_in_a_tall_stack_does_not_explode) {
    // 100 boxes dropped one above another onto the same spot is a hard case for any solver.
    World w;
    w.addBody(makePlane({0, 0, 0}, {0, 1, 0}));
    for (int i = 0; i < 100; ++i) w.addBody(makeBox(1, {1, 1, 1}, {0.01 * (i % 5), 0.5 + i * 1.05, 0.01 * (i % 3)}));
    for (int i = 0; i < 8 * 120; ++i) w.step(kDt);
    bool ok = true;
    for (std::size_t k = 1; k < w.bodyCount(); ++k)
        ok = ok && finite(w.body(k).position) && length(w.body(k).position) < 500 && w.body(k).position.y > 0.2;
    CHECK(ok);
}
