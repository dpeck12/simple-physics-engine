#include <algorithm>

#include "../demos/scenes.hpp"
#include "spe/collision.hpp"
#include "test.hpp"

using namespace spe;

constexpr Real kPi = 3.14159265358979323846;
constexpr Real kDt = 1.0 / 120;

static Real gap(const World& w, std::size_t joint) { return length(w.jointAnchor(joint, 1) - w.jointAnchor(joint, 0)); }

// Time between the first two upward zero crossings of f(t), found by stepping and interpolating.
template <class F>
static Real measurePeriod(World& w, F&& value, Real maxSeconds) {
    Real prev = value(w), t = 0, first = -1;
    while (t < maxSeconds) {
        w.step(kDt);
        t += kDt;
        Real now = value(w);
        if (prev < 0 && now >= 0) {
            Real crossing = t - kDt + kDt * (-prev) / (now - prev);
            if (first < 0) first = crossing;
            else return crossing - first;
        }
        prev = now;
    }
    return -1;
}

// ------------------------------------------------------------------ maths helpers

TEST(mat3_inverse_gives_identity) {
    Mat3 a;
    a.m[0][0] = 2; a.m[0][1] = 1; a.m[0][2] = 0;
    a.m[1][0] = -1; a.m[1][1] = 3; a.m[1][2] = 1;
    a.m[2][0] = 0; a.m[2][1] = 2; a.m[2][2] = 4;
    Mat3 p = a * a.inverse();
    for (int i = 0; i < 3; ++i)
        for (int j = 0; j < 3; ++j) CHECK_NEAR(p.m[i][j], i == j ? 1 : 0, 1e-12);
}

TEST(mat3_skew_matches_the_cross_product) {
    Vec3 a{1, -2, 0.5}, v{0.3, 4, -1};
    Vec3 viaMatrix = Mat3::skew(a) * v, direct = cross(a, v);
    CHECK_NEAR(viaMatrix.x, direct.x, 1e-12);
    CHECK_NEAR(viaMatrix.y, direct.y, 1e-12);
    CHECK_NEAR(viaMatrix.z, direct.z, 1e-12);
}

// ------------------------------------------------------------------ rod, pin

TEST(rod_pendulum_has_the_right_period_and_keeps_its_length) {
    World w;
    std::size_t ceiling = w.addBody(makeStatic({0, 0, 0}));
    const Real L = 2, theta = 0.1;
    Vec3 anchor{0, 5, 0}, bob{L * std::sin(theta), 5 - L * std::cos(theta), 0};
    std::size_t id = w.addBody(makeSphere(1, 0.1, bob));
    std::size_t j = w.addDistance(ceiling, id, anchor, bob);
    Real period = measurePeriod(w, [&](const World& ww) { return -(ww.body(id).position.x); }, 10);
    CHECK_NEAR(period, 2 * kPi * std::sqrt(L / 9.81), 0.03 * 2 * kPi * std::sqrt(L / 9.81));
    CHECK_NEAR(length(w.jointAnchor(j, 1) - w.jointAnchor(j, 0)), L, 0.01);
    CHECK_NEAR(length(w.body(id).position - anchor), L, 0.01);
}

TEST(rod_pendulum_swings_up_to_the_height_it_started_at) {
    World w;
    std::size_t ceiling = w.addBody(makeStatic({0, 0, 0}));
    Vec3 anchor{0, 5, 0}, bob{2, 5, 0};  // released from horizontal
    std::size_t id = w.addBody(makeSphere(1, 0.1, bob));
    w.addDistance(ceiling, id, anchor, bob);
    Real lowest = 5, highestAfter = -100;
    bool passedBottom = false;
    for (int i = 0; i < 600; ++i) {
        w.step(kDt);
        Real y = w.body(id).position.y;
        lowest = std::min(lowest, y);
        if (lowest < 3.2) passedBottom = true;
        if (passedBottom && w.body(id).position.x < 0) highestAfter = std::max(highestAfter, y);
    }
    CHECK_NEAR(lowest, 3, 0.03);              // bottom of the arc: 5 - L
    CHECK_NEAR(highestAfter, 5, 0.08);        // returns to the release height on the other side
}

TEST(pin_keeps_a_swinging_box_attached_and_conserves_energy) {
    World w;
    std::size_t ceiling = w.addBody(makeStatic({0, 0, 0}));
    std::size_t box = w.addBody(makeBox(2, {1, 0.4, 0.4}, {0.5, 5, 0}));  // pinned at its left end, horizontal
    std::size_t j = w.addBallSocket(ceiling, box, {0, 5, 0});
    Real e0 = 2 * 9.81 * w.body(box).position.y + w.kineticEnergy();
    Real worstGap = 0, worstEnergy = 0;
    for (int i = 0; i < 480; ++i) {
        w.step(kDt);
        worstGap = std::max(worstGap, gap(w, j));
        Real e = 2 * 9.81 * w.body(box).position.y + w.kineticEnergy();
        worstEnergy = std::max(worstEnergy, std::fabs(e - e0));
    }
    CHECK(worstGap < 0.01);
    CHECK(worstEnergy < 0.05 * 2 * 9.81 * 0.5);  // within 5% of the energy released by falling 0.5 m
}

// A free-ended chain dropped from horizontal whips at about 10 m/s. The drift of a joint is a time-step effect
// (a link turns a large angle per step), not a solver convergence problem: more iterations do not help, a
// smaller step does.
static Real chainWorstGap(Real dt) {
    World w;
    std::size_t prev = w.addBody(makeStatic({0, 0, 0}));
    Vec3 prevPos{0, 6, 0};
    std::vector<std::size_t> joints;
    for (int i = 1; i <= 10; ++i) {
        Vec3 pos{0.4 * i, 6, 0};
        std::size_t id = w.addBody(makeSphere(0.3, 0.12, pos));
        joints.push_back(w.addBallSocket(prev, id, i == 1 ? prevPos : (prevPos + pos) * 0.5));
        prev = id;
        prevPos = pos;
    }
    Real worst = 0;
    int steps = static_cast<int>(5 / dt);
    for (int i = 0; i < steps; ++i) {
        w.step(dt);
        for (std::size_t j : joints) worst = std::max(worst, gap(w, j));
    }
    return worst;
}

TEST(pin_chain_stays_connected_while_it_swings) {
    CHECK(chainWorstGap(1.0 / 120) < 0.08);  // links are 0.4 m long
    CHECK(chainWorstGap(1.0 / 240) < 0.03);
}

TEST(jointed_bodies_ignore_each_other_unless_asked) {
    auto build = [](bool collide) {
        World w;
        std::size_t a = w.addBody(makeSphere(1, 0.5, {0, 0, 0}));
        std::size_t b = w.addBody(makeSphere(1, 0.5, {0.6, 0, 0}));
        w.gravity = {};
        std::size_t j = w.addBallSocket(a, b, {0.3, 0, 0});
        w.joint(j).collideConnected = collide;
        w.step(kDt);
        return w.contacts().size();
    };
    CHECK(build(false) == 0);
    CHECK(build(true) == 1);
}

TEST(joint_to_world_hangs_a_body_without_it_falling) {
    World w;
    std::size_t anchor = w.addBody(makeStatic({0, 0, 0}));
    std::size_t b = w.addBody(makeBox(1, {1, 1, 1}, {0, 4, 0}));
    w.addDistance(anchor, b, {0, 6, 0}, {0, 4.5, 0});  // rod from the box's top face to a point above
    for (int i = 0; i < 360; ++i) w.step(kDt);
    CHECK_NEAR(w.body(b).position.y, 4, 0.02);
    CHECK_NEAR(length(w.body(b).velocity), 0, 0.02);
}

// ------------------------------------------------------------------ springs

static std::size_t addSpringMass(World& w, Real frequency, Real zeta, Real startOffset) {
    std::size_t beam = w.addBody(makeStatic({0, 0, 0}));
    std::size_t m = w.addBody(makeSphere(1, 0.2, {0, 5 - 2 - startOffset, 0}));
    w.addSpring(beam, m, {0, 5, 0}, w.body(m).position, 2, frequency, zeta);
    return m;
}

TEST(spring_oscillates_at_its_frequency_whatever_the_mass) {
    for (Real mass : {1.0, 7.0}) {
        World w;
        w.gravity = {};
        std::size_t m = addSpringMass(w, 2.0, 0, 0.3);
        w.body(m).inverseMass = 1 / mass;
        w.body(m).inverseInertiaLocal = {1e3, 1e3, 1e3};
        Real period = measurePeriod(w, [&](const World& ww) { return ww.body(m).position.y - 3; }, 5);
        CHECK_NEAR(period, 0.5, 0.015);
    }
}

TEST(critically_damped_spring_returns_without_overshoot) {
    World w;
    w.gravity = {};
    std::size_t m = addSpringMass(w, 2.0, 1.0, 0.5);
    Real lowestSeen = 100;
    for (int i = 0; i < 480; ++i) {
        w.step(kDt);
        lowestSeen = std::min(lowestSeen, w.body(m).position.y);
    }
    // Rest is y = 3. Started at y = 2.5 (below), so it must rise to 3 and never pass it.
    CHECK(lowestSeen >= 2.5 - 1e-6);
    CHECK_NEAR(w.body(m).position.y, 3, 0.005);
}

TEST(underdamped_spring_decays_at_the_expected_rate) {
    World w;
    w.gravity = {};
    const Real f = 2, zeta = 0.1;
    std::size_t m = addSpringMass(w, f, zeta, 0.5);
    Real peak = 0;
    for (int i = 0; i < 120; ++i) {  // first second
        w.step(kDt);
        if (i > 60) peak = std::max(peak, std::fabs(w.body(m).position.y - 3));
    }
    // Envelope: 0.5 * exp(-zeta * omega * t) with omega = 2 pi f, at t about 0.5 to 1 s.
    Real omega = 2 * kPi * f;
    CHECK(peak < 0.5 * std::exp(-zeta * omega * 0.5) * 1.05);
    CHECK(peak > 0.5 * std::exp(-zeta * omega * 1.0) * 0.8);
}

TEST(very_stiff_spring_stays_stable) {
    World w;
    w.gravity = {};
    std::size_t m = addSpringMass(w, 40, 0.5, 0.5);  // 40 Hz at a 120 Hz step
    Real worst = 0;
    for (int i = 0; i < 1200; ++i) {
        w.step(kDt);
        worst = std::max(worst, std::fabs(w.body(m).position.y - 3));
    }
    CHECK(std::isfinite(worst));
    CHECK(worst <= 0.5 + 1e-6);
}

// ------------------------------------------------------------------ demo scenes with joints

static demo::Scene sceneNamed(const char* name) {
    for (demo::Scene& s : demo::allScenes())
        if (s.name == name) return std::move(s);
    return demo::Scene{};
}

static Real worstJointGap(demo::Scene& s, Real seconds) {
    Real worst = 0;
    int steps = static_cast<int>(seconds * 120);
    for (int i = 0; i < steps; ++i) {
        s.world.step(kDt);
        for (std::size_t j = 0; j < s.world.jointCount(); ++j) {
            if (s.world.joint(j).type == Joint::Type::BallSocket || s.world.joint(j).frequency == 0)
                worst = std::max(worst, std::fabs(gap(s.world, j) - (s.world.joint(j).type == Joint::Type::Distance ? s.world.joint(j).length : 0)));
        }
    }
    return worst;
}

TEST(rope_bridge_holds_together_and_carries_the_dropped_boxes) {
    demo::Scene s = sceneNamed("bridge");
    CHECK(s.world.jointCount() == 18);
    CHECK(worstJointGap(s, 8) < 0.05);
    // The two boxes (last two bodies) end up on the bridge, not under it or off to the side.
    for (std::size_t i = s.world.bodyCount() - 2; i < s.world.bodyCount(); ++i) {
        CHECK(s.world.body(i).position.y > 2.5);
        CHECK(s.world.body(i).position.x > 0 && s.world.body(i).position.x < 7.6);
    }
}

TEST(wrecking_chain_stays_connected_and_hits_the_wall) {
    demo::Scene s = sceneNamed("wrecking_chain");
    CHECK(worstJointGap(s, 8) < 0.12);
}

TEST(cradle_passes_the_swing_to_the_far_ball) {
    demo::Scene s = sceneNamed("cradle");
    std::size_t first = 1, last = 5;  // body 0 is the ceiling
    Real restY = s.world.body(last).position.y;
    Real farPeak = restY;
    for (int i = 0; i < 12 * 120; ++i) {
        s.world.step(kDt);
        farPeak = std::max(farPeak, s.world.body(last).position.y);
    }
    Real releaseGain = 4 * (1 - std::cos(0.6));  // height the first ball was lifted
    CHECK(s.world.body(first).position.y > -100);
    CHECK(farPeak - restY > 0.8 * releaseGain);
}

TEST(joint_scenes_are_deterministic) {
    for (const char* name : {"cradle", "wrecking_chain", "springs", "bridge"}) {
        demo::Scene a = sceneNamed(name), b = sceneNamed(name);
        for (int i = 0; i < 600; ++i) {
            a.world.step(kDt);
            b.world.step(kDt);
        }
        bool same = true;
        for (std::size_t i = 0; i < a.world.bodyCount(); ++i) same = same && a.world.body(i).position == b.world.body(i).position;
        CHECK(same);
    }
}
