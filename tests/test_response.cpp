#include <algorithm>

#include "spe/collision.hpp"
#include "test.hpp"

using namespace spe;

constexpr Real kPi = 3.14159265358979323846;
constexpr Real kDt = 1.0 / 120;

static void run(World& w, Real seconds) {
    int n = static_cast<int>(seconds / kDt + 0.5);
    for (int i = 0; i < n; ++i) w.step(kDt);
}

TEST(ball_dropped_on_ground_comes_to_rest_on_the_surface) {
    World w;
    w.addBody(makePlane({0, 0, 0}, {0, 1, 0}));
    std::size_t ball = w.addBody(makeSphere(1, 0.5, {0, 3, 0}));
    run(w, 4);
    CHECK_NEAR(w.body(ball).position.y, 0.5, 0.01);
    CHECK_NEAR(length(w.body(ball).velocity), 0, 0.05);
}

TEST(ball_bounces_to_the_expected_height) {
    World w;
    Body ground = makePlane({0, 0, 0}, {0, 1, 0});
    ground.restitution = 0.8;
    w.addBody(ground);
    Body ball = makeSphere(1, 0.5, {0, 3, 0});
    ball.restitution = 0.8;
    std::size_t id = w.addBody(ball);

    // Fall from a drop of 2.5 m: arrives at sqrt(2 g h) and leaves at 0.8 of that,
    // rising e^2 * h = 1.6 m above the contact height, so the centre peaks at 0.5 + 1.6.
    bool bounced = false;
    Real peak = 0;
    for (int i = 0; i < 600; ++i) {
        Real vBefore = w.body(id).velocity.y;
        w.step(kDt);
        if (!bounced && vBefore < -1 && w.body(id).velocity.y > 0) bounced = true;
        if (bounced) {
            peak = std::max(peak, w.body(id).position.y);
            if (w.body(id).velocity.y < 0 && peak > 1) break;
        }
    }
    CHECK(bounced);
    CHECK_NEAR(peak, 0.5 + 0.64 * 2.5, 0.12);
}

TEST(equal_spheres_colliding_elastically_swap_velocities) {
    World w;
    w.gravity = {};
    Body a = makeSphere(1, 0.5, {-1, 0, 0}), b = makeSphere(1, 0.5, {1, 0, 0});
    a.restitution = b.restitution = 1;
    a.velocity = {4, 0, 0};
    std::size_t ia = w.addBody(a), ib = w.addBody(b);
    run(w, 1);
    CHECK_NEAR(w.body(ia).velocity.x, 0, 1e-6);
    CHECK_NEAR(w.body(ib).velocity.x, 4, 1e-6);
    CHECK_NEAR(w.body(ia).velocity.x + w.body(ib).velocity.x, 4, 1e-9);  // momentum conserved
}

TEST(inelastic_collision_conserves_momentum_and_loses_energy) {
    World w;
    w.gravity = {};
    Body a = makeSphere(2, 0.5, {-1, 0, 0}), b = makeSphere(1, 0.5, {1, 0, 0});
    a.restitution = b.restitution = 0.5;
    a.velocity = {3, 0, 0};
    std::size_t ia = w.addBody(a), ib = w.addBody(b);
    Real momentumBefore = 2 * 3;
    Real energyBefore = w.kineticEnergy();
    run(w, 1);
    Real momentumAfter = 2 * w.body(ia).velocity.x + 1 * w.body(ib).velocity.x;
    CHECK_NEAR(momentumAfter, momentumBefore, 1e-9);
    CHECK_NEAR(w.body(ib).velocity.x - w.body(ia).velocity.x, 0.5 * 3, 1e-6);  // e * approach speed
    CHECK(w.kineticEnergy() < energyBefore);
}

TEST(fast_sphere_does_not_pass_through_a_wall) {
    World w;
    w.gravity = {};
    w.addBody(makeStaticBox({0.4, 10, 10}, {0, 0, 0}));
    Body ball = makeSphere(1, 0.5, {-3, 0, 0});
    ball.velocity = {30, 0, 0};
    std::size_t id = w.addBody(ball);
    run(w, 1);
    CHECK(w.body(id).position.x < 0);
}

TEST(fast_box_does_not_pass_through_a_thick_floor) {
    World w;
    w.addBody(makeStaticBox({20, 1, 20}, {0, -0.5, 0}));
    Body box = makeBox(1, {1, 1, 1}, {0, 6, 0});
    box.velocity = {0, -10, 0};
    std::size_t id = w.addBody(box);
    run(w, 3);
    CHECK_NEAR(w.body(id).position.y, 0.5, 0.02);
}

TEST(box_dropped_flat_lands_flat_and_stays_put) {
    World w;
    w.addBody(makePlane({0, 0, 0}, {0, 1, 0}));
    std::size_t box = w.addBody(makeBox(2, {1, 1, 1}, {0, 1.5, 0}));
    run(w, 3);
    const Body& b = w.body(box);
    CHECK_NEAR(b.position.y, 0.5, 0.01);
    CHECK_NEAR(b.position.x, 0, 1e-3);
    CHECK_NEAR(b.position.z, 0, 1e-3);
    CHECK_NEAR(std::fabs(b.orientation.w), 1, 1e-4);
    CHECK_NEAR(length(b.velocity), 0, 0.02);
    CHECK_NEAR(length(b.angularVelocity), 0, 0.02);
}

TEST(stack_of_five_boxes_stays_standing) {
    World w;
    w.addBody(makePlane({0, 0, 0}, {0, 1, 0}));
    std::size_t ids[5];
    for (int i = 0; i < 5; ++i) ids[i] = w.addBody(makeBox(1, {1, 1, 1}, {0, 0.5 + i, 0}));
    run(w, 10);
    for (int i = 0; i < 5; ++i) {
        const Body& b = w.body(ids[i]);
        CHECK_NEAR(b.position.y, 0.5 + i, 0.03);
        CHECK_NEAR(b.position.x, 0, 0.02);
        CHECK_NEAR(b.position.z, 0, 0.02);
        CHECK_NEAR(std::fabs(b.orientation.w), 1, 1e-3);
    }
}

TEST(offset_stack_of_boxes_keeps_its_shape) {
    World w;
    w.addBody(makePlane({0, 0, 0}, {0, 1, 0}));
    std::size_t lower = w.addBody(makeBox(1, {2, 1, 2}, {0, 0.5, 0}));
    std::size_t upper = w.addBody(makeBox(1, {1, 1, 1}, {0.4, 1.5, 0.3}));  // centre of mass still over the base
    run(w, 5);
    CHECK_NEAR(w.body(lower).position.y, 0.5, 0.02);
    CHECK_NEAR(w.body(upper).position.y, 1.5, 0.03);
    CHECK_NEAR(w.body(upper).position.x, 0.4, 0.02);
    CHECK_NEAR(w.body(upper).position.z, 0.3, 0.02);
}

TEST(sliding_box_is_stopped_by_friction_over_the_expected_distance) {
    World w;
    Body ground = makePlane({0, 0, 0}, {0, 1, 0});
    ground.friction = 0.5;
    w.addBody(ground);
    Body box = makeBox(1, {1, 1, 1}, {0, 0.5, 0});
    box.friction = 0.5;
    box.velocity = {5, 0, 0};
    std::size_t id = w.addBody(box);
    run(w, 4);
    // d = v^2 / (2 mu g)
    CHECK_NEAR(w.body(id).position.x, 25 / (2 * 0.5 * 9.81), 0.2);
    CHECK_NEAR(length(w.body(id).velocity), 0, 0.02);
    CHECK_NEAR(w.body(id).position.y, 0.5, 0.01);
}

static std::size_t addBoxOnRamp(World& w, Real angle, Real mu) {
    Vec3 n{-std::sin(angle), std::cos(angle), 0};
    Body ramp = makePlane({0, 0, 0}, n);
    ramp.friction = mu;
    w.addBody(ramp);
    Body box = makeBox(1, {1, 1, 1}, n * 0.5);
    box.orientation = Quat::fromAxisAngle({0, 0, 1}, angle);
    box.friction = mu;
    return w.addBody(box);
}

TEST(box_stays_on_a_ramp_when_friction_is_high_enough) {
    World w;
    std::size_t id = addBoxOnRamp(w, kPi / 6, 0.8);  // tan 30 deg = 0.577 < 0.8
    Vec3 start = w.body(id).position;
    run(w, 3);
    CHECK(length(w.body(id).position - start) < 0.03);
}

TEST(box_slides_down_a_ramp_with_the_expected_acceleration) {
    World w;
    Real angle = kPi / 6, mu = 0.2;
    std::size_t id = addBoxOnRamp(w, angle, mu);
    Vec3 start = w.body(id).position;
    run(w, 1.5);
    Vec3 downhill{-std::cos(angle), -std::sin(angle), 0};
    Real travelled = dot(w.body(id).position - start, downhill);
    Real a = 9.81 * (std::sin(angle) - mu * std::cos(angle));
    CHECK_NEAR(travelled, 0.5 * a * 1.5 * 1.5, 0.06 * 0.5 * a * 1.5 * 1.5);
}

TEST(resting_contacts_do_not_gain_energy) {
    World w;
    w.addBody(makePlane({0, 0, 0}, {0, 1, 0}));
    std::size_t id = w.addBody(makeBox(1, {1, 1, 1}, {0, 0.5, 0}));
    Real maxEnergy = 0;
    for (int i = 0; i < 600; ++i) {
        w.step(kDt);
        maxEnergy = std::max(maxEnergy, w.kineticEnergy());
    }
    CHECK(maxEnergy < 0.01);
    CHECK_NEAR(w.body(id).position.y, 0.5, 0.01);
}

TEST(response_is_deterministic) {
    auto build = []() {
        World w;
        w.addBody(makePlane({0, 0, 0}, {0, 1, 0}));
        for (int i = 0; i < 6; ++i) {
            Body b = makeBox(1, {1, 1, 1}, {0.15 * i, 0.6 + 1.05 * i, 0.1 * i});
            b.angularVelocity = {0.2, 0.1 * i, 0};
            w.addBody(b);
        }
        return w;
    };
    World a = build(), b = build();
    for (int i = 0; i < 1200; ++i) {
        a.step(kDt);
        b.step(kDt);
    }
    bool same = true;
    for (std::size_t i = 0; i < a.bodyCount(); ++i)
        same = same && a.body(i).position == b.body(i).position && a.body(i).velocity == b.body(i).velocity;
    CHECK(same);
}
