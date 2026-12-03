#include <cstring>

#include "spe/world.hpp"
#include "test.hpp"

using namespace spe;

TEST(free_fall_matches_analytic_answer) {
    World w;
    std::size_t i = w.addBody(makeSphere(1, 0.5, {0, 100, 0}));
    const Real dt = 1.0 / 240, T = 2.0;
    int n = static_cast<int>(T / dt + 0.5);
    for (int s = 0; s < n; ++s) w.step(dt);
    // Exact: y = y0 - g t^2 / 2, v = -g t. Semi-implicit Euler is off by g*dt*t/2 in position.
    CHECK_NEAR(w.body(i).velocity.y, -9.81 * T, 1e-9);
    CHECK_NEAR(w.body(i).position.y, 100 - 0.5 * 9.81 * T * T, 9.81 * dt * T / 2 + 1e-9);
    CHECK_NEAR(w.body(i).position.x, 0, 1e-15);
}

TEST(static_body_never_moves) {
    World w;
    std::size_t i = w.addBody(makeStatic({1, 2, 3}));
    for (int s = 0; s < 100; ++s) w.step(1.0 / 60);
    CHECK(w.body(i).position == Vec3(1, 2, 3));
    CHECK(w.body(i).velocity == Vec3());
}

TEST(force_gives_f_over_m_acceleration) {
    World w;
    w.gravity = {};
    std::size_t i = w.addBody(makeBox(4, {1, 1, 1}, {}));
    w.body(i).applyForce({8, 0, 0});  // a = 2
    w.step(0.5);
    CHECK_NEAR(w.body(i).velocity.x, 1.0, 1e-12);
    w.step(0.5);  // force cleared after the first step, so no further change
    CHECK_NEAR(w.body(i).velocity.x, 1.0, 1e-12);
}

TEST(spinning_sphere_keeps_energy_and_unit_orientation) {
    World w;
    w.gravity = {};
    std::size_t i = w.addBody(makeSphere(2, 0.3, {}));
    w.body(i).angularVelocity = {1, 2, 3};
    Real e0 = w.kineticEnergy();
    for (int s = 0; s < 10000; ++s) w.step(1.0 / 240);
    CHECK_NEAR(w.kineticEnergy(), e0, 1e-9);
    CHECK_NEAR(w.body(i).orientation.norm(), 1, 1e-12);
    CHECK(w.body(i).angularVelocity == Vec3(1, 2, 3));
}

TEST(torque_from_offset_force_spins_the_body) {
    World w;
    w.gravity = {};
    std::size_t i = w.addBody(makeBox(1, {1, 1, 1}, {}));
    // Push +x at a point above the centre: torque = r x f = (0,.5,0) x (1,0,0) = (0,0,-.5)
    w.body(i).applyForceAtPoint({1, 0, 0}, {0, 0.5, 0});
    w.step(0.1);
    CHECK(w.body(i).angularVelocity.z < 0);
    CHECK_NEAR(w.body(i).angularVelocity.x, 0, 1e-15);
}

static World makeScene() {
    World w;
    w.addBody(makeStatic({0, 0, 0}));
    for (int k = 0; k < 20; ++k) {
        std::size_t i = w.addBody(makeBox(1 + k * 0.1, {1, 0.5, 2}, {k * 0.7, 5.0 + k, -k * 0.3}));
        w.body(i).velocity = {0.1 * k, 0, 0.05 * k};
        w.body(i).angularVelocity = {0.3, -0.2 * k, 0.1};
    }
    return w;
}

TEST(same_inputs_give_bit_identical_state) {
    World a = makeScene(), b = makeScene();
    for (int s = 0; s < 5000; ++s) {
        a.step(1.0 / 120);
        b.step(1.0 / 120);
    }
    bool same = true;
    for (std::size_t i = 0; i < a.bodyCount(); ++i) {
        same = same && std::memcmp(&a.body(i).position, &b.body(i).position, sizeof(Vec3)) == 0 &&
               std::memcmp(&a.body(i).orientation, &b.body(i).orientation, sizeof(Quat)) == 0 &&
               std::memcmp(&a.body(i).velocity, &b.body(i).velocity, sizeof(Vec3)) == 0;
    }
    CHECK(same);
}
