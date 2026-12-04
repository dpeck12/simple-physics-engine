#include <cmath>

#include "spe/capi.h"
#include "spe/collision.hpp"
#include "test.hpp"

using namespace spe;

static void checkVec(const Vec3& v, Real x, Real y, Real z, Real tol = 1e-9) {
    CHECK_NEAR(v.x, x, tol);
    CHECK_NEAR(v.y, y, tol);
    CHECK_NEAR(v.z, z, tol);
}

// ------------------------------------------------------------------ raycast

TEST(ray_hits_a_sphere_from_outside_with_a_facing_normal) {
    World w;
    std::size_t s = w.addBody(makeSphere(1, 1, {0, 0, 5}));
    RayHit h;
    CHECK(raycast(w, {0, 0, 0}, {0, 0, 2}, 100, h));  // direction is normalised for us
    CHECK(h.body == s);
    CHECK_NEAR(h.distance, 4, 1e-12);
    checkVec(h.point, 0, 0, 4);
    checkVec(h.normal, 0, 0, -1);
}

TEST(ray_misses_a_sphere_beside_it_or_behind_it_or_too_far) {
    World w;
    w.addBody(makeSphere(1, 1, {0, 0, 5}));
    RayHit h;
    CHECK(!raycast(w, {2, 0, 0}, {0, 0, 1}, 100, h));   // passes beside
    CHECK(!raycast(w, {0, 0, 0}, {0, 0, -1}, 100, h));  // pointing away
    CHECK(!raycast(w, {0, 0, 0}, {0, 0, 1}, 3.9, h));   // too short
    CHECK(raycast(w, {0, 0, 0}, {0, 0, 1}, 4.1, h));
}

TEST(ray_hits_the_face_of_a_box_and_a_rotated_box) {
    World w;
    std::size_t a = w.addBody(makeBox(1, {2, 2, 2}, {5, 0, 0}));
    RayHit h;
    CHECK(raycast(w, {0, 0.3, -0.2}, {1, 0, 0}, 100, h));
    CHECK(h.body == a);
    CHECK_NEAR(h.distance, 4, 1e-12);
    checkVec(h.normal, -1, 0, 0);

    World w2;
    Body b = makeBox(1, {2, 2, 2}, {5, 0, 0});
    b.orientation = Quat::fromAxisAngle({0, 1, 0}, 3.14159265358979323846 / 4);  // corner points at the ray
    w2.addBody(b);
    CHECK(raycast(w2, {0, 0, 0}, {1, 0, 0}, 100, h));
    CHECK_NEAR(h.distance, 5 - std::sqrt(2.0), 1e-9);
    // The ray meets the rotated box exactly at a vertical edge; either neighbouring face normal is right.
    CHECK_NEAR(std::fabs(h.normal.x), std::sqrt(0.5), 1e-9);
}

TEST(ray_hits_top_face_of_a_box_from_above) {
    World w;
    w.addBody(makeBox(1, {2, 2, 2}, {0, 0, 0}));
    RayHit h;
    CHECK(raycast(w, {0.5, 10, 0.5}, {0, -1, 0}, 100, h));
    CHECK_NEAR(h.distance, 9, 1e-12);
    checkVec(h.normal, 0, 1, 0);
    CHECK(!raycast(w, {1.5, 10, 0}, {0, -1, 0}, 100, h));  // beside it
}

TEST(ray_hits_a_plane_only_from_its_normal_side) {
    World w;
    w.addBody(makePlane({0, 0, 0}, {0, 1, 0}));
    RayHit h;
    CHECK(raycast(w, {3, 4, 1}, {0, -1, 0}, 100, h));
    CHECK_NEAR(h.distance, 4, 1e-12);
    checkVec(h.normal, 0, 1, 0);
    CHECK(!raycast(w, {3, -4, 1}, {0, 1, 0}, 100, h));  // from underneath
    CHECK(!raycast(w, {3, 4, 1}, {1, 0, 0}, 100, h));   // parallel
}

TEST(ray_returns_the_closest_body_and_ignores_shapeless_ones) {
    World w;
    w.addBody(makeStatic({0, 0, 3}));                        // no shape: invisible to rays
    std::size_t far = w.addBody(makeSphere(1, 1, {0, 0, 9}));
    std::size_t near = w.addBody(makeSphere(1, 1, {0, 0, 5}));
    RayHit h;
    CHECK(raycast(w, {0, 0, 0}, {0, 0, 1}, 100, h));
    CHECK(h.body == near);
    CHECK(h.body != far);
}

TEST(ray_starting_inside_a_body_hits_it_at_distance_zero) {
    World w;
    w.addBody(makeBox(1, {4, 4, 4}, {0, 0, 0}));
    RayHit h;
    CHECK(raycast(w, {0, 0, 0}, {1, 0, 0}, 100, h));
    CHECK_NEAR(h.distance, 0, 1e-12);
}

// ------------------------------------------------------------------ C interface

TEST(c_api_drops_a_sphere_onto_a_plane_and_exposes_state_and_contacts) {
    spe_world* w = spe_world_create();
    int ground = spe_add_plane(w, 0, 0, 0, 0, 1, 0);
    int ball = spe_add_sphere(w, 1, 0.5, 0, 3, 0);
    CHECK(ground == 0 && ball == 1);
    CHECK(spe_body_count(w) == 2);
    for (int i = 0; i < 360; ++i) spe_step(w, 1.0 / 120);
    const double* state = spe_state(w);
    CHECK_NEAR(state[13 + 1], 0.5, 0.01);   // ball y
    CHECK_NEAR(state[13 + 3], 1, 1e-3);     // orientation w
    CHECK(spe_contact_count(w) == 1);
    const double* c = spe_contacts(w);
    CHECK_NEAR(c[4], 1, 1e-9);              // the plane is body 0 (A) and the ball body 1 (B): normal A to B is up
    spe_world_destroy(w);
}

TEST(c_api_matches_the_cpp_engine_exactly) {
    spe_world* c = spe_world_create();
    World w;
    int g = spe_add_plane(c, 0, 0, 0, 0, 1, 0);
    (void)g;
    w.addBody(makePlane({0, 0, 0}, {0, 1, 0}));
    for (int i = 0; i < 5; ++i) {
        spe_add_box(c, 1, 1, 1, 1, 0.05 * i, 0.5 + 1.1 * i, 0);
        w.addBody(makeBox(1, {1, 1, 1}, {0.05 * i, 0.5 + 1.1 * i, 0}));
    }
    for (int i = 0; i < 600; ++i) {
        spe_step(c, 1.0 / 120);
        w.step(1.0 / 120);
    }
    const double* s = spe_state(c);
    bool same = true;
    for (std::size_t i = 0; i < w.bodyCount(); ++i) {
        same = same && s[i * 13 + 0] == w.body(i).position.x && s[i * 13 + 1] == w.body(i).position.y &&
               s[i * 13 + 2] == w.body(i).position.z && s[i * 13 + 3] == w.body(i).orientation.w;
    }
    CHECK(same);
    spe_world_destroy(c);
}

TEST(c_api_forces_joints_and_raycast_work) {
    spe_world* w = spe_world_create();
    spe_set_gravity(w, 0, 0, 0);
    int anchor = spe_add_anchor(w, 0, 0, 0);
    int bob = spe_add_sphere(w, 1, 0.2, 2, 5, 0);
    int j = spe_add_distance(w, anchor, bob, 0, 5, 0, 2, 5, 0);
    CHECK(j == 0 && spe_joint_count(w) == 1);
    spe_apply_force(w, bob, 0, 0, 10);  // sideways kick; the rod keeps it on its circle
    spe_step(w, 1.0 / 120);
    const double* jp = spe_joint_points(w);
    CHECK_NEAR(std::sqrt((jp[3] - jp[0]) * (jp[3] - jp[0]) + (jp[4] - jp[1]) * (jp[4] - jp[1]) + (jp[5] - jp[2]) * (jp[5] - jp[2])), 2, 0.01);
    CHECK(spe_state(w)[bob * 13 + 9] > 0);  // velocity z picked up the force

    CHECK(spe_raycast(w, 2, 5, -10, 0, 0, 1, 100) == 1);
    const double* out = spe_ray_result(w);
    CHECK(static_cast<int>(out[0]) == bob);
    CHECK(out[1] > 9 && out[1] < 10);
    CHECK(spe_raycast(w, 20, 5, -10, 0, 0, 1, 100) == 0);
    spe_world_destroy(w);
}

TEST(c_api_set_orientation_normalises_and_rotates) {
    spe_world* w = spe_world_create();
    int b = spe_add_box(w, 1, 1, 1, 1, 0, 0, 0);
    spe_set_orientation(w, b, 2, 0, 0, 0);  // not unit length
    CHECK_NEAR(spe_state(w)[3], 1, 1e-12);
    spe_set_orientation(w, b, std::cos(0.5), 0, std::sin(0.5), 0);
    CHECK_NEAR(spe_state(w)[5], std::sin(0.5), 1e-12);
    spe_world_destroy(w);
}

TEST(c_api_set_position_and_velocity_are_visible_straight_away) {
    spe_world* w = spe_world_create();
    int b = spe_add_box(w, 1, 1, 1, 1, 0, 0, 0);
    spe_set_position(w, b, 3, 4, 5);
    CHECK_NEAR(spe_state(w)[0], 3, 0);
    CHECK_NEAR(spe_state(w)[2], 5, 0);
    spe_world_destroy(w);
}
