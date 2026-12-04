#include "spe/collision.hpp"
#include "test.hpp"

using namespace spe;

constexpr Real kPi = 3.14159265358979323846;

static void checkVec(const Vec3& v, Real x, Real y, Real z, Real tol = 1e-9) {
    CHECK_NEAR(v.x, x, tol);
    CHECK_NEAR(v.y, y, tol);
    CHECK_NEAR(v.z, z, tol);
}

// ------------------------------------------------------------------ bounding boxes

TEST(aabb_of_sphere_and_rotated_box) {
    Aabb s = computeAabb(makeSphere(1, 2, {1, 2, 3}));
    checkVec(s.min, -1, 0, 1);
    checkVec(s.max, 3, 4, 5);

    Body b = makeBox(1, {2, 2, 2}, {0, 0, 0});
    b.orientation = Quat::fromAxisAngle({0, 0, 1}, kPi / 4);
    Aabb a = computeAabb(b);
    CHECK_NEAR(a.max.x, std::sqrt(2.0), 1e-12);
    CHECK_NEAR(a.max.y, std::sqrt(2.0), 1e-12);
    CHECK_NEAR(a.max.z, 1, 1e-12);
}

// ------------------------------------------------------------------ sphere pairs

TEST(sphere_sphere_overlap_has_normal_depth_and_point) {
    Body a = makeSphere(1, 1, {0, 0, 0}), b = makeSphere(1, 1, {1.5, 0, 0});
    Manifold m;
    CHECK(collide(a, b, m));
    CHECK(m.count == 1);
    checkVec(m.contacts[0].normal, 1, 0, 0);
    CHECK_NEAR(m.contacts[0].depth, 0.5, 1e-12);
    checkVec(m.contacts[0].point, 0.75, 0, 0);
}

TEST(sphere_sphere_separated_and_exactly_touching_do_not_collide) {
    Manifold m;
    CHECK(!collide(makeSphere(1, 1, {}), makeSphere(1, 1, {2.5, 0, 0}), m));
    CHECK(!collide(makeSphere(1, 1, {}), makeSphere(1, 1, {2, 0, 0}), m));
}

TEST(sphere_sphere_same_centre_still_gives_a_unit_normal) {
    Manifold m;
    CHECK(collide(makeSphere(1, 1, {}), makeSphere(1, 1, {}), m));
    CHECK_NEAR(length(m.contacts[0].normal), 1, 1e-12);
    CHECK_NEAR(m.contacts[0].depth, 2, 1e-12);
}

TEST(sphere_resting_in_ground_plane) {
    Body ground = makePlane({0, 0, 0}, {0, 1, 0});
    Body ball = makeSphere(1, 0.5, {3, 0.4, 2});
    Manifold m;
    CHECK(collide(ball, ground, m));  // A = ball, B = ground: normal points down
    checkVec(m.contacts[0].normal, 0, -1, 0);
    CHECK_NEAR(m.contacts[0].depth, 0.1, 1e-12);
    CHECK(collide(ground, ball, m));  // swapped: normal points up
    checkVec(m.contacts[0].normal, 0, 1, 0);
    CHECK(!collide(ground, makeSphere(1, 0.5, {0, 0.6, 0}), m));
}

TEST(sphere_box_face_contact) {
    Body box = makeBox(1, {2, 2, 2}, {0, 0, 0});
    Body ball = makeSphere(1, 0.5, {0, 1.4, 0});
    Manifold m;
    CHECK(collide(ball, box, m));  // normal from ball to box points down
    checkVec(m.contacts[0].normal, 0, -1, 0);
    CHECK_NEAR(m.contacts[0].depth, 0.1, 1e-12);
    CHECK(collide(box, ball, m));
    checkVec(m.contacts[0].normal, 0, 1, 0);
}

TEST(sphere_box_corner_contact_normal_points_along_the_diagonal) {
    Body box = makeBox(1, {2, 2, 2}, {0, 0, 0});
    Real o = 1 + 0.4 / std::sqrt(3.0);  // sphere centre 0.4 from the corner (1,1,1), radius 0.5
    Body ball = makeSphere(1, 0.5, {o, o, o});
    Manifold m;
    CHECK(collide(box, ball, m));
    Real k = 1 / std::sqrt(3.0);
    checkVec(m.contacts[0].normal, k, k, k, 1e-9);
    CHECK_NEAR(m.contacts[0].depth, 0.1, 1e-9);
}

TEST(sphere_box_centre_inside_leaves_by_nearest_face) {
    Body box = makeBox(1, {2, 2, 2}, {0, 0, 0});
    Body ball = makeSphere(1, 0.25, {0.9, 0, 0});  // 0.1 from the +x face
    Manifold m;
    CHECK(collide(box, ball, m));
    checkVec(m.contacts[0].normal, 1, 0, 0);
    CHECK_NEAR(m.contacts[0].depth, 0.35, 1e-12);
}

TEST(sphere_box_separated) {
    Manifold m;
    CHECK(!collide(makeSphere(1, 0.5, {0, 1.6, 0}), makeBox(1, {2, 2, 2}, {}), m));
}

// ------------------------------------------------------------------ box vs plane

TEST(box_flat_on_ground_gives_four_equal_contacts) {
    Body ground = makePlane({0, 0, 0}, {0, 1, 0});
    Body box = makeBox(1, {2, 2, 2}, {0, 0.95, 0});
    Manifold m;
    CHECK(collide(box, ground, m));
    CHECK(m.count == 4);
    for (int i = 0; i < m.count; ++i) {
        CHECK_NEAR(m.contacts[i].depth, 0.05, 1e-12);
        checkVec(m.contacts[i].normal, 0, -1, 0);
    }
}

TEST(box_on_one_corner_gives_one_contact) {
    Body ground = makePlane({0, 0, 0}, {0, 1, 0});
    Body box = makeBox(1, {2, 2, 2}, {0, 0, 0});
    // Stand the cube on its corner: rotate so the (1,1,1) diagonal points down.
    box.orientation = Quat::fromAxisAngle(normalized(Vec3{1, 0, -1}), std::acos(1 / std::sqrt(3.0)));
    box.position = {0, std::sqrt(3.0) - 0.02, 0};
    Manifold m;
    CHECK(collide(box, ground, m));
    CHECK(m.count == 1);
    CHECK_NEAR(m.contacts[0].depth, 0.02, 1e-9);
}

TEST(box_above_ground_does_not_collide) {
    Manifold m;
    CHECK(!collide(makeBox(1, {2, 2, 2}, {0, 1.01, 0}), makePlane({0, 0, 0}, {0, 1, 0}), m));
}

// ------------------------------------------------------------------ box vs box

TEST(box_stacked_exactly_gives_four_contacts_and_up_normal) {
    Body lower = makeBox(1, {2, 2, 2}, {0, 0, 0});
    Body upper = makeBox(1, {2, 2, 2}, {0, 1.95, 0});
    Manifold m;
    CHECK(collide(lower, upper, m));
    CHECK(m.count == 4);
    for (int i = 0; i < m.count; ++i) {
        checkVec(m.contacts[i].normal, 0, 1, 0);
        CHECK_NEAR(m.contacts[i].depth, 0.05, 1e-9);
        CHECK_NEAR(m.contacts[i].point.y, 0.975, 1e-9);
    }
    // Reverse order: same contacts, normal flipped.
    CHECK(collide(upper, lower, m));
    CHECK(m.count == 4);
    checkVec(m.contacts[0].normal, 0, -1, 0);
}

TEST(box_stacked_with_offset_clips_to_the_overlap_area) {
    Body lower = makeBox(1, {2, 2, 2}, {0, 0, 0});
    Body upper = makeBox(1, {2, 2, 2}, {1, 1.95, 0});  // shifted half a width in x
    Manifold m;
    CHECK(collide(lower, upper, m));
    CHECK(m.count == 4);
    // Overlap region is x in [0,1], z in [-1,1].
    for (int i = 0; i < m.count; ++i) {
        CHECK(m.contacts[i].point.x > -1e-9 && m.contacts[i].point.x < 1 + 1e-9);
        CHECK_NEAR(std::fabs(m.contacts[i].point.z), 1, 1e-9);
    }
}

TEST(box_small_on_big_gives_four_contacts_inside_the_small_face) {
    Body big = makeBox(1, {4, 1, 4}, {0, 0, 0});
    Body small = makeBox(1, {1, 1, 1}, {0.5, 0.95, 0.3});
    Manifold m;
    CHECK(collide(big, small, m));
    CHECK(m.count == 4);
    for (int i = 0; i < m.count; ++i) {
        CHECK_NEAR(m.contacts[i].depth, 0.05, 1e-9);
        CHECK(std::fabs(m.contacts[i].point.x - 0.5) <= 0.5 + 1e-9);
        CHECK(std::fabs(m.contacts[i].point.z - 0.3) <= 0.5 + 1e-9);
    }
}

TEST(box_separated_boxes_do_not_collide) {
    Manifold m;
    CHECK(!collide(makeBox(1, {2, 2, 2}, {}), makeBox(1, {2, 2, 2}, {2.01, 0, 0}), m));
    // Overlapping on all three axes does collide.
    CHECK(collide(makeBox(1, {2, 2, 2}, {}), makeBox(1, {2, 2, 2}, {1.9, 1.9, 1.9}), m));
}

TEST(box_rotated_45_degrees_about_y_still_collides_and_separates) {
    Body a = makeBox(1, {2, 2, 2}, {0, 0, 0});
    Body b = makeBox(1, {2, 2, 2}, {0, 0, 0});
    b.orientation = Quat::fromAxisAngle({0, 1, 0}, kPi / 4);
    b.position = {1.2, 0, 0};  // rotated cube's x extent is sqrt(2): 1 + 1.414 > 1.2 + ... overlaps
    Manifold m;
    CHECK(collide(a, b, m));
    CHECK(m.count >= 1);
    b.position = {2.5, 0, 0};  // 1 + 1.414 = 2.414 < 2.5: apart
    CHECK(!collide(a, b, m));
}

TEST(box_edge_on_edge_gives_one_contact_between_the_edges) {
    Body a = makeBox(1, {2, 2, 2}, {0, 0, 0});
    a.orientation = Quat::fromAxisAngle({0, 0, 1}, kPi / 4);  // top edge runs along z at y = sqrt(2)
    Body b = makeBox(1, {2, 2, 2}, {0, 0, 0});
    b.orientation = Quat::fromAxisAngle({1, 0, 0}, kPi / 4);  // bottom edge runs along x
    Real top = std::sqrt(2.0);
    b.position = {0, top + top - 0.1, 0};
    Manifold m;
    CHECK(collide(a, b, m));
    CHECK(m.count == 1);
    checkVec(m.contacts[0].normal, 0, 1, 0, 1e-9);
    CHECK_NEAR(m.contacts[0].depth, 0.1, 1e-9);
    checkVec(m.contacts[0].point, 0, top - 0.05, 0, 1e-9);
}

TEST(collide_normals_flip_when_the_arguments_swap) {
    Body a = makeBox(1, {2, 1, 3}, {0, 0, 0});
    a.orientation = Quat::fromAxisAngle({1, 1, 0}, 0.3);
    Body b = makeBox(1, {1, 2, 1}, {0.9, 0.6, 0.2});
    b.orientation = Quat::fromAxisAngle({0, 1, 1}, 0.5);
    Manifold ab, ba;
    bool hit1 = collide(a, b, ab);
    bool hit2 = collide(b, a, ba);
    CHECK(hit1 && hit2);
    CHECK(ab.count == ba.count);
    CHECK_NEAR(ab.contacts[0].depth, ba.contacts[0].depth, 1e-9);
    CHECK_NEAR(dot(ab.contacts[0].normal, ba.contacts[0].normal), -1, 1e-9);
}

TEST(contact_normals_are_unit_and_point_from_a_to_b) {
    Body a = makeBox(1, {2, 2, 2}, {0, 0, 0});
    a.orientation = Quat::fromAxisAngle({1, 2, 3}, 0.4);
    Body b = makeBox(1, {2, 2, 2}, {1.5, 0.3, 0.2});
    b.orientation = Quat::fromAxisAngle({-1, 0.5, 2}, 1.0);
    Manifold m;
    CHECK(collide(a, b, m));
    for (int i = 0; i < m.count; ++i) {
        CHECK_NEAR(length(m.contacts[i].normal), 1, 1e-9);
        CHECK(dot(m.contacts[i].normal, b.position - a.position) > 0);
        CHECK(m.contacts[i].depth > 0);
    }
}

// ------------------------------------------------------------------ broadphase

TEST(broadphase_finds_overlapping_pairs_only) {
    World w;
    w.addBody(makeSphere(1, 1, {0, 0, 0}));    // 0
    w.addBody(makeSphere(1, 1, {1.5, 0, 0}));  // 1 overlaps 0
    w.addBody(makeSphere(1, 1, {10, 0, 0}));   // 2 alone
    w.addBody(makeSphere(1, 1, {1.5, 5, 0}));  // 3 overlaps 1 on x but not on y
    auto pairs = broadphasePairs(w);
    CHECK(pairs.size() == 1);
    CHECK(pairs[0].first == 0 && pairs[0].second == 1);
}

TEST(broadphase_skips_static_pairs_and_bodies_without_shapes) {
    World w;
    w.addBody(makePlane({0, 0, 0}, {0, 1, 0}));
    w.addBody(makePlane({0, 0, 0}, {1, 0, 0}));
    w.addBody(makeStatic({0, 0, 0}));
    CHECK(broadphasePairs(w).empty());
    w.addBody(makeSphere(1, 1, {0, 5, 0}));
    CHECK(broadphasePairs(w).size() == 2);  // sphere against each plane (AABBs are infinite)
}

TEST(broadphase_matches_brute_force_on_a_scatter_of_bodies) {
    World w;
    unsigned state = 12345;
    auto rnd = [&state]() {
        state = state * 1664525u + 1013904223u;
        return static_cast<Real>(state >> 8) / static_cast<Real>(1 << 24);
    };
    for (int i = 0; i < 60; ++i) {
        Vec3 p{rnd() * 20, rnd() * 20, rnd() * 20};
        if (i % 2) w.addBody(makeSphere(1, 0.5 + rnd(), p));
        else w.addBody(makeBox(1, {1 + rnd(), 1 + rnd(), 1 + rnd()}, p));
    }
    std::vector<std::pair<std::size_t, std::size_t>> brute;
    for (std::size_t i = 0; i < w.bodyCount(); ++i)
        for (std::size_t j = i + 1; j < w.bodyCount(); ++j)
            if (computeAabb(w.body(i)).overlaps(computeAabb(w.body(j)))) brute.emplace_back(i, j);
    CHECK(broadphasePairs(w) == brute);
}

TEST(detect_collisions_reports_manifolds_with_body_indices) {
    World w;
    std::size_t ground = w.addBody(makePlane({0, 0, 0}, {0, 1, 0}));
    std::size_t ball = w.addBody(makeSphere(1, 0.5, {0, 0.45, 0}));
    w.addBody(makeSphere(1, 0.5, {5, 3, 0}));  // in the air
    auto hits = detectCollisions(w);
    CHECK(hits.size() == 1);
    CHECK(hits[0].a == ground && hits[0].b == ball);
    checkVec(hits[0].contacts[0].normal, 0, 1, 0);
}
