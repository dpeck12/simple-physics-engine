#include "spe/math.hpp"
#include "test.hpp"

using namespace spe;

constexpr Real kPi = 3.14159265358979323846;

TEST(vec3_basic_ops) {
    Vec3 a{1, 2, 3}, b{4, -5, 6};
    CHECK((a + b) == Vec3(5, -3, 9));
    CHECK((a - b) == Vec3(-3, 7, -3));
    CHECK((a * 2) == Vec3(2, 4, 6));
    CHECK(dot(a, b) == 12);
    CHECK_NEAR(length(Vec3{3, 4, 0}), 5, 1e-15);
}

TEST(vec3_cross_is_right_handed_and_perpendicular) {
    CHECK(cross(Vec3{1, 0, 0}, Vec3{0, 1, 0}) == Vec3(0, 0, 1));
    Vec3 a{1, 2, 3}, b{-2, 0.5, 4};
    Vec3 c = cross(a, b);
    CHECK_NEAR(dot(c, a), 0, 1e-12);
    CHECK_NEAR(dot(c, b), 0, 1e-12);
}

TEST(vec3_normalized_handles_zero) {
    CHECK(normalized(Vec3{}) == Vec3());
    CHECK_NEAR(length(normalized(Vec3{0, 7, 0})), 1, 1e-15);
}

TEST(quat_rotates_x_to_y_about_z) {
    Quat q = Quat::fromAxisAngle({0, 0, 1}, kPi / 2);
    Vec3 v = q.rotate({1, 0, 0});
    CHECK_NEAR(v.x, 0, 1e-12);
    CHECK_NEAR(v.y, 1, 1e-12);
    CHECK_NEAR(v.z, 0, 1e-12);
}

TEST(quat_product_composes_rotations) {
    Quat a = Quat::fromAxisAngle({0, 0, 1}, kPi / 2);
    Quat b = Quat::fromAxisAngle({1, 0, 0}, kPi / 2);
    // Apply b first, then a.
    Vec3 viaProduct = (a * b).rotate({0, 1, 0});
    Vec3 viaSteps = a.rotate(b.rotate({0, 1, 0}));
    CHECK_NEAR(viaProduct.x, viaSteps.x, 1e-12);
    CHECK_NEAR(viaProduct.y, viaSteps.y, 1e-12);
    CHECK_NEAR(viaProduct.z, viaSteps.z, 1e-12);
}

TEST(quat_conjugate_undoes_rotation) {
    Quat q = Quat::fromAxisAngle({1, 2, 3}, 0.7);
    Vec3 v{0.3, -1, 2};
    Vec3 back = q.conjugate().rotate(q.rotate(v));
    CHECK_NEAR(back.x, v.x, 1e-12);
    CHECK_NEAR(back.y, v.y, 1e-12);
    CHECK_NEAR(back.z, v.z, 1e-12);
}

TEST(mat3_from_quat_is_orthonormal) {
    Mat3 r = Quat::fromAxisAngle({1, -1, 0.5}, 1.1).toMat3();
    Mat3 p = r * r.transposed();
    for (int i = 0; i < 3; ++i)
        for (int j = 0; j < 3; ++j) CHECK_NEAR(p.m[i][j], i == j ? 1 : 0, 1e-12);
}
