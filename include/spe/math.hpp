// Maths for the engine: Vec3, Quat, Mat3.
//
// Determinism rules (see README):
//  - Real is double. No fast-math, no FMA contraction (set in CMakeLists.txt).
//  - Nothing here reads a clock or a random source.
#pragma once

#include <cmath>

namespace spe {

using Real = double;

struct Vec3 {
    Real x = 0, y = 0, z = 0;

    constexpr Vec3() = default;
    constexpr Vec3(Real x_, Real y_, Real z_) : x(x_), y(y_), z(z_) {}

    constexpr Vec3 operator+(const Vec3& o) const { return {x + o.x, y + o.y, z + o.z}; }
    constexpr Vec3 operator-(const Vec3& o) const { return {x - o.x, y - o.y, z - o.z}; }
    constexpr Vec3 operator-() const { return {-x, -y, -z}; }
    constexpr Vec3 operator*(Real s) const { return {x * s, y * s, z * s}; }
    constexpr Vec3 operator/(Real s) const { return {x / s, y / s, z / s}; }
    constexpr Vec3& operator+=(const Vec3& o) { x += o.x; y += o.y; z += o.z; return *this; }
    constexpr Vec3& operator-=(const Vec3& o) { x -= o.x; y -= o.y; z -= o.z; return *this; }
    constexpr Vec3& operator*=(Real s) { x *= s; y *= s; z *= s; return *this; }
    constexpr bool operator==(const Vec3& o) const { return x == o.x && y == o.y && z == o.z; }
    constexpr Real operator[](int i) const { return i == 0 ? x : (i == 1 ? y : z); }
};

constexpr Vec3 operator*(Real s, const Vec3& v) { return v * s; }
constexpr Real dot(const Vec3& a, const Vec3& b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
constexpr Vec3 cross(const Vec3& a, const Vec3& b) {
    return {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x};
}
constexpr Real lengthSq(const Vec3& v) { return dot(v, v); }
inline Real length(const Vec3& v) { return std::sqrt(dot(v, v)); }
// Returns the zero vector for a zero-length input rather than NaN.
inline Vec3 normalized(const Vec3& v) {
    Real l = length(v);
    return l > 0 ? v / l : Vec3{};
}

// 3x3 matrix, row-major: m[row][col].
struct Mat3 {
    Real m[3][3] = {{1, 0, 0}, {0, 1, 0}, {0, 0, 1}};

    static constexpr Mat3 diagonal(const Vec3& d) {
        Mat3 r;
        r.m[0][0] = d.x; r.m[1][1] = d.y; r.m[2][2] = d.z;
        return r;
    }
    constexpr Vec3 operator*(const Vec3& v) const {
        return {m[0][0] * v.x + m[0][1] * v.y + m[0][2] * v.z,
                m[1][0] * v.x + m[1][1] * v.y + m[1][2] * v.z,
                m[2][0] * v.x + m[2][1] * v.y + m[2][2] * v.z};
    }
    constexpr Mat3 operator*(const Mat3& o) const {
        Mat3 r;
        for (int i = 0; i < 3; ++i)
            for (int j = 0; j < 3; ++j)
                r.m[i][j] = m[i][0] * o.m[0][j] + m[i][1] * o.m[1][j] + m[i][2] * o.m[2][j];
        return r;
    }
    constexpr Mat3 transposed() const {
        Mat3 r;
        for (int i = 0; i < 3; ++i)
            for (int j = 0; j < 3; ++j) r.m[i][j] = m[j][i];
        return r;
    }
    constexpr Mat3 operator+(const Mat3& o) const {
        Mat3 r;
        for (int i = 0; i < 3; ++i)
            for (int j = 0; j < 3; ++j) r.m[i][j] = m[i][j] + o.m[i][j];
        return r;
    }
    constexpr Mat3 operator-(const Mat3& o) const {
        Mat3 r;
        for (int i = 0; i < 3; ++i)
            for (int j = 0; j < 3; ++j) r.m[i][j] = m[i][j] - o.m[i][j];
        return r;
    }
    constexpr Mat3 operator*(Real s) const {
        Mat3 r;
        for (int i = 0; i < 3; ++i)
            for (int j = 0; j < 3; ++j) r.m[i][j] = m[i][j] * s;
        return r;
    }

    // The matrix S with S * v == cross(a, v).
    static constexpr Mat3 skew(const Vec3& a) {
        Mat3 r;
        r.m[0][0] = 0;    r.m[0][1] = -a.z; r.m[0][2] = a.y;
        r.m[1][0] = a.z;  r.m[1][1] = 0;    r.m[1][2] = -a.x;
        r.m[2][0] = -a.y; r.m[2][1] = a.x;  r.m[2][2] = 0;
        return r;
    }

    // Inverse by cofactors. A singular matrix gives the zero matrix.
    constexpr Mat3 inverse() const {
        Real c00 = m[1][1] * m[2][2] - m[1][2] * m[2][1];
        Real c01 = m[1][2] * m[2][0] - m[1][0] * m[2][2];
        Real c02 = m[1][0] * m[2][1] - m[1][1] * m[2][0];
        Real det = m[0][0] * c00 + m[0][1] * c01 + m[0][2] * c02;
        Mat3 r = diagonal({0, 0, 0});
        if (det > -1e-300 && det < 1e-300) return r;
        Real id = 1 / det;
        r.m[0][0] = c00 * id;
        r.m[0][1] = (m[0][2] * m[2][1] - m[0][1] * m[2][2]) * id;
        r.m[0][2] = (m[0][1] * m[1][2] - m[0][2] * m[1][1]) * id;
        r.m[1][0] = c01 * id;
        r.m[1][1] = (m[0][0] * m[2][2] - m[0][2] * m[2][0]) * id;
        r.m[1][2] = (m[0][2] * m[1][0] - m[0][0] * m[1][2]) * id;
        r.m[2][0] = c02 * id;
        r.m[2][1] = (m[0][1] * m[2][0] - m[0][0] * m[2][1]) * id;
        r.m[2][2] = (m[0][0] * m[1][1] - m[0][1] * m[1][0]) * id;
        return r;
    }
};

// Unit quaternion (w + xi + yj + zk) for orientation.
struct Quat {
    Real w = 1, x = 0, y = 0, z = 0;

    constexpr Quat() = default;
    constexpr Quat(Real w_, Real x_, Real y_, Real z_) : w(w_), x(x_), y(y_), z(z_) {}

    // Rotation of `angle` radians about `axis` (the axis need not be unit length).
    static Quat fromAxisAngle(const Vec3& axis, Real angle) {
        Vec3 a = spe::normalized(axis);
        Real s = std::sin(angle / 2);
        return {std::cos(angle / 2), a.x * s, a.y * s, a.z * s};
    }

    constexpr Quat operator*(const Quat& o) const {
        return {w * o.w - x * o.x - y * o.y - z * o.z,
                w * o.x + x * o.w + y * o.z - z * o.y,
                w * o.y - x * o.z + y * o.w + z * o.x,
                w * o.z + x * o.y - y * o.x + z * o.w};
    }
    constexpr Quat conjugate() const { return {w, -x, -y, -z}; }
    Real norm() const { return std::sqrt(w * w + x * x + y * y + z * z); }
    Quat normalized() const {
        Real n = norm();
        return n > 0 ? Quat{w / n, x / n, y / n, z / n} : Quat{};
    }

    constexpr Mat3 toMat3() const {
        Mat3 r;
        Real xx = x * x, yy = y * y, zz = z * z;
        Real xy = x * y, xz = x * z, yz = y * z;
        Real wx = w * x, wy = w * y, wz = w * z;
        r.m[0][0] = 1 - 2 * (yy + zz); r.m[0][1] = 2 * (xy - wz);     r.m[0][2] = 2 * (xz + wy);
        r.m[1][0] = 2 * (xy + wz);     r.m[1][1] = 1 - 2 * (xx + zz); r.m[1][2] = 2 * (yz - wx);
        r.m[2][0] = 2 * (xz - wy);     r.m[2][1] = 2 * (yz + wx);     r.m[2][2] = 1 - 2 * (xx + yy);
        return r;
    }
    Vec3 rotate(const Vec3& v) const { return toMat3() * v; }
};

}  // namespace spe
