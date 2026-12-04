// Collision shapes. A shape is attached to a Body and positioned by the body's transform.
#pragma once

#include "spe/math.hpp"

namespace spe {

struct Shape {
    enum class Type { None, Sphere, Box, Plane };

    Type type = Type::None;
    Real radius = 0;                  // Sphere
    Vec3 halfExtents{0, 0, 0};        // Box: half of the full size along each local axis
    Vec3 normal{0, 1, 0};             // Plane: world-space unit normal; the plane passes through the body position

    static Shape sphere(Real r) {
        Shape s;
        s.type = Type::Sphere;
        s.radius = r;
        return s;
    }
    static Shape box(const Vec3& half) {
        Shape s;
        s.type = Type::Box;
        s.halfExtents = half;
        return s;
    }
    // A half-space: everything on the far side of the plane (opposite the normal) is solid.
    static Shape plane(const Vec3& n) {
        Shape s;
        s.type = Type::Plane;
        s.normal = normalized(n);
        return s;
    }
};

}  // namespace spe
