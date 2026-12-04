// World, rigid bodies and the fixed-step integrator (no collisions yet).
#pragma once

#include <cstddef>
#include <vector>

#include "spe/math.hpp"
#include "spe/shapes.hpp"

namespace spe {

struct Body {
    // Collision shape (None means the body does not collide).
    Shape shape;

    // State.
    Vec3 position;
    Quat orientation;
    Vec3 velocity;
    Vec3 angularVelocity;  // world space, radians per second

    // Mass properties. inverseMass == 0 means a static body (it never moves).
    Real inverseMass = 1;
    Vec3 inverseInertiaLocal{1, 1, 1};  // diagonal of the inverse inertia tensor, body space

    // Accumulators, cleared at the end of every step.
    Vec3 force;
    Vec3 torque;

    bool isStatic() const { return inverseMass == 0; }
    Mat3 inverseInertiaWorld() const {
        Mat3 r = orientation.toMat3();
        return r * Mat3::diagonal(inverseInertiaLocal) * r.transposed();
    }
    void applyForce(const Vec3& f) { force += f; }
    void applyForceAtPoint(const Vec3& f, const Vec3& worldPoint) {
        force += f;
        torque += cross(worldPoint - position, f);
    }
};

// A solid box of the given mass and full size (width, height, depth).
Body makeBox(Real mass, const Vec3& size, const Vec3& position);
// A solid sphere.
Body makeSphere(Real mass, Real radius, const Vec3& position);
// An immovable body with no collision shape.
Body makeStatic(const Vec3& position);
// An immovable half-space through `point` with the given outward normal (the ground, for normal {0,1,0}).
Body makePlane(const Vec3& point, const Vec3& normal);

class World {
public:
    Vec3 gravity{0, -9.81, 0};

    // Returns the index of the new body. Indices stay valid (bodies are never removed or reordered).
    std::size_t addBody(const Body& b);
    Body& body(std::size_t i) { return bodies_[i]; }
    const Body& body(std::size_t i) const { return bodies_[i]; }
    std::size_t bodyCount() const { return bodies_.size(); }

    // Advance by one fixed step of dt seconds (semi-implicit Euler).
    void step(Real dt);

    // Total kinetic energy (linear + rotational) of all dynamic bodies.
    Real kineticEnergy() const;

private:
    std::vector<Body> bodies_;
};

}  // namespace spe
