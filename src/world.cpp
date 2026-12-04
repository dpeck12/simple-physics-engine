#include "spe/world.hpp"

#include "spe/collision.hpp"

namespace spe {

Body makeStaticBox(const Vec3& size, const Vec3& position) {
    Body b = makeStatic(position);
    b.shape = Shape::box(size * 0.5);
    return b;
}

Body makeBox(Real mass, const Vec3& size, const Vec3& position) {
    Body b;
    b.position = position;
    b.shape = Shape::box(size * 0.5);
    b.inverseMass = 1 / mass;
    // Solid cuboid: I = m/12 * (h^2 + d^2, w^2 + d^2, w^2 + h^2)
    Real k = mass / 12;
    b.inverseInertiaLocal = {1 / (k * (size.y * size.y + size.z * size.z)),
                             1 / (k * (size.x * size.x + size.z * size.z)),
                             1 / (k * (size.x * size.x + size.y * size.y))};
    return b;
}

Body makeSphere(Real mass, Real radius, const Vec3& position) {
    Body b;
    b.position = position;
    b.shape = Shape::sphere(radius);
    b.inverseMass = 1 / mass;
    Real inv =1 / (0.4 * mass * radius * radius);  // solid sphere: I = 2/5 m r^2
    b.inverseInertiaLocal = {inv, inv, inv};
    return b;
}

Body makeStatic(const Vec3& position) {
    Body b;
    b.position = position;
    b.inverseMass = 0;
    b.inverseInertiaLocal = {0, 0, 0};
    return b;
}

Body makePlane(const Vec3& point, const Vec3& normal) {
    Body b = makeStatic(point);
    b.shape = Shape::plane(normal);
    return b;
}

std::size_t World::addBody(const Body& b) {
    bodies_.push_back(b);
    return bodies_.size() - 1;
}

void World::step(Real dt) {
    // 1. Velocities from forces and gravity.
    for (Body& b : bodies_) {
        if (b.isStatic()) continue;
        b.velocity += (gravity + b.force * b.inverseMass) * dt;
        b.angularVelocity += (b.inverseInertiaWorld() * b.torque) * dt;
    }

    // 2. Find contacts and solve them so the velocities no longer push bodies into each other.
    manifolds_ = detectCollisions(*this);
    solveContacts(dt);

    // 3. Positions from the corrected velocities (semi-implicit Euler).
    for (Body& b : bodies_) {
        if (b.isStatic()) {
            b.force = {};
            b.torque = {};
            continue;
        }
        b.position += b.velocity * dt;
        const Vec3& w = b.angularVelocity;
        Quat spin{0, w.x, w.y, w.z};
        Quat dq = spin * b.orientation;
        b.orientation = Quat{b.orientation.w + 0.5 * dt * dq.w, b.orientation.x + 0.5 * dt * dq.x,
                             b.orientation.y + 0.5 * dt * dq.y, b.orientation.z + 0.5 * dt * dq.z}
                            .normalized();

        b.force = {};
        b.torque = {};
    }
}

Real World::kineticEnergy() const {
    Real e = 0;
    for (const Body& b : bodies_) {
        if (b.isStatic()) continue;
        e += 0.5 * lengthSq(b.velocity) / b.inverseMass;
        // 1/2 w . (I w) with I = (inverse inertia)^-1; use the body-space diagonal.
        Vec3 wl = b.orientation.conjugate().rotate(b.angularVelocity);
        const Vec3& i = b.inverseInertiaLocal;
        e += 0.5 * ((i.x > 0 ? wl.x * wl.x / i.x : 0) + (i.y > 0 ? wl.y * wl.y / i.y : 0) +
                    (i.z > 0 ? wl.z * wl.z / i.z : 0));
    }
    return e;
}

}  // namespace spe
