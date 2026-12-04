// Contact solver: sequential impulses with friction, restitution and warm starting.
//
// For each contact point we keep three accumulated impulses (along the normal and two tangents).
// Each iteration changes the relative velocity at the contact towards what we want, clamps the
// *accumulated* impulse (normal >= 0, friction inside the Coulomb cone), and applies the difference.
#include <algorithm>
#include <cmath>

#include "spe/world.hpp"

namespace spe {

namespace {

struct Constraint {
    std::size_t a = 0, b = 0;
    Vec3 point, normal, t1, t2, rA, rB;
    Mat3 invIA, invIB;
    Real massN = 0, massT1 = 0, massT2 = 0;  // effective masses along each direction
    Real bias = 0;                           // wanted separating speed along the normal
    Real friction = 0;
    Real jn = 0, jt1 = 0, jt2 = 0;           // accumulated impulses
};

Real effectiveMass(const Constraint& c, const Body& a, const Body& b, const Vec3& dir) {
    Vec3 ra = cross(c.rA, dir), rb = cross(c.rB, dir);
    Real k = a.inverseMass + b.inverseMass + dot(cross(c.invIA * ra, c.rA), dir) +
             dot(cross(c.invIB * rb, c.rB), dir);
    return k > 0 ? 1 / k : 0;
}

// Velocity of B relative to A at the contact point.
Vec3 relativeVelocity(const Constraint& c, const Body& a, const Body& b) {
    return (b.velocity + cross(b.angularVelocity, c.rB)) - (a.velocity + cross(a.angularVelocity, c.rA));
}

// Apply impulse p to B and -p to A at the contact point.
void applyImpulse(const Constraint& c, Body& a, Body& b, const Vec3& p) {
    a.velocity -= p * a.inverseMass;
    a.angularVelocity -= c.invIA * cross(c.rA, p);
    b.velocity += p * b.inverseMass;
    b.angularVelocity += c.invIB * cross(c.rB, p);
}

// Two unit vectors perpendicular to n and to each other.
void tangentBasis(const Vec3& n, Vec3& t1, Vec3& t2) {
    Vec3 helper = std::fabs(n.x) < 0.9 ? Vec3{1, 0, 0} : Vec3{0, 1, 0};
    t1 = normalized(cross(n, helper));
    t2 = cross(n, t1);
}

}  // namespace

void World::solveContacts(Real dt) {
    std::vector<Constraint> cs;
    for (const Manifold& m : manifolds_) {
        Body& a = bodies_[m.a];
        Body& b = bodies_[m.b];
        Real mu = std::sqrt(a.friction * b.friction);
        Real e = std::max(a.restitution, b.restitution);
        Mat3 invIA = a.inverseInertiaWorld(), invIB = b.inverseInertiaWorld();

        auto old = warm_.find({m.a, m.b});
        std::vector<char> used(old != warm_.end() ? old->second.size() : 0, 0);

        for (int i = 0; i < m.count; ++i) {
            const Contact& ct = m.contacts[i];
            Constraint c;
            c.a = m.a; c.b = m.b;
            c.point = ct.point; c.normal = ct.normal;
            tangentBasis(c.normal, c.t1, c.t2);
            c.rA = ct.point - a.position;
            c.rB = ct.point - b.position;
            c.invIA = invIA; c.invIB = invIB;
            c.massN = effectiveMass(c, a, b, c.normal);
            c.massT1 = effectiveMass(c, a, b, c.t1);
            c.massT2 = effectiveMass(c, a, b, c.t2);
            c.friction = mu;

            // Wanted separating speed: bounce back if arriving fast, and push out of overlap.
            Real vn = dot(relativeVelocity(c, a, b), c.normal);
            Real bounce = vn < -restitutionThreshold ? -e * vn : 0;
            Real push = std::min(baumgarte / dt * std::max(ct.depth - slop, Real(0)), maxCorrectionSpeed);
            c.bias = std::max(bounce, push);

            // Start from last step's impulse for the nearest old contact of this pair.
            if (old != warm_.end()) {
                int best = -1;
                Real bestDist = 0.05 * 0.05;
                for (std::size_t k = 0; k < old->second.size(); ++k) {
                    if (used[k]) continue;
                    Real d2 = lengthSq(old->second[k].point - ct.point);
                    if (d2 < bestDist) { bestDist = d2; best = static_cast<int>(k); }
                }
                if (best >= 0) {
                    used[static_cast<std::size_t>(best)] = 1;
                    const ContactImpulse& w = old->second[static_cast<std::size_t>(best)];
                    c.jn = w.normal;
                    c.jt1 = dot(w.tangent, c.t1);
                    c.jt2 = dot(w.tangent, c.t2);
                }
            }
            cs.push_back(c);
        }
    }

    for (const Constraint& c : cs)
        applyImpulse(c, bodies_[c.a], bodies_[c.b], c.normal * c.jn + c.t1 * c.jt1 + c.t2 * c.jt2);

    for (int it = 0; it < solverIterations; ++it) {
        for (Constraint& c : cs) {
            Body& a = bodies_[c.a];
            Body& b = bodies_[c.b];

            // Friction: oppose sliding, but never more than mu times the normal impulse.
            Vec3 v = relativeVelocity(c, a, b);
            Real n1 = c.jt1 - dot(v, c.t1) * c.massT1;
            Real n2 = c.jt2 - dot(v, c.t2) * c.massT2;
            Real maxJ = c.friction * c.jn;
            Real mag = std::sqrt(n1 * n1 + n2 * n2);
            if (mag > maxJ) {
                Real s = mag > 0 ? maxJ / mag : 0;
                n1 *= s;
                n2 *= s;
            }
            applyImpulse(c, a, b, c.t1 * (n1 - c.jt1) + c.t2 * (n2 - c.jt2));
            c.jt1 = n1;
            c.jt2 = n2;

            // Normal: reach the wanted separating speed, but contacts can only push.
            v = relativeVelocity(c, a, b);
            Real jnNew = std::max(c.jn + (c.bias - dot(v, c.normal)) * c.massN, Real(0));
            applyImpulse(c, a, b, c.normal * (jnNew - c.jn));
            c.jn = jnNew;
        }
    }

    // Remember this step's impulses for the next one.
    warm_.clear();
    for (const Constraint& c : cs)
        warm_[{c.a, c.b}].push_back({c.point, c.jn, c.t1 * c.jt1 + c.t2 * c.jt2});
}

}  // namespace spe
