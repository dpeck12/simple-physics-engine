// Constraint solver: sequential impulses for contacts (with friction, restitution) and joints.
//
// Contacts keep three accumulated impulses (along the normal and two tangents). Each iteration changes
// the relative velocity at the contact towards what we want, clamps the *accumulated* impulse (normal >= 0,
// friction inside the Coulomb cone), and applies the difference. Joints are bilateral: no clamping, and a
// bias velocity that pulls the anchors back together when they have drifted.
#include <algorithm>
#include <cmath>

#include "spe/world.hpp"

namespace spe {

namespace {

constexpr Real kTwoPi = 6.28318530717958647692;

// Where an impulse acts on a pair of bodies: offsets from each centre of mass and their inverse inertias.
struct Lever {
    Vec3 rA, rB;
    Mat3 invIA, invIB;
};

// Velocity of B relative to A at the lever's point.
Vec3 relativeVelocity(const Lever& l, const Body& a, const Body& b) {
    return (b.velocity + cross(b.angularVelocity, l.rB)) - (a.velocity + cross(a.angularVelocity, l.rA));
}

// Apply impulse p to B and -p to A at the lever's point.
void applyImpulse(const Lever& l, Body& a, Body& b, const Vec3& p) {
    a.velocity -= p * a.inverseMass;
    a.angularVelocity -= l.invIA * cross(l.rA, p);
    b.velocity += p * b.inverseMass;
    b.angularVelocity += l.invIB * cross(l.rB, p);
}

// Effective mass along dir: how much impulse a unit change of relative speed along dir takes.
Real effectiveMass(const Lever& l, const Body& a, const Body& b, const Vec3& dir) {
    Vec3 ra = cross(l.rA, dir), rb = cross(l.rB, dir);
    Real k = a.inverseMass + b.inverseMass + dot(cross(l.invIA * ra, l.rA), dir) + dot(cross(l.invIB * rb, l.rB), dir);
    return k > 0 ? 1 / k : 0;
}

// Two unit vectors perpendicular to n and to each other.
void tangentBasis(const Vec3& n, Vec3& t1, Vec3& t2) {
    Vec3 helper = std::fabs(n.x) < 0.9 ? Vec3{1, 0, 0} : Vec3{0, 1, 0};
    t1 = normalized(cross(n, helper));
    t2 = cross(n, t1);
}

struct ContactConstraint {
    std::size_t a = 0, b = 0;
    Lever lever;
    Vec3 point, normal, t1, t2;
    Real massN = 0, massT1 = 0, massT2 = 0;  // effective masses along each direction
    Real bias = 0;                           // wanted separating speed along the normal
    Real friction = 0;
    Real jn = 0, jt1 = 0, jt2 = 0;           // accumulated impulses
};

struct JointConstraint {
    std::size_t index = 0;  // into World::joints_
    std::size_t a = 0, b = 0;
    Lever lever;
    // BallSocket
    Mat3 kInverse;
    Vec3 biasVec;
    Vec3 impulse;
    // Distance
    Vec3 u;
    Real softMass = 0, gamma = 0, bias = 0, lambda = 0;
};

}  // namespace

void World::solveContacts(Real dt) {
    // ---------------------------------------------------------------- set up contacts
    std::vector<ContactConstraint> cs;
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
            ContactConstraint c;
            c.a = m.a; c.b = m.b;
            c.point = ct.point; c.normal = ct.normal;
            tangentBasis(c.normal, c.t1, c.t2);
            c.lever = {ct.point - a.position, ct.point - b.position, invIA, invIB};
            c.massN = effectiveMass(c.lever, a, b, c.normal);
            c.massT1 = effectiveMass(c.lever, a, b, c.t1);
            c.massT2 = effectiveMass(c.lever, a, b, c.t2);
            c.friction = mu;

            // Wanted separating speed: bounce back if arriving fast, and push out of overlap.
            Real vn = dot(relativeVelocity(c.lever, a, b), c.normal);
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

    // ---------------------------------------------------------------- set up joints
    std::vector<JointConstraint> js;
    for (std::size_t i = 0; i < joints_.size(); ++i) {
        const Joint& j = joints_[i];
        Body& a = bodies_[j.a];
        Body& b = bodies_[j.b];
        if (a.isStatic() && b.isStatic()) continue;
        JointConstraint c;
        c.index = i; c.a = j.a; c.b = j.b;
        Vec3 rA = a.orientation.toMat3() * j.localA, rB = b.orientation.toMat3() * j.localB;
        c.lever = {rA, rB, a.inverseInertiaWorld(), b.inverseInertiaWorld()};
        Vec3 error = (b.position + rB) - (a.position + rA);  // how far the anchors have drifted apart

        if (j.type == Joint::Type::BallSocket) {
            Real invMass = a.inverseMass + b.inverseMass;
            Mat3 k = Mat3{} * invMass - Mat3::skew(rA) * c.lever.invIA * Mat3::skew(rA) -
                     Mat3::skew(rB) * c.lever.invIB * Mat3::skew(rB);
            c.kInverse = k.inverse();
            c.biasVec = error * (baumgarte / dt);
            c.impulse = j.impulse;
        } else {
            Real len = length(error);
            c.u = len > 1e-9 ? error / len : Vec3{0, 1, 0};
            Real mass = effectiveMass(c.lever, a, b, c.u);
            Real stretch = len - j.length;
            if (j.frequency > 0) {
                // Soft constraint (spring-damper): stiffness and damping from frequency and damping ratio.
                Real omega = kTwoPi * j.frequency;
                Real damping = 2 * mass * j.dampingRatio * omega;
                Real stiffness = mass * omega * omega;
                c.gamma = dt * (damping + dt * stiffness);
                c.gamma = c.gamma != 0 ? 1 / c.gamma : 0;
                c.bias = stretch * dt * stiffness * c.gamma;
                Real k = (mass > 0 ? 1 / mass : 0) + c.gamma;
                c.softMass = k > 0 ? 1 / k : 0;
            } else {
                c.gamma = 0;
                c.bias = stretch * (baumgarte / dt);
                c.softMass = mass;
            }
            c.lambda = j.lambda;
        }
        js.push_back(c);
    }

    // ---------------------------------------------------------------- warm start
    for (const JointConstraint& c : js) {
        const Joint& j = joints_[c.index];
        applyImpulse(c.lever, bodies_[c.a], bodies_[c.b], j.type == Joint::Type::BallSocket ? c.impulse : c.u * c.lambda);
    }
    for (const ContactConstraint& c : cs)
        applyImpulse(c.lever, bodies_[c.a], bodies_[c.b], c.normal * c.jn + c.t1 * c.jt1 + c.t2 * c.jt2);

    // ---------------------------------------------------------------- iterate
    for (int it = 0; it < solverIterations; ++it) {
        // Joints first, so contacts (which must not be violated) have the last word.
        for (JointConstraint& c : js) {
            Body& a = bodies_[c.a];
            Body& b = bodies_[c.b];
            Vec3 v = relativeVelocity(c.lever, a, b);
            if (joints_[c.index].type == Joint::Type::BallSocket) {
                Vec3 p = c.kInverse * (-(v + c.biasVec));
                c.impulse += p;
                applyImpulse(c.lever, a, b, p);
            } else {
                Real imp = -c.softMass * (dot(v, c.u) + c.bias + c.gamma * c.lambda);
                c.lambda += imp;
                applyImpulse(c.lever, a, b, c.u * imp);
            }
        }

        for (ContactConstraint& c : cs) {
            Body& a = bodies_[c.a];
            Body& b = bodies_[c.b];

            // Friction: oppose sliding, but never more than mu times the normal impulse.
            Vec3 v = relativeVelocity(c.lever, a, b);
            Real n1 = c.jt1 - dot(v, c.t1) * c.massT1;
            Real n2 = c.jt2 - dot(v, c.t2) * c.massT2;
            Real maxJ = c.friction * c.jn;
            Real mag = std::sqrt(n1 * n1 + n2 * n2);
            if (mag > maxJ) {
                Real s = mag > 0 ? maxJ / mag : 0;
                n1 *= s;
                n2 *= s;
            }
            applyImpulse(c.lever, a, b, c.t1 * (n1 - c.jt1) + c.t2 * (n2 - c.jt2));
            c.jt1 = n1;
            c.jt2 = n2;

            // Normal: reach the wanted separating speed, but contacts can only push.
            v = relativeVelocity(c.lever, a, b);
            Real jnNew = std::max(c.jn + (c.bias - dot(v, c.normal)) * c.massN, Real(0));
            applyImpulse(c.lever, a, b, c.normal * (jnNew - c.jn));
            c.jn = jnNew;
        }
    }

    // ---------------------------------------------------------------- remember impulses for the next step
    for (const JointConstraint& c : js) {
        joints_[c.index].impulse = c.impulse;
        joints_[c.index].lambda = c.lambda;
    }
    warm_.clear();
    for (const ContactConstraint& c : cs)
        warm_[{c.a, c.b}].push_back({c.point, c.jn, c.t1 * c.jt1 + c.t2 * c.jt2});
}

}  // namespace spe
