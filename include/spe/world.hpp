// World, rigid bodies and the fixed-step integrator (no collisions yet).
#pragma once

#include <cstddef>
#include <map>
#include <utility>
#include <vector>

#include "spe/contact.hpp"
#include "spe/math.hpp"
#include "spe/shapes.hpp"

namespace spe {

struct Body {
    // Collision shape (None means the body does not collide).
    Shape shape;
    // Surface material. A pair uses sqrt(friction_a * friction_b) and max(restitution_a, restitution_b).
    Real friction = 0.5;
    Real restitution = 0;  // 0 = no bounce, 1 = perfectly elastic
    // Velocity lost per second to drag (v *= 1 / (1 + damping * dt)). Zero by default.
    Real linearDamping = 0;
    Real angularDamping = 0;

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
// An immovable box (a wall, a platform) of the given full size.
Body makeStaticBox(const Vec3& size, const Vec3& position);
// An immovable body with no collision shape.
Body makeStatic(const Vec3& position);
// An immovable half-space through `point` with the given outward normal (the ground, for normal {0,1,0}).
Body makePlane(const Vec3& point, const Vec3& normal);

// A constraint between two bodies, attached at a point fixed in each body's own frame.
// Use a static body (makeStatic) as one end to hang something from the world.
struct Joint {
    enum class Type {
        BallSocket,  // the two anchor points stay together; the bodies may rotate freely about it (a pin)
        Distance,    // the anchor points stay a fixed distance apart (a rod); with frequency > 0 it is a spring
    };
    Type type = Type::BallSocket;
    std::size_t a = 0, b = 0;
    Vec3 localA, localB;          // anchor points in each body's local frame
    Real length = 0;              // Distance: rest length
    Real frequency = 0;           // Distance: spring frequency in Hz (0 = rigid)
    Real dampingRatio = 0;        // Distance spring: 0 = never settles, 1 = critically damped
    bool collideConnected = false;  // false: the two bodies ignore each other's collisions

    // Solver state kept between steps for warm starting.
    Vec3 impulse;
    Real lambda = 0;
};

class World {
public:
    Vec3 gravity{0, -9.81, 0};

    // Returns the index of the new body. Indices stay valid (bodies are never removed or reordered).
    std::size_t addBody(const Body& b);
    Body& body(std::size_t i) { return bodies_[i]; }
    const Body& body(std::size_t i) const { return bodies_[i]; }
    std::size_t bodyCount() const { return bodies_.size(); }

    // Joints. Anchors are given in world space at the time of the call, in the bodies' current poses.
    // A pin: the point stays shared between the bodies.
    std::size_t addBallSocket(std::size_t a, std::size_t b, const Vec3& worldAnchor);
    // A rod between an anchor on each body; the rest length is the current distance between them.
    std::size_t addDistance(std::size_t a, std::size_t b, const Vec3& anchorA, const Vec3& anchorB);
    // A spring-damper between two anchors. frequencyHz is how fast the pair oscillates (it does not depend on
    // the masses); dampingRatio 0 never settles, 1 is critically damped. Stable at any stiffness.
    std::size_t addSpring(std::size_t a, std::size_t b, const Vec3& anchorA, const Vec3& anchorB, Real restLength,
                          Real frequencyHz, Real dampingRatio);
    Joint& joint(std::size_t i) { return joints_[i]; }
    const Joint& joint(std::size_t i) const { return joints_[i]; }
    std::size_t jointCount() const { return joints_.size(); }
    // World-space position of one end of a joint (end 0 = body a, end 1 = body b).
    Vec3 jointAnchor(std::size_t i, int end) const;

    // Solver settings.
    int solverIterations = 20;      // velocity iterations per step
    Real baumgarte = 0.2;           // fraction of penetration corrected per step
    Real slop = 0.005;              // penetration tolerated before correcting (stops jitter)
    Real maxCorrectionSpeed = 5;    // cap on the push-out speed from the positional correction
    Real restitutionThreshold = 1;  // approach speeds below this do not bounce (so resting contacts stay still)

    // Advance by one fixed step of dt seconds: forces and gravity, collision detection, contact
    // solving (normal impulses, friction, restitution), then positions.
    void step(Real dt);

    // Contacts found in the last step (for debug drawing and tests).
    const std::vector<Manifold>& contacts() const { return manifolds_; }

    // Total kinetic energy (linear + rotational) of all dynamic bodies.
    Real kineticEnergy() const;

private:
    void solveContacts(Real dt);

    std::vector<Body> bodies_;
    std::vector<Joint> joints_;
    std::vector<Manifold> manifolds_;
    std::map<std::pair<std::size_t, std::size_t>, std::vector<ContactImpulse>> warm_;
};

}  // namespace spe
