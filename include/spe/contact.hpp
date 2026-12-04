// Contact data shared by collision detection and the solver.
//
// Conventions:
//  - A contact normal is a unit vector pointing from body A towards body B.
//    Pushing A along -normal and B along +normal separates them.
//  - depth is how far the shapes overlap along the normal (always > 0 for a reported contact).
//  - point is a world-space position midway between the two surfaces.
#pragma once

#include <cstddef>

#include "spe/math.hpp"

namespace spe {

struct Contact {
    Vec3 point;
    Vec3 normal;
    Real depth = 0;
};

struct Manifold {
    static constexpr int kMaxContacts = 8;
    std::size_t a = 0, b = 0;  // body indices in the world (set by detectCollisions)
    Contact contacts[kMaxContacts];
    int count = 0;
};

// Impulses the solver applied to one contact last step. Kept so the next step can start from them
// (warm starting), which is what lets a stack of boxes come to rest.
struct ContactImpulse {
    Vec3 point;          // where the contact was, to match it against next step's contacts
    Real normal = 0;     // accumulated impulse along the contact normal
    Vec3 tangent;        // accumulated friction impulse as a world-space vector
};

}  // namespace spe
