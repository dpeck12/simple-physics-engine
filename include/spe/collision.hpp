// Collision detection: bounding boxes, broadphase and narrowphase.
//
// Conventions:
//  - A contact normal is a unit vector pointing from body A towards body B.
//    Pushing A along -normal and B along +normal separates them.
//  - depth is how far the shapes overlap along the normal (always > 0 for a reported contact).
//  - point is a world-space position midway between the two surfaces.
#pragma once

#include <cstddef>
#include <utility>
#include <vector>

#include "spe/world.hpp"

namespace spe {

struct Aabb {
    Vec3 min, max;
    bool overlaps(const Aabb& o) const {
        return min.x <= o.max.x && max.x >= o.min.x && min.y <= o.max.y && max.y >= o.min.y &&
               min.z <= o.max.z && max.z >= o.min.z;
    }
};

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

// World-space bounding box. Planes get an effectively infinite box.
Aabb computeAabb(const Body& body);

// Narrowphase test between two bodies. On a hit fills `out.contacts` and `out.count` and returns true.
// Supported pairs: sphere-sphere, sphere-box, box-box, and sphere/box against a plane.
// out.a and out.b are not touched.
bool collide(const Body& a, const Body& b, Manifold& out);

// Candidate pairs (index a < index b) whose bounding boxes overlap, found by sweep and prune along x.
// Pairs of two static bodies and bodies with no shape are skipped. Sorted, so the order is deterministic.
std::vector<std::pair<std::size_t, std::size_t>> broadphasePairs(const World& world);

// Broadphase plus narrowphase over the whole world.
std::vector<Manifold> detectCollisions(const World& world);

}  // namespace spe
