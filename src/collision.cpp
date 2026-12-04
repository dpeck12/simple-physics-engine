#include "spe/collision.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace spe {

namespace {

constexpr Real kHuge = 1e30;

// ---------------------------------------------------------------- oriented box helper

struct Obb {
    Vec3 c;
    Vec3 axis[3];
    Vec3 h;
};

Obb obbOf(const Body& b) {
    Mat3 r = b.orientation.toMat3();
    Obb o;
    o.c = b.position;
    for (int i = 0; i < 3; ++i) o.axis[i] = Vec3{r.m[0][i], r.m[1][i], r.m[2][i]};
    o.h = b.shape.halfExtents;
    return o;
}

Vec3 obbCorner(const Obb& o, int signs) {
    return o.c + o.axis[0] * ((signs & 1) ? o.h.x : -o.h.x) + o.axis[1] * ((signs & 2) ? o.h.y : -o.h.y) +
           o.axis[2] * ((signs & 4) ? o.h.z : -o.h.z);
}

void flip(Manifold& m) {
    for (int i = 0; i < m.count; ++i) m.contacts[i].normal = -m.contacts[i].normal;
}

// ---------------------------------------------------------------- sphere pairs

bool sphereSphere(const Body& a, const Body& b, Manifold& m) {
    Vec3 d = b.position - a.position;
    Real rsum = a.shape.radius + b.shape.radius;
    Real dist2 = lengthSq(d);
    if (dist2 >= rsum * rsum) return false;
    Real dist = std::sqrt(dist2);
    Vec3 n = dist > 0 ? d / dist : Vec3{0, 1, 0};
    Real depth = rsum - dist;
    m.contacts[0] = {a.position + n * (a.shape.radius - depth * 0.5), n, depth};
    m.count = 1;
    return true;
}

bool spherePlane(const Body& s, const Body& p, Manifold& m) {
    const Vec3& np = p.shape.normal;
    Real dist = dot(s.position - p.position, np);
    Real r = s.shape.radius;
    if (dist >= r) return false;
    Real depth = r - dist;
    m.contacts[0] = {s.position - np * (r - depth * 0.5), -np, depth};
    m.count = 1;
    return true;
}

bool sphereBox(const Body& s, const Body& bx, Manifold& m) {
    Obb o = obbOf(bx);
    Vec3 rel = s.position - o.c;
    Vec3 local{dot(rel, o.axis[0]), dot(rel, o.axis[1]), dot(rel, o.axis[2])};
    Vec3 q{std::clamp(local.x, -o.h.x, o.h.x), std::clamp(local.y, -o.h.y, o.h.y),
           std::clamp(local.z, -o.h.z, o.h.z)};
    Real r = s.shape.radius;
    Vec3 outward;  // world-space direction from the box towards the sphere
    Real depth;
    Vec3 surface;  // point on the box surface nearest the sphere centre

    if (q == local) {
        // Sphere centre is inside the box: leave through the nearest face.
        int axisIdx = 0;
        Real best = o.h.x - std::fabs(local.x);
        for (int k = 1; k < 3; ++k) {
            Real gap = o.h[k] - std::fabs(local[k]);
            if (gap < best) { best = gap; axisIdx = k; }
        }
        Real sgn = local[axisIdx] >= 0 ? 1 : -1;
        outward = o.axis[axisIdx] * sgn;
        depth = r + best;
        surface = s.position + outward * best;
    } else {
        Vec3 qWorld = o.c + o.axis[0] * q.x + o.axis[1] * q.y + o.axis[2] * q.z;
        Vec3 diff = s.position - qWorld;
        Real dist2 = lengthSq(diff);
        if (dist2 >= r * r) return false;
        Real dist = std::sqrt(dist2);
        outward = diff / dist;
        depth = r - dist;
        surface = qWorld;
    }
    // Normal points from the sphere (A) to the box (B).
    m.contacts[0] = {surface + outward * (depth * 0.5), -outward, depth};
    m.count = 1;
    return true;
}

// ---------------------------------------------------------------- box vs plane

bool boxPlane(const Body& bx, const Body& p, Manifold& m) {
    Obb o = obbOf(bx);
    const Vec3& np = p.shape.normal;
    for (int s = 0; s < 8; ++s) {
        Vec3 v = obbCorner(o, s);
        Real dist = dot(v - p.position, np);
        if (dist < 0) m.contacts[m.count++] = {v - np * (dist * 0.5), -np, -dist};
    }
    return m.count > 0;
}

// ---------------------------------------------------------------- box vs box (SAT + clipping)

// Clip a convex polygon (in-place) against the half-space dot(p - origin, dir) <= limit.
int clipPolygon(Vec3* pts, int n, const Vec3& origin, const Vec3& dir, Real limit) {
    Vec3 out[16];
    int count = 0;
    for (int i = 0; i < n; ++i) {
        const Vec3& cur = pts[i];
        const Vec3& nxt = pts[(i + 1) % n];
        Real dc = dot(cur - origin, dir) - limit;
        Real dn = dot(nxt - origin, dir) - limit;
        if (dc <= 0) out[count++] = cur;
        if ((dc < 0 && dn > 0) || (dc > 0 && dn < 0)) {
            Real t = dc / (dc - dn);
            out[count++] = cur + (nxt - cur) * t;
        }
        if (count >= 14) break;
    }
    for (int i = 0; i < count; ++i) pts[i] = out[i];
    return count;
}

// Contacts where the incident box pushes into a face of the reference box.
// nOut is the unit outward normal of the reference face (along reference axis k).
// Contacts are written with normal = nOut (the caller flips if needed).
int faceContacts(const Obb& ref, const Obb& inc, const Vec3& nOut, int k, Contact* out) {
    Vec3 refCenter = ref.c + nOut * ref.h[k];
    int ui = (k + 1) % 3, vi = (k + 2) % 3;
    const Vec3& u = ref.axis[ui];
    const Vec3& v = ref.axis[vi];

    // Incident face: the face of `inc` that points most against nOut.
    int j = 0;
    Real bestDot = std::fabs(dot(inc.axis[0], nOut));
    for (int a = 1; a < 3; ++a) {
        Real dd = std::fabs(dot(inc.axis[a], nOut));
        if (dd > bestDot) { bestDot = dd; j = a; }
    }
    Vec3 e = dot(inc.axis[j], nOut) > 0 ? -inc.axis[j] : inc.axis[j];
    Vec3 incCenter = inc.c + e * inc.h[j];
    int pi = (j + 1) % 3, qi = (j + 2) % 3;
    const Vec3& pa = inc.axis[pi];
    const Vec3& qa = inc.axis[qi];
    Real hp = inc.h[pi], hq = inc.h[qi];

    Vec3 poly[16] = {incCenter + pa * hp + qa * hq, incCenter - pa * hp + qa * hq,
                     incCenter - pa * hp - qa * hq, incCenter + pa * hp - qa * hq};
    int n = 4;
    n = clipPolygon(poly, n, refCenter, u, ref.h[ui]);
    if (n > 0) n = clipPolygon(poly, n, refCenter, -u, ref.h[ui]);
    if (n > 0) n = clipPolygon(poly, n, refCenter, v, ref.h[vi]);
    if (n > 0) n = clipPolygon(poly, n, refCenter, -v, ref.h[vi]);

    int count = 0;
    for (int i = 0; i < n && count < Manifold::kMaxContacts; ++i) {
        Real s = dot(poly[i] - refCenter, nOut);  // signed height above the reference face
        if (s <= 0) out[count++] = {poly[i] - nOut * (s * 0.5), nOut, -s};
    }
    return count;
}

bool boxBox(const Body& bodyA, const Body& bodyB, Manifold& m) {
    Obb a = obbOf(bodyA), b = obbOf(bodyB);
    Vec3 d = b.c - a.c;

    enum { kFaceA = 0, kFaceB = 1, kEdge = 2 };
    Real bestScore = std::numeric_limits<Real>::infinity();
    Real bestOverlap = 0;
    int bestType = -1, bestI = 0, bestJ = 0;
    Vec3 bestN;

    // Returns false if the axis separates the boxes.
    auto test = [&](Vec3 axis, int type, int i, int j) -> bool {
        Real len = length(axis);
        if (len < 1e-9) return true;  // parallel edges: no useful axis
        axis = axis / len;
        Real dist = dot(d, axis);
        if (dist < 0) { axis = -axis; dist = -dist; }
        Real ra = 0, rb = 0;
        for (int k = 0; k < 3; ++k) {
            ra += a.h[k] * std::fabs(dot(axis, a.axis[k]));
            rb += b.h[k] * std::fabs(dot(axis, b.axis[k]));
        }
        Real overlap = ra + rb - dist;
        if (overlap < 0) return false;
        // Prefer face axes: an edge axis must win by a margin.
        Real score = overlap + (type == kEdge ? 1e-4 : 0);
        if (score < bestScore) {
            bestScore = score; bestOverlap = overlap; bestType = type; bestI = i; bestJ = j; bestN = axis;
        }
        return true;
    };

    for (int i = 0; i < 3; ++i)
        if (!test(a.axis[i], kFaceA, i, 0)) return false;
    for (int j = 0; j < 3; ++j)
        if (!test(b.axis[j], kFaceB, 0, j)) return false;
    for (int i = 0; i < 3; ++i)
        for (int j = 0; j < 3; ++j)
            if (!test(cross(a.axis[i], b.axis[j]), kEdge, i, j)) return false;
    if (bestType < 0) return false;

    if (bestType == kFaceA) {
        m.count = faceContacts(a, b, bestN, bestI, m.contacts);  // normal already A to B
    } else if (bestType == kFaceB) {
        m.count = faceContacts(b, a, -bestN, bestJ, m.contacts);  // outward of B points to A
        flip(m);
    } else {
        // Edge against edge: one contact at the closest points of the two support edges.
        Vec3 pA = a.c, pB = b.c;
        for (int k = 0; k < 3; ++k) {
            if (k != bestI) pA += a.axis[k] * (dot(a.axis[k], bestN) > 0 ? a.h[k] : -a.h[k]);
            if (k != bestJ) pB += b.axis[k] * (dot(b.axis[k], bestN) > 0 ? -b.h[k] : b.h[k]);
        }
        const Vec3& dA = a.axis[bestI];
        const Vec3& dB = b.axis[bestJ];
        Vec3 r = pA - pB;
        Real bb = dot(dA, dB);
        Real f = dot(dB, r), c = dot(dA, r);
        Real denom = 1 - bb * bb;  // > 0 because parallel edges were skipped
        Real s = (bb * f - c) / denom;
        Real t = (bb * s + f);
        Vec3 c1 = pA + dA * s;
        Vec3 c2 = pB + dB * t;
        m.contacts[0] = {(c1 + c2) * 0.5, bestN, bestOverlap};
        m.count = 1;
    }
    return m.count > 0;
}

int rank(Shape::Type t) {
    switch (t) {
        case Shape::Type::Sphere: return 0;
        case Shape::Type::Box: return 1;
        case Shape::Type::Plane: return 2;
        default: return 3;
    }
}

}  // namespace

// ------------------------------------------------------------------------ public

Aabb computeAabb(const Body& b) {
    switch (b.shape.type) {
        case Shape::Type::Sphere: {
            Vec3 r{b.shape.radius, b.shape.radius, b.shape.radius};
            return {b.position - r, b.position + r};
        }
        case Shape::Type::Box: {
            Mat3 rot = b.orientation.toMat3();
            Vec3 e;
            Real* ep[3] = {&e.x, &e.y, &e.z};
            for (int i = 0; i < 3; ++i)
                *ep[i] = std::fabs(rot.m[i][0]) * b.shape.halfExtents.x + std::fabs(rot.m[i][1]) * b.shape.halfExtents.y +
                         std::fabs(rot.m[i][2]) * b.shape.halfExtents.z;
            return {b.position - e, b.position + e};
        }
        case Shape::Type::Plane:
            return {{-kHuge, -kHuge, -kHuge}, {kHuge, kHuge, kHuge}};
        default:
            return {b.position, b.position};
    }
}

bool collide(const Body& a, const Body& b, Manifold& out) {
    out.count = 0;
    int ra = rank(a.shape.type), rb = rank(b.shape.type);
    if (ra == 3 || rb == 3) return false;
    if (ra > rb) {
        bool hit = collide(b, a, out);
        flip(out);
        return hit;
    }
    switch (a.shape.type) {
        case Shape::Type::Sphere:
            if (b.shape.type == Shape::Type::Sphere) return sphereSphere(a, b, out);
            if (b.shape.type == Shape::Type::Box) return sphereBox(a, b, out);
            return spherePlane(a, b, out);
        case Shape::Type::Box:
            if (b.shape.type == Shape::Type::Box) return boxBox(a, b, out);
            return boxPlane(a, b, out);
        default:
            return false;  // plane vs plane
    }
}

std::vector<std::pair<std::size_t, std::size_t>> broadphasePairs(const World& world) {
    struct Entry {
        std::size_t index;
        Aabb box;
    };
    std::vector<Entry> entries;
    for (std::size_t i = 0; i < world.bodyCount(); ++i) {
        const Body& b = world.body(i);
        if (b.shape.type == Shape::Type::None) continue;
        entries.push_back({i, computeAabb(b)});
    }
    std::sort(entries.begin(), entries.end(), [](const Entry& l, const Entry& r) {
        if (l.box.min.x != r.box.min.x) return l.box.min.x < r.box.min.x;
        return l.index < r.index;
    });

    std::vector<std::pair<std::size_t, std::size_t>> pairs;
    for (std::size_t i = 0; i < entries.size(); ++i) {
        for (std::size_t j = i + 1; j < entries.size() && entries[j].box.min.x <= entries[i].box.max.x; ++j) {
            std::size_t ia = entries[i].index, ib = entries[j].index;
            if (world.body(ia).isStatic() && world.body(ib).isStatic()) continue;
            if (!entries[i].box.overlaps(entries[j].box)) continue;
            pairs.emplace_back(std::min(ia, ib), std::max(ia, ib));
        }
    }
    std::sort(pairs.begin(), pairs.end());
    return pairs;
}

namespace {

// Distance along the (unit) ray to the body's surface, if it is hit. Fills the normal.
bool rayBody(const Body& b, const Vec3& o, const Vec3& d, Real maxDistance, Real& t, Vec3& normal) {
    switch (b.shape.type) {
        case Shape::Type::Sphere: {
            Vec3 oc = o - b.position;
            Real r = b.shape.radius;
            Real c = dot(oc, oc) - r * r;
            if (c <= 0) { t = 0; normal = -d; return true; }  // starts inside
            Real h = dot(oc, d);
            Real disc = h * h - c;
            if (h > 0 || disc < 0) return false;  // pointing away, or missing
            t = -h - std::sqrt(disc);
            normal = normalized(oc + d * t);
            return t <= maxDistance;
        }
        case Shape::Type::Box: {
            Mat3 inv = b.orientation.toMat3().transposed();
            Vec3 lo = inv * (o - b.position), ld = inv * d;
            Real tmin = -std::numeric_limits<Real>::infinity(), tmax = std::numeric_limits<Real>::infinity();
            int axisIn = 0;
            Real signIn = 1;
            for (int k = 0; k < 3; ++k) {
                Real h = b.shape.halfExtents[k], oc = lo[k], dk = ld[k];
                if (std::fabs(dk) < 1e-12) {
                    if (std::fabs(oc) > h) return false;
                    continue;
                }
                Real t1 = (-h - oc) / dk, t2 = (h - oc) / dk;
                Real sgn = -1;  // entering through the negative face if t1 is the nearer
                if (t1 > t2) { std::swap(t1, t2); sgn = 1; }
                if (t1 > tmin) { tmin = t1; axisIn = k; signIn = sgn; }
                tmax = std::min(tmax, t2);
                if (tmin > tmax) return false;
            }
            if (tmax < 0) return false;
            if (tmin < 0) { t = 0; normal = -d; return true; }  // starts inside
            t = tmin;
            Vec3 local{0, 0, 0};
            if (axisIn == 0) local.x = signIn; else if (axisIn == 1) local.y = signIn; else local.z = signIn;
            normal = b.orientation.toMat3() * local;
            return t <= maxDistance;
        }
        case Shape::Type::Plane: {
            Real denom = dot(b.shape.normal, d);
            if (denom >= -1e-12) return false;
            t = dot(b.position - o, b.shape.normal) / denom;
            normal = b.shape.normal;
            return t >= 0 && t <= maxDistance;
        }
        default:
            return false;
    }
}

}  // namespace

bool raycast(const World& world, const Vec3& origin, const Vec3& direction, Real maxDistance, RayHit& hit) {
    Vec3 d = normalized(direction);
    if (lengthSq(d) == 0) return false;
    bool any = false;
    Real best = maxDistance;
    for (std::size_t i = 0; i < world.bodyCount(); ++i) {
        Real t;
        Vec3 n;
        if (rayBody(world.body(i), origin, d, best, t, n) && (t < best || !any)) {
            best = t;
            hit = {i, t, origin + d * t, n};
            any = true;
        }
    }
    return any;
}

std::vector<Manifold> detectCollisions(const World& world) {
    std::vector<Manifold> result;
    for (const auto& [ia, ib] : broadphasePairs(world)) {
        Manifold m;
        if (collide(world.body(ia), world.body(ib), m)) {
            m.a = ia;
            m.b = ib;
            result.push_back(m);
        }
    }
    return result;
}

}  // namespace spe
