#include "spe/capi.h"

#include <vector>

#include "spe/collision.hpp"
#include "spe/world.hpp"

struct spe_world {
    spe::World world;
    std::vector<double> state;     // 13 doubles per body
    std::vector<double> contacts;  // 6 doubles per contact point
    std::vector<double> joints;    // 6 doubles per joint
    int contactCount = 0;
    mutable double ray[8] = {0, 0, 0, 0, 0, 0, 0, 0};  // result of the last spe_raycast

    void refresh() {
        state.resize(world.bodyCount() * 13);
        for (std::size_t i = 0; i < world.bodyCount(); ++i) {
            const spe::Body& b = world.body(i);
            double* s = &state[i * 13];
            s[0] = b.position.x; s[1] = b.position.y; s[2] = b.position.z;
            s[3] = b.orientation.w; s[4] = b.orientation.x; s[5] = b.orientation.y; s[6] = b.orientation.z;
            s[7] = b.velocity.x; s[8] = b.velocity.y; s[9] = b.velocity.z;
            s[10] = b.angularVelocity.x; s[11] = b.angularVelocity.y; s[12] = b.angularVelocity.z;
        }
        contacts.clear();
        contactCount = 0;
        for (const spe::Manifold& m : world.contacts())
            for (int i = 0; i < m.count; ++i) {
                const spe::Contact& c = m.contacts[i];
                const double v[6] = {c.point.x, c.point.y, c.point.z, c.normal.x, c.normal.y, c.normal.z};
                contacts.insert(contacts.end(), v, v + 6);
                ++contactCount;
            }
        joints.resize(world.jointCount() * 6);
        for (std::size_t k = 0; k < world.jointCount(); ++k) {
            spe::Vec3 p = world.jointAnchor(k, 0), q = world.jointAnchor(k, 1);
            double* j = &joints[k * 6];
            j[0] = p.x; j[1] = p.y; j[2] = p.z; j[3] = q.x; j[4] = q.y; j[5] = q.z;
        }
    }
    int add(const spe::Body& b) {
        int id = static_cast<int>(world.addBody(b));
        refresh();
        return id;
    }
};

using spe::Vec3;

extern "C" {

spe_world* spe_world_create(void) { return new spe_world(); }
void spe_world_destroy(spe_world* w) { delete w; }

void spe_set_gravity(spe_world* w, double x, double y, double z) { w->world.gravity = {x, y, z}; }
void spe_step(spe_world* w, double dt) {
    w->world.step(dt);
    w->refresh();
}

int spe_add_sphere(spe_world* w, double mass, double radius, double x, double y, double z) {
    if (mass <= 0) {
        spe::Body b = spe::makeStatic({x, y, z});
        b.shape = spe::Shape::sphere(radius);
        return w->add(b);
    }
    return w->add(spe::makeSphere(mass, radius, {x, y, z}));
}

int spe_add_box(spe_world* w, double mass, double sx, double sy, double sz, double x, double y, double z) {
    if (mass <= 0) return w->add(spe::makeStaticBox({sx, sy, sz}, {x, y, z}));
    return w->add(spe::makeBox(mass, {sx, sy, sz}, {x, y, z}));
}

int spe_add_plane(spe_world* w, double px, double py, double pz, double nx, double ny, double nz) {
    return w->add(spe::makePlane({px, py, pz}, {nx, ny, nz}));
}

int spe_add_anchor(spe_world* w, double x, double y, double z) { return w->add(spe::makeStatic({x, y, z})); }

int spe_body_count(const spe_world* w) { return static_cast<int>(w->world.bodyCount()); }

void spe_set_material(spe_world* w, int body, double friction, double restitution) {
    w->world.body(static_cast<std::size_t>(body)).friction = friction;
    w->world.body(static_cast<std::size_t>(body)).restitution = restitution;
}
void spe_set_damping(spe_world* w, int body, double linear, double angular) {
    w->world.body(static_cast<std::size_t>(body)).linearDamping = linear;
    w->world.body(static_cast<std::size_t>(body)).angularDamping = angular;
}
void spe_set_position(spe_world* w, int body, double x, double y, double z) {
    w->world.body(static_cast<std::size_t>(body)).position = {x, y, z};
    w->refresh();
}
void spe_set_orientation(spe_world* w, int body, double qw, double qx, double qy, double qz) {
    w->world.body(static_cast<std::size_t>(body)).orientation = spe::Quat{qw, qx, qy, qz}.normalized();
    w->refresh();
}
void spe_set_velocity(spe_world* w, int body, double x, double y, double z) {
    w->world.body(static_cast<std::size_t>(body)).velocity = {x, y, z};
}
void spe_set_angular_velocity(spe_world* w, int body, double x, double y, double z) {
    w->world.body(static_cast<std::size_t>(body)).angularVelocity = {x, y, z};
}
void spe_apply_force(spe_world* w, int body, double fx, double fy, double fz) {
    w->world.body(static_cast<std::size_t>(body)).applyForce({fx, fy, fz});
}
void spe_apply_force_at(spe_world* w, int body, double fx, double fy, double fz, double px, double py, double pz) {
    w->world.body(static_cast<std::size_t>(body)).applyForceAtPoint({fx, fy, fz}, {px, py, pz});
}

int spe_add_ball_socket(spe_world* w, int a, int b, double x, double y, double z) {
    int id = static_cast<int>(w->world.addBallSocket(static_cast<std::size_t>(a), static_cast<std::size_t>(b), {x, y, z}));
    w->refresh();
    return id;
}
int spe_add_distance(spe_world* w, int a, int b, double ax, double ay, double az, double bx, double by, double bz) {
    int id = static_cast<int>(
        w->world.addDistance(static_cast<std::size_t>(a), static_cast<std::size_t>(b), {ax, ay, az}, {bx, by, bz}));
    w->refresh();
    return id;
}
int spe_add_spring(spe_world* w, int a, int b, double ax, double ay, double az, double bx, double by, double bz,
                   double restLength, double frequencyHz, double dampingRatio) {
    int id = static_cast<int>(w->world.addSpring(static_cast<std::size_t>(a), static_cast<std::size_t>(b), {ax, ay, az},
                                                 {bx, by, bz}, restLength, frequencyHz, dampingRatio));
    w->refresh();
    return id;
}
int spe_joint_count(const spe_world* w) { return static_cast<int>(w->world.jointCount()); }
const double* spe_joint_points(const spe_world* w) { return w->joints.data(); }

const double* spe_state(const spe_world* w) { return w->state.data(); }

int spe_contact_count(const spe_world* w) { return w->contactCount; }
const double* spe_contacts(const spe_world* w) { return w->contacts.data(); }

int spe_raycast(const spe_world* w, double ox, double oy, double oz, double dx, double dy, double dz,
                double maxDistance) {
    spe::RayHit hit;
    if (!spe::raycast(w->world, {ox, oy, oz}, {dx, dy, dz}, maxDistance, hit)) return 0;
    w->ray[0] = static_cast<double>(hit.body);
    w->ray[1] = hit.distance;
    w->ray[2] = hit.point.x; w->ray[3] = hit.point.y; w->ray[4] = hit.point.z;
    w->ray[5] = hit.normal.x; w->ray[6] = hit.normal.y; w->ray[7] = hit.normal.z;
    return 1;
}
const double* spe_ray_result(const spe_world* w) { return w->ray; }

double spe_kinetic_energy(const spe_world* w) { return w->world.kineticEnergy(); }

}  // extern "C"
