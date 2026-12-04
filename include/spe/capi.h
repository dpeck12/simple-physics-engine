/* A flat C interface to the engine, for WebAssembly (and any other language that can call C).
 *
 * Everything is plain numbers and integer ids. Bodies and joints are numbered in the order they are added.
 * Array results are read through pointers into memory owned by the world; they stay valid until the next
 * call that changes the world (step, add body) and must not be freed.
 *
 * Body state layout (spe_state): 13 doubles per body:
 *   position x y z, orientation w x y z, velocity x y z, angular velocity x y z
 */
#ifndef SPE_CAPI_H
#define SPE_CAPI_H

#ifdef __cplusplus
extern "C" {
#endif

#if defined(__EMSCRIPTEN__)
#include <emscripten.h>
#define SPE_API EMSCRIPTEN_KEEPALIVE
#else
#define SPE_API
#endif

typedef struct spe_world spe_world;

SPE_API spe_world* spe_world_create(void);
SPE_API void spe_world_destroy(spe_world* w);

SPE_API void spe_set_gravity(spe_world* w, double x, double y, double z);
/* Advance by dt seconds. Refreshes the state, contact and joint arrays. */
SPE_API void spe_step(spe_world* w, double dt);

/* Adding bodies. Each returns the new body's id. A mass of 0 or less makes a static body. */
SPE_API int spe_add_sphere(spe_world* w, double mass, double radius, double x, double y, double z);
SPE_API int spe_add_box(spe_world* w, double mass, double sizeX, double sizeY, double sizeZ, double x, double y, double z);
SPE_API int spe_add_plane(spe_world* w, double px, double py, double pz, double nx, double ny, double nz);
/* A body with no shape: use it as the "world" end of a joint. */
SPE_API int spe_add_anchor(spe_world* w, double x, double y, double z);

SPE_API int spe_body_count(const spe_world* w);
SPE_API void spe_set_material(spe_world* w, int body, double friction, double restitution);
SPE_API void spe_set_damping(spe_world* w, int body, double linear, double angular);
SPE_API void spe_set_position(spe_world* w, int body, double x, double y, double z);
/* Orientation as a quaternion (w x y z); it is normalised for you. */
SPE_API void spe_set_orientation(spe_world* w, int body, double qw, double qx, double qy, double qz);
SPE_API void spe_set_velocity(spe_world* w, int body, double x, double y, double z);
SPE_API void spe_set_angular_velocity(spe_world* w, int body, double x, double y, double z);
/* Forces are cleared at the end of every step, so apply them before each step. */
SPE_API void spe_apply_force(spe_world* w, int body, double fx, double fy, double fz);
SPE_API void spe_apply_force_at(spe_world* w, int body, double fx, double fy, double fz, double px, double py, double pz);

/* Joints. Anchors are world-space points at the time of the call. Each returns the joint id. */
SPE_API int spe_add_ball_socket(spe_world* w, int a, int b, double x, double y, double z);
SPE_API int spe_add_distance(spe_world* w, int a, int b, double ax, double ay, double az, double bx, double by, double bz);
SPE_API int spe_add_spring(spe_world* w, int a, int b, double ax, double ay, double az, double bx, double by, double bz,
                           double restLength, double frequencyHz, double dampingRatio);
SPE_API int spe_joint_count(const spe_world* w);
/* Joint ends in world space: 6 doubles per joint (end a xyz, end b xyz). */
SPE_API const double* spe_joint_points(const spe_world* w);

SPE_API const double* spe_state(const spe_world* w);

/* Contacts from the last step: 6 doubles each (point xyz, normal xyz). */
SPE_API int spe_contact_count(const spe_world* w);
SPE_API const double* spe_contacts(const spe_world* w);

/* Ray cast. Returns 1 on a hit, 0 otherwise. On a hit, spe_ray_result gives 8 doubles:
 * body id, distance, point xyz, normal xyz. */
SPE_API int spe_raycast(const spe_world* w, double ox, double oy, double oz, double dx, double dy, double dz,
                        double maxDistance);
SPE_API const double* spe_ray_result(const spe_world* w);

/* Total kinetic energy, for checks. */
SPE_API double spe_kinetic_energy(const spe_world* w);

#ifdef __cplusplus
}
#endif

#endif
