#ifndef PCORE_API_H
#define PCORE_API_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef _WIN32
  #ifdef PCORE_BUILD_DLL
    #define PCORE_API __declspec(dllexport)
  #elif defined(PCORE_USE_DLL)
    #define PCORE_API __declspec(dllimport)
  #else
    #define PCORE_API
  #endif
#else
  #define PCORE_API
#endif

#ifdef __cplusplus
extern "C" {
#endif

typedef struct PCoreWorld PCoreWorld;

#ifndef PCORE_FIELD_BRIDGE_TYPES_DEFINED
#define PCORE_FIELD_BRIDGE_TYPES_DEFINED
typedef struct { double x, y, z; } PCoreVec3;
#endif
typedef struct { double w, x, y, z; } PCoreQuat;

typedef struct {
    PCoreVec3 min;
    PCoreVec3 max;
} PCoreAABBInfo;

/* Pluggable memory allocator. user is passed back verbatim to both hooks.
   Only alloc / free: every engine heap allocation is "alloc once at build, free the whole block at
   destroy"; nothing ever needs to grow in place (an unused realloc would only be dead API). */
typedef struct {
    void* user;
    void* (*alloc)(void* user, size_t size);
    void  (*free)(void* user, void* ptr);
} PCoreAllocatorSpec;

/* Monotonic microsecond clock hook: returns increasing microseconds (absolute value is meaningless,
   only deltas matter). */
typedef double (*PCoreClockFn)(void* ctx);

typedef struct {
    int body_a;
    int body_b;
    int plane_idx;
    PCoreVec3 normal;
    PCoreVec3 contact_point;
    double penetration;
    double normal_impulse;
} PCoreContactInfo;

/* Contact lifecycle event (Batch TA). Identical to the guarded block in pcore_types.h: the public
   header must stay self-contained, and internal headers must not include this one. */
#ifndef PCORE_CONTACT_EVENT_TYPES_DEFINED
#define PCORE_CONTACT_EVENT_TYPES_DEFINED
typedef enum {
    PCORE_CONTACT_BEGIN = 0,
    PCORE_CONTACT_END = 1
} PCoreContactPhase;

typedef struct {
    PCoreContactPhase phase;
    int body_a;
    int body_b;    /* -1 when the other side is a plane */
    int plane_idx; /* -1 when the other side is a body */
} PCoreContactEvent;

typedef void (*PCoreContactEventFn)(const PCoreContactEvent* ev, void* ctx);
#endif /* PCORE_CONTACT_EVENT_TYPES_DEFINED */

typedef struct {
    bool hit;
    int body_id;
    int plane_id;
    PCoreVec3 point;
    PCoreVec3 normal;
    double distance;
} PCoreRayHitInfo;

/* One drawable part of a rigid body. A compound is split into several parts, each with its own local position.
   points/edges point into SDK-owned data, valid until that shape is destroyed - do not free. */
typedef struct {
    int shape;            /* 0 sphere / 1 box / 2 capsule / 4 convex hull */
    PCoreVec3 local_pos;  /* relative to the parent body (always 0 for single bodies) */
    PCoreVec3 half_ext;   /* used by sphere/box/capsule */
    const double* points; /* 3 * point_count, part-local coords; NULL unless convex */
    int point_count;
    const int* edges;     /* 2 * edge_count, vertex indices; NULL unless convex */
    int edge_count;
    /* Child orientation inside a compound (identity {1,0,0,0} for single bodies and for
       compounds built through the old create_compound_shape entry point).
       Appended at the END on purpose: the first seven fields keep their offsets, so existing
       callers that only read shape/local_pos/half_ext stay source- and ABI-compatible. */
    PCoreQuat local_rot;
} PCoreRenderPart;

// World lifecycle & stepping
PCORE_API PCoreWorld* pcore_sdk_create_world(double gravity, double medium_density);
/* Create a world with a custom memory allocator: spec == NULL is the same as pcore_sdk_create_world.
   Every heap allocation inside the world (shape vertices/planes, mesh triangles and BVH, lazy debug
   edge tables) plus PCoreWorld itself goes through these hooks; alloc / free must both be given. */
PCORE_API PCoreWorld* pcore_sdk_create_world_ex(double gravity, double medium_density,
                                               const PCoreAllocatorSpec* allocator);
PCORE_API void        pcore_sdk_world_init(PCoreWorld* w, double gravity, double medium_density);
PCORE_API void        pcore_sdk_destroy_world(PCoreWorld* w);
PCORE_API void        pcore_sdk_step(PCoreWorld* w, double dt, int sub_steps, int solver_iterations);
/* Inject a monotonic microsecond clock (for the profiler). now_us == NULL falls back to the platform default. */
PCORE_API void        pcore_sdk_set_clock(PCoreWorld* w, PCoreClockFn now_us, void* ctx);

// Per-world material & surface interaction tables
PCORE_API void pcore_sdk_init_tables(PCoreWorld* w);
PCORE_API void pcore_sdk_register_material(PCoreWorld* w, int id, double e, double mu, double cd1, double cd2, double rot_drag);
PCORE_API void pcore_sdk_set_pair(PCoreWorld* w, int id_a, int id_b, double e, double mu);

// Atomic rigid bodies, filters & CCD
PCORE_API int  pcore_sdk_add_sphere(PCoreWorld* w, PCoreVec3 pos, double radius, double mass, int mat_id);
PCORE_API int  pcore_sdk_add_capsule(PCoreWorld* w, PCoreVec3 pos, double radius, double half_height, double mass, int mat_id);
PCORE_API int  pcore_sdk_add_box(PCoreWorld* w, PCoreVec3 pos, PCoreVec3 half_extents, double mass, int mat_id);
PCORE_API int  pcore_sdk_add_plane(PCoreWorld* w, PCoreVec3 point, PCoreVec3 normal, int mat_id);
PCORE_API void pcore_sdk_set_collision_filter(PCoreWorld* w, int body_id, uint32_t category_bits, uint32_t mask_bits);
PCORE_API void pcore_sdk_set_ccd(PCoreWorld* w, int body_id, double motion_threshold);

// Atomic constraints & softness / limits / motors
PCORE_API int  pcore_sdk_add_ball_joint(PCoreWorld* w, int body_a, int body_b, PCoreVec3 anchor_a, PCoreVec3 anchor_b);
PCORE_API int  pcore_sdk_add_distance_joint(PCoreWorld* w, int body_a, int body_b, PCoreVec3 anchor_a, PCoreVec3 anchor_b, double rest_len);
PCORE_API int  pcore_sdk_add_hinge_joint(PCoreWorld* w, int body_a, int body_b, PCoreVec3 anchor_a, PCoreVec3 anchor_b, PCoreVec3 axis_a, PCoreVec3 axis_b);
PCORE_API int  pcore_sdk_add_slider_joint(PCoreWorld* w, int body_a, int body_b, PCoreVec3 anchor_a, PCoreVec3 anchor_b, PCoreVec3 axis_a, PCoreVec3 axis_b, double rest_offset);
PCORE_API void pcore_sdk_set_joint_softness(PCoreWorld* w, int joint_id, double freq_hz, double damping, bool tension_only);
PCORE_API void pcore_sdk_set_joint_limit(PCoreWorld* w, int joint_id, bool enable, double lower_limit, double upper_limit);
PCORE_API void pcore_sdk_set_joint_collide_connected(PCoreWorld* w, int joint_id, bool enable);
/* T2.4 -- general 6-DOF joint. Axis convention: 0..2 = A-frame X/Y/Z translation (metres),
   3..5 = A-frame X/Y/Z rotation (radians). A locked axis is just limit [0,0]. */
PCORE_API int  pcore_sdk_add_6dof_joint(PCoreWorld* w, int body_a, int body_b,
                                        PCoreVec3 anchor_a, PCoreVec3 anchor_b,
                                        PCoreQuat frame_a, PCoreQuat frame_b);
PCORE_API void pcore_sdk_set_6dof_axis_limit(PCoreWorld* w, int joint_id, int axis, bool enable, double lower, double upper);
PCORE_API void pcore_sdk_set_6dof_axis_soft(PCoreWorld* w, int joint_id, int axis, double frequency_hz, double damping_ratio);
PCORE_API void pcore_sdk_set_6dof_axis_drive(PCoreWorld* w, int joint_id, int axis, bool enable,
                                             double target_pos, double target_vel,
                                             double stiffness, double damping, double max_impulse);
PCORE_API void pcore_sdk_set_joint_motor(PCoreWorld* w, int joint_id, bool enable, double motor_speed, double max_motor_force);
/* T2.1/T2.2 -- ball-socket swing (cone) and twist limits. The reference axis pair defines both the
   centre of the swing cone and the twist axis. Both limits are opt-in: leaving them false keeps the
   plain ball joint bit-identical. Angles are radians. */
PCORE_API void pcore_sdk_set_ball_joint_limit(PCoreWorld* w, int joint_id,
                                             bool enable_cone, double cone_max_angle,
                                             bool enable_twist, double twist_lower, double twist_upper,
                                             PCoreVec3 ref_axis_a, PCoreVec3 ref_axis_b);
/* T2.3 -- target-orientation PD drive. target_rot is body B's orientation expressed in body A's
   frame (so it follows A). max_impulse is an angular impulse cap in N*m*s; the equivalent torque cap
   is max_impulse / dt. Velocity layer only: with frequency_hz > 0 the position solver keeps the
   soft constraint and the drive never fights it. */
PCORE_API void pcore_sdk_set_ball_joint_drive(PCoreWorld* w, int joint_id, bool enable,
                                              PCoreQuat target_rot, double stiffness,
                                              double damping, double max_impulse);

// State query & atomic force/impulse
PCORE_API void   pcore_sdk_apply_impulse(PCoreWorld* w, int body_id, PCoreVec3 impulse, PCoreVec3 world_offset);
PCORE_API void   pcore_sdk_apply_force(PCoreWorld* w, int body_id, PCoreVec3 force, PCoreVec3 world_offset);
PCORE_API void   pcore_sdk_apply_torque(PCoreWorld* w, int body_id, PCoreVec3 torque);
PCORE_API void   pcore_sdk_set_momentum(PCoreWorld* w, int body_id, PCoreVec3 mom);
PCORE_API void   pcore_sdk_set_mass(PCoreWorld* w, int body_id, double mass);
PCORE_API void   pcore_sdk_set_rotation(PCoreWorld* w, int body_id, PCoreQuat rot);
PCORE_API double pcore_sdk_get_mass(const PCoreWorld* w, int body_id);
/* Read-only material lookups. Purpose: let an extension (optics, acoustics, ...) map a raycast
   hit to the caller's own per-material table without ever seeing PCoreBody.
   Both return -1 for an invalid id, and both are pure reads: no state change, no step impact. */
PCORE_API int    pcore_sdk_get_body_material(const PCoreWorld* w, int body_id);
PCORE_API int    pcore_sdk_get_plane_material(const PCoreWorld* w, int plane_id);
PCORE_API int    pcore_sdk_get_body_count(const PCoreWorld* w);
PCORE_API bool   pcore_sdk_get_transform(const PCoreWorld* w, int body_id, PCoreVec3* out_pos, PCoreQuat* out_rot);
PCORE_API bool   pcore_sdk_get_body_render_data(const PCoreWorld* w, int body_id, int* out_shape, PCoreVec3* out_pos, PCoreQuat* out_rot, PCoreVec3* out_half_ext);
PCORE_API int    pcore_sdk_get_body_render_parts(const PCoreWorld* w, int body_id, PCoreRenderPart* out_parts, int max_parts);
PCORE_API bool   pcore_sdk_get_body_aabb(const PCoreWorld* w, int body_id, PCoreAABBInfo* out_aabb);
PCORE_API int    pcore_sdk_get_contact_count(const PCoreWorld* w);
PCORE_API bool   pcore_sdk_get_contact(const PCoreWorld* w, int index, PCoreContactInfo* out_info);

/* ---- per-body policy overrides (Batch TA) ----
   All of these default to the previous behaviour, so a world that never calls them is bit-identical.
   allow_sleep: false keeps this body simulating forever; its island may still fall asleep.
   gravity_scale: multiplies **uniform** gravity only (never inverse-square sources).
   damping: < 0 keeps the material drag path; >= 0 overrides it with k_eff [N*s/m] / gamma [1/s]. */
PCORE_API void   pcore_sdk_set_body_allow_sleep(PCoreWorld* w, int body_id, bool allow_sleep);
PCORE_API void   pcore_sdk_set_body_gravity_scale(PCoreWorld* w, int body_id, double scale);
PCORE_API void   pcore_sdk_set_body_damping(PCoreWorld* w, int body_id,
                                            double linear_damping, double angular_damping);
/* Contact begin/end events. fn == NULL disables the whole path (one pointer test in the hot loop). */
PCORE_API void   pcore_sdk_set_contact_listener(PCoreWorld* w, PCoreContactEventFn fn, void* ctx);

// Geometric queries
PCORE_API bool pcore_sdk_raycast(const PCoreWorld* w, PCoreVec3 origin, PCoreVec3 dir, double max_dist, uint32_t layer_mask, PCoreRayHitInfo* out_hit);
PCORE_API int  pcore_sdk_overlap_sphere(const PCoreWorld* w, PCoreVec3 center, double radius, uint32_t layer_mask, int* out_body_ids, int max_results);
PCORE_API int  pcore_sdk_overlap_aabb(const PCoreWorld* w, PCoreAABBInfo box, uint32_t layer_mask, int* out_body_ids, int max_results);

// Step profiler (seven sub-stages, microseconds)
typedef struct {
    double t_gravity;
    double t_integrate;
    double t_broadphase;
    double t_narrowphase;
    double t_vel_solver;
    double t_pos_solver;
    double t_sleep;
} PCoreStepStatsInfo;

PCORE_API void pcore_sdk_set_step_profiling(PCoreWorld* w, bool enable);
PCORE_API bool pcore_sdk_get_step_stats(const PCoreWorld* w, PCoreStepStatsInfo* out_stats);

/* Inverse-square gravity sources moved out of the microkernel: their seven entry points are
   declared in addons/gravity/pcore_gravity_api.h. The core keeps only the PCoreIntegratorOps
   policy slot the stepping pipeline always consulted. */

// Shared Collision Shape, Mesh Assets
PCORE_API int  pcore_sdk_create_sphere_shape(PCoreWorld* w, double radius);
PCORE_API int  pcore_sdk_create_box_shape(PCoreWorld* w, PCoreVec3 half_extents);
PCORE_API int  pcore_sdk_create_capsule_shape(PCoreWorld* w, double radius, double half_height);
PCORE_API int  pcore_sdk_create_mesh_shape(PCoreWorld* w, const PCoreVec3* vertices, int vertex_count, const int* indices, int index_count);
PCORE_API int  pcore_sdk_create_convex_shape(PCoreWorld* w, const PCoreVec3* vertices, int vertex_count);
PCORE_API int  pcore_sdk_create_compound_shape(PCoreWorld* w, const int* child_shape_ids, const PCoreVec3* local_positions, const double* weights, int child_count);
/* With child orientations (PCoreQuat, may be NULL = all identity). Zero quaternions degrade to identity inside. */
PCORE_API int  pcore_sdk_create_compound_shape_ex(PCoreWorld* w, const int* child_shape_ids, const PCoreVec3* local_positions,
                                                  const PCoreQuat* local_rotations, const double* weights, int child_count);
PCORE_API bool pcore_sdk_destroy_shape(PCoreWorld* w, int shape_id);

// Instance creation & slot recycling
PCORE_API int  pcore_sdk_add_body_with_shape(PCoreWorld* w, int shape_id, PCoreVec3 pos, double mass, int mat_id);
PCORE_API bool pcore_sdk_remove_body(PCoreWorld* w, int body_id);
PCORE_API bool pcore_sdk_remove_joint(PCoreWorld* w, int joint_id);

// Direct state read/write (teleport / velocity introspection)
/* Teleport. Updates the AABB and the query tree immediately, wakes the body, and drops every
   contact / separation-axis cache entry recorded for the old pose, so the next raycast already
   sees the new position and the next solve does not push the body out of a stale contact. */
PCORE_API void pcore_sdk_set_position(PCoreWorld* w, int body_id, PCoreVec3 pos);
/* Read-only velocities. Linear = momentum / mass, angular = I^-1 * L in world space.
   Static bodies and sleeping bodies report zero (a sleeping island has no velocity by definition).
   Either output pointer may be NULL. Returns false for an invalid body id. */
PCORE_API bool pcore_sdk_get_velocity(const PCoreWorld* w, int body_id, PCoreVec3* out_lin_vel, PCoreVec3* out_ang_vel);
/* Sets world-space angular momentum (I^-1 * L); a non-zero value wakes the body. */
PCORE_API void pcore_sdk_set_angular_momentum(PCoreWorld* w, int body_id, PCoreVec3 ang_mom);

// Analytic function surface terrain: y = f(x, z), Y up
/* Height callback. Receives **world** (x, z) and returns the **world** y of the sheet.
   grad_fn may be NULL (engine falls back to a central difference, step 1e-5 m).
   domain_fn is the inequality predicate (true = on the surface, false = clipped hole); NULL means
   the whole rectangle is valid. bounds_min / bounds_max are the local clip rectangle:
   x/z relative to the body position, y the accepted height band relative to the body position.
   Surfaces are always static (mass forced to 0) and cannot be rotated. */
typedef double (*PCoreSurfaceHeightFn)(double x, double z, void* ctx);
typedef void   (*PCoreSurfaceGradFn)(double x, double z, double* out_dhdx, double* out_dhdz, void* ctx);
typedef bool   (*PCoreSurfaceDomainFn)(double x, double z, void* ctx);
PCORE_API int  pcore_sdk_create_func_surface_shape(PCoreWorld* w, PCoreSurfaceHeightFn height_fn,
                                                  PCoreSurfaceGradFn grad_fn, PCoreSurfaceDomainFn domain_fn,
                                                  void* ctx, PCoreVec3 bounds_min, PCoreVec3 bounds_max);

// Custom 3D spatial force fields
/* F(body_id, pos, vel, mass, sim_time, ctx) -> force [N]. Applied to every awake/active dynamic
   body whose category_bits intersect layer_mask. A field force above the wake threshold wakes a
   sleeping body, so "field on, nothing moves" cannot happen. sim_time is accumulated simulation
   time (cleared by world init), never wall-clock. */
#ifndef PCORE_FORCE_FIELD_FN_DEFINED
#define PCORE_FORCE_FIELD_FN_DEFINED
typedef PCoreVec3 (*PCoreForceFieldFn)(int body_id, PCoreVec3 pos, PCoreVec3 vel, double mass, double sim_time, void* ctx);
#endif
/* Returns the field id (>= 0), or -1 when the 16 slots are full. */
PCORE_API int  pcore_sdk_add_force_field(PCoreWorld* w, PCoreForceFieldFn fn, void* ctx, uint32_t layer_mask);
PCORE_API bool pcore_sdk_remove_force_field(PCoreWorld* w, int field_id);
/* Drops every field; the stepping hot path then returns on its first compare again. */
PCORE_API void pcore_sdk_clear_force_fields(PCoreWorld* w);

#ifdef __cplusplus
}
#endif

#endif
