#ifndef PCORE_TYPES_H
#define PCORE_TYPES_H

#include <stdbool.h>
#include <stdint.h>

#include "pcore_config.h"

#define PCORE_MAX_MATERIALS 32
#define PCORE_PAIR_TABLE_SIZE ((PCORE_MAX_MATERIALS * (PCORE_MAX_MATERIALS + 1)) / 2)
#define PCORE_MAX_SHAPES 128
#define PCORE_MAX_COMPOUND_CHILDREN 16
#define PCORE_MAX_PLANES 32
#define PCORE_MAX_JOINTS 256
#define PCORE_MAX_GRAVITY_SOURCES 64
#define PCORE_MAX_MANIFOLD_POINTS 4

typedef struct
{
    double x, y, z;
} Vec3;

typedef struct
{
    double w, x, y, z;
} Quat;

typedef struct
{
    Vec3 min;
    Vec3 max;
} PCoreAABB;

typedef enum
{
    PCORE_SHAPE_SPHERE = 0,
    PCORE_SHAPE_BOX = 1,
    PCORE_SHAPE_CAPSULE = 2,
    PCORE_SHAPE_MESH = 3,
    PCORE_SHAPE_CONVEX = 4,
    PCORE_SHAPE_COMPOUND = 5,
    /* Analytic height field y = f(x, z). The value is a permanent part of the ABI even when
       PCORE_ENABLE_SURFACE is 0: the enum is what callers pass around, and renumbering it
       later would silently turn a "terrain" into something else. With the switch off the
       dispatch table for this slot stays empty, so such a body simply never collides. */
    PCORE_SHAPE_FUNC_SURFACE = 6
} PCoreShape;

#if PCORE_ENABLE_SURFACE
/* --- analytic surface callbacks, internal (double x, z) flavour ---
   Public header exposes the same three signatures under different names
   (PCoreSurfaceHeightFn / ...GradFn / ...DomainFn), because the SDK boundary never hands out
   internal types. Height is the **world-space** y at world (x, z); the domain predicate returns
   true when that point is part of the surface (false = hole / clipped away). */
typedef double (*PCoreSurfaceHeightHook)(double x, double z, void *ctx);
typedef void (*PCoreSurfaceGradHook)(double x, double z, double *out_dhdx, double *out_dhdz, void *ctx);
typedef bool (*PCoreSurfaceDomainHook)(double x, double z, void *ctx);
#endif

/* The custom force-field slot / pool types live in pcore_field.h: they are that module's own
   PODs, and PCoreWorld (pcore_world.h) reaches them by including it. Same for the surface
   callbacks below -- they have to sit next to PCoreShapeAsset because the asset embeds them,
   and pcore_surface.h already includes this header (the reverse would be a cycle). */

typedef struct
{
    Vec3 v0, v1, v2;
    Vec3 normal;
    PCoreAABB aabb;
} PCoreTriangle;

struct PCoreShapeAsset;

typedef struct
{
    int child_shape_id;
    Vec3 local_pos;
    /* Child orientation relative to the parent body (stored normalised; a zero quaternion at
       creation falls back to identity).
       New in commit 4: previously only translation was supported, so a compound mounted at an
       angle was treated as axis-aligned and both inertia and AABB came out wrong. */
    Quat local_rot;
    double mass_weight;
    const struct PCoreShapeAsset *child_asset;
} PCoreCompoundChild;

/* Flat BVH node of the triangle mesh. Internal node: tri_count == 0, left / right_or_first are
   child indices. Leaf node: tri_count > 0, right_or_first is the start index into asset->triangles */
typedef struct
{
    PCoreAABB aabb;
    int left;
    int right_or_first;
    int tri_count;
} PCoreBVHNode;

/* Convex hull face: local-space half space n·x <= offset, n points out of the hull.
   The name deliberately avoids the existing PCorePlane (that one is the world's infinite plane). */
typedef struct
{
    Vec3 normal;
    double offset;
} PCoreConvexPlane;

typedef struct PCoreShapeAsset
{
    bool active;
    int ref_count;
    PCoreShape type;
    double radius;
    Vec3 half_extents;
    PCoreTriangle *triangles;
    int triangle_count;
    PCoreBVHNode *bvh_nodes; /* flat BVH (triangle meshes only) */
    int bvh_node_count;
    Vec3 *convex_verts;
    int convex_vert_count;
    /* Convex hull half-space planes (used by Cyrus-Beck ray clipping); not built for high vertex counts, GJK fallback instead */
    PCoreConvexPlane *convex_planes;
    int convex_plane_count;
    PCoreCompoundChild children[PCORE_MAX_COMPOUND_CHILDREN];
    int child_count;
    /* Local bounding box. Meaning is per shape kind: for the symmetric primitives it is the
       box around the origin, and for FUNC_SURFACE it is the **asymmetric** domain rectangle
       (x/z form the horizontal clip rectangle relative to the body position, y the accepted
       height band relative to the body position). That is exactly why the surface needs its
       own AABB op instead of reusing aabb_oriented. */
    PCoreAABB local_aabb;
#if PCORE_ENABLE_SURFACE
    /* Analytic height field payload (only meaningful when type == PCORE_SHAPE_FUNC_SURFACE).
       func_height is mandatory; func_grad == NULL falls back to a central difference with
       PCORE_SURFACE_FD_STEP; func_domain == NULL means the whole rectangle is valid. */
    PCoreSurfaceHeightHook func_height;
    PCoreSurfaceGradHook func_grad;
    PCoreSurfaceDomainHook func_domain;
    void *func_ctx;
#endif
} PCoreShapeAsset;

typedef struct
{
    double restitution;
    double friction;
    double drag_cd1;
    double drag_cd2;
    double rot_drag;
} PCoreMaterial;

typedef struct
{
    double e;
    double mu;
} PCorePairProp;

/* Public-facing bridge types, shared with pcore_api.h behind one macro.
   Why duplicate instead of include: the public header must stay self-contained, and no internal
   header may include pcore_api.h (that would invert the dependency). Both sides therefore carry
   the identical definition and the first one included wins. */
#ifndef PCORE_FIELD_BRIDGE_TYPES_DEFINED
#define PCORE_FIELD_BRIDGE_TYPES_DEFINED
typedef struct
{
    double x, y, z;
} PCoreVec3;

/* User force-field callback (public flavour). Kept here so the SDK bridge can hold it with its own
   real type instead of casting a function pointer through void(*)(void) -- calling through a cast
   pointer is undefined behaviour (C11 6.3.2.3p8). */
struct PCoreForceFieldSlotTag;
#ifndef PCORE_FORCE_FIELD_FN_DEFINED
#define PCORE_FORCE_FIELD_FN_DEFINED
typedef PCoreVec3 (*PCoreForceFieldFn)(int body_id, PCoreVec3 pos, PCoreVec3 vel, double mass,
                                       double sim_time, void *ctx);
#endif
#endif /* PCORE_FIELD_BRIDGE_TYPES_DEFINED */


/* Contact lifecycle event (Batch TA). The same guarded block also lives in pcore_api.h: the
   public header may not include an internal one, and internal headers may not include the public
   one either, so both sides share the identical definition behind one macro. */
#ifndef PCORE_CONTACT_EVENT_TYPES_DEFINED
#define PCORE_CONTACT_EVENT_TYPES_DEFINED
typedef enum
{
    PCORE_CONTACT_BEGIN = 0,
    PCORE_CONTACT_END = 1
} PCoreContactPhase;

typedef struct
{
    PCoreContactPhase phase;
    int body_a;
    int body_b;    /* -1 when the other side is a plane */
    int plane_idx; /* -1 when the other side is a body */
} PCoreContactEvent;

typedef void (*PCoreContactEventFn)(const PCoreContactEvent *ev, void *ctx);
#endif /* PCORE_CONTACT_EVENT_TYPES_DEFINED */

typedef struct
{
    bool active;
    bool sleeping;
    double sleep_timer;
    int shape_id;
    PCoreShape shape;
    int mat_id;
    uint32_t category_bits;
    uint32_t mask_bits;
    double ccd_motion_threshold;
    Vec3 pos;
    Vec3 mom;
    Vec3 force;
    Quat rot;
    Vec3 ang_mom;
    Vec3 torque;
    /* Pseudo-velocity used by Split Impulse: only pushes penetration apart, cleared at end of
       step, never contaminates mom / ang_mom.
       Translation only -- the angular pseudo-velocity implementation toppled a 5-layer tower in
       300 steps, and that experimental branch has been deleted. */
    Vec3 pseudo_vel;
    double mass;
    double radius;
    Vec3 half_extents;
    Vec3 inv_inertia_b;
    const PCoreShapeAsset *shape_asset;
    PCoreAABB aabb;
    /* ---- per-body policy overrides (Batch TA) ----
       Placed after the hot fields on purpose: the solver loop touches the first cache lines only.
       These are *explicitly* initialised by body_init_policy() in every creation entry point --
       the memset alone cannot express gravity_scale = 1.0 or the -1.0 "use material" sentinels. */
    bool allow_sleep;      /* false = this body never sleeps; its island may still sleep */
    int pad_policy;        /* keeps the doubles below 8-byte aligned without relying on memset */
    double gravity_scale;  /* multiplies **uniform** gravity only; 1.0 = world value */
    double linear_damping; /* < 0 = material drag path; >= 0 = k_eff [N*s/m], tau = m / k_eff */
    double angular_damping;/* < 0 = material rot_drag path; >= 0 = gamma [1/s]; 0 = no damping */
} PCoreBody;

typedef struct
{
    Vec3 point;
    Vec3 normal;
    int mat_id;
} PCorePlane;

/* Inverse-square gravity source: acceleration a = mu * (src - pos) / |src - pos|^3, mu = G*M.
   When body_id >= 0 the source follows that body (mutually attracting N-body mode),
   otherwise the hard-coded pos is used (central-star mode). */
typedef struct
{
    bool active;
    Vec3 pos;
    double mu;
    int body_id;
} PCoreGravitySource;

typedef enum
{
    PCORE_JOINT_BALL = 0,
    PCORE_JOINT_DISTANCE = 1,
    PCORE_JOINT_HINGE = 2,
    PCORE_JOINT_SLIDER = 3,
    PCORE_JOINT_6DOF = 4
} PCoreJointType;

/* T2.4: configuration for a general 6-DOF joint. This lives in a parallel cold array on the world
   (indexed 1:1 with joints[]), NOT inside PCoreJoint's union: stuffing ~280 bytes per joint into the
   union would enlarge every ball / hinge / slider / distance joint and pollute the hot cache lines
   the velocity solver walks every iteration.
   Axis convention: 0..2 = A-frame X/Y/Z translation, 3..5 = A-frame X/Y/Z rotation. */
#define PCORE_6DOF_AXES 6
typedef struct
{
    Quat frame_a; /* joint frame in body A's local space */
    Quat frame_b; /* joint frame in body B's local space */
    double lower[PCORE_6DOF_AXES];
    double upper[PCORE_6DOF_AXES];
    double soft_freq[PCORE_6DOF_AXES];  /* Hz, 0 = rigid */
    double soft_ratio[PCORE_6DOF_AXES]; /* damping ratio, dimensionless */
    double tgt_pos[PCORE_6DOF_AXES];    /* m for 0..2, rad for 3..5 */
    double tgt_vel[PCORE_6DOF_AXES];    /* m/s or rad/s */
    double stiff[PCORE_6DOF_AXES];      /* N/m or N*m/rad */
    double damp[PCORE_6DOF_AXES];       /* N*s/m or N*m*s/rad */
    double max_imp[PCORE_6DOF_AXES];    /* impulse cap per step, 0 = unlimited */
    double acc[PCORE_6DOF_AXES];        /* accumulated impulse per axis */
    unsigned char locked_mask;          /* bit i: axis i is limited / locked */
    unsigned char soft_mask;            /* bit i: axis i uses the soft spring */
    unsigned char drive_mask;           /* bit i: axis i is driven */
} PCoreJoint6DOFData;

typedef struct
{
    bool active;
    PCoreJointType type;
    int body_a;
    int body_b;
    Vec3 local_anchor_a;
    Vec3 local_anchor_b;

    double frequency_hz;
    double damping;
    bool tension_only;

    bool enable_limit;
    double lower_limit;
    double upper_limit;

    bool enable_motor;
    double motor_speed;
    double max_motor_force;
    /* Whether the two jointed bodies still collide with each other (default false = disabled,
       matching behaviour before commit 4).
       The broad phase used to hard-code "skip this pair if it has an active joint". */
    bool collide_connected;

    union
    {
        struct
        {
            double rest_length;
            double acc_j;
        } dist;
        struct
        {
            double acc_j[3];
            /* T2.1/T2.2: swing (cone) + twist limits about a reference axis pair.
               Both default off, so the solver branch is never entered and existing scenes stay
               bit-identical (zero-drift rule). */
            Vec3 local_ref_a;  /* cone centre axis, also the twist axis (body A frame) */
            Vec3 local_ref_b;  /* the same axis in body B's frame */
            bool enable_cone;
            bool enable_twist;
            double cone_max_angle; /* rad, half-angle of the swing cone */
            double twist_lower;    /* rad */
            double twist_upper;    /* rad */
            double acc_cone;       /* accumulated angular impulse on the swing push-back row */
            double acc_twist;      /* accumulated angular impulse about the twist axis */
            /* T2.3: target-orientation PD drive (scheme A). target_rot is B's orientation
               expressed in A's frame, so the target follows A around. */
            Quat target_rot;
            double drive_stiffness;   /* N*m/rad */
            double drive_damping;     /* N*m*s/rad */
            double drive_max_impulse; /* N*m*s, per step clamp on the accumulated drive impulse */
            bool enable_drive;
            Vec3 acc_drive;           /* accumulated drive angular impulse, world space */
        } ball;
        struct
        {
            Vec3 local_axis_a;
            Vec3 local_axis_b;
            Vec3 local_ref_a;
            Vec3 local_ref_b;
            double acc_j[3];
            double acc_motor_j;
            double acc_limit_j;
        } hinge;
        struct
        {
            Vec3 local_axis_a;
            Vec3 local_axis_b;
            /* Orthogonal reference axis recorded at creation: a single-ended slider (body_b == -1)
               needs it to lock all 3 rotational DOF; cross-product error on one axis alone leaves
               2 free spins. */
            Vec3 local_ref_a;
            Vec3 local_ref_b;
            double rest_offset;
            double acc_j[3];
            double acc_motor_j;
            double acc_limit_j;
        } slider;
    } data;
} PCoreJoint;

/* **Hot** contact-point data: read and written on every velocity/position iteration, so it must
   stay compact. 6 doubles = 48 B, not one byte more. */
typedef struct
{
    Vec3 world_pt;
    double penetration;
    double acc_jn;
    double acc_jt1;
    double acc_jt2;
    double acc_push; /* accumulated Split Impulse pseudo-impulse (clamped non-negative, not real momentum) */
} PCoreContactPoint;

/* **Cold** contact-point data: only touched during narrow-phase merging (once per frame), never in
   the solver's hot loop.
   Stored in parallel with the manifold slots (PCoreManifoldMeta); must be moved in sync when slots are compacted. */
typedef struct
{
    /* Local anchors for cross-frame persistence:
       body pair -> one coordinate frame per body; infinite plane -> local_pt_b holds world coordinates.
       Transforming them back to world space next frame tells us whether the contact point still holds. */
    Vec3 local_pt_a;
    Vec3 local_pt_b;
    int feature_id;  /* reserved feature id (-1 means match by distance) */
    int life_frames; /* frames survived, used for debug and ageing stats */
} PCoreContactPointMeta;

typedef struct
{
    int body_a;
    int body_b;
    int plane_idx;
    Vec3 normal;
    Vec3 tangent1;
    Vec3 tangent2;
    PCorePairProp prop;
    PCoreContactPoint points[PCORE_MAX_MANIFOLD_POINTS];
    int point_count;
} PCoreManifold;

/* World-space inverse-inertia cache used by vel_solver: exactly 64 B = 1 cache line.
   [ixx iyy izz ixy ixz iyz] are the 6 independent components of the symmetric tensor I_world^-1,
   inv_mass occupies its own slot. Momentum space then does ω = I_world^-1 · L directly as a
   symmetric matrix-vector product, completely removing the "call pcore_single_quat_axes plus
   three back-and-forth projections into the body frame every iteration" cost.

   Only dynamic bodies that are "active and awake" get non-zero values; static/asleep bodies are
   all 0 (inv_mass is 0 too), so the solver treats them as static support for free with no extra branch. */
typedef struct
{
    double ixx, iyy, izz;
    double ixy, ixz, iyz;
    double inv_mass;
    double pad; /* align to 64 B */
} PCoreSolverInertia;

_Static_assert(sizeof(PCoreSolverInertia) == 64, "PCoreSolverInertia must be 64 bytes (one cache line)");

/* Per-contact-point precomputation block for the velocity solver (separate parallel arrays,
   **not** inside PCoreManifold).
   96 B per point: two lever arms + two sets of momentum-space effective mass denominators,
   free and locked (3 directions each).

   [Three deviations from the spec, all forced by "bit-identical"]
   1) Store the denominator, not its reciprocal: x/d and x*(1/d) differ by 1 ulp, and 1 ulp is
      enough to drift the manifold count in stacked scenes
      (measured at ±5%). The hard requirement is "bit-identical to 4d1a1d6", so division stays.
   2) 96 B instead of 72 B: in 4d1a1d6 the locked side's lever arm is **set to 0**
      (r_a = a_dyn ? ... : 0, and a_dyn includes !lock_a), so the rot term in locked mode differs
      from free mode and there really are two sets of denominators. Storing one set would mean
      changing the shock-propagation semantics = changing the physics.
      The N=4000 measurement (see commit message) proves those extra 24 B are not the bottleneck.
   3) Lock direction is fixed: la < lb locks A, lb < la locks B (la == lb takes free mode),
      exactly matching the main loop's dispatch, so each manifold needs only one denom_lock set. */
typedef struct
{
    Vec3 r_a;
    Vec3 r_b;
    /* free mode (two-body) denominators */
    double denom_free_n;
    double denom_free_t1;
    double denom_free_t2;
    /* one-way locked mode denominators: the locked side's lever arm is set to 0, so the rot term
       really differs and cannot be merged with free mode -- merging would change the 8-pass
       shock-propagation semantics. */
    double denom_lock_n;
    double denom_lock_t1;
    double denom_lock_t2;
} PCoreContactCache;

_Static_assert(sizeof(PCoreContactCache) == 96, "PCoreContactCache must be 96 bytes");

/* Cold data slot in one-to-one correspondence with PCoreManifold: not walked by the solver. */
typedef struct
{
    PCoreContactPointMeta points[PCORE_MAX_MANIFOLD_POINTS];
} PCoreManifoldMeta;

/* (since commit 3) The debug edge table is no longer owned by the world: pcore_debug_build_convex_edges()
   is a pure function and the caller brings its own buffer; PCoreRenderPart.edges stays NULL / 0
   (backward compatible). */

/* Narrow-phase separating-axis cache entry (its own open-addressing table, does not count against
   manifold_pool).
   Caches only the last minimum-penetration axis for BOX/BOX and for any body pair involving CONVEX:
   next frame a single projection along that axis confirms separation and skips the full 15-axis SAT
   or GJK/EPA.
   A stale cache only costs one extra test, never a wrong answer -- the test is still an exact
   separation predicate. */
/* Empty slot = -1 (world_init's 0xFF fill yields it naturally); tombstone = -2.
   Deleting an entry must write a tombstone rather than -1, otherwise the linear probe chain breaks
   in the middle and later keys of the same kind never find their cached axis again (performance
   degrades only, correctness is unaffected). */
#define PCORE_SEP_CACHE_TOMBSTONE (-2)

typedef struct
{
    int body_a;   /* ascending key, -1 empty slot / -2 tombstone */
    int body_b;
    int stamp;    /* frame number at write time, used to evict the oldest slot when full */
    Vec3 axis;    /* unit vector, direction A -> B */
} PCoreSepAxisEntry;

#endif
