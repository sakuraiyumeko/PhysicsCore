#ifndef PCORE_WORLD_H
#define PCORE_WORLD_H
#include "pcore_integrator.h"
#include "pcore_field.h"
#include "pcore_platform.h"
#include "pcore_types.h"
/* Per-substage timing of one step (microseconds). These fields stay 0 while enabled=0. */
typedef struct
{
    int enabled;
    double t_gravity;     /* stage A: gravity-field Yoshida symplectic integrator */
    double t_integrate;   /* stage B: single-body closed-form integration + CCD + AABB */
    double t_broadphase;  /* persistent SAP maintenance and pair filtering */
    double t_narrowphase; /* narrowphase detection + persistent manifold refresh/prune */
    double t_vel_solver;  /* warm start + velocity constraint iterations + joints */
    double t_pos_solver;  /* Split Impulse iterations + joint positions */
    double t_sleep;       /* support propagation and sleep-state update */
} PCoreStepStats;

/* ============================================================================
   World state is grouped by responsibility into three **value-embedded** substructs
   (zero extra allocation, zero extra memory traffic: at compile time it is the same
   contiguous block of memory, just named in three layers).
   Split out so the read/write boundary of the seven substages is explicit in the types:
   contact pool is touched only by narrowphase/solver, island solver only by
   build/solve/sleep, SAP only by broadphase.
   ============================================================================ */

/* Contact pool: persistent manifolds + cold anchor data + hash/seen flags + separation-axis cache + solver precompute blocks */
typedef struct
{
    PCoreManifold pool[PCORE_MAX_BODIES * PCORE_MANIFOLD_POOL_MULT];
    /* Head pointer of the pool. The existing `w->manifolds[i]` spelling is kept and points at pool. */
    PCoreManifold *manifolds;
    int count; /* active manifolds in the pool (= the manifold count visible outside) */
    /* Cumulative contact-pool overflows: silently dropping manifolds is the nastiest
       class of "ghost tunnelling"; keep an observable counter so the caller can raise
       PCORE_MANIFOLD_POOL_MULT because of it. */
    long overflow_count;
    /* Cold data (cross-frame anchors), 1:1 with pool. The solver hot loop never touches
       it, but compact / remove_body must move it in step when slots are compacted,
       otherwise the anchors desync. */
    PCoreManifoldMeta meta[PCORE_MAX_BODIES * PCORE_MANIFOLD_POOL_MULT];
    int hash[PCORE_MANIFOLD_HASH_BUCKETS]; /* open addressing, value is a pool slot, -1 = empty */
    unsigned char seen[PCORE_MAX_BODIES * PCORE_MANIFOLD_POOL_MULT];
    /* Contact-point precompute block: indexed as [manifold pool slot * 4 + point index],
       1:1 with pool. Filled once before the velocity iterations; the iteration inner
       loop is pure scalar reads. */
    PCoreContactCache cache[PCORE_MAX_BODIES * PCORE_MANIFOLD_POOL_MULT * PCORE_MAX_MANIFOLD_POINTS];
    /* Narrowphase separation-axis cache (separate open-addressed table, consumes no pool slots) */
    PCoreSepAxisEntry sep[PCORE_SEP_CACHE_BUCKETS];
    int sep_stamp;
    /* ---- contact lifecycle events (Batch TA) ----
       Fixed-capacity buffer filled during narrowphase and drained (sorted + dispatched) at the end
       of the same stage, so no event ever survives a frame and nothing is knocked out of order.
       Capacity is the manifold pool cap: one manifold can only be born or die once per frame.
       Dropping events is observable through event_overflow, never silent. */
    PCoreContactEvent event_buf[PCORE_MAX_BODIES * PCORE_MANIFOLD_POOL_MULT];
    int event_count;
    long event_overflow;
} PCoreContactPool;

/* Island solver: layering / solve order / union-find islands / residual & early exit / inverse-inertia cache / sleep grounding audit */
typedef struct
{
    /* Layer numbers and solve order used by shock propagation */
    int layer[PCORE_MAX_BODIES];
    int layer_head[PCORE_MAX_BODIES + 1];        /* BFS adjacency list head (indexed by body) */
    int layer_next[PCORE_MANIFOLD_POOL_CAP * 2]; /* adjacency list: one node per manifold end */
    int layer_queue[PCORE_MAX_BODIES];           /* BFS queue */
    int solve_order[PCORE_MANIFOLD_POOL_CAP];    /* only manifolds with "at least one awake side" */
    int solve_count;                             /* valid length of solve_order */
    unsigned char solve_iter[PCORE_MANIFOLD_POOL_CAP];  /* iteration rounds this manifold joins (per island) */
    unsigned char solve_shock[PCORE_MANIFOLD_POOL_CAP]; /* shock passes this manifold joins (per island) */
    int solve_root[PCORE_MANIFOLD_POOL_CAP];            /* root of this manifold's island (residual gathering) */
    /* Union-find simulation islands: 1~3-body islands get fewer iterations, large islands
       keep the default; the whole island sleeps and wakes together.
       parent/rank are the union-find itself (body-indexed); the rest are root-indexed. */
    int parent[PCORE_MAX_BODIES];
    int rank[PCORE_MAX_BODIES];
    int root[PCORE_MAX_BODIES];      /* island root each body belongs to */
    int size[PCORE_MAX_BODIES];      /* dynamic body count of each root */
    int max_layer[PCORE_MAX_BODIES]; /* max topological layer of each root */
    int iter_limit[PCORE_MAX_BODIES];
    int shock_limit[PCORE_MAX_BODIES];
    unsigned char sleep_ok[PCORE_MAX_BODIES]; /* per root: did every member meet the sleep condition */
    int island_count;
    /* Joint -> island ownership: single-ended (dynamic<->static anchor) joints never union
       the static body, otherwise one shared ground glues the whole world into one island. */
    int joint_root[PCORE_MAX_JOINTS];
    /* Compact island-root list: clearing residuals / measuring convergence walks only these roots, never all bodies */
    int roots[PCORE_MAX_BODIES];
    int root_count;
    int has_joint[PCORE_MAX_BODIES];   /* island holds active joint constraints */
    int has_drive[PCORE_MAX_BODIES];   /* island holds a soft spring or active motor (early exit must be stricter) */
    double max_delta[PCORE_MAX_BODIES];/* max absolute impulse correction over all constraints this round */
    int quiet_streak[PCORE_MAX_BODIES];/* consecutive quiet rounds */
    unsigned char converged[PCORE_MAX_BODIES]; /* converged this step, remaining rounds can be skipped */
    double max_pen[PCORE_MAX_BODIES];  /* max effective penetration at step start */
    int skip_manifold_solves;          /* stats: manifold solves skipped this step by early exit */
    /* Support-graph flags: reset every frame, then filled by manifolds/joints. Kept in the
       world struct to save a per-frame stack memset + guarantee no thread-stack blowup at
       large body counts. */
    bool has_support[PCORE_MAX_BODIES];
    /* World inverse-inertia cache for the velocity solver (1:1 direct index, same index as PCoreBody) */
    PCoreSolverInertia inertia[PCORE_MAX_BODIES];
    /* ---------- Sleep grounding audit (rooted-support reachability) ----------
       Only islands that can reach a ground point (a static body or an infinite plane)
       along contacts/joints may sleep. sleep_rooted is recomputed every frame;
       sleep_audit_dirty is set by external changes (remove body / remove joint /
       change mass / change rotation) so a stranded island is woken before the next
       frame's first solve stage. */
    unsigned char sleep_rooted[PCORE_MAX_BODIES];
    bool sleep_audit_dirty;
    long step_tick;         /* step counter, used for periodic sweeps and the "audited this frame?" stamp */
    long sleep_audit_stamp; /* step_tick of the last audit, -1 = never audited */
    int sleep_queue[PCORE_MAX_BODIES];    /* audit BFS queue (preallocated, zero dynamic allocation) */
    int joint_head[PCORE_MAX_BODIES];     /* joint adjacency list head (indexed by body) */
    int joint_next[PCORE_MAX_JOINTS * 2]; /* joint adjacency list: one node per joint end */
} PCoreIslandSolver;

/* Dynamic bounding volume tree (DBVT), **serves global spatial queries only** (ray / sphere overlap / AABB overlap).
   Broadphase is still the persistent SAP above: leaving broadphase enumeration order untouched
   is the only way to keep manifold solve order and the bitwise-reproducible baseline; DBVT just
   takes queries from an O(N) linear scan down to O(log N).

   All memory is value-embedded in PCoreWorld (2N nodes + one leaf slot per body), managed by a
   free list; stepping and querying never call malloc/free.

   Node convention: parent/left/right are always **node indices** (-1 = none); the body index
   lives separately in body. It used to be packed into a reused right_or_body, and then a rotation
   would happily treat a body index as a child-node index when rebalancing (that multi-leaf-pointing-
   at-one-body mixup); better to spend 4 extra bytes and keep the two apart.
     body >= 0  -> leaf node, holds the body index
     body == -1 -> internal node (left/right both point at children)
     height     -> AVL-style balancing value (0 for a leaf)
     fat        -> fat AABB grown by PCORE_DBVT_FAT_MARGIN; only a real AABB escaping it forces a reinsert */
typedef struct
{
    PCoreAABB fat;
    int parent;
    int left;
    int right;
    int body;
    int height;
} PCoreDBVTNode;

typedef struct
{
    PCoreDBVTNode nodes[2 * PCORE_MAX_BODIES];
    int leaf_of[PCORE_MAX_BODIES]; /* leaf node index per body, -1 = not in the tree */
    int free_head;                 /* free list head, -1 = empty */
    int root;
    int live_nodes;
    /* Node pool exhausted (body count breaks the 2N bound of PCORE_MAX_BODIES): once set,
       every query falls back unconditionally to a linear scan; slower, but never misses a
       result. */
    bool overflowed;
} PCoreWorldDBVT;

/* Broadphase: persistent SAP. The index array is reused across frames; insertion sort cashes in frame-to-frame coherence. */
typedef struct
{
    int indices[PCORE_MAX_BODIES];
    int count;
    bool member[PCORE_MAX_BODIES];
} PCoreBroadphaseSAP;

typedef struct PCoreWorld
{
    /* Platform services: memory allocator and clock hook. world_init must preserve them (it resets world content only). */
    PCoreAllocator allocator;
    PCoreClockHook clock_hook;
    void *clock_ctx;
    /* Current integrator policy (uniform gravity / smooth conservative field), switched by the gravity subsystem */
    const PCoreIntegratorOps *integration;
    PCoreMaterial materials[PCORE_MAX_MATERIALS];
    PCorePairProp pair_table[PCORE_PAIR_TABLE_SIZE];
    PCoreShapeAsset shapes[PCORE_MAX_SHAPES];
    PCoreBody bodies[PCORE_MAX_BODIES];
    int body_count;
    int free_bodies[PCORE_MAX_BODIES];
    int free_body_count;
    PCorePlane planes[PCORE_MAX_PLANES];
    int plane_count;
    PCoreJoint joints[PCORE_MAX_JOINTS];
    /* T2.4: cold, parallel to joints[] (1:1 index, same slot lifecycle). Only joints of type
       PCORE_JOINT_6DOF read it, so the hot joint array keeps its exact old size. */
    PCoreJoint6DOFData joint6[PCORE_MAX_JOINTS];
    int joint_count;
    int free_joints[PCORE_MAX_JOINTS];
    int free_joint_count;
    /* ---- three high-cohesion substates (value-embedded, one block allocation, zero extra memory traffic) ---- */
    PCoreContactPool contacts;      /* contact pool */
    PCoreIslandSolver islands;      /* island solver + sleep audit */
    PCoreBroadphaseSAP sap;         /* persistent SAP (broadphase, keeps enumeration order) */
    PCoreWorldDBVT dbvt;            /* query acceleration tree (read paths only, not part of broadphase) */
    /* Per-step profiling (off by default; when off the cost is one if) */
    PCoreStepStats stats;
    /* Inverse-square gravity sources (optional, summed on top of the scalar gravity) */
    PCoreGravitySource gravity_sources[PCORE_MAX_GRAVITY_SOURCES];
    int gravity_source_count;
    double gravity_softening;
    double gravity;
    double medium_density;
    /* Accumulated simulated time [s], advanced by dt once per (sub)step and cleared by world_init.
       Custom force fields receive it as their `sim_time` argument, so time-varying fields are
       reproducible from the step schedule alone (no wall clock anywhere near physics). */
    double sim_time;
#if PCORE_ENABLE_FIELD
    /* User-registered 3D spatial force fields (value-embedded, see pcore_field.c) */
    PCoreForceFieldPool fields;
#endif
    /* Contact begin/end listener (Batch TA). NULL = the event path is not even recorded. */
    PCoreContactEventFn contact_fn;
    void *contact_ctx;
} PCoreWorld;

void pcore_init_tables(PCoreWorld *w);
void pcore_register_material(PCoreWorld *w, int id, PCoreMaterial mat);
void pcore_set_pair(PCoreWorld *w, int id_a, int id_b, double e, double mu);
// Shared Collision Shape, Mesh, Convex Hull & Compound Assets
int pcore_world_create_sphere_shape(PCoreWorld *w, double radius);
int pcore_world_create_box_shape(PCoreWorld *w, Vec3 half_extents);
int pcore_world_create_capsule_shape(PCoreWorld *w, double radius, double half_height);
int pcore_world_create_mesh_shape(PCoreWorld *w, const Vec3 *vertices, int vertex_count, const int *indices, int index_count);
int pcore_world_create_convex_shape(PCoreWorld *w, const Vec3 *vertices, int vertex_count);
int pcore_world_create_compound_shape(PCoreWorld *w, const int *child_shape_ids, const Vec3 *local_positions, const double *weights, int child_count);
/* Overload with per-child orientation: with local_rotations == NULL this equals the entry above (identity quaternion) */
int pcore_world_create_compound_shape_ex(PCoreWorld *w, const int *child_shape_ids, const Vec3 *local_positions,
                                         const Quat *local_rotations, const double *weights, int child_count);
bool pcore_world_destroy_shape(PCoreWorld *w, int shape_id);
// World init is a full reset: it deactivates every body and releases shared shapes (convex hulls and compounds included).
// PCoreWorld must be zeroed as a whole before first use (pcore_sdk_create_world already does that),
// otherwise this will free wild pointers out of the shape table.
void pcore_world_init(PCoreWorld *w, double gravity, double medium_density);
void pcore_world_clear_shapes(PCoreWorld *w);
int pcore_world_add_body_with_shape(PCoreWorld *w, int shape_id, Vec3 pos, double mass, int mat_id);
int pcore_world_add_sphere(PCoreWorld *w, Vec3 pos, double radius, double mass, int mat_id);
int pcore_world_add_capsule(PCoreWorld *w, Vec3 pos, double radius, double half_height, double mass, int mat_id);
int pcore_world_add_box(PCoreWorld *w, Vec3 pos, Vec3 half_extents, double mass, int mat_id);
bool pcore_world_remove_body(PCoreWorld *w, int body_id);
int pcore_world_add_plane(PCoreWorld *w, Vec3 point, Vec3 normal, int mat_id);
int pcore_world_add_ball_joint(PCoreWorld *w, int body_a, int body_b, Vec3 anchor_a, Vec3 anchor_b);
int pcore_world_add_distance_joint(PCoreWorld *w, int body_a, int body_b, Vec3 anchor_a, Vec3 anchor_b, double rest_length);
int pcore_world_add_hinge_joint(PCoreWorld *w, int body_a, int body_b, Vec3 anchor_a, Vec3 anchor_b, Vec3 axis_a, Vec3 axis_b);
int pcore_world_add_slider_joint(PCoreWorld *w, int body_a, int body_b, Vec3 anchor_a, Vec3 anchor_b, Vec3 axis_a, Vec3 axis_b, double rest_offset);
int pcore_world_add_6dof_joint(PCoreWorld *w, int body_a, int body_b, Vec3 anchor_a, Vec3 anchor_b, Quat frame_a, Quat frame_b);
void pcore_world_set_6dof_axis_limit(PCoreWorld *w, int joint_id, int axis, bool enable, double lower, double upper);
void pcore_world_set_6dof_axis_soft(PCoreWorld *w, int joint_id, int axis, double frequency_hz, double damping_ratio);
void pcore_world_set_6dof_axis_drive(PCoreWorld *w, int joint_id, int axis, bool enable, double target_pos,
                                     double target_vel, double stiffness, double damping, double max_impulse);
bool pcore_world_remove_joint(PCoreWorld *w, int joint_id);
void pcore_world_set_joint_softness(PCoreWorld *w, int joint_id, double frequency_hz, double damping, bool tension_only);
void pcore_world_set_joint_limit(PCoreWorld *w, int joint_id, bool enable, double lower_limit, double upper_limit);
void pcore_world_set_joint_collide_connected(PCoreWorld *w, int joint_id, bool enable);
void pcore_world_set_joint_motor(PCoreWorld *w, int joint_id, bool enable, double motor_speed, double max_motor_force);
/* T2.1/T2.2: ball-socket swing (cone) + twist limits about a reference axis pair per body. */
void pcore_world_set_ball_joint_limit(PCoreWorld *w, int joint_id, bool enable_cone, double cone_max_angle,
                                      bool enable_twist, double twist_lower, double twist_upper,
                                      Vec3 ref_axis_a, Vec3 ref_axis_b);
/* T2.3: target-orientation PD drive. target_rot is B's orientation in A's frame; max_impulse is an
   angular impulse cap in N*m*s (the equivalent torque cap is max_impulse/dt). */
void pcore_world_set_ball_joint_drive(PCoreWorld *w, int joint_id, bool enable, Quat target_rot, double stiffness,
                                      double damping, double max_impulse);
void pcore_world_set_mass(PCoreWorld *w, int body_id, double mass);
/* Batch TA per-body policy overrides. Defaults: allow_sleep = true, gravity_scale = 1.0,
   damping sentinels = -1.0 (use the material path). */
void pcore_world_set_body_allow_sleep(PCoreWorld *w, int body_id, bool allow_sleep);
void pcore_world_set_body_gravity_scale(PCoreWorld *w, int body_id, double scale);
void pcore_world_set_body_damping(PCoreWorld *w, int body_id, double linear_damping, double angular_damping);
void pcore_world_set_contact_listener(PCoreWorld *w, PCoreContactEventFn fn, void *ctx);
/* Teleport a body: position, world AABB and DBVT leaf are updated in place, the body is woken and
   every contact / separation-axis cache entry recorded for its old pose is dropped.
   Without that cleanup a teleported body keeps solving last frame's penetration at last frame's
   lever arm, which launches it (the same reason set_rotation drops the manifolds). */
void pcore_world_set_position(PCoreWorld *w, int body_id, Vec3 pos);
/* World-space angular velocity of a body (rad/s), i.e. I^-1 * ang_mom through the body-frame
   inverse inertia. Zero for static / sleeping bodies. */
Vec3 pcore_world_get_angular_velocity(const PCoreWorld *w, int body_id);
void pcore_world_set_angular_momentum(PCoreWorld *w, int body_id, Vec3 ang_mom);
void pcore_world_set_rotation(PCoreWorld *w, int body_id, Quat rot);
void pcore_world_set_collision_filter(PCoreWorld *w, int body_id, uint32_t category_bits, uint32_t mask_bits);
void pcore_world_set_ccd(PCoreWorld *w, int body_id, double motion_threshold);
bool pcore_world_get_body_aabb(const PCoreWorld *w, int body_id, PCoreAABB *out_aabb);
void pcore_world_apply_impulse(PCoreWorld *w, int body_id, Vec3 impulse, Vec3 contact_r);
void pcore_world_apply_force(PCoreWorld *w, int body_id, Vec3 force, Vec3 contact_r);
void pcore_world_apply_torque(PCoreWorld *w, int body_id, Vec3 torque);
void pcore_world_clear_forces(PCoreWorld *w);

// Inverse-square gravity source management now lives in addons/gravity/pcore_gravity.h
// (declarations only: the value-embedded source array stays in PCoreWorld -- "peel the skin,
// keep the bones"). The microkernel no longer carries these prototypes.

// Dynamic bounding volume tree (serves spatial queries only, takes no part in broadphase pairing)
void pcore_world_dbvt_reset(PCoreWorld *w);
void pcore_world_dbvt_sync(PCoreWorld *w); /* end of each step: reinsert bodies whose real AABB escaped the fat box */
void pcore_world_dbvt_remove_body_hook(PCoreWorld *w, int body_id); /* detach the leaf on remove_body */
bool pcore_world_dbvt_usable(const PCoreWorld *w);
/* The last parameter reports "the traversal stack ran out, the answer may be incomplete".
   Callers must then redo the query with the linear scan -- dropping subtrees silently is how a
   body ends up invisible to rays. */
bool pcore_world_dbvt_raycast(const PCoreWorld *w, Vec3 origin, Vec3 dir, double max_dist, uint32_t layer_mask,
                              int *out_body, double *out_t, Vec3 *out_n, bool *out_overflow);
int pcore_world_dbvt_overlap_sphere(const PCoreWorld *w, Vec3 center, double radius, uint32_t layer_mask, int *out_ids,
                                    int max_results, bool *out_overflow);
int pcore_world_dbvt_overlap_aabb(const PCoreWorld *w, PCoreAABB box, uint32_t layer_mask, int *out_ids, int max_results,
                                  bool *out_overflow);
// Per-step profiling switch (off by default)
void pcore_world_set_profiling(PCoreWorld *w, bool enable);
void pcore_world_step(PCoreWorld *w, double dt, int solver_iterations);
#endif