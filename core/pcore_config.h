#ifndef PCORE_CONFIG_H
#define PCORE_CONFIG_H

/* Engine-wide configuration: physical thresholds / integrator switching / solver damping and tolerances.
   No .c file carries its own magic numbers any more; tune everything here.
   Units: length m, mass kg, time s, angle rad; (dimensionless) marks a proportion factor. */

#define PCORE_PI 3.14159265358979323846
#define PCORE_EPSILON 1e-12      /* generic division guard (m or dimensionless, context-dependent) */
#define PCORE_GEOM_EPS 1e-12     /* geometry degeneracy test: length m */
#define PCORE_MATH_EPS 1e-12     /* vector degeneracy test in pcore_math.h */
#define PCORE_MIN_DIST_EPS 1e-9  /* minimum norm of a distance/direction m */
#define PCORE_INVALID_INDEX (-1)
#define PCORE_INVALID_PROP (-1.0)  /* pair table "unset" marker (dimensionless) */
#define PCORE_ALL_BITS_MASK 0xFFFFFFFFu
#define PCORE_TRI_INDICES 3
#define PCORE_AXIS_ALIGN_THRESH 0.7 /* parallel test when building a reference axis (dimensionless) */
#define PCORE_AABB_MARGIN 0.005        /* AABB outward margin, prevents missed hits m */
/* DBVT fat-AABB margin: while the true body AABB stays inside the fat box it is not
   reinserted, so resting / micro-moving bodies cost zero tree rebuilds.
   Too small -> constant reinsertion; too large -> queries walk extra levels. */
#define PCORE_DBVT_FAT_MARGIN 0.05
#define PCORE_SLEEP_LIN_VEL_THRESH 0.05 /* sleep-entry linear velocity threshold m/s */
#define PCORE_SLEEP_ANG_VEL_THRESH 0.05 /* sleep-entry angular velocity threshold rad/s */
#define PCORE_SLEEP_TIME_THRESH 0.5     /* how long low speed must persist before sleeping s */
#define PCORE_FORCE_WAKE_EPS_SQ 1e-8    /* force/torque wake threshold (N)^2 or (N·m)^2 */
#define PCORE_MIN_SOLVER_ITERS 1        /* minimum velocity-solver iterations */
#define PCORE_CONTACT_POS_SLOP 0.002      /* position-correction dead zone, kills jitter m */
#define PCORE_CONTACT_BAUMGARTE_BETA 0.45 /* position-correction ratio (dimensionless) */
/* Dedicated dead zone and gain for single-point curvature contacts (sphere/capsule/sharp corner,
   point_count == 1).
   Why not just enlarge the global slop: the 2 mm dead zone is the calibration baseline that keeps a
   20-layer box tower from jittering (face contacts interlock);
   but sphere-sphere point contacts differ -- after the 2.8 mm residual penetration is amplified by
   spherical geometry, each ball pair can shift sideways by
   sqrt(2·d·pen) = 4.6 cm while staying in contact, so a string of balls acts as a rigid diagonal strut
   (the §5.4 candied-hawthorn phenomenon).
   Measured: the manifolds of the 20-layer tower and of the chain are all 4-point face contacts;
   this rule does not fire on a single one of them. */
#define PCORE_CONTACT_POS_SLOP_POINT_REL 0.1 /* point-contact dead zone = 0.1 * face-contact dead zone (dimensionless) */
#define PCORE_CONTACT_POS_SLOP_POINT (PCORE_CONTACT_POS_SLOP * PCORE_CONTACT_POS_SLOP_POINT_REL) /* 0.2 mm */
#ifndef PCORE_POSITION_BETA_POINT
#define PCORE_POSITION_BETA_POINT 0.45 /* point-contact correction gain (converges faster, still < 1 so it cannot diverge) */
#endif
/* Sleep grounding audit: while any body is asleep, sweep for rooted support every this many
   frames (catches pure slip-out of the bottom layer) */
#ifndef PCORE_SLEEP_AUDIT_INTERVAL
#define PCORE_SLEEP_AUDIT_INTERVAL 15
#endif
#ifndef PCORE_POSITION_ITERATIONS
#define PCORE_POSITION_ITERATIONS 8       /* pseudo-velocity iteration count for Split Impulse */
#endif
#ifndef PCORE_POSITION_MAX_CORRECTION
#define PCORE_POSITION_MAX_CORRECTION 0.02 /* max penetration pushed out per step, prevents a single-step launch m */
#endif
#ifndef PCORE_POSITION_BETA
#define PCORE_POSITION_BETA 0.25          /* correction ratio of the pseudo-velocity method */
#endif
/* Shock-propagation pass count adapts to the island's max topological layer:
   shallow islands with max_layer <= PCORE_ISLAND_DEEP_LAYER run only PCORE_SHOCK_PASSES_MIN passes (keep throughput),
   tall stacked islands are raised to min(PCORE_SHOCK_PASSES_MAX, max_layer / 2) passes (keep the 20-layer tower). */
#ifndef PCORE_SHOCK_PASSES_MAX
#define PCORE_SHOCK_PASSES_MAX 8 /* shock-propagation pass cap: measured, a 20-layer tower needs 8 */
#endif
#ifndef PCORE_SHOCK_PASSES_MIN
#define PCORE_SHOCK_PASSES_MIN 2 /* shallow islands run only 2 passes (restores top throughput) */
#endif
#ifndef PCORE_ISLAND_DEEP_LAYER
#define PCORE_ISLAND_DEEP_LAYER 4 /* island counts as tall-stacked only above this topological layer count */
#endif
#ifndef PCORE_ISLAND_SMALL_BODIES
#define PCORE_ISLAND_SMALL_BODIES 3 /* islands with body count <= this get reduced velocity iterations */
#endif
#ifndef PCORE_ISLAND_SMALL_ITERS
/* Measured: 5 lets composite scene #7 (three spinning dumbbells colliding) launch a dumbbell to
   5.67 m (baseline stays within 2.5 m); 6 and up matches baseline behaviour. Small islands have
   few manifolds to begin with and 6 already buys a 25% saving -- no reason to take the risk. */
#define PCORE_ISLAND_SMALL_ITERS 6 /* velocity iteration count used by small islands */
#endif
/* Narrow-phase separating-axis cache: standalone open-addressing table, capacity a power of 2,
   key is the body pair (ascending) */
#define PCORE_SEP_CACHE_BUCKETS (1u << 14)
#define PCORE_SEP_CACHE_PROBE 8 /* linear probe limit; when full, evict the oldest slot */
/* ---------- per-island residual early exit (stage B) ----------
   Triple gate: minimum iteration count + consecutive quiet iterations + no significant residual penetration.
   Thresholds were co-calibrated on five scenes (see HANDOFF and commit message); rerun those five before changing. */
/* ---------- normal 2×2 block solve (LCP closed form, 4 branches) ----------
   det(K) = K00·K11 - K01². The two below are **relative** criteria (dimensionless):
   - DET_REL: lower bound on det relative to K00·K11; below it the two points are taken to be
     nearly coincident / the matrix singular;
   - COND_MAX: condition-number guard; K00² (or K11²) larger than det by this factor means ill-conditioned.
   If both fail, fall back to per-point 1D PGS: better slow than produce NaN or break the shock-propagation calibration. */
#ifndef PCORE_BLOCK_LCP_DET_REL
#define PCORE_BLOCK_LCP_DET_REL 1e-8
#endif
#ifndef PCORE_BLOCK_LCP_COND_MAX
#define PCORE_BLOCK_LCP_COND_MAX 1000.0
#endif

#ifndef PCORE_SOLVER_EARLY_EXIT_EPS
/* Per-iteration impulse-correction residual threshold (momentum units kg·m/s). Five-scene co-calibration:
   1e-5 / 1e-4: all guards green, but it almost never fires (load-bearing contacts still correct ~1e-2 per pass);
   3e-3: chain stretch still 5.0%, 20-layer tower 20/20, ragdoll unchanged -- the legal upper bound, take it;
   1e-2: chain 5.1% (touches the 5.0% red line, rejected);
   3e-2: chain 8.6% (obvious regression, rejected). */
#define PCORE_SOLVER_EARLY_EXIT_EPS 3e-3
#endif
#ifndef PCORE_SOLVER_EARLY_EXIT_MIN_ITER
#define PCORE_SOLVER_EARLY_EXIT_MIN_ITER 2 /* must run at least this many iterations before convergence may be declared */
#endif
#ifndef PCORE_SOLVER_EARLY_EXIT_QUIET
#define PCORE_SOLVER_EARLY_EXIT_QUIET 2 /* this many consecutive quiet iterations are required to count as converged */
#endif
#ifndef PCORE_SOLVER_EARLY_EXIT_PEN_MULT
/* Residual-penetration gate = this factor * PCORE_CONTACT_POS_SLOP:
   an island with deep penetration must first let the position solver act; no early exit allowed. */
#define PCORE_SOLVER_EARLY_EXIT_PEN_MULT 1.5
#endif
#ifndef PCORE_SOLVER_EARLY_EXIT_EPS_DRIVE
/* Islands with soft springs or active motors use a stricter threshold (drive constraints decay slower) */
#define PCORE_SOLVER_EARLY_EXIT_EPS_DRIVE 0.25
#endif
#define PCORE_WARM_START_FACTOR 0.85      /* cross-frame warm-start impulse retention ratio (dimensionless) */
#define PCORE_WARM_MATCH_DIST 0.04        /* warm-start contact-point match distance m */
#define PCORE_RESTITUTION_SLOP_G_MULT 2.0 /* restitution threshold = this factor * |g| * dt m/s */
#ifndef PCORE_RESTITUTION_SLOP_MIN
/* Restitution threshold floor m/s: with gravity == 0 (space / pure central field) the term above
   collapses to zero, tiny approach speeds keep firing restitution, and bodies micro-bounce on the
   contact surface forever. */
#define PCORE_RESTITUTION_SLOP_MIN 0.05
#endif
#define PCORE_MANIFOLD_CAP_MULT 4         /* manifold capacity = this multiple * body count */
#define PCORE_PERSIST_BREAK_DIST 0.04 /* contact-point death distance: normal separation or tangential slip beyond it m */
#define PCORE_PERSIST_MATCH_DIST 0.02 /* match radius for merging old and new contact points m */
/* Body-slot capacity. Lives here (not in pcore_types.h) because PCORE_MANIFOLD_POOL_CAP below is
   derived from it: pcore_config.h must stay compilable on its own.
   Override with -DPCORE_MAX_BODIES=<n>; the world is one block allocation, so the cost scales
   linearly and the SAP / manifold / island arrays follow automatically. */
#ifndef PCORE_MAX_BODIES
#define PCORE_MAX_BODIES 1024
#endif
#define PCORE_MANIFOLD_POOL_MULT 4    /* persistent manifold pool capacity = this multiple * body count */
#define PCORE_MANIFOLD_HASH_MULT 2    /* hash buckets = this multiple * pool capacity (open addressing needs slack) */
#define PCORE_MANIFOLD_POOL_CAP (PCORE_MAX_BODIES * PCORE_MANIFOLD_POOL_MULT)
#define PCORE_MANIFOLD_HASH_BUCKETS (PCORE_MANIFOLD_POOL_CAP * PCORE_MANIFOLD_HASH_MULT)
#define PCORE_MAX_MANIFOLD_POINTS_DEFAULT 4
#define PCORE_SAT_FACE_BIAS 0.995       /* face-axis preference bias (dimensionless) */
#define PCORE_BOX_CLIP_DEPTH_SLOP 0.01  /* out-of-plane depth tolerance allowed while clipping m */
#define PCORE_BOX_CLIP_EXTENT_SLOP 0.02 /* in-plane extent tolerance allowed while clipping m */
#define PCORE_CCD_CONTACT_BIAS 0.01 /* contact margin left by the sweep clamp m */
#define PCORE_CONVEX_FACET_MAX_VERTS 24 /* above this vertex count no topology is built; ray casts fall back to GJK */
#define PCORE_CONVEX_FACET_MAX 128      /* face/edge/plane table capacity */
#define PCORE_CONVEX_PLANE_DEDUP_DOT 1e-6 /* half-space plane dedup by normal (dimensionless) */
#define PCORE_GJK_MAX_ITERS 48
/* T3.1 distance query. Core overlap test (m): below this the core skeletons are treated as
   intersecting and the query switches to EPA. Chosen an order of magnitude under the smallest
   feature size the engine's shapes use (1 mm). */
#define PCORE_GJK_CORE_EPS 1e-9
/* Relative termination: the new support point must improve the closest distance by more than this
   fraction of the current distance, otherwise the simplex is already optimal. */
#define PCORE_GJK_REL_TOL 1e-13
#define PCORE_EPA_MAX_ITERS 48
#define PCORE_EPA_MAX_FACES 128
#define PCORE_EPA_TOLERANCE_MIN 1e-9     /* EPA convergence tolerance floor m */
#define PCORE_EPA_TOLERANCE_REL 1e-6     /* EPA relative tolerance = factor * characteristic scale (dimensionless) */
#define PCORE_EPA_PEN_FLOOR_REL 0.01     /* degenerate penetration floor = factor * characteristic scale (dimensionless) */
#define PCORE_EPA_PEN_FLOOR_MAX 1e-3     /* degenerate penetration floor cap m */
/* EPA's two internal dedup thresholds used to be hard-coded absolute squared lengths (1e-6 / 1e-8),
   i.e. "anything within 1 mm / 0.1 mm is the same point" -- catastrophic for millimetre-scale
   geometry (the whole simplex gets judged duplicated) and too tight for 10 m bodies.
   Now scaled by the characteristic scale; unit: dimensionless (becomes m only after multiplying char_scale). */
#define PCORE_EPA_DUP_REL 1e-3  /* simplex duplicate-vertex distance = factor * characteristic scale */
#define PCORE_EPA_EDGE_REL 1e-4 /* loose-edge pairing distance = factor * characteristic scale */
/* Candidate-axis budget for degenerate fallback normals: six world axes + centroid line + hull face normals of both sides */
#define PCORE_EPA_FALLBACK_MAX_AXES 64
#define PCORE_CHAR_SCALE_MIN 1e-6        /* characteristic scale floor m */
#define PCORE_HULL_RAY_MARCH_STEPS 32
#define PCORE_HULL_RAY_BISECT_STEPS 20
#define PCORE_HULL_RAY_FD_REL 1e-3 /* transverse finite-difference step = factor * AABB diagonal (dimensionless) */
/* A thin-slab hull's AABB chord can be far longer than the plate is thick (a 2 m × 2 m × 2 mm
   plate rotated 45° gives a vertical-ray AABB chord of 1.42 m while the shell layer is only 2.8 mm).
   A fixed 32 steps jumps straight over the shell layer, so the sample count adapts to
   "chord / local minimum half-extent (plate thickness)": at least STEPS, at most MAX. */
#ifndef PCORE_HULL_RAY_MARCH_FEATURE_FRAC
#define PCORE_HULL_RAY_MARCH_FEATURE_FRAC 0.5  /* sample spacing cap = factor * local minimum half-extent (dimensionless) */
#define PCORE_HULL_RAY_MARCH_STEPS_MAX 1024   /* adaptive sample-count cap (keeps pathological input from blowing up the time budget) */
#endif /* PCORE_HULL_RAY_MARCH_FEATURE_FRAC */
/* Bisection termination: with a fixed 20 iterations the precision ceiling is chord/2^20 (a 2 m chord
   only reaches 2 µm), which misses the "analytic branch aligned to 1e-9" acceptance bar, so it is now
   "iteration cap + early exit on length tolerance". */
#ifndef PCORE_HULL_RAY_BISECT_TOL
#define PCORE_HULL_RAY_BISECT_TOL 1e-10 /* bisection interval termination width m */
#define PCORE_HULL_RAY_BISECT_STEPS_MAX 128
#endif /* PCORE_HULL_RAY_BISECT_TOL */
#define PCORE_QUAT_TINY_SQ 1e-16 /* Taylor-branch threshold for rotation vector -> quaternion rad^2 */
#define PCORE_QUAT_TAYLOR_Y2 8.0 /* cos expansion coefficient: 1 - θ²/8 */
#define PCORE_QUAT_TAYLOR_S2 48.0 /* sin/θ expansion coefficient: 1/2 - θ²/48 */
#define PCORE_MIN_DRAG_COEFF 1e-8 /* drag coefficient floor; below it the exact drag-free branch is taken */
/* The two criteria of the quadratic-drag closed form (units in the comments):
   - MIN_DRAG_EPS: the "negligible" threshold for momentum/force; below it no direction has to be computed (kg·m/s)
   - QUAD_DRAG_LINEAR_REL: usable upper bound of cd1 relative to cd2·|v|; above it the linear term is
     not negligible, the closed form no longer applies and we fall back to the instantaneous k_eff
     exponential solution (dimensionless) */
#define PCORE_MIN_DRAG_EPS 1e-12
#define PCORE_QUAD_DRAG_LINEAR_REL 1e-6
#define PCORE_SPHERE_INERTIA_FACTOR 0.4    /* solid sphere I = 2/5 m r² */
#define PCORE_SPHERE_INV_FACTOR 2.5        /* inverse inertia = 2.5 / (m r²) */
#define PCORE_BOX_INERTIA_FACTOR 3.0       /* box I = m(h²+h²)/3 */
#define PCORE_CAPSULE_HEMI_VOL 1.3333333333333333 /* hemisphere volume factor 4/3 */
#define PCORE_CAPSULE_CYL_AXIAL 0.5        /* cylinder axial inertia factor 1/2 */
#define PCORE_CAPSULE_SPH_FACTOR 0.4       /* sphere/hemisphere inertia factor 2/5 */
#define PCORE_CAPSULE_CYL_TRANS_R 3.0
#define PCORE_CAPSULE_CYL_TRANS_H 4.0
#define PCORE_CAPSULE_CYL_TRANS_DENOM 12.0
#define PCORE_CAPSULE_HEMI_COM 0.75        /* hemisphere centre-of-mass offset factor 3/4 */
#define PCORE_JOINT_POS_BETA 0.35        /* translation/axial correction ratio (dimensionless) */
#define PCORE_JOINT_SLIDER_ROT_BETA 0.25 /* slider two-body rotation correction ratio (dimensionless) */
#define PCORE_JOINT_MIN_DT 1e-12         /* minimum step for joint solving s */
/* Unified criterion in the joint solver: "inverse effective mass / inertia term too small ->
   that direction's constraint is meaningless".
   Units: (kg^-1) or (kg·m²)^-1, depending on context; these are division guards only, not physical thresholds. */
#define PCORE_JOINT_INV_MASS_EPS 1e-12
/* Joint axis / reference axis degeneracy test (dimensionless): cross length below it means collinear */
#define PCORE_JOINT_AXIS_EPS 1e-9
/* Gentle bias for joint limits (Baumgarte on velocity level):
   only once the overshoot exceeds the dead zone is a **one-way** push-back velocity applied, avoiding the
   "hit the limit at speed -> hard clamp -> bounce back -> hit again" limit cycle.
   The dead zone swallows numerical jitter; factor < 1 keeps the limit from behaving like a wall. */
#define PCORE_JOINT_LIMIT_SLOP 0.002   /* limit dead zone: linear m / angular rad */
#define PCORE_JOINT_LIMIT_BETA 0.2     /* limit push-back ratio (dimensionless, < 1) */
/* Minimum |cos(half relative angle)| for the ball twist limit to engage. Below it the swing-twist
   decomposition is ill-conditioned (the twist flips sign), so the row stands down and the swing row
   keeps the joint bounded. 0.2 corresponds to a relative rotation of about 157 deg. */
#define PCORE_BALL_TWIST_MIN_W 0.2
/* Ceiling on the ball twist limit's Baumgarte bias, rad/s. A tumbling pair can present a large
   apparent twist error for one frame; without a ceiling that turns into a huge impulse. 20 rad/s is
   above any physically plausible joint speed in this engine and below the range where the
   velocity solver starts pumping energy. */
#define PCORE_BALL_TWIST_MAX_BIAS 20.0
#define PCORE_MESH_TRI_PAD 0.01 /* mesh AABB / triangle AABB outward margin m */
#define PCORE_BVH_LEAF_SIZE 4      /* max triangles per leaf */
#define PCORE_BVH_MAX_DEPTH 32     /* build-depth cap; keeps pathological input from degenerating into a linked list */
#define PCORE_BVH_MIN_EXTENT 1e-9  /* stop splitting once the centroid extent drops below this m */
/* Fixed traversal stack depth, zero dynamic allocation. Overridable with -D for tests that need to
   force the overflow fallback (see the stack=1 audit build). */
#ifndef PCORE_BVH_STACK_SIZE
#define PCORE_BVH_STACK_SIZE 64
#endif

/* Mesh one-sided contact acceptance (see mesh_collide_triangle_with_body in pcore_mesh.c).
   Both values are the original hard-coded literals, lifted into the config with their meaning and
   unit spelled out. They are "existing behaviour" numbers, not freshly tuned ones: changing either
   changes how deeply a box may sink into a triangle strip before the contact is accepted, so any
   change here must come with a new trajectory baseline and a mesh-specific acceptance test. */
#define PCORE_MESH_BACKFACE_THICKNESS 0.35 /* [m] max sink below the front face before a sample is rejected
                                              (stops the back face from sucking the body in) */
#define PCORE_MESH_TRI_EDGE_MARGIN 0.02    /* [m] the projected sample must land this close to the
                                              triangle, i.e. half the smallest demo feature (4 cm plate) */
#define PCORE_FORCE_EPS_SQ 1e-8 /* force-application wake threshold (N)^2 */

/* ============================================================================
   Optional extensions. Both are compiled in by default and both are **inert**
   when unused: with no analytic surface in the world the narrowphase dispatch
   branch is never taken, and with no custom force field registered
   pcore_field_apply_all() is a single `return`. That is what keeps the main
   stepping pipeline bit-identical for scenes that use neither.
   Setting either to 0 removes the module from the build entirely (the shape
   enum value / the API entry points then simply report "unsupported").
   ============================================================================ */
#ifndef PCORE_ENABLE_SURFACE
#define PCORE_ENABLE_SURFACE 1 /* y = f(x, z) analytic height-field terrain (pcore_surface.c) */
#endif
#ifndef PCORE_ENABLE_FIELD
#define PCORE_ENABLE_FIELD 1 /* user-registered 3D spatial force fields (pcore_field.c) */
#endif

/* ---------- analytic function surface ---------- */
#define PCORE_SURFACE_FD_STEP 1e-5      /* central-difference step when only the height callback is given m */
#define PCORE_SURFACE_BAND_SLOP 1e-6    /* allowed overshoot of the declared height band m */
/* Ray march: the step spacing is capped at FACTOR * local feature size (the smallest of the
   horizontal half-extents and the vertical extent), so a "2 m wide, 2 mm tall" sheet is not
   skipped over by a fixed sample count. Clamped to MIN/MAX samples per ray. */
#define PCORE_SURFACE_RAY_STEP_FRAC 0.25 /* dimensionless */
#define PCORE_SURFACE_RAY_STEPS_MIN 32
#define PCORE_SURFACE_RAY_STEPS_MAX 1024
#define PCORE_SURFACE_RAY_BISECT_TOL 1e-10    /* bisection interval termination width m */
#define PCORE_SURFACE_RAY_BISECT_STEPS_MAX 200
/* Candidate contact points gathered from a box / convex hull before prune-to-4.
   A hull may have far more vertices than the manifold can hold; when the buffer is full the
   shallowest candidate is replaced, so the deepest 64 survive -> deterministic, fixed memory. */
#define PCORE_SURFACE_MAX_CANDIDATES 64
#define PCORE_SURFACE_POINT_DEDUP_SQ 1e-10 /* two candidates closer than 1e-5 m are the same contact m^2 */

/* ---------- custom 3D force fields ---------- */
#define PCORE_MAX_CUSTOM_FIELDS 16 /* value-embedded slot count inside PCoreWorld */

#endif
