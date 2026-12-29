#ifndef PCORE_PAIR_H
#define PCORE_PAIR_H
#include "pcore_math.h"
#include "pcore_types.h"
/* Symmetric world inverse-inertia tensor times a vector / the angular effective-mass
   reciprocal along dir. Solver and precompute (world side) use this one implementation,
   so the math convention cannot drift between the two places. */
static inline Vec3 pcore_inertia_mul(const PCoreSolverInertia *si, Vec3 L)
{
    return (Vec3){si->ixx * L.x + si->ixy * L.y + si->ixz * L.z,
                  si->ixy * L.x + si->iyy * L.y + si->iyz * L.z,
                  si->ixz * L.x + si->iyz * L.y + si->izz * L.z};
}

static inline double pcore_inertia_rot_term(const PCoreSolverInertia *si, Vec3 r, Vec3 dir)
{
    Vec3 rc = v3_cross(r, dir);
    return v3_dot(rc, pcore_inertia_mul(si, rc));
}

/* Bounded deepest-first candidate insertion (Batch TC). Exposed so the acceptance test can drive
   the 68-point overflow case directly: the public API cannot exceed 64 candidates (16 children x 4
   points), and faking child_count > 16 would index past the fixed children[] array. */
void pair_push_deepest(PCoreContactPoint *cand, int *cand_n, const PCoreContactPoint *pt, int cap);

bool pcore_pair_detect_plane(const PCoreBody *a, int idx_a, const PCorePlane *pl, int idx_pl,
                             PCorePairProp prop, PCoreManifold *out_m);
bool pcore_pair_detect_bodies(const PCoreBody *a, int idx_a, const PCoreBody *b, int idx_b,
                              PCorePairProp prop, PCoreManifold *out_m);
/* Cross-frame warm start: apply acc_jn/jt scaled by PCORE_WARM_START_FACTOR and write the
   scaled values back into the accumulators */
void pcore_pair_warm_start(PCoreBody *bodies, PCoreManifold *m);
/* 4-point pruning now lives in pcore_math.h (pure geometry, shared by solver and narrow phase) */
/* iner is the world inverse-inertia cache, 1:1 with bodies (see PCoreSolverInertia).
   The momentum-space solve only reads it; the body-axis projection is no longer recomputed
   every iteration. */
/* cc points at this manifold's own 4 precomputed blocks
   (PCoreContactCache[PCORE_MAX_MANIFOLD_POINTS]). */
/* Returns the largest absolute impulse correction produced by this call (used for the
   island-residual early-out). */
double pcore_pair_solve_velocity(PCoreBody *bodies, const PCoreSolverInertia *iner, const PCoreContactCache *cc,
                                 PCoreManifold *m, double restitution_slop);
void pcore_pair_solve_position(PCoreBody *bodies, PCoreManifold *m, double dt);
double pcore_pair_solve_velocity_shock(PCoreBody *bodies, const PCoreSolverInertia *iner,
                                       const PCoreContactCache *cc, PCoreManifold *m, double restitution_slop,
                                       bool lock_a, bool lock_b);
void pcore_pair_solve_position_shock(PCoreBody *bodies, PCoreManifold *m, double dt, bool lock_a, bool lock_b);
/* Integrate pseudo velocity into the pose (position + exponential-map orientation) and clear
   the pseudo velocity */
void pcore_pair_apply_pseudo(PCoreBody *b, double dt);
#endif
