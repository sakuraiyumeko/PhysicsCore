#ifndef PCORE_SHAPE_H
#define PCORE_SHAPE_H

/* Shape subsystem:
   - Shape asset factory and lifetime (create_*_shape / destroy_shape / clear_shapes)
   - Convex hull topology (edge table + half-space plane table)
   - Per-shape static policy table PCoreShapeOps (AABB / inertia / frontal area / ray / sphere overlap)

   Callers (world / single / query) reach shapes only through the pcore_shape_* dispatch
   entry points and pcore_shape_get_ops; no per-site if-else shape chains. */

#include "pcore_types.h"

struct PCoreWorld;

/* Static behaviour set for one shape kind. Tables are const: process-wide read-only, stateless. */
typedef struct PCoreShapeOps
{
    /* Recompute the body's world AABB for this shape */
    void (*compute_aabb)(PCoreBody *b);
    /* Recompute the body-space inverse inertia for this shape */
    void (*compute_inertia)(PCoreBody *b);
    /* Frontal area projected along the motion direction (axes = body frame at step start) */
    double (*projected_area)(const PCoreBody *b, const Vec3 axes[3]);
    /* Ray intersection; on a hit out_t is the world-space distance */
    bool (*raycast)(const PCoreBody *b, Vec3 orig, Vec3 dir, double max_dist, double *out_t, Vec3 *out_n);
    /* Sphere overlap query */
    bool (*overlap_sphere)(const PCoreBody *b, Vec3 center, double radius);
} PCoreShapeOps;

/* Invalid enum returns a safe empty table (all function pointers NULL) - never read out of bounds */
const PCoreShapeOps *pcore_shape_get_ops(PCoreShape type);

/* ---------- Dispatch entry points (table lookup inside) ---------- */
void pcore_shape_update_aabb(PCoreBody *b);
void pcore_shape_update_inertia(PCoreBody *b);
double pcore_shape_projected_area(const PCoreBody *b, const Vec3 axes[3]);
bool pcore_shape_raycast(const PCoreBody *b, Vec3 orig, Vec3 dir, double max_dist, double *out_t, Vec3 *out_n);
bool pcore_shape_overlap_sphere(const PCoreBody *b, Vec3 center, double radius);

/* Shape asset factory/destroy still live in this module under the public pcore_world_* signatures,
   declared in pcore_world.h (public API unchanged); not re-exported here. */

/* Slot allocator shared with the analytic-surface module (pcore_surface.c). Returns a cleared,
   active asset slot or PCORE_INVALID_INDEX when the 128 slots are exhausted. */
int pcore_shape_alloc_slot(struct PCoreWorld *w);

#endif
