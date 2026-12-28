#ifndef PCORE_SURFACE_H
#define PCORE_SURFACE_H

/* ============================================================================
   Analytic height-field terrain: y = f(x, z), Y up, optional inequality domain.

   A surface is a **shape asset** (PCORE_SHAPE_FUNC_SURFACE) made of three callbacks plus a
   local rectangle. Everything it needs lives inside PCoreShapeAsset, so a world can hold any
   number of them at different positions with different domains (bowl + ramp in one world), and
   no runtime allocation, no mesh, no BVH is involved.

   Coordinate convention (must stay consistent with the narrowphase and the ray cast):
     - func_height / func_grad / func_domain receive **world** x and z;
     - func_height returns the **world** y of the sheet at that (x, z);
     - the asset's local_aabb rectangle is **relative to the body position**:
         x - pos.x in [min.x, max.x], z - pos.z in [min.z, max.z]  -> horizontal clip rectangle
         pos.y + [min.y, max.y]                                    -> accepted height band
       so placing the terrain body at the origin makes the two coincide with world space,
       while moving the body slides the clip rectangle (and the AABB) along with it.
     - the outward normal is normalize(-df/dx, 1, -df/dz), i.e. it points up out of the sheet.
   ============================================================================ */

#include "pcore_types.h"

#if PCORE_ENABLE_SURFACE

struct PCoreWorld;

/* Domain predicate including the rectangle test and the user's inequality callback.
   x / z are world coordinates, b_pos is the terrain body position. */
bool surface_in_domain(const PCoreShapeAsset *asset, Vec3 b_pos, double x, double z);

/* Height and unit outward normal at world (x, z). Uses func_grad when present, otherwise a
   central difference with step PCORE_SURFACE_FD_STEP. Degenerate / NaN gradients fall back to
   the straight-up normal instead of poisoning the solver. */
void surface_eval(const PCoreShapeAsset *asset, double x, double z, double *out_h, Vec3 *out_normal);

/* AABB op for the PCORE_SHAPE_FUNC_SURFACE slot of PCoreShapeOps: body position + the asset's
   own (asymmetric) local box + PCORE_AABB_MARGIN. */
void aabb_func_surface(PCoreBody *b);

/* Ray op: slab test against b->aabb, then an adaptive march looking for a + -> - sign flip of
   y(t) - f(x(t), z(t)) with both end points inside the domain, then bisection to
   PCORE_SURFACE_RAY_BISECT_TOL. The sheet is one-sided: an upward ray from below does not hit. */
bool pcore_surface_raycast(const PCoreBody *b, Vec3 orig, Vec3 dir, double max_dist, double *out_t, Vec3 *out_n);

/* Sphere overlap op: reuses the sphere-vs-surface contact test with a temporary probe sphere. */
bool pcore_surface_overlap_sphere(const PCoreBody *b, Vec3 center, double radius);

/* Narrowphase: analytic surface vs sphere / capsule / box / convex hull.
   Fills out_m with the body_a -> body_b normal convention (identical to the mesh path). */
bool pcore_surface_detect_body(const PCoreBody *surface_body, int surface_idx, const PCoreBody *other,
                               int other_idx, bool surface_is_a, PCorePairProp prop, PCoreManifold *out_m);

/* Shape factory: registers the three callbacks and the local rectangle, no allocation.
   bounds_min / bounds_max are in body-local coordinates (see the convention above). */
int pcore_surface_create_shape(struct PCoreWorld *w, PCoreSurfaceHeightHook height, PCoreSurfaceGradHook grad,
                               PCoreSurfaceDomainHook domain, void *ctx, Vec3 bounds_min, Vec3 bounds_max);

#endif /* PCORE_ENABLE_SURFACE */

#endif
