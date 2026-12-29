#ifndef PCORE_CONVEX_H
#define PCORE_CONVEX_H

#include "pcore_types.h"
#include <stdbool.h>

bool pcore_convex_detect_bodies(const PCoreBody *a, int idx_a,
                                const PCoreBody *b, int idx_b,
                                PCorePairProp prop, PCoreManifold *out_m);

bool pcore_convex_detect_plane(const PCoreBody *b, int body_idx,
                               const PCorePlane *pl, int plane_idx,
                               PCorePairProp prop, PCoreManifold *out_m);

bool pcore_convex_raycast(const PCoreBody *b, Vec3 orig, Vec3 dir, double max_dist,
                          double *out_t, Vec3 *out_n);

/* Conservative fallback for degenerate EPA (MTV candidate axes). Exported separately only so
   this path can be tested directly: a degenerate case where "EPA must fail" is hard to construct
   in practice, so without exporting it the path would never be covered. */
void pcore_convex_fallback_contact(const PCoreBody *a, const Vec3 ax_a[3], const PCoreBody *b,
                                   const Vec3 ax_b[3], Vec3 *out_normal, double *out_pen,
                                   Vec3 *out_contact);

bool pcore_convex_overlap_sphere(const PCoreBody *hull, Vec3 center, double radius);

/* T3.1 -- GJK closest-point / separation distance between two bodies.
   Sign convention:
     > 0  separated, the value is the exact Euclidean surface distance, out_normal is the unit
          direction from A towards B, out_pt_a / out_pt_b are the surface points
       0  exactly touching (within PCORE_GJK_CORE_EPS)
     < 0  penetrating, |value| is the depth reported by the existing EPA narrow phase (reused, not
          reimplemented); out_pt_a / out_pt_b / out_normal describe the contact.
   Sphere and capsule are contracted to their core skeleton (a point / a segment) before the loop,
   so curved shapes converge in a handful of iterations instead of sliding along their surface. */
double pcore_convex_distance(const PCoreBody *a, const PCoreBody *b, Vec3 *out_pt_a, Vec3 *out_pt_b,
                             Vec3 *out_normal);

#endif
