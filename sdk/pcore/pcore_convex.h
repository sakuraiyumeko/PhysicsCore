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

/* EPA 退化时的保守回退（MTV 候选轴）。单独导出只为能直测这条路径：
   实际场景里很难造出"EPA 必失败"的退化用例，不导出就永远测不到。 */
void pcore_convex_fallback_contact(const PCoreBody *a, const Vec3 ax_a[3], const PCoreBody *b,
                                   const Vec3 ax_b[3], Vec3 *out_normal, double *out_pen,
                                   Vec3 *out_contact);

bool pcore_convex_overlap_sphere(const PCoreBody *hull, Vec3 center, double radius);

#endif
