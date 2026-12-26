#ifndef PCORE_MESH_H
#define PCORE_MESH_H

#include "pcore_types.h"
#include <stdbool.h>

bool pcore_mesh_detect_body(const PCoreBody *mesh_body, int mesh_idx,
                            const PCoreBody *other_body, int other_idx,
                            bool mesh_is_a, PCorePairProp prop, PCoreManifold *out_m);

bool pcore_mesh_raycast(const PCoreBody *mesh_body, Vec3 orig, Vec3 dir, double max_dist,
                        double *out_t, Vec3 *out_n);

bool pcore_mesh_overlap_sphere(const PCoreBody *mesh_body, Vec3 center, double radius);

#endif
