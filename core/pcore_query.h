#ifndef PCORE_QUERY_H
#define PCORE_QUERY_H

#include "pcore_world.h"
#include <stdbool.h>
#include <stdint.h>

typedef struct
{
    bool hit;
    int body_id;
    int plane_id;
    Vec3 point;
    Vec3 normal;
    double distance;
} PCoreRayHit;

bool pcore_world_raycast(const PCoreWorld *w, Vec3 origin, Vec3 dir, double max_dist,
                         uint32_t layer_mask, PCoreRayHit *out_hit);

int pcore_world_overlap_sphere(const PCoreWorld *w, Vec3 center, double radius,
                               uint32_t layer_mask, int *out_body_ids, int max_results);

int pcore_world_overlap_aabb(const PCoreWorld *w, PCoreAABB box,
                             uint32_t layer_mask, int *out_body_ids, int max_results);

#endif