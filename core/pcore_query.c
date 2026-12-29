#include "pcore_query.h"
#include "pcore_single.h"
#include "pcore_mesh.h"
#include "pcore_convex.h"
#include <math.h>
#include <string.h>
#include "pcore_math.h"
#include "pcore_shape.h"

bool pcore_world_raycast(const PCoreWorld *w, Vec3 origin, Vec3 dir, double max_dist, uint32_t layer_mask, PCoreRayHit *out_hit)
{
    if (!w || !out_hit || max_dist <= 0.0)
        return false;
    double dl = v3_len(dir);
    if (dl <= 1e-12)
        return false;
    Vec3 ndir = v3_scale(dir, 1.0 / dl);

    memset(out_hit, 0, sizeof(PCoreRayHit));
    out_hit->body_id = -1;
    out_hit->plane_id = -1;
    double best_t = max_dist;

    for (int p = 0; p < w->plane_count; ++p)
    {
        const PCorePlane *pl = &w->planes[p];
        double denom = v3_dot(ndir, pl->normal);
        if (denom < -1e-12)
        {
            double t = v3_dot(v3_sub(pl->point, origin), pl->normal) / denom;
            if (t >= 0.0 && t < best_t)
            {
                best_t = t;
                out_hit->hit = true;
                out_hit->body_id = -1;
                out_hit->plane_id = p;
                out_hit->distance = t;
                out_hit->point = v3_add(origin, v3_scale(ndir, t));
                out_hit->normal = pl->normal;
            }
        }
    }

    /* Bodies go through the DBVT (O(log N) + exact shape intersection).
       The DBVT gives **exactly equivalent** results to a linear scan: fat boxes only prune, and the t
       comparison semantics (replace only when closer, keep the lower index on ties) match the scan;
       when the tree is unusable we fall back to scanning the whole table. */
    int hit_body = -1;
    double t_hit = 0.0;
    Vec3 n_hit = {0.0, 1.0, 0.0};
    bool dbvt_overflow = false;
    if (pcore_world_dbvt_raycast(w, origin, ndir, best_t, layer_mask, &hit_body, &t_hit, &n_hit, &dbvt_overflow))
    {
        if (t_hit < best_t || (t_hit == best_t && (out_hit->body_id < 0 || hit_body < out_hit->body_id)))
        {
            best_t = t_hit;
            out_hit->hit = true;
            out_hit->body_id = hit_body;
            out_hit->plane_id = -1;
            out_hit->distance = t_hit;
            out_hit->point = v3_add(origin, v3_scale(ndir, t_hit));
            out_hit->normal = n_hit;
        }
    }
    if (!pcore_world_dbvt_usable(w) || dbvt_overflow)
    {
        /* Tree unusable (node pool overflow / empty tree), or the traversal ran out of stack:
           linear scan, semantics item-for-item identical */
        for (int i = 0; i < w->body_count; ++i)
        {
            const PCoreBody *b = &w->bodies[i];
            if (!b->active || (b->category_bits & layer_mask) == 0)
                continue;

            double t = 0.0;
            Vec3 n = {0.0, 1.0, 0.0};
            if (pcore_shape_raycast(b, origin, ndir, best_t, &t, &n) && t < best_t)
            {
                best_t = t;
                out_hit->hit = true;
                out_hit->body_id = i;
                out_hit->plane_id = -1;
                out_hit->distance = t;
                out_hit->point = v3_add(origin, v3_scale(ndir, t));
                out_hit->normal = n;
            }
        }
    }

    return out_hit->hit;
}

int pcore_world_overlap_sphere(const PCoreWorld *w, Vec3 center, double radius, uint32_t layer_mask, int *out_body_ids, int max_results)
{
    if (!w || !out_body_ids || max_results <= 0 || radius < 0.0)
        return 0;
    if (pcore_world_dbvt_usable(w))
    {
        bool ovf = false;
        int n = pcore_world_dbvt_overlap_sphere(w, center, radius, layer_mask, out_body_ids,
                                                max_results, &ovf);
        if (!ovf)
            return n;
        /* partial result would silently miss bodies: redo linearly below */
    }
    int count = 0;
    for (int i = 0; i < w->body_count && count < max_results; ++i)
    {
        const PCoreBody *b = &w->bodies[i];
        if (!b->active || (b->category_bits & layer_mask) == 0)
            continue;
        if (pcore_shape_overlap_sphere(b, center, radius))
        {
            out_body_ids[count++] = i;
        }
    }
    return count;
}
int pcore_world_overlap_aabb(const PCoreWorld *w, PCoreAABB box, uint32_t layer_mask, int *out_body_ids, int max_results)
{
    if (!w || !out_body_ids || max_results <= 0)
        return 0;
    if (pcore_world_dbvt_usable(w))
    {
        bool ovf = false;
        int n = pcore_world_dbvt_overlap_aabb(w, box, layer_mask, out_body_ids, max_results, &ovf);
        if (!ovf)
            return n;
    }
    int count = 0;
    for (int i = 0; i < w->body_count && count < max_results; ++i)
    {
        const PCoreBody *b = &w->bodies[i];
        if (!b->active || (b->category_bits & layer_mask) == 0)
            continue;
        if ((b->aabb.min.x <= box.max.x && b->aabb.max.x >= box.min.x) &&
            (b->aabb.min.y <= box.max.y && b->aabb.max.y >= box.min.y) &&
            (b->aabb.min.z <= box.max.z && b->aabb.max.z >= box.min.z))
        {
            out_body_ids[count++] = i;
        }
    }
    return count;
}