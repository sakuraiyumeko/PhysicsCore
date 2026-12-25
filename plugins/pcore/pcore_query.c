#include "pcore_query.h"
#include "pcore_single.h"
#include <math.h>
#include <string.h>

enum
{
    AX_X = 0,
    AX_Y = 1,
    AX_Z = 2,
    AX_DIM = 3
};

static inline Vec3 v3_add(Vec3 a, Vec3 b) { return (Vec3){a.x + b.x, a.y + b.y, a.z + b.z}; }
static inline Vec3 v3_sub(Vec3 a, Vec3 b) { return (Vec3){a.x - b.x, a.y - b.y, a.z - b.z}; }
static inline Vec3 v3_scale(Vec3 a, double s) { return (Vec3){a.x * s, a.y * s, a.z * s}; }
static inline double v3_dot(Vec3 a, Vec3 b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
static inline double v3_len_sq(Vec3 a) { return v3_dot(a, a); }
static inline double v3_len(Vec3 a) { return sqrt(v3_len_sq(a)); }

static bool ray_intersect_plane(Vec3 orig, Vec3 dir, double max_dist, const PCorePlane *pl,
                                double *out_t, Vec3 *out_n)
{
    double denom = v3_dot(dir, pl->normal);
    if (fabs(denom) <= 1e-12)
        return false;
    double t = v3_dot(v3_sub(pl->point, orig), pl->normal) / denom;
    if (t < 0.0 || t > max_dist)
        return false;
    *out_t = t;
    *out_n = (denom < 0.0) ? pl->normal : v3_scale(pl->normal, -1.0);
    return true;
}

static bool ray_intersect_sphere(Vec3 orig, Vec3 dir, double max_dist, const PCoreBody *b,
                                 double *out_t, Vec3 *out_n)
{
    Vec3 oc = v3_sub(orig, b->pos);
    double b_proj = v3_dot(oc, dir);
    double c = v3_len_sq(oc) - b->radius * b->radius;
    if (c > 0.0 && b_proj > 0.0)
        return false;

    double discr = b_proj * b_proj - c;
    if (discr < 0.0)
        return false;

    double t = -b_proj - sqrt(discr);
    if (t < 0.0)
        t = 0.0; // 射线起点在球体内部
    if (t > max_dist)
        return false;

    Vec3 hit_pt = v3_add(orig, v3_scale(dir, t));
    Vec3 n = v3_sub(hit_pt, b->pos);
    double n_len = v3_len(n);
    *out_t = t;
    *out_n = (n_len > 1e-12) ? v3_scale(n, 1.0 / n_len) : v3_scale(dir, -1.0);
    return true;
}

static bool ray_intersect_obb(Vec3 orig, Vec3 dir, double max_dist, const PCoreBody *b,
                              double *out_t, Vec3 *out_n)
{
    Vec3 axes[AX_DIM];
    pcore_single_quat_axes(b->rot, axes);

    Vec3 rel_orig = v3_sub(orig, b->pos);
    double orig_loc[AX_DIM] = {v3_dot(rel_orig, axes[AX_X]), v3_dot(rel_orig, axes[AX_Y]), v3_dot(rel_orig, axes[AX_Z])};
    double dir_loc[AX_DIM] = {v3_dot(dir, axes[AX_X]), v3_dot(dir, axes[AX_Y]), v3_dot(dir, axes[AX_Z])};
    double ext[AX_DIM] = {b->half_extents.x, b->half_extents.y, b->half_extents.z};

    double t_min = 0.0;
    double t_max = max_dist;
    int hit_axis = -1;
    double hit_sign = 1.0;

    for (int i = 0; i < AX_DIM; ++i)
    {
        if (fabs(dir_loc[i]) <= 1e-12)
        {
            if (orig_loc[i] < -ext[i] || orig_loc[i] > ext[i])
                return false;
        }
        else
        {
            double inv_d = 1.0 / dir_loc[i];
            double t1 = (-ext[i] - orig_loc[i]) * inv_d;
            double t2 = (ext[i] - orig_loc[i]) * inv_d;
            double sign = -1.0;
            if (t1 > t2)
            {
                double tmp = t1;
                t1 = t2;
                t2 = tmp;
                sign = 1.0;
            }
            if (t1 > t_min)
            {
                t_min = t1;
                hit_axis = i;
                hit_sign = sign;
            }
            if (t2 < t_max)
            {
                t_max = t2;
            }
            if (t_min > t_max)
                return false;
        }
    }

    *out_t = t_min;
    if (hit_axis >= 0)
    {
        *out_n = v3_scale(axes[hit_axis], hit_sign);
    }
    else
    {
        // 射线起点就在 OBB 内部，取最近表面法线
        double min_pen = 1e18;
        int best_ax = 0;
        double best_sgn = 1.0;
        for (int i = 0; i < AX_DIM; ++i)
        {
            double d_pos = ext[i] - orig_loc[i];
            double d_neg = orig_loc[i] + ext[i];
            if (d_pos < min_pen)
            {
                min_pen = d_pos;
                best_ax = i;
                best_sgn = 1.0;
            }
            if (d_neg < min_pen)
            {
                min_pen = d_neg;
                best_ax = i;
                best_sgn = -1.0;
            }
        }
        *out_n = v3_scale(axes[best_ax], best_sgn);
    }
    return true;
}

bool pcore_world_raycast(const PCoreWorld *w, Vec3 origin, Vec3 dir, double max_dist,
                         uint32_t layer_mask, PCoreRayHit *out_hit)
{
    if (!w || !out_hit || max_dist <= 0.0)
        return false;

    memset(out_hit, 0, sizeof(PCoreRayHit));
    out_hit->body_id = -1;
    out_hit->plane_id = -1;

    double len = v3_len(dir);
    if (len <= 1e-12)
        return false;
    Vec3 ndir = v3_scale(dir, 1.0 / len);

    double best_t = max_dist;
    bool found = false;

    for (int p = 0; p < w->plane_count; ++p)
    {
        double t;
        Vec3 n;
        if (ray_intersect_plane(origin, ndir, best_t, &w->planes[p], &t, &n))
        {
            best_t = t;
            found = true;
            out_hit->body_id = -1;
            out_hit->plane_id = p;
            out_hit->normal = n;
        }
    }

    for (int i = 0; i < w->body_count; ++i)
    {
        const PCoreBody *b = &w->bodies[i];
        if (!b->active || (b->category_bits & layer_mask) == 0)
            continue;

        double t;
        Vec3 n;
        bool hit_b = false;
        if (b->shape == PCORE_SHAPE_SPHERE)
        {
            hit_b = ray_intersect_sphere(origin, ndir, best_t, b, &t, &n);
        }
        else if (b->shape == PCORE_SHAPE_BOX)
        {
            hit_b = ray_intersect_obb(origin, ndir, best_t, b, &t, &n);
        }

        if (hit_b)
        {
            best_t = t;
            found = true;
            out_hit->body_id = i;
            out_hit->plane_id = -1;
            out_hit->normal = n;
        }
    }

    if (found)
    {
        out_hit->hit = true;
        out_hit->distance = best_t;
        out_hit->point = v3_add(origin, v3_scale(ndir, best_t));
    }
    return found;
}

int pcore_world_overlap_sphere(const PCoreWorld *w, Vec3 center, double radius,
                               uint32_t layer_mask, int *out_body_ids, int max_results)
{
    if (!w || radius < 0.0 || !out_body_ids || max_results <= 0)
        return 0;

    int count = 0;
    double r_sq = radius * radius;

    for (int i = 0; i < w->body_count; ++i)
    {
        if (count >= max_results)
            break;
        const PCoreBody *b = &w->bodies[i];
        if (!b->active || (b->category_bits & layer_mask) == 0)
            continue;

        if (b->shape == PCORE_SHAPE_SPHERE)
        {
            double r_sum = radius + b->radius;
            if (v3_len_sq(v3_sub(center, b->pos)) <= r_sum * r_sum)
            {
                out_body_ids[count++] = i;
            }
        }
        else if (b->shape == PCORE_SHAPE_BOX)
        {
            Vec3 axes[AX_DIM];
            pcore_single_quat_axes(b->rot, axes);
            Vec3 d = v3_sub(center, b->pos);
            double h[AX_DIM] = {b->half_extents.x, b->half_extents.y, b->half_extents.z};
            Vec3 closest = b->pos;
            for (int k = 0; k < AX_DIM; ++k)
            {
                double dist = v3_dot(d, axes[k]);
                if (dist > h[k])
                    dist = h[k];
                if (dist < -h[k])
                    dist = -h[k];
                closest = v3_add(closest, v3_scale(axes[k], dist));
            }
            if (v3_len_sq(v3_sub(center, closest)) <= r_sq)
            {
                out_body_ids[count++] = i;
            }
        }
    }
    return count;
}
