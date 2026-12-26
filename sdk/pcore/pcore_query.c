#include "pcore_query.h"
#include "pcore_single.h"
#include "pcore_mesh.h"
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

static bool ray_intersect_aabb_fast(Vec3 orig, Vec3 dir, double max_dist, const PCoreAABB *box)
{
    double o[3] = {orig.x, orig.y, orig.z};
    double d[3] = {dir.x, dir.y, dir.z};
    double bmin[3] = {box->min.x, box->min.y, box->min.z};
    double bmax[3] = {box->max.x, box->max.y, box->max.z};

    double t_min = 0.0;
    double t_max = max_dist;
    for (int i = 0; i < 3; ++i)
    {
        if (fabs(d[i]) <= 1e-12)
        {
            if (o[i] < bmin[i] || o[i] > bmax[i])
                return false;
        }
        else
        {
            double inv_d = 1.0 / d[i];
            double t1 = (bmin[i] - o[i]) * inv_d;
            double t2 = (bmax[i] - o[i]) * inv_d;
            if (t1 > t2)
            {
                double tmp = t1;
                t1 = t2;
                t2 = tmp;
            }
            if (t1 > t_min)
                t_min = t1;
            if (t2 < t_max)
                t_max = t2;
            if (t_min > t_max)
                return false;
        }
    }
    return true;
}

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
        t = 0.0;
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

static bool ray_intersect_capsule(Vec3 orig, Vec3 dir, double max_dist, const PCoreBody *b,
                                  double *out_t, Vec3 *out_n)
{
    Vec3 axes[AX_DIM];
    pcore_single_quat_axes(b->rot, axes);

    Vec3 rel = v3_sub(orig, b->pos);
    Vec3 o = {v3_dot(rel, axes[AX_X]), v3_dot(rel, axes[AX_Y]), v3_dot(rel, axes[AX_Z])};
    Vec3 d = {v3_dot(dir, axes[AX_X]), v3_dot(dir, axes[AX_Y]), v3_dot(dir, axes[AX_Z])};

    double r = b->radius;
    double h = b->half_extents.y;
    double best_t = max_dist + 1.0;
    Vec3 best_n_loc = {0.0, 1.0, 0.0};
    bool hit = false;

    double a_cyl = d.x * d.x + d.z * d.z;
    if (a_cyl > 1e-12)
    {
        double b_cyl = o.x * d.x + o.z * d.z;
        double c_cyl = o.x * o.x + o.z * o.z - r * r;
        double discr = b_cyl * b_cyl - a_cyl * c_cyl;
        if (discr >= 0.0)
        {
            double t = (-b_cyl - sqrt(discr)) / a_cyl;
            if (t >= 0.0 && t <= max_dist)
            {
                double y_hit = o.y + d.y * t;
                if (y_hit >= -h && y_hit <= h)
                {
                    best_t = t;
                    best_n_loc = (Vec3){(o.x + d.x * t) / r, 0.0, (o.z + d.z * t) / r};
                    hit = true;
                }
            }
        }
    }

    double cap_y[2] = {-h, h};
    for (int k = 0; k < 2; ++k)
    {
        Vec3 oc = {o.x, o.y - cap_y[k], o.z};
        double b_proj = v3_dot(oc, d);
        double c_sph = v3_len_sq(oc) - r * r;
        double discr = b_proj * b_proj - c_sph;
        if (discr >= 0.0)
        {
            double t = -b_proj - sqrt(discr);
            if (t < 0.0 && c_sph <= 0.0)
                t = 0.0;
            if (t >= 0.0 && t < best_t && t <= max_dist)
            {
                Vec3 hp = v3_add(o, v3_scale(d, t));
                Vec3 n_loc = {hp.x, hp.y - cap_y[k], hp.z};
                double nl = v3_len(n_loc);
                best_t = t;
                best_n_loc = (nl > 1e-12) ? v3_scale(n_loc, 1.0 / nl) : (Vec3){0.0, (k == 0 ? -1.0 : 1.0), 0.0};
                hit = true;
            }
        }
    }

    if (hit)
    {
        *out_t = best_t;
        *out_n = v3_add(v3_add(v3_scale(axes[AX_X], best_n_loc.x), v3_scale(axes[AX_Y], best_n_loc.y)),
                        v3_scale(axes[AX_Z], best_n_loc.z));
    }
    return hit;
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

        // 宽相世界 AABB 快速剔除
        if (!ray_intersect_aabb_fast(origin, ndir, best_t, &b->aabb))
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
        else if (b->shape == PCORE_SHAPE_CAPSULE)
        {
            hit_b = ray_intersect_capsule(origin, ndir, best_t, b, &t, &n);
        }
        else if (b->shape == PCORE_SHAPE_MESH)
        {
            hit_b = pcore_mesh_raycast(b, origin, ndir, best_t, &t, &n);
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

    PCoreAABB query_box = {
        {center.x - radius, center.y - radius, center.z - radius},
        {center.x + radius, center.y + radius, center.z + radius}};
    int count = 0;
    double r_sq = radius * radius;
    for (int i = 0; i < w->body_count; ++i)
    {
        if (count >= max_results)
            break;
        const PCoreBody *b = &w->bodies[i];
        if (!b->active || (b->category_bits & layer_mask) == 0)
            continue;
        // 宽相 AABB 预过滤
        if (b->aabb.max.x < query_box.min.x || b->aabb.min.x > query_box.max.x ||
            b->aabb.max.y < query_box.min.y || b->aabb.min.y > query_box.max.y ||
            b->aabb.max.z < query_box.min.z || b->aabb.min.z > query_box.max.z)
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
        else if (b->shape == PCORE_SHAPE_CAPSULE)
        {
            Vec3 axes[AX_DIM];
            pcore_single_quat_axes(b->rot, axes);
            Vec3 off = v3_scale(axes[AX_Y], b->half_extents.y);
            Vec3 p0 = v3_sub(b->pos, off);
            Vec3 p1 = v3_add(b->pos, off);
            Vec3 ab = v3_sub(p1, p0);
            double ab2 = v3_len_sq(ab);
            double t = (ab2 > 1e-12) ? (v3_dot(v3_sub(center, p0), ab) / ab2) : 0.0;
            if (t < 0.0)
                t = 0.0;
            if (t > 1.0)
                t = 1.0;
            Vec3 closest = v3_add(p0, v3_scale(ab, t));
            double r_sum = radius + b->radius;
            if (v3_len_sq(v3_sub(center, closest)) <= r_sum * r_sum)
            {
                out_body_ids[count++] = i;
            }
        }
        else if (b->shape == PCORE_SHAPE_MESH)
        {
            if (pcore_mesh_overlap_sphere(b, center, radius))
            {
                out_body_ids[count++] = i;
            }
        }
    }
    return count;
}
int pcore_world_overlap_aabb(const PCoreWorld *w, PCoreAABB box,
                             uint32_t layer_mask, int *out_body_ids, int max_results)
{
    if (!w || !out_body_ids || max_results <= 0)
        return 0;
    int count = 0;
    for (int i = 0; i < w->body_count; ++i)
    {
        if (count >= max_results)
            break;
        const PCoreBody *b = &w->bodies[i];
        if (!b->active || (b->category_bits & layer_mask) == 0)
            continue;
        if (b->aabb.min.x <= box.max.x && b->aabb.max.x >= box.min.x &&
            b->aabb.min.y <= box.max.y && b->aabb.max.y >= box.min.y &&
            b->aabb.min.z <= box.max.z && b->aabb.max.z >= box.min.z)
        {
            out_body_ids[count++] = i;
        }
    }
    return count;
}