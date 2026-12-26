#include "pcore_query.h"
#include "pcore_single.h"
#include "pcore_mesh.h"
#include "pcore_convex.h"
#include <math.h>
#include <string.h>

static inline Vec3 v3_sub(Vec3 a, Vec3 b) { return (Vec3){a.x - b.x, a.y - b.y, a.z - b.z}; }
static inline Vec3 v3_add(Vec3 a, Vec3 b) { return (Vec3){a.x + b.x, a.y + b.y, a.z + b.z}; }
static inline Vec3 v3_scale(Vec3 a, double s) { return (Vec3){a.x * s, a.y * s, a.z * s}; }
static inline double v3_dot(Vec3 a, Vec3 b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
static inline double v3_len_sq(Vec3 a) { return v3_dot(a, a); }
static inline double v3_len(Vec3 a) { return sqrt(v3_len_sq(a)); }
static inline double clamp_d(double v, double lo, double hi) { return (v < lo) ? lo : ((v > hi) ? hi : v); }

static bool ray_sphere(Vec3 orig, Vec3 dir, Vec3 center, double radius, double max_dist, double *out_t, Vec3 *out_n)
{
    Vec3 oc = v3_sub(orig, center);
    double b = v3_dot(oc, dir);
    double c = v3_len_sq(oc) - radius * radius;
    if (c > 0.0 && b > 0.0)
        return false;
    double disc = b * b - c;
    if (disc < 0.0)
        return false;
    double t = -b - sqrt(disc);
    if (t < 0.0)
        t = 0.0;
    if (t > max_dist)
        return false;
    Vec3 hit_p = v3_add(orig, v3_scale(dir, t));
    Vec3 n = v3_sub(hit_p, center);
    double nl = v3_len(n);
    *out_t = t;
    *out_n = (nl > 1e-12) ? v3_scale(n, 1.0 / nl) : (Vec3){0.0, 1.0, 0.0};
    return true;
}

static bool ray_obb(Vec3 orig, Vec3 dir, const PCoreBody *b, double max_dist, double *out_t, Vec3 *out_n)
{
    Vec3 axes[3];
    pcore_single_quat_axes(b->rot, axes);
    Vec3 rel_o = v3_sub(orig, b->pos);
    double o[3] = {v3_dot(rel_o, axes[0]), v3_dot(rel_o, axes[1]), v3_dot(rel_o, axes[2])};
    double d[3] = {v3_dot(dir, axes[0]), v3_dot(dir, axes[1]), v3_dot(dir, axes[2])};
    double h[3] = {b->half_extents.x, b->half_extents.y, b->half_extents.z};

    double tmin = 0.0;
    double tmax = max_dist;
    int hit_axis = 0;
    double hit_sign = 1.0;

    for (int i = 0; i < 3; ++i)
    {
        if (fabs(d[i]) < 1e-12)
        {
            if (o[i] < -h[i] || o[i] > h[i])
                return false;
        }
        else
        {
            double inv_d = 1.0 / d[i];
            double t1 = (-h[i] - o[i]) * inv_d;
            double t2 = (h[i] - o[i]) * inv_d;
            double sign = -1.0;
            if (t1 > t2)
            {
                double tmp = t1;
                t1 = t2;
                t2 = tmp;
                sign = 1.0;
            }
            if (t1 > tmin)
            {
                tmin = t1;
                hit_axis = i;
                hit_sign = sign;
            }
            if (t2 < tmax)
                tmax = t2;
            if (tmin > tmax)
                return false;
        }
    }

    *out_t = tmin;
    *out_n = v3_scale(axes[hit_axis], hit_sign);
    return true;
}

static bool ray_capsule(Vec3 orig, Vec3 dir, const PCoreBody *b, double max_dist, double *out_t, Vec3 *out_n)
{
    Vec3 axes[3];
    pcore_single_quat_axes(b->rot, axes);
    double h = b->half_extents.y;
    double r = b->radius;
    Vec3 pa = v3_sub(b->pos, v3_scale(axes[1], h));
    Vec3 pb = v3_add(b->pos, v3_scale(axes[1], h));

    double best_t = max_dist + 1.0;
    Vec3 best_n = {0.0, 1.0, 0.0};
    bool hit = false;

    double t_cap;
    Vec3 n_cap;
    if (ray_sphere(orig, dir, pa, r, max_dist, &t_cap, &n_cap) && t_cap < best_t)
    {
        best_t = t_cap;
        best_n = n_cap;
        hit = true;
    }
    if (ray_sphere(orig, dir, pb, r, max_dist, &t_cap, &n_cap) && t_cap < best_t)
    {
        best_t = t_cap;
        best_n = n_cap;
        hit = true;
    }

    Vec3 d_ax = axes[1];
    Vec3 ao = v3_sub(orig, pa);
    Vec3 d_perp = v3_sub(dir, v3_scale(d_ax, v3_dot(dir, d_ax)));
    Vec3 ao_perp = v3_sub(ao, v3_scale(d_ax, v3_dot(ao, d_ax)));
    double A = v3_len_sq(d_perp);
    if (A > 1e-12)
    {
        double B = v3_dot(ao_perp, d_perp);
        double C = v3_len_sq(ao_perp) - r * r;
        double disc = B * B - A * C;
        if (disc >= 0.0)
        {
            double t = (-B - sqrt(disc)) / A;
            if (t >= 0.0 && t <= max_dist && t < best_t)
            {
                Vec3 hp = v3_add(orig, v3_scale(dir, t));
                double proj = v3_dot(v3_sub(hp, pa), d_ax);
                if (proj >= 0.0 && proj <= 2.0 * h)
                {
                    Vec3 axis_pt = v3_add(pa, v3_scale(d_ax, proj));
                    Vec3 n = v3_sub(hp, axis_pt);
                    double nl = v3_len(n);
                    best_t = t;
                    best_n = (nl > 1e-12) ? v3_scale(n, 1.0 / nl) : (Vec3){1.0, 0.0, 0.0};
                    hit = true;
                }
            }
        }
    }

    if (hit)
    {
        *out_t = best_t;
        *out_n = best_n;
    }
    return hit;
}

static bool ray_body_single(const PCoreBody *b, Vec3 orig, Vec3 dir, double max_dist, double *out_t, Vec3 *out_n)
{
    if (b->shape == PCORE_SHAPE_SPHERE)
        return ray_sphere(orig, dir, b->pos, b->radius, max_dist, out_t, out_n);
    if (b->shape == PCORE_SHAPE_BOX)
        return ray_obb(orig, dir, b, max_dist, out_t, out_n);
    if (b->shape == PCORE_SHAPE_CAPSULE)
        return ray_capsule(orig, dir, b, max_dist, out_t, out_n);
    if (b->shape == PCORE_SHAPE_MESH)
        return pcore_mesh_raycast(b, orig, dir, max_dist, out_t, out_n);
    if (b->shape == PCORE_SHAPE_CONVEX)
        return pcore_convex_raycast(b, orig, dir, max_dist, out_t, out_n);
    if (b->shape == PCORE_SHAPE_COMPOUND && b->shape_asset)
    {
        Vec3 axes[3];
        pcore_single_quat_axes(b->rot, axes);
        double best_t = max_dist;
        Vec3 best_n = {0.0, 1.0, 0.0};
        bool hit = false;
        for (int c = 0; c < b->shape_asset->child_count; ++c)
        {
            const PCoreCompoundChild *ch = &b->shape_asset->children[c];
            if (!ch->child_asset)
                continue;
            PCoreBody sub = *b;
            sub.shape = ch->child_asset->type;
            sub.shape_asset = ch->child_asset;
            sub.radius = ch->child_asset->radius;
            sub.half_extents = ch->child_asset->half_extents;
            sub.pos = (Vec3){
                b->pos.x + axes[0].x * ch->local_pos.x + axes[1].x * ch->local_pos.y + axes[2].x * ch->local_pos.z,
                b->pos.y + axes[0].y * ch->local_pos.x + axes[1].y * ch->local_pos.y + axes[2].y * ch->local_pos.z,
                b->pos.z + axes[0].z * ch->local_pos.x + axes[1].z * ch->local_pos.y + axes[2].z * ch->local_pos.z};
            double t;
            Vec3 n;
            if (ray_body_single(&sub, orig, dir, best_t, &t, &n) && t < best_t)
            {
                best_t = t;
                best_n = n;
                hit = true;
            }
        }
        if (hit)
        {
            *out_t = best_t;
            *out_n = best_n;
        }
        return hit;
    }
    return false;
}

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

    for (int i = 0; i < w->body_count; ++i)
    {
        const PCoreBody *b = &w->bodies[i];
        if (!b->active || (b->category_bits & layer_mask) == 0)
            continue;

        double t = 0.0;
        Vec3 n = {0.0, 1.0, 0.0};
        if (ray_body_single(b, origin, ndir, best_t, &t, &n) && t < best_t)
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

    return out_hit->hit;
}

static bool sphere_overlap_body_single(const PCoreBody *b, Vec3 center, double radius)
{
    double r_sum = radius + b->radius;
    if (b->shape == PCORE_SHAPE_SPHERE)
    {
        return v3_len_sq(v3_sub(center, b->pos)) <= r_sum * r_sum;
    }
    if (b->shape == PCORE_SHAPE_CAPSULE)
    {
        Vec3 axes[3];
        pcore_single_quat_axes(b->rot, axes);
        double h = b->half_extents.y;
        Vec3 pa = v3_sub(b->pos, v3_scale(axes[1], h));
        Vec3 pb = v3_add(b->pos, v3_scale(axes[1], h));
        Vec3 ab = v3_sub(pb, pa);
        double len2 = v3_len_sq(ab);
        double t = (len2 > 1e-14) ? clamp_d(v3_dot(v3_sub(center, pa), ab) / len2, 0.0, 1.0) : 0.0;
        Vec3 closest = v3_add(pa, v3_scale(ab, t));
        return v3_len_sq(v3_sub(center, closest)) <= r_sum * r_sum;
    }
    if (b->shape == PCORE_SHAPE_MESH)
    {
        return pcore_mesh_overlap_sphere(b, center, radius);
    }
    if (b->shape == PCORE_SHAPE_CONVEX)
    {
        return pcore_convex_overlap_sphere(b, center, radius);
    }
    if (b->shape == PCORE_SHAPE_COMPOUND && b->shape_asset)
    {
        Vec3 axes[3];
        pcore_single_quat_axes(b->rot, axes);
        for (int c = 0; c < b->shape_asset->child_count; ++c)
        {
            const PCoreCompoundChild *ch = &b->shape_asset->children[c];
            if (!ch->child_asset)
                continue;
            PCoreBody sub = *b;
            sub.shape = ch->child_asset->type;
            sub.shape_asset = ch->child_asset;
            sub.radius = ch->child_asset->radius;
            sub.half_extents = ch->child_asset->half_extents;
            sub.pos = (Vec3){
                b->pos.x + axes[0].x * ch->local_pos.x + axes[1].x * ch->local_pos.y + axes[2].x * ch->local_pos.z,
                b->pos.y + axes[0].y * ch->local_pos.x + axes[1].y * ch->local_pos.y + axes[2].y * ch->local_pos.z,
                b->pos.z + axes[0].z * ch->local_pos.x + axes[1].z * ch->local_pos.y + axes[2].z * ch->local_pos.z};
            if (sphere_overlap_body_single(&sub, center, radius))
                return true;
        }
        return false;
    }
    Vec3 axes[3];
    pcore_single_quat_axes(b->rot, axes);
    Vec3 d = v3_sub(center, b->pos);
    Vec3 rel = {v3_dot(d, axes[0]), v3_dot(d, axes[1]), v3_dot(d, axes[2])};
    Vec3 h = b->half_extents;
    Vec3 cl = {clamp_d(rel.x, -h.x, h.x), clamp_d(rel.y, -h.y, h.y), clamp_d(rel.z, -h.z, h.z)};
    return v3_len_sq(v3_sub(rel, cl)) <= radius * radius;
}
int pcore_world_overlap_sphere(const PCoreWorld *w, Vec3 center, double radius, uint32_t layer_mask, int *out_body_ids, int max_results)
{
    if (!w || !out_body_ids || max_results <= 0 || radius < 0.0)
        return 0;
    int count = 0;
    for (int i = 0; i < w->body_count && count < max_results; ++i)
    {
        const PCoreBody *b = &w->bodies[i];
        if (!b->active || (b->category_bits & layer_mask) == 0)
            continue;
        if (sphere_overlap_body_single(b, center, radius))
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