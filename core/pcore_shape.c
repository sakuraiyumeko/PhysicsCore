#include "pcore_shape.h"

#include <math.h>
#include <stdlib.h>
#include <string.h>

#include "pcore_convex.h"
#include "pcore_math.h"
#include "pcore_mesh.h"
#include "pcore_surface.h"
#include "pcore_world.h"

/* ============================================================================
   Shape subsystem
   Still implements the public pcore_world_* signatures (declared in pcore_world.h),
   plus pcore_shape_* dispatch entry points that route through the policy table.
   ============================================================================ */

/* ---------- Triangle mesh flat BVH ---------- */

/* Union AABB over every triangle in the range */
static void bvh_range_aabb(const PCoreTriangle *tris, const int *idx, int first, int count, PCoreAABB *out)
{
    PCoreAABB box = tris[idx[first]].aabb;
    for (int i = 1; i < count; ++i)
    {
        const PCoreAABB *t = &tris[idx[first + i]].aabb;
        if (t->min.x < box.min.x) box.min.x = t->min.x;
        if (t->min.y < box.min.y) box.min.y = t->min.y;
        if (t->min.z < box.min.z) box.min.z = t->min.z;
        if (t->max.x > box.max.x) box.max.x = t->max.x;
        if (t->max.y > box.max.y) box.max.y = t->max.y;
        if (t->max.z > box.max.z) box.max.z = t->max.z;
    }
    *out = box;
}

/* Recursive build, returns this node's index; nodes stay in pre-order, idx is partitioned in place */
static int bvh_build(PCoreBVHNode *nodes, int *node_count,
                     const PCoreTriangle *tris, int *idx, int first, int count, int depth)
{
    int node = (*node_count)++;
    PCoreAABB box;
    bvh_range_aabb(tris, idx, first, count, &box);
    nodes[node].aabb = box;
    nodes[node].left = -1;
    nodes[node].right_or_first = first;
    nodes[node].tri_count = count;

    if (count <= PCORE_BVH_LEAF_SIZE || depth >= PCORE_BVH_MAX_DEPTH)
        return node;

    /* Centroid bounds, split at the midpoint of the longest axis (cheap, good enough for uniform terrain meshes) */
    Vec3 cmin = {1e300, 1e300, 1e300};
    Vec3 cmax = {-1e300, -1e300, -1e300};
    for (int i = 0; i < count; ++i)
    {
        const PCoreTriangle *t = &tris[idx[first + i]];
        Vec3 c = {0.5 * (t->aabb.min.x + t->aabb.max.x), 0.5 * (t->aabb.min.y + t->aabb.max.y),
                  0.5 * (t->aabb.min.z + t->aabb.max.z)};
        if (c.x < cmin.x) cmin.x = c.x;
        if (c.y < cmin.y) cmin.y = c.y;
        if (c.z < cmin.z) cmin.z = c.z;
        if (c.x > cmax.x) cmax.x = c.x;
        if (c.y > cmax.y) cmax.y = c.y;
        if (c.z > cmax.z) cmax.z = c.z;
    }
    double ex = cmax.x - cmin.x, ey = cmax.y - cmin.y, ez = cmax.z - cmin.z;
    int axis = 0;
    double ext = ex;
    if (ey > ext) { axis = 1; ext = ey; }
    if (ez > ext) { axis = 2; ext = ez; }
    if (ext <= PCORE_BVH_MIN_EXTENT)
        return node; /* all centroids coincide, nothing to split on, keep as a leaf */

    double mid_val = ((axis == 0) ? cmin.x : (axis == 1) ? cmin.y : cmin.z) + 0.5 * ext;
    int i = first, j = first + count - 1;
    while (i <= j)
    {
        const PCoreTriangle *t = &tris[idx[i]];
        double c = (axis == 0) ? 0.5 * (t->aabb.min.x + t->aabb.max.x)
                               : (axis == 1) ? 0.5 * (t->aabb.min.y + t->aabb.max.y)
                                             : 0.5 * (t->aabb.min.z + t->aabb.max.z);
        if (c < mid_val)
        {
            i++;
        }
        else
        {
            int tmp = idx[i];
            idx[i] = idx[j];
            idx[j] = tmp;
            j--;
        }
    }
    int split = i;
    if (split <= first || split >= first + count)
        split = first + count / 2; /* degenerate fallback: split in half */

    int l = bvh_build(nodes, node_count, tris, idx, first, split - first, depth + 1);
    int r = bvh_build(nodes, node_count, tris, idx, split, first + count - split, depth + 1);
    nodes[node].left = l;
    nodes[node].right_or_first = r;
    nodes[node].tri_count = 0;
    return node;
}

/* Build the BVH for a mesh shape; on failure leave it NULL - the three mesh queries fall back to a full scan */
static void build_mesh_bvh(PCoreWorld *w, PCoreShapeAsset *s)
{
    int n = s->triangle_count;
    if (n <= 0)
        return;
    PCoreBVHNode *nodes = (PCoreBVHNode *)pcore_allocator_alloc(&w->allocator, sizeof(PCoreBVHNode) * (size_t)(2 * n));
    int *idx = (int *)pcore_allocator_alloc(&w->allocator, sizeof(int) * (size_t)n);
    PCoreTriangle *scratch = (PCoreTriangle *)pcore_allocator_alloc(&w->allocator, sizeof(PCoreTriangle) * (size_t)n);
    if (!nodes || !idx || !scratch)
    {
        pcore_allocator_free(&w->allocator, nodes);
        pcore_allocator_free(&w->allocator, idx);
        pcore_allocator_free(&w->allocator, scratch);
        return;
    }
    for (int i = 0; i < n; ++i)
        idx[i] = i;

    int node_count = 0;
    bvh_build(nodes, &node_count, s->triangles, idx, 0, n, 0);

    /* Reorder triangles by idx so each leaf owns one contiguous run of triangles */
    memcpy(scratch, s->triangles, sizeof(PCoreTriangle) * (size_t)n);
    for (int i = 0; i < n; ++i)
        s->triangles[i] = scratch[idx[i]];

    pcore_allocator_free(&w->allocator, scratch);
    pcore_allocator_free(&w->allocator, idx);
    s->bvh_nodes = nodes;
    s->bvh_node_count = node_count;
}

/* ---------- AABB: three implementations cover all six shapes ---------- */

static void aabb_sphere(PCoreBody *b)
{
    double r = b->radius + PCORE_AABB_MARGIN;
    b->aabb.min = (Vec3){b->pos.x - r, b->pos.y - r, b->pos.z - r};
    b->aabb.max = (Vec3){b->pos.x + r, b->pos.y + r, b->pos.z + r};
}

static void aabb_capsule(PCoreBody *b)
{
    Vec3 axes[3];
    pcore_single_quat_axes(b->rot, axes);
    double h = b->half_extents.y;
    double r = b->radius + PCORE_AABB_MARGIN;
    double ex = fabs(axes[1].x) * h + r;
    double ey = fabs(axes[1].y) * h + r;
    double ez = fabs(axes[1].z) * h + r;
    b->aabb.min = (Vec3){b->pos.x - ex, b->pos.y - ey, b->pos.z - ez};
    b->aabb.max = (Vec3){b->pos.x + ex, b->pos.y + ey, b->pos.z + ez};
}

static void aabb_oriented(PCoreBody *b)
{
    Vec3 axes[3];
    pcore_single_quat_axes(b->rot, axes);
    Vec3 h = b->half_extents;
    double ex = fabs(axes[0].x) * h.x + fabs(axes[1].x) * h.y + fabs(axes[2].x) * h.z + PCORE_AABB_MARGIN;
    double ey = fabs(axes[0].y) * h.x + fabs(axes[1].y) * h.y + fabs(axes[2].y) * h.z + PCORE_AABB_MARGIN;
    double ez = fabs(axes[0].z) * h.x + fabs(axes[1].z) * h.y + fabs(axes[2].z) * h.z + PCORE_AABB_MARGIN;
    b->aabb.min = (Vec3){b->pos.x - ex, b->pos.y - ey, b->pos.z - ez};
    b->aabb.max = (Vec3){b->pos.x + ex, b->pos.y + ey, b->pos.z + ez};
}

/* ---------- Inertia ---------- */

void pcore_shape_update_inertia(PCoreBody *b); /* the compound branch recurses */

static void inertia_zero(PCoreBody *b)
{
    b->inv_inertia_b = (Vec3){0.0, 0.0, 0.0};
}

static void inertia_sphere(PCoreBody *b)
{
    double r2 = b->radius * b->radius;
    double inv_i = (r2 > PCORE_EPSILON) ? (PCORE_SPHERE_INV_FACTOR / (b->mass * r2)) : 0.0;
    b->inv_inertia_b = (Vec3){inv_i, inv_i, inv_i};
}

static void inertia_capsule(PCoreBody *b)
{
    double r = b->radius;
    double h = b->half_extents.y;
    double r2 = r * r;
    double cyl_vol = PCORE_PI * r2 * (2.0 * h);
    double sph_vol = PCORE_CAPSULE_HEMI_VOL * PCORE_PI * r2 * r;
    double tot_vol = cyl_vol + sph_vol;
    if (tot_vol <= PCORE_EPSILON)
    {
        inertia_zero(b);
        return;
    }
    double m_cyl = b->mass * (cyl_vol / tot_vol);
    double m_sph = b->mass * (sph_vol / tot_vol);
    double iy = PCORE_CAPSULE_CYL_AXIAL * m_cyl * r2 + PCORE_CAPSULE_SPH_FACTOR * m_sph * r2;
    double ixz = m_cyl * (PCORE_CAPSULE_CYL_TRANS_R * r2 + PCORE_CAPSULE_CYL_TRANS_H * h * h) /
                     PCORE_CAPSULE_CYL_TRANS_DENOM +
                 m_sph * (PCORE_CAPSULE_SPH_FACTOR * r2 + h * h + PCORE_CAPSULE_HEMI_COM * r * h);
    b->inv_inertia_b.x = (ixz > PCORE_EPSILON) ? (1.0 / ixz) : 0.0;
    b->inv_inertia_b.y = (iy > PCORE_EPSILON) ? (1.0 / iy) : 0.0;
    b->inv_inertia_b.z = (ixz > PCORE_EPSILON) ? (1.0 / ixz) : 0.0;
}

/* Box / convex hull / childless compound all use bounding-box inertia */
static void inertia_boxlike(PCoreBody *b)
{
    Vec3 h = b->half_extents;
    double ix = h.y * h.y + h.z * h.z;
    double iy = h.x * h.x + h.z * h.z;
    double iz = h.x * h.x + h.y * h.y;
    b->inv_inertia_b.x = (ix > PCORE_EPSILON) ? (PCORE_BOX_INERTIA_FACTOR / (b->mass * ix)) : 0.0;
    b->inv_inertia_b.y = (iy > PCORE_EPSILON) ? (PCORE_BOX_INERTIA_FACTOR / (b->mass * iy)) : 0.0;
    b->inv_inertia_b.z = (iz > PCORE_EPSILON) ? (PCORE_BOX_INERTIA_FACTOR / (b->mass * iz)) : 0.0;
}

/* Compose with the parallel axis theorem */
static void inertia_compound(PCoreBody *b)
{
    if (!b->shape_asset || b->shape_asset->child_count <= 0)
    {
        inertia_boxlike(b);
        return;
    }
    const PCoreShapeAsset *comp = b->shape_asset;
    double sum_w = 0.0;
    for (int c = 0; c < comp->child_count; ++c)
        sum_w += comp->children[c].mass_weight;
    if (sum_w <= PCORE_EPSILON)
    {
        inertia_zero(b);
        return;
    }
    double tot_ix = 0.0, tot_iy = 0.0, tot_iz = 0.0;
    for (int c = 0; c < comp->child_count; ++c)
    {
        const PCoreCompoundChild *ch = &comp->children[c];
        if (!ch->child_asset)
            continue;
        PCoreBody sub;
        memset(&sub, 0, sizeof(sub));
        sub.shape = ch->child_asset->type;
        sub.shape_asset = ch->child_asset;
        sub.radius = ch->child_asset->radius;
        sub.half_extents = ch->child_asset->half_extents;
        sub.mass = b->mass * (ch->mass_weight / sum_w);
        pcore_shape_update_inertia(&sub);
        double ix = (sub.inv_inertia_b.x > PCORE_EPSILON) ? (1.0 / sub.inv_inertia_b.x) : 0.0;
        double iy = (sub.inv_inertia_b.y > PCORE_EPSILON) ? (1.0 / sub.inv_inertia_b.y) : 0.0;
        double iz = (sub.inv_inertia_b.z > PCORE_EPSILON) ? (1.0 / sub.inv_inertia_b.z) : 0.0;
        /* If a child is rotated relative to the parent, its principal inertia axes no longer align
           with the parent axes: I_parent = R * diag(ix,iy,iz) * R^T, then keep the diagonal only
           (PCoreBody.inv_inertia_b is a fixed 3-component diagonal, there is no off-diagonal slot).
           Diagonal = sum_k R[i][k]^2 * I_kk, i.e. the principal inertia each parent axis sees. */
        Vec3 rax[3];
        pcore_single_quat_axes(ch->local_rot, rax);
        double rx[3] = {rax[0].x, rax[1].x, rax[2].x};
        double ry[3] = {rax[0].y, rax[1].y, rax[2].y};
        double rz[3] = {rax[0].z, rax[1].z, rax[2].z};
        double i_diag[3] = {ix, iy, iz};
        double rx_ix = 0.0, ry_iy = 0.0, rz_iz = 0.0;
        for (int k = 0; k < 3; ++k)
        {
            rx_ix += rx[k] * rx[k] * i_diag[k];
            ry_iy += ry[k] * ry[k] * i_diag[k];
            rz_iz += rz[k] * rz[k] * i_diag[k];
        }
        Vec3 lp = ch->local_pos;
        tot_ix += rx_ix + sub.mass * (lp.y * lp.y + lp.z * lp.z);
        tot_iy += ry_iy + sub.mass * (lp.x * lp.x + lp.z * lp.z);
        tot_iz += rz_iz + sub.mass * (lp.x * lp.x + lp.y * lp.y);
    }
    b->inv_inertia_b.x = (tot_ix > PCORE_EPSILON) ? (1.0 / tot_ix) : 0.0;
    b->inv_inertia_b.y = (tot_iy > PCORE_EPSILON) ? (1.0 / tot_iy) : 0.0;
    b->inv_inertia_b.z = (tot_iz > PCORE_EPSILON) ? (1.0 / tot_iz) : 0.0;
}

/* ---------- Frontal area ---------- */

static double area_sphere(const PCoreBody *b, const Vec3 axes[3])
{
    (void)axes;
    return PCORE_PI * b->radius * b->radius;
}

static double area_capsule(const PCoreBody *b, const Vec3 axes[3])
{
    double r = b->radius;
    double h = b->half_extents.y;
    double circle_area = PCORE_PI * r * r;
    double side_area = 4.0 * r * h;
    double p_len = v3_len(b->mom);
    if (p_len < PCORE_MIN_DIST_EPS)
        return circle_area + 0.5 * side_area;
    Vec3 dir = v3_scale(b->mom, 1.0 / p_len);
    double cos_theta = fabs(v3_dot(axes[1], dir));
    double sin2 = 1.0 - cos_theta * cos_theta;
    double sin_theta = sqrt((sin2 > 0.0) ? sin2 : 0.0);
    return circle_area + side_area * sin_theta;
}

static double area_from_ext(const PCoreBody *b, const Vec3 axes[3], Vec3 ext)
{
    double ax = 4.0 * ext.y * ext.z;
    double ay = 4.0 * ext.x * ext.z;
    double az = 4.0 * ext.x * ext.y;
    double p_len = v3_len(b->mom);
    if (p_len < PCORE_MIN_DIST_EPS)
        return (ax + ay + az) / 3.0;
    Vec3 dir = v3_scale(b->mom, 1.0 / p_len);
    return ax * fabs(v3_dot(axes[0], dir)) + ay * fabs(v3_dot(axes[1], dir)) + az * fabs(v3_dot(axes[2], dir));
}

static double area_boxlike(const PCoreBody *b, const Vec3 axes[3])
{
    return area_from_ext(b, axes, b->half_extents);
}

/* Convex hull / compound: derive an equivalent bounding box from the shape's own local AABB */
static double area_hull(const PCoreBody *b, const Vec3 axes[3])
{
    Vec3 ext = b->half_extents;
    if (b->shape_asset)
    {
        const PCoreAABB *la = &b->shape_asset->local_aabb;
        ext.x = 0.5 * (la->max.x - la->min.x);
        ext.y = 0.5 * (la->max.y - la->min.y);
        ext.z = 0.5 * (la->max.z - la->min.z);
    }
    return area_from_ext(b, axes, ext);
}

/* ---------- Ray: adapters for three primitives + compound recursion ---------- */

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

static bool ray_body_sphere(const PCoreBody *b, Vec3 orig, Vec3 dir, double max_dist, double *out_t, Vec3 *out_n)
{
    return ray_sphere(orig, dir, b->pos, b->radius, max_dist, out_t, out_n);
}

static bool ray_body_obb(const PCoreBody *b, Vec3 orig, Vec3 dir, double max_dist, double *out_t, Vec3 *out_n)
{
    return ray_obb(orig, dir, b, max_dist, out_t, out_n);
}

static bool ray_body_capsule(const PCoreBody *b, Vec3 orig, Vec3 dir, double max_dist, double *out_t, Vec3 *out_n)
{
    return ray_capsule(orig, dir, b, max_dist, out_t, out_n);
}

/* Compound: intersect every child and keep the nearest */
static bool ray_body_compound(const PCoreBody *b, Vec3 orig, Vec3 dir, double max_dist, double *out_t, Vec3 *out_n)
{
    if (!b->shape_asset)
        return false;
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
        sub.pos = local_to_world(b, axes, ch->local_pos);
        sub.rot = pcore_quat_mul(b->rot, ch->local_rot);
        double t;
        Vec3 n;
        if (pcore_shape_raycast(&sub, orig, dir, best_t, &t, &n) && t < best_t)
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

/* ---------- Sphere overlap ---------- */

static bool overlap_body_sphere(const PCoreBody *b, Vec3 center, double radius)
{
    double r_sum = radius + b->radius;
    return v3_len_sq(v3_sub(center, b->pos)) <= r_sum * r_sum;
}

static bool overlap_body_capsule(const PCoreBody *b, Vec3 center, double radius)
{
    double r_sum = radius + b->radius;
    Vec3 axes[3];
    pcore_single_quat_axes(b->rot, axes);
    double h = b->half_extents.y;
    Vec3 pa = v3_sub(b->pos, v3_scale(axes[1], h));
    Vec3 pb = v3_add(b->pos, v3_scale(axes[1], h));
    Vec3 ab = v3_sub(pb, pa);
    double len2 = v3_len_sq(ab);
    double t = (len2 > PCORE_GEOM_EPS) ? clamp_d(v3_dot(v3_sub(center, pa), ab) / len2, 0.0, 1.0) : 0.0;
    Vec3 closest = v3_add(pa, v3_scale(ab, t));
    return v3_len_sq(v3_sub(center, closest)) <= r_sum * r_sum;
}

static bool overlap_body_boxlike(const PCoreBody *b, Vec3 center, double radius)
{
    Vec3 axes[3];
    pcore_single_quat_axes(b->rot, axes);
    Vec3 rel = world_to_local(b, axes, center);
    Vec3 h = b->half_extents;
    Vec3 cl = {clamp_d(rel.x, -h.x, h.x), clamp_d(rel.y, -h.y, h.y), clamp_d(rel.z, -h.z, h.z)};
    return v3_len_sq(v3_sub(rel, cl)) <= radius * radius;
}

static bool overlap_body_compound(const PCoreBody *b, Vec3 center, double radius)
{
    if (!b->shape_asset)
        return false;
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
        sub.pos = local_to_world(b, axes, ch->local_pos);
        sub.rot = pcore_quat_mul(b->rot, ch->local_rot);
        if (pcore_shape_overlap_sphere(&sub, center, radius))
            return true;
    }
    return false;
}

#if PCORE_ENABLE_SURFACE
/* Analytic terrain: the body is static by construction (mass forced to 0 on attach), so it never
   enters the closed-form integrator and has no frontal area. Explicit rather than "happens to be
   zero because half_extents is zero". */
static double area_surface(const PCoreBody *b, const Vec3 axes[3])
{
    (void)b;
    (void)axes;
    return 0.0;
}
#endif

/* ---------- Static policy tables ---------- */

static const PCoreShapeOps g_ops_sphere = {
    aabb_sphere, inertia_sphere, area_sphere, ray_body_sphere, overlap_body_sphere};
static const PCoreShapeOps g_ops_box = {
    aabb_oriented, inertia_boxlike, area_boxlike, ray_body_obb, overlap_body_boxlike};
static const PCoreShapeOps g_ops_capsule = {
    aabb_capsule, inertia_capsule, area_capsule, ray_body_capsule, overlap_body_capsule};
static const PCoreShapeOps g_ops_mesh = {
    aabb_oriented, inertia_zero, area_boxlike, pcore_mesh_raycast, pcore_mesh_overlap_sphere};
static const PCoreShapeOps g_ops_convex = {
    aabb_oriented, inertia_boxlike, area_hull, pcore_convex_raycast, pcore_convex_overlap_sphere};
static const PCoreShapeOps g_ops_compound = {
    aabb_oriented, inertia_compound, area_hull, ray_body_compound, overlap_body_compound};
#if PCORE_ENABLE_SURFACE
/* Analytic height field: asymmetric local box -> its own AABB op, zero inertia, zero drag area,
   march-and-bisect ray cast, and sphere overlap reusing the exact same contact test. */
static const PCoreShapeOps g_ops_func_surface = {
    aabb_func_surface, inertia_zero, area_surface, pcore_surface_raycast, pcore_surface_overlap_sphere};
#endif

/* Safe fallback for invalid enums: all function pointers NULL, every caller null-checks */
static const PCoreShapeOps g_ops_invalid = {NULL, NULL, NULL, NULL, NULL};

const PCoreShapeOps *pcore_shape_get_ops(PCoreShape type)
{
    switch (type)
    {
    case PCORE_SHAPE_SPHERE:
        return &g_ops_sphere;
    case PCORE_SHAPE_BOX:
        return &g_ops_box;
    case PCORE_SHAPE_CAPSULE:
        return &g_ops_capsule;
    case PCORE_SHAPE_MESH:
        return &g_ops_mesh;
    case PCORE_SHAPE_CONVEX:
        return &g_ops_convex;
    case PCORE_SHAPE_COMPOUND:
        return &g_ops_compound;
#if PCORE_ENABLE_SURFACE
    case PCORE_SHAPE_FUNC_SURFACE:
        return &g_ops_func_surface;
#endif
    default:
        return &g_ops_invalid;
    }
}

/* ---------- Dispatch entry points ---------- */

void pcore_shape_update_aabb(PCoreBody *b)
{
    if (!b)
        return;
    const PCoreShapeOps *ops = pcore_shape_get_ops(b->shape);
    if (ops->compute_aabb)
        ops->compute_aabb(b);
}

void pcore_shape_update_inertia(PCoreBody *b)
{
    if (!b)
        return;
    if (b->mass <= 0.0)
    {
        b->inv_inertia_b = (Vec3){0.0, 0.0, 0.0};
        return;
    }
    const PCoreShapeOps *ops = pcore_shape_get_ops(b->shape);
    if (ops->compute_inertia)
        ops->compute_inertia(b);
    else
        b->inv_inertia_b = (Vec3){0.0, 0.0, 0.0};
}

double pcore_shape_projected_area(const PCoreBody *b, const Vec3 axes[3])
{
    if (!b)
        return 0.0;
    const PCoreShapeOps *ops = pcore_shape_get_ops(b->shape);
    return ops->projected_area ? ops->projected_area(b, axes) : 0.0;
}

bool pcore_shape_raycast(const PCoreBody *b, Vec3 orig, Vec3 dir, double max_dist, double *out_t, Vec3 *out_n)
{
    if (!b)
        return false;
    const PCoreShapeOps *ops = pcore_shape_get_ops(b->shape);
    return ops->raycast ? ops->raycast(b, orig, dir, max_dist, out_t, out_n) : false;
}

bool pcore_shape_overlap_sphere(const PCoreBody *b, Vec3 center, double radius)
{
    if (!b)
        return false;
    const PCoreShapeOps *ops = pcore_shape_get_ops(b->shape);
    return ops->overlap_sphere ? ops->overlap_sphere(b, center, radius) : false;
}

/* ============================================================================
   Shape assets: factory / topology / lifetime
   ============================================================================ */

static int alloc_shape_slot(PCoreWorld *w)
{
    if (!w)
        return PCORE_INVALID_INDEX;
    for (int i = 0; i < PCORE_MAX_SHAPES; ++i)
    {
        if (!w->shapes[i].active)
        {
            memset(&w->shapes[i], 0, sizeof(PCoreShapeAsset));
            w->shapes[i].active = true;
            return i;
        }
    }
    return PCORE_INVALID_INDEX;
}

/* Shared slot allocator: pcore_surface.c registers its assets through this instead of keeping a
   second copy of the sweep (the two copies would drift the moment the slot policy changes). */
int pcore_shape_alloc_slot(PCoreWorld *w)
{
    return alloc_shape_slot(w);
}

int pcore_world_create_sphere_shape(PCoreWorld *w, double radius)
{
    int id = alloc_shape_slot(w);
    if (id < 0)
        return PCORE_INVALID_INDEX;
    PCoreShapeAsset *s = &w->shapes[id];
    s->type = PCORE_SHAPE_SPHERE;
    s->radius = radius;
    s->local_aabb.min = (Vec3){-radius, -radius, -radius};
    s->local_aabb.max = (Vec3){radius, radius, radius};
    return id;
}

int pcore_world_create_box_shape(PCoreWorld *w, Vec3 half_extents)
{
    int id = alloc_shape_slot(w);
    if (id < 0)
        return PCORE_INVALID_INDEX;
    PCoreShapeAsset *s = &w->shapes[id];
    s->type = PCORE_SHAPE_BOX;
    s->half_extents = half_extents;
    s->local_aabb.min = (Vec3){-half_extents.x, -half_extents.y, -half_extents.z};
    s->local_aabb.max = half_extents;
    return id;
}

int pcore_world_create_capsule_shape(PCoreWorld *w, double radius, double half_height)
{
    int id = alloc_shape_slot(w);
    if (id < 0)
        return PCORE_INVALID_INDEX;
    PCoreShapeAsset *s = &w->shapes[id];
    s->type = PCORE_SHAPE_CAPSULE;
    s->radius = radius;
    s->half_extents = (Vec3){radius, half_height, radius};
    s->local_aabb.min = (Vec3){-radius, -(half_height + radius), -radius};
    s->local_aabb.max = (Vec3){radius, half_height + radius, radius};
    return id;
}

int pcore_world_create_mesh_shape(PCoreWorld *w, const Vec3 *vertices, int vertex_count, const int *indices, int index_count)
{
    if (!w || !vertices || !indices || vertex_count < PCORE_TRI_INDICES || index_count < PCORE_TRI_INDICES)
        return PCORE_INVALID_INDEX;
    int tri_count = index_count / PCORE_TRI_INDICES;
    PCoreTriangle *tris = (PCoreTriangle *)pcore_allocator_alloc(&w->allocator, sizeof(PCoreTriangle) * (size_t)tri_count);
    if (!tris)
        return PCORE_INVALID_INDEX;

    int id = alloc_shape_slot(w);
    if (id < 0)
    {
        pcore_allocator_free(&w->allocator, tris);
        return PCORE_INVALID_INDEX;
    }

    Vec3 min_p = {1e18, 1e18, 1e18};
    Vec3 max_p = {-1e18, -1e18, -1e18};
    int valid_tris = 0;

    for (int t = 0; t < tri_count; ++t)
    {
        int i0 = indices[t * PCORE_TRI_INDICES + 0];
        int i1 = indices[t * PCORE_TRI_INDICES + 1];
        int i2 = indices[t * PCORE_TRI_INDICES + 2];
        if (i0 < 0 || i0 >= vertex_count || i1 < 0 || i1 >= vertex_count || i2 < 0 || i2 >= vertex_count)
            continue;

        Vec3 v0 = vertices[i0];
        Vec3 v1 = vertices[i1];
        Vec3 v2 = vertices[i2];
        Vec3 e1 = {v1.x - v0.x, v1.y - v0.y, v1.z - v0.z};
        Vec3 e2 = {v2.x - v0.x, v2.y - v0.y, v2.z - v0.z};
        Vec3 n = {e1.y * e2.z - e1.z * e2.y, e1.z * e2.x - e1.x * e2.z, e1.x * e2.y - e1.y * e2.x};
        double nl = sqrt(n.x * n.x + n.y * n.y + n.z * n.z);
        if (nl <= PCORE_EPSILON)
            continue;
        n.x /= nl;
        n.y /= nl;
        n.z /= nl;

        PCoreTriangle *dst = &tris[valid_tris++];
        dst->v0 = v0;
        dst->v1 = v1;
        dst->v2 = v2;
        dst->normal = n;
        dst->aabb.min = (Vec3){fmin(v0.x, fmin(v1.x, v2.x)), fmin(v0.y, fmin(v1.y, v2.y)), fmin(v0.z, fmin(v1.z, v2.z))};
        dst->aabb.max = (Vec3){fmax(v0.x, fmax(v1.x, v2.x)), fmax(v0.y, fmax(v1.y, v2.y)), fmax(v0.z, fmax(v1.z, v2.z))};

        if (dst->aabb.min.x < min_p.x)
            min_p.x = dst->aabb.min.x;
        if (dst->aabb.min.y < min_p.y)
            min_p.y = dst->aabb.min.y;
        if (dst->aabb.min.z < min_p.z)
            min_p.z = dst->aabb.min.z;
        if (dst->aabb.max.x > max_p.x)
            max_p.x = dst->aabb.max.x;
        if (dst->aabb.max.y > max_p.y)
            max_p.y = dst->aabb.max.y;
        if (dst->aabb.max.z > max_p.z)
            max_p.z = dst->aabb.max.z;
    }

    if (valid_tris == 0)
    {
        pcore_allocator_free(&w->allocator, tris);
        w->shapes[id].active = false;
        return PCORE_INVALID_INDEX;
    }

    PCoreShapeAsset *s = &w->shapes[id];
    s->type = PCORE_SHAPE_MESH;
    s->triangles = tris;
    s->triangle_count = valid_tris;
    s->local_aabb.min = min_p;
    s->local_aabb.max = max_p;
    s->half_extents = (Vec3){
        fmax(fabs(min_p.x), fabs(max_p.x)),
        fmax(fabs(min_p.y), fabs(max_p.y)),
        fmax(fabs(min_p.z), fabs(max_p.z))};
    /* A mesh must have a BVH: ray/overlap queries rely on it to go from O(n) to O(log n) */
    build_mesh_bvh(w, s);
    return id;
}

/* Half-space plane table of a convex hull (used by Cyrus-Beck ray clipping): take a plane from three
   points, keep it when every point lies on one side, then dedupe by normal.
   Plane convention: n_local points out of the hull, n_local . x_local <= offset.
   Give up when the vertex count exceeds PCORE_CONVEX_FACET_MAX_VERTS (collision is unaffected, rays fall
   back to GJK). Note: the convex **edge table** is pure view data, computed on demand by
   pcore_debug_build_convex_edges() in the caller's buffer - the kernel holds no view topology. */
static void build_convex_planes(PCoreWorld *w, const Vec3 *verts, int n,
                                PCoreConvexPlane **out_planes, int *out_plane_count)
{
    *out_planes = NULL;
    *out_plane_count = 0;
    if (n < 4 || n > PCORE_CONVEX_FACET_MAX_VERTS)
        return;

    double scale = 1.0;
    for (int i = 0; i < n; ++i)
    {
        double ax = fabs(verts[i].x);
        double ay = fabs(verts[i].y);
        double az = fabs(verts[i].z);
        if (ax > scale)
            scale = ax;
        if (ay > scale)
            scale = ay;
        if (az > scale)
            scale = az;
    }
    const double tol = 1e-9 * scale;

    Vec3 facet_n[PCORE_CONVEX_FACET_MAX];
    double facet_d[PCORE_CONVEX_FACET_MAX];
    int facet_count = 0;

    for (int i = 0; i < n && facet_count < PCORE_CONVEX_FACET_MAX; ++i)
    {
        for (int j = i + 1; j < n && facet_count < PCORE_CONVEX_FACET_MAX; ++j)
        {
            for (int k = j + 1; k < n && facet_count < PCORE_CONVEX_FACET_MAX; ++k)
            {
                Vec3 e1 = {verts[j].x - verts[i].x, verts[j].y - verts[i].y, verts[j].z - verts[i].z};
                Vec3 e2 = {verts[k].x - verts[i].x, verts[k].y - verts[i].y, verts[k].z - verts[i].z};
                Vec3 nr = {e1.y * e2.z - e1.z * e2.y, e1.z * e2.x - e1.x * e2.z, e1.x * e2.y - e1.y * e2.x};
                double nl = sqrt(nr.x * nr.x + nr.y * nr.y + nr.z * nr.z);
                if (nl <= tol) /* collinear degenerate triple */
                    continue;
                nr.x /= nl;
                nr.y /= nl;
                nr.z /= nl;
                double d = nr.x * verts[i].x + nr.y * verts[i].y + nr.z * verts[i].z;

                double mx = -1e300;
                double mn = 1e300;
                for (int m = 0; m < n; ++m)
                {
                    double t = nr.x * verts[m].x + nr.y * verts[m].y + nr.z * verts[m].z - d;
                    if (t > mx)
                        mx = t;
                    if (t < mn)
                        mn = t;
                }
                if (mx <= tol)
                {
                    facet_n[facet_count] = nr;
                    facet_d[facet_count] = d;
                }
                else if (mn >= -tol)
                {
                    facet_n[facet_count] = (Vec3){-nr.x, -nr.y, -nr.z};
                    facet_d[facet_count] = -d;
                }
                else
                {
                    continue;
                }
                facet_count++;
            }
        }
    }
    if (facet_count == 0)
        return;

    /* Dedupe by normal */
    PCoreConvexPlane *planes =
        (PCoreConvexPlane *)pcore_allocator_alloc(&w->allocator, sizeof(PCoreConvexPlane) * PCORE_CONVEX_FACET_MAX);
    if (!planes)
        return;
    int plane_count = 0;
    for (int f = 0; f < facet_count; ++f)
    {
        bool dup = false;
        for (int q = 0; q < plane_count; ++q)
        {
            double dot = planes[q].normal.x * facet_n[f].x + planes[q].normal.y * facet_n[f].y +
                         planes[q].normal.z * facet_n[f].z;
            if (dot > 1.0 - PCORE_CONVEX_PLANE_DEDUP_DOT)
            {
                dup = true;
                break;
            }
        }
        if (!dup)
        {
            planes[plane_count].normal = facet_n[f];
            planes[plane_count].offset = facet_d[f];
            plane_count++;
        }
    }
    if (plane_count > 0)
    {
        *out_planes = planes;
        *out_plane_count = plane_count;
    }
    else
    {
        pcore_allocator_free(&w->allocator, planes);
    }
}

int pcore_world_create_convex_shape(PCoreWorld *w, const Vec3 *vertices, int vertex_count)
{
    if (!w || !vertices || vertex_count < 4)
        return PCORE_INVALID_INDEX;

    Vec3 *vcopy = (Vec3 *)pcore_allocator_alloc(&w->allocator, sizeof(Vec3) * (size_t)vertex_count);
    if (!vcopy)
        return PCORE_INVALID_INDEX;

    int id = alloc_shape_slot(w);
    if (id < 0)
    {
        pcore_allocator_free(&w->allocator, vcopy);
        return PCORE_INVALID_INDEX;
    }

    Vec3 min_p = {1e18, 1e18, 1e18};
    Vec3 max_p = {-1e18, -1e18, -1e18};
    for (int i = 0; i < vertex_count; ++i)
    {
        vcopy[i] = vertices[i];
        if (vertices[i].x < min_p.x)
            min_p.x = vertices[i].x;
        if (vertices[i].y < min_p.y)
            min_p.y = vertices[i].y;
        if (vertices[i].z < min_p.z)
            min_p.z = vertices[i].z;
        if (vertices[i].x > max_p.x)
            max_p.x = vertices[i].x;
        if (vertices[i].y > max_p.y)
            max_p.y = vertices[i].y;
        if (vertices[i].z > max_p.z)
            max_p.z = vertices[i].z;
    }

    PCoreShapeAsset *s = &w->shapes[id];
    s->type = PCORE_SHAPE_CONVEX;
    s->convex_verts = vcopy;
    s->convex_vert_count = vertex_count;
    build_convex_planes(w, vcopy, vertex_count, &s->convex_planes, &s->convex_plane_count);
    s->local_aabb.min = min_p;
    s->local_aabb.max = max_p;
    s->half_extents = (Vec3){
        fmax(fabs(min_p.x), fabs(max_p.x)),
        fmax(fabs(min_p.y), fabs(max_p.y)),
        fmax(fabs(min_p.z), fabs(max_p.z))};
    /* Convex hulls have no triangles, so no BVH is needed (there used to be a no-op build_mesh_bvh here) */
    return id;
}

int pcore_world_create_compound_shape_ex(PCoreWorld *w, const int *child_shape_ids, const Vec3 *local_positions,
                                         const Quat *local_rotations, const double *weights, int child_count)
{
    if (!w || !child_shape_ids || !local_positions || child_count <= 0 || child_count > PCORE_MAX_COMPOUND_CHILDREN)
        return PCORE_INVALID_INDEX;

    for (int i = 0; i < child_count; ++i)
    {
        int cid = child_shape_ids[i];
        if (cid < 0 || cid >= PCORE_MAX_SHAPES || !w->shapes[cid].active ||
            w->shapes[cid].type == PCORE_SHAPE_MESH || w->shapes[cid].type == PCORE_SHAPE_COMPOUND)
            return PCORE_INVALID_INDEX;
    }

    int id = alloc_shape_slot(w);
    if (id < 0)
        return PCORE_INVALID_INDEX;

    PCoreShapeAsset *s = &w->shapes[id];
    s->type = PCORE_SHAPE_COMPOUND;
    s->child_count = child_count;
    for (int i = 0; i < child_count; ++i)
    {
        s->children[i].child_shape_id = child_shape_ids[i];
        s->children[i].child_asset = &w->shapes[child_shape_ids[i]];
        s->children[i].local_pos = local_positions[i];
        /* Orientation: zero/degenerate quaternions fall back to identity (otherwise every later rotation turns into NaN) */
        Quat q = local_rotations ? local_rotations[i] : (Quat){1.0, 0.0, 0.0, 0.0};
        double n = sqrt(q.w * q.w + q.x * q.x + q.y * q.y + q.z * q.z);
        s->children[i].local_rot = (n > PCORE_EPSILON) ? (Quat){q.w / n, q.x / n, q.y / n, q.z / n}
                                                       : (Quat){1.0, 0.0, 0.0, 0.0};
        /* Plain assignment (it used to be +=, only safe because the shape slot had just been zeroed).
           Weights must be positive: 0 or negative degrades sum_w and the whole child mass split becomes meaningless. */
        s->children[i].mass_weight = (weights && weights[i] > 0.0) ? weights[i] : 1.0;
        w->shapes[child_shape_ids[i]].ref_count++;
    }
    /* Local AABB: rotate each child AABB by its local_rot, then merge them.
       Without the rotation a tilted child is pruned by the SAP broadphase on too-small boxes -> missed contacts. */
    Vec3 min_p = {1e18, 1e18, 1e18};
    Vec3 max_p = {-1e18, -1e18, -1e18};
    for (int i = 0; i < child_count; ++i)
    {
        const PCoreCompoundChild *ch = &s->children[i];
        Vec3 cax[3];
        pcore_single_quat_axes(ch->local_rot, cax);
        const PCoreAABB *la = &ch->child_asset->local_aabb;
        for (int corner = 0; corner < 8; ++corner)
        {
            Vec3 lp = {(corner & 1) ? la->max.x : la->min.x, (corner & 2) ? la->max.y : la->min.y,
                       (corner & 4) ? la->max.z : la->min.z};
            Vec3 wp = dir_local_to_world(cax, lp);
            wp = v3_add(wp, ch->local_pos);
            min_p.x = fmin(min_p.x, wp.x);
            min_p.y = fmin(min_p.y, wp.y);
            min_p.z = fmin(min_p.z, wp.z);
            max_p.x = fmax(max_p.x, wp.x);
            max_p.y = fmax(max_p.y, wp.y);
            max_p.z = fmax(max_p.z, wp.z);
        }
    }
    s->local_aabb.min = min_p;
    s->local_aabb.max = max_p;
    s->half_extents = (Vec3){fmax(fabs(min_p.x), fabs(max_p.x)), fmax(fabs(min_p.y), fabs(max_p.y)),
                             fmax(fabs(min_p.z), fabs(max_p.z))};
    return id;
}

int pcore_world_create_compound_shape(PCoreWorld *w, const int *child_shape_ids, const Vec3 *local_positions,
                                      const double *weights, int child_count)
{
    /* Backward-compatible entry: every child orientation is identity (identical to before commit 4) */
    return pcore_world_create_compound_shape_ex(w, child_shape_ids, local_positions, NULL, weights, child_count);
}

bool pcore_world_destroy_shape(PCoreWorld *w, int shape_id)
{
    if (!w || shape_id < 0 || shape_id >= PCORE_MAX_SHAPES)
        return false;
    PCoreShapeAsset *s = &w->shapes[shape_id];
    if (!s->active || s->ref_count > 0)
        return false;
    if (s->triangles)
    {
        pcore_allocator_free(&w->allocator, s->triangles);
        s->triangles = NULL;
    }
    if (s->bvh_nodes)
    {
        pcore_allocator_free(&w->allocator, s->bvh_nodes);
        s->bvh_nodes = NULL;
    }
    s->bvh_node_count = 0;
    if (s->convex_verts)
    {
        pcore_allocator_free(&w->allocator, s->convex_verts);
        s->convex_verts = NULL;
    }
    if (s->convex_planes)
    {
        pcore_allocator_free(&w->allocator, s->convex_planes);
        s->convex_planes = NULL;
    }
    s->convex_vert_count = 0;
    s->convex_plane_count = 0;
    /* The render edge table is a view-layer cache; it has to go when the shape does */
    if (s->type == PCORE_SHAPE_COMPOUND)
    {
        for (int c = 0; c < s->child_count && c < PCORE_MAX_COMPOUND_CHILDREN; ++c)
        {
            int cid = s->children[c].child_shape_id;
            if (cid >= 0 && cid < PCORE_MAX_SHAPES && w->shapes[cid].ref_count > 0)
                w->shapes[cid].ref_count--;
            /* The child asset is a raw pointer into the shape table, and that slot may be recycled
               by a completely different shape later. Leaving it dangling means a render query on a
               half-destroyed compound reads somebody else's vertices. */
            s->children[c].child_asset = NULL;
            s->children[c].child_shape_id = PCORE_INVALID_INDEX;
        }
    }
    s->child_count = 0;
    s->active = false;
    return true;
}

void pcore_world_clear_shapes(PCoreWorld *w)
{
    if (!w)
        return;
    for (int i = 0; i < PCORE_MAX_SHAPES; ++i)
    {
        if (w->shapes[i].active && w->shapes[i].triangles)
        {
            pcore_allocator_free(&w->allocator, w->shapes[i].triangles);
            w->shapes[i].triangles = NULL;
        }
        if (w->shapes[i].bvh_nodes)
        {
            pcore_allocator_free(&w->allocator, w->shapes[i].bvh_nodes);
            w->shapes[i].bvh_nodes = NULL;
        }
        w->shapes[i].bvh_node_count = 0;
        if (w->shapes[i].convex_verts)
        {
            pcore_allocator_free(&w->allocator, w->shapes[i].convex_verts);
            w->shapes[i].convex_verts = NULL;
        }
        if (w->shapes[i].convex_planes)
        {
            pcore_allocator_free(&w->allocator, w->shapes[i].convex_planes);
            w->shapes[i].convex_planes = NULL;
        }
        w->shapes[i].convex_vert_count = 0;
        w->shapes[i].convex_plane_count = 0;
        w->shapes[i].child_count = 0;
        memset(w->shapes[i].children, 0, sizeof(w->shapes[i].children));
        w->shapes[i].active = false;
        w->shapes[i].ref_count = 0;
        /* The view edge table dies with the shape (memory owned by the world allocator) */
    }
}

