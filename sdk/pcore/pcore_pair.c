#include "pcore_pair.h"
#include "pcore_mesh.h"
#include "pcore_single.h"
#include <math.h>
#include <string.h>

enum
{
    AX_X = 0,
    AX_Y = 1,
    AX_Z = 2,
    AX_DIM = 3,
    SAT_MAX = 15
};

static inline Vec3 v3_add(Vec3 a, Vec3 b) { return (Vec3){a.x + b.x, a.y + b.y, a.z + b.z}; }
static inline Vec3 v3_sub(Vec3 a, Vec3 b) { return (Vec3){a.x - b.x, a.y - b.y, a.z - b.z}; }
static inline Vec3 v3_scale(Vec3 a, double s) { return (Vec3){a.x * s, a.y * s, a.z * s}; }
static inline double v3_dot(Vec3 a, Vec3 b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
static inline Vec3 v3_cross(Vec3 a, Vec3 b)
{
    return (Vec3){a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x};
}
static inline double v3_len_sq(Vec3 a) { return v3_dot(a, a); }
static inline double v3_len(Vec3 a) { return sqrt(v3_len_sq(a)); }
static inline Vec3 v3_norm(Vec3 a)
{
    double l = v3_len(a);
    return (l > 1e-12) ? v3_scale(a, 1.0 / l) : (Vec3){0.0, 1.0, 0.0};
}
static inline double clamp_d(double v, double lo, double hi)
{
    return (v < lo) ? lo : ((v > hi) ? hi : v);
}

static void build_tangent_basis(Vec3 n, Vec3 *t1, Vec3 *t2)
{
    Vec3 ref = (fabs(n.x) < 0.7) ? (Vec3){1.0, 0.0, 0.0} : (Vec3){0.0, 1.0, 0.0};
    *t1 = v3_norm(v3_cross(n, ref));
    *t2 = v3_cross(n, *t1);
}

static void manifold_add_point(PCoreManifold *m, Vec3 pt, double pen)
{
    if (m->point_count < PCORE_MAX_MANIFOLD_POINTS)
    {
        int idx = m->point_count++;
        m->points[idx] = (PCoreContactPoint){pt, pen, 0.0, 0.0, 0.0};
        return;
    }
    int shallow_idx = 0;
    for (int i = 1; i < PCORE_MAX_MANIFOLD_POINTS; ++i)
    {
        if (m->points[i].penetration < m->points[shallow_idx].penetration)
        {
            shallow_idx = i;
        }
    }
    if (pen > m->points[shallow_idx].penetration)
    {
        m->points[shallow_idx] = (PCoreContactPoint){pt, pen, 0.0, 0.0, 0.0};
    }
}

static double box_proj_radius(const PCoreBody *b, const Vec3 axes[AX_DIM], Vec3 axis)
{
    return b->half_extents.x * fabs(v3_dot(axes[AX_X], axis)) +
           b->half_extents.y * fabs(v3_dot(axes[AX_Y], axis)) +
           b->half_extents.z * fabs(v3_dot(axes[AX_Z], axis));
}

static Vec3 box_closest_point(const PCoreBody *b, const Vec3 axes[AX_DIM], Vec3 pt)
{
    Vec3 d = v3_sub(pt, b->pos);
    double h[AX_DIM] = {b->half_extents.x, b->half_extents.y, b->half_extents.z};
    Vec3 res = b->pos;
    for (int i = 0; i < AX_DIM; ++i)
    {
        double dist = clamp_d(v3_dot(d, axes[i]), -h[i], h[i]);
        res = v3_add(res, v3_scale(axes[i], dist));
    }
    return res;
}

static Vec3 segment_closest_point(Vec3 a, Vec3 b, Vec3 p)
{
    Vec3 ab = v3_sub(b, a);
    double len_sq = v3_len_sq(ab);
    if (len_sq <= 1e-12)
        return a;
    double t = clamp_d(v3_dot(v3_sub(p, a), ab) / len_sq, 0.0, 1.0);
    return v3_add(a, v3_scale(ab, t));
}

static void segment_closest_points(Vec3 p1, Vec3 q1, Vec3 p2, Vec3 q2, Vec3 *out_c1, Vec3 *out_c2)
{
    Vec3 d1 = v3_sub(q1, p1);
    Vec3 d2 = v3_sub(q2, p2);
    Vec3 r = v3_sub(p1, p2);
    double a = v3_dot(d1, d1);
    double e = v3_dot(d2, d2);
    double f = v3_dot(d2, r);
    double s = 0.0, t = 0.0;

    if (a <= 1e-12 && e <= 1e-12)
    {
        *out_c1 = p1;
        *out_c2 = p2;
        return;
    }
    if (a <= 1e-12)
    {
        t = clamp_d(f / e, 0.0, 1.0);
    }
    else
    {
        double c = v3_dot(d1, r);
        if (e <= 1e-12)
        {
            s = clamp_d(-c / a, 0.0, 1.0);
        }
        else
        {
            double b = v3_dot(d1, d2);
            double denom = a * e - b * b;
            if (denom > 1e-12)
            {
                s = clamp_d((b * f - c * e) / denom, 0.0, 1.0);
            }
            t = (b * s + f) / e;
            if (t < 0.0)
            {
                t = 0.0;
                s = clamp_d(-c / a, 0.0, 1.0);
            }
            else if (t > 1.0)
            {
                t = 1.0;
                s = clamp_d((b - c) / a, 0.0, 1.0);
            }
        }
    }
    *out_c1 = v3_add(p1, v3_scale(d1, s));
    *out_c2 = v3_add(p2, v3_scale(d2, t));
}

static Vec3 segment_closest_midpoint(Vec3 p1, Vec3 q1, Vec3 p2, Vec3 q2)
{
    Vec3 c1, c2;
    segment_closest_points(p1, q1, p2, q2, &c1, &c2);
    return v3_scale(v3_add(c1, c2), 0.5);
}

static void capsule_endpoints(const PCoreBody *cap, Vec3 *out_p0, Vec3 *out_p1)
{
    Vec3 axes[AX_DIM];
    pcore_single_quat_axes(cap->rot, axes);
    Vec3 offset = v3_scale(axes[AX_Y], cap->half_extents.y);
    *out_p0 = v3_sub(cap->pos, offset);
    *out_p1 = v3_add(cap->pos, offset);
}

// 求解局部 AABB [-ext, +ext] 与局部线段 [p0, p1] 的最近点对
static void segment_aabb_closest_local(Vec3 p0, Vec3 p1, Vec3 ext, Vec3 *out_seg_pt, Vec3 *out_box_pt)
{
    double e[3] = {ext.x, ext.y, ext.z};
    double a[3] = {p0.x, p0.y, p0.z};
    double b[3] = {p1.x, p1.y, p1.z};
    double d[3] = {b[0] - a[0], b[1] - a[1], b[2] - a[2]};

    // 采样候选参数 t：端点 0, 1 以及线段与 AABB 6 个平面的交点参数
    double cand_t[16];
    int cand_cnt = 0;
    cand_t[cand_cnt++] = 0.0;
    cand_t[cand_cnt++] = 1.0;

    for (int i = 0; i < 3; ++i)
    {
        if (fabs(d[i]) > 1e-12)
        {
            double t_neg = (-e[i] - a[i]) / d[i];
            double t_pos = (e[i] - a[i]) / d[i];
            if (t_neg > 0.0 && t_neg < 1.0)
                cand_t[cand_cnt++] = t_neg;
            if (t_pos > 0.0 && t_pos < 1.0)
                cand_t[cand_cnt++] = t_pos;
        }
    }

    // 对每段区间中点，若在 box 外部则把点投影到 box 表面并反求最近线段 t
    for (int i = 0; i < cand_cnt; ++i)
    {
        for (int j = i + 1; j < cand_cnt; ++j)
        {
            if (cand_t[j] < cand_t[i])
            {
                double tmp = cand_t[i];
                cand_t[i] = cand_t[j];
                cand_t[j] = tmp;
            }
        }
    }

    double best_d2 = 1e30;
    Vec3 best_s = p0;
    Vec3 best_b = {clamp_d(p0.x, -ext.x, ext.x), clamp_d(p0.y, -ext.y, ext.y), clamp_d(p0.z, -ext.z, ext.z)};

    int total_samples = cand_cnt;
    for (int i = 0; i + 1 < total_samples; ++i)
    {
        double tm = 0.5 * (cand_t[i] + cand_t[i + 1]);
        Vec3 sp = v3_add(p0, v3_scale(v3_sub(p1, p0), tm));
        Vec3 bp = {clamp_d(sp.x, -ext.x, ext.x), clamp_d(sp.y, -ext.y, ext.y), clamp_d(sp.z, -ext.z, ext.z)};
        Vec3 refine_s = segment_closest_point(p0, p1, bp);
        Vec3 refine_b = {clamp_d(refine_s.x, -ext.x, ext.x), clamp_d(refine_s.y, -ext.y, ext.y), clamp_d(refine_s.z, -ext.z, ext.z)};
        double d2 = v3_len_sq(v3_sub(refine_s, refine_b));
        if (d2 < best_d2)
        {
            best_d2 = d2;
            best_s = refine_s;
            best_b = refine_b;
        }
    }

    for (int i = 0; i < cand_cnt; ++i)
    {
        Vec3 sp = v3_add(p0, v3_scale(v3_sub(p1, p0), cand_t[i]));
        Vec3 bp = {clamp_d(sp.x, -ext.x, ext.x), clamp_d(sp.y, -ext.y, ext.y), clamp_d(sp.z, -ext.z, ext.z)};
        double d2 = v3_len_sq(v3_sub(sp, bp));
        if (d2 < best_d2)
        {
            best_d2 = d2;
            best_s = sp;
            best_b = bp;
        }
    }

    *out_seg_pt = best_s;
    *out_box_pt = best_b;
}

bool pcore_pair_detect_plane(const PCoreBody *a, int idx_a, const PCorePlane *pl, int idx_pl,
                             PCorePairProp prop, PCoreManifold *out_m)
{
    if (!a->active || a->mass <= 0.0 || a->sleeping)
        return false;
    memset(out_m, 0, sizeof(PCoreManifold));
    out_m->body_a = idx_a;
    out_m->body_b = -1;
    out_m->plane_idx = idx_pl;
    out_m->normal = v3_scale(pl->normal, -1.0);
    out_m->prop = prop;
    build_tangent_basis(out_m->normal, &out_m->tangent1, &out_m->tangent2);

    if (a->shape == PCORE_SHAPE_SPHERE)
    {
        double dist = v3_dot(v3_sub(a->pos, pl->point), pl->normal);
        if (dist < a->radius)
        {
            Vec3 cp = v3_sub(a->pos, v3_scale(pl->normal, dist));
            manifold_add_point(out_m, cp, a->radius - dist);
            return true;
        }
        return false;
    }

    if (a->shape == PCORE_SHAPE_CAPSULE)
    {
        Vec3 p0, p1;
        capsule_endpoints(a, &p0, &p1);
        double d0 = v3_dot(v3_sub(p0, pl->point), pl->normal);
        double d1 = v3_dot(v3_sub(p1, pl->point), pl->normal);
        if (d0 < a->radius)
        {
            Vec3 cp0 = v3_sub(p0, v3_scale(pl->normal, d0));
            manifold_add_point(out_m, cp0, a->radius - d0);
        }
        if (d1 < a->radius)
        {
            Vec3 cp1 = v3_sub(p1, v3_scale(pl->normal, d1));
            manifold_add_point(out_m, cp1, a->radius - d1);
        }
        return out_m->point_count > 0;
    }

    Vec3 axes[AX_DIM];
    pcore_single_quat_axes(a->rot, axes);
    for (int sx = -1; sx <= 1; sx += 2)
    {
        for (int sy = -1; sy <= 1; sy += 2)
        {
            for (int sz = -1; sz <= 1; sz += 2)
            {
                Vec3 r = v3_add(v3_add(v3_scale(axes[AX_X], sx * a->half_extents.x),
                                       v3_scale(axes[AX_Y], sy * a->half_extents.y)),
                                v3_scale(axes[AX_Z], sz * a->half_extents.z));
                Vec3 vw = v3_add(a->pos, r);
                double dist = v3_dot(v3_sub(vw, pl->point), pl->normal);
                if (dist < 0.0)
                {
                    manifold_add_point(out_m, vw, -dist);
                }
            }
        }
    }
    return out_m->point_count > 0;
}

static bool detect_capsule_vs_box(const PCoreBody *cap, const PCoreBody *box, bool cap_is_a, PCoreManifold *out_m)
{
    Vec3 p0_w, p1_w;
    capsule_endpoints(cap, &p0_w, &p1_w);

    Vec3 ax_box[AX_DIM];
    pcore_single_quat_axes(box->rot, ax_box);

    Vec3 rel0 = v3_sub(p0_w, box->pos);
    Vec3 rel1 = v3_sub(p1_w, box->pos);
    Vec3 p0_loc = {v3_dot(rel0, ax_box[AX_X]), v3_dot(rel0, ax_box[AX_Y]), v3_dot(rel0, ax_box[AX_Z])};
    Vec3 p1_loc = {v3_dot(rel1, ax_box[AX_X]), v3_dot(rel1, ax_box[AX_Y]), v3_dot(rel1, ax_box[AX_Z])};

    Vec3 seg_loc, box_loc;
    segment_aabb_closest_local(p0_loc, p1_loc, box->half_extents, &seg_loc, &box_loc);
    Vec3 seg_w = v3_add(box->pos, v3_add(v3_add(v3_scale(ax_box[AX_X], seg_loc.x), v3_scale(ax_box[AX_Y], seg_loc.y)), v3_scale(ax_box[AX_Z], seg_loc.z)));
    Vec3 box_w = v3_add(box->pos, v3_add(v3_add(v3_scale(ax_box[AX_X], box_loc.x), v3_scale(ax_box[AX_Y], box_loc.y)), v3_scale(ax_box[AX_Z], box_loc.z)));
    Vec3 diff = v3_sub(box_w, seg_w);
    double d2 = v3_len_sq(diff);
    if (d2 >= cap->radius * cap->radius)
        return false;
    Vec3 n_cap_to_box;
    double pen = 0.0;
    if (d2 > 1e-12)
    {
        double d = sqrt(d2);
        n_cap_to_box = v3_scale(diff, 1.0 / d);
        pen = cap->radius - d;
    }
    else
    {
        // 线段中心已穿入 Box 内部，取局部最近表面外法线（从 Box 指向 Capsule 的反方向）
        double ext[3] = {box->half_extents.x, box->half_extents.y, box->half_extents.z};
        double sl[3] = {seg_loc.x, seg_loc.y, seg_loc.z};
        double min_face_dist = 1e18;
        int best_ax = 1;
        double best_sgn = 1.0;
        for (int i = 0; i < 3; ++i)
        {
            double dp = ext[i] - sl[i];
            double dn = sl[i] + ext[i];
            if (dp < min_face_dist)
            {
                min_face_dist = dp;
                best_ax = i;
                best_sgn = 1.0;
            }
            if (dn < min_face_dist)
            {
                min_face_dist = dn;
                best_ax = i;
                best_sgn = -1.0;
            }
        }
        // Box 外法线指向 Capsule，因此 Cap -> Box 法线为 -best_sgn * ax_box[best_ax]
        n_cap_to_box = v3_scale(ax_box[best_ax], -best_sgn);
        pen = cap->radius + min_face_dist;
    }
    out_m->normal = cap_is_a ? n_cap_to_box : v3_scale(n_cap_to_box, -1.0);
    build_tangent_basis(out_m->normal, &out_m->tangent1, &out_m->tangent2);
    manifold_add_point(out_m, box_w, pen);
    return true;
}
bool pcore_pair_detect_bodies(const PCoreBody *a, int idx_a, const PCoreBody *b, int idx_b,
                              PCorePairProp prop, PCoreManifold *out_m)
{
    if (!a->active || !b->active || (a->mass <= 0.0 && b->mass <= 0.0))
        return false;
    if (a->sleeping && b->sleeping)
        return false;
    memset(out_m, 0, sizeof(PCoreManifold));
    out_m->body_a = idx_a;
    out_m->body_b = idx_b;
    out_m->plane_idx = -1;
    out_m->prop = prop;
    if (a->shape == PCORE_SHAPE_MESH || b->shape == PCORE_SHAPE_MESH)
    {
        if (a->shape == PCORE_SHAPE_MESH && b->shape == PCORE_SHAPE_MESH)
            return false; // 静态三角网格之间不产生碰撞
        if (a->shape == PCORE_SHAPE_MESH)
            return pcore_mesh_detect_body(a, idx_a, b, idx_b, true, prop, out_m);
        else
            return pcore_mesh_detect_body(b, idx_b, a, idx_a, false, prop, out_m);
    }
    // 1. Sphere - Sphere
    if (a->shape == PCORE_SHAPE_SPHERE && b->shape == PCORE_SHAPE_SPHERE)
    {
        Vec3 diff = v3_sub(b->pos, a->pos);
        double d2 = v3_len_sq(diff);
        double r_sum = a->radius + b->radius;
        if (d2 >= r_sum * r_sum || d2 < 1e-12)
            return false;
        double d = sqrt(d2);
        out_m->normal = v3_scale(diff, 1.0 / d);
        build_tangent_basis(out_m->normal, &out_m->tangent1, &out_m->tangent2);
        manifold_add_point(out_m, v3_add(a->pos, v3_scale(out_m->normal, a->radius)), r_sum - d);
        return true;
    }
    // 2. Capsule - Capsule
    if (a->shape == PCORE_SHAPE_CAPSULE && b->shape == PCORE_SHAPE_CAPSULE)
    {
        Vec3 a0, a1, b0, b1;
        capsule_endpoints(a, &a0, &a1);
        capsule_endpoints(b, &b0, &b1);
        Vec3 ca, cb;
        segment_closest_points(a0, a1, b0, b1, &ca, &cb);
        Vec3 diff = v3_sub(cb, ca);
        double d2 = v3_len_sq(diff);
        double r_sum = a->radius + b->radius;
        if (d2 >= r_sum * r_sum || d2 < 1e-12)
            return false;
        double d = sqrt(d2);
        out_m->normal = v3_scale(diff, 1.0 / d);
        build_tangent_basis(out_m->normal, &out_m->tangent1, &out_m->tangent2);
        Vec3 cp = v3_add(ca, v3_scale(out_m->normal, a->radius));
        manifold_add_point(out_m, cp, r_sum - d);
        return true;
    }
    // 3. Capsule - Sphere
    if ((a->shape == PCORE_SHAPE_CAPSULE && b->shape == PCORE_SHAPE_SPHERE) ||
        (a->shape == PCORE_SHAPE_SPHERE && b->shape == PCORE_SHAPE_CAPSULE))
    {
        bool a_is_cap = (a->shape == PCORE_SHAPE_CAPSULE);
        const PCoreBody *cap = a_is_cap ? a : b;
        const PCoreBody *sph = a_is_cap ? b : a;
        Vec3 p0, p1;
        capsule_endpoints(cap, &p0, &p1);
        Vec3 closest_seg = segment_closest_point(p0, p1, sph->pos);
        Vec3 diff = v3_sub(sph->pos, closest_seg);
        double d2 = v3_len_sq(diff);
        double r_sum = cap->radius + sph->radius;
        if (d2 >= r_sum * r_sum || d2 < 1e-12)
            return false;
        double d = sqrt(d2);
        Vec3 n_cap_to_sph = v3_scale(diff, 1.0 / d);
        out_m->normal = a_is_cap ? n_cap_to_sph : v3_scale(n_cap_to_sph, -1.0);
        build_tangent_basis(out_m->normal, &out_m->tangent1, &out_m->tangent2);
        Vec3 cp = v3_add(closest_seg, v3_scale(n_cap_to_sph, cap->radius));
        manifold_add_point(out_m, cp, r_sum - d);
        return true;
    }
    // 4. Capsule - Box
    if ((a->shape == PCORE_SHAPE_CAPSULE && b->shape == PCORE_SHAPE_BOX) ||
        (a->shape == PCORE_SHAPE_BOX && b->shape == PCORE_SHAPE_CAPSULE))
    {
        bool a_is_cap = (a->shape == PCORE_SHAPE_CAPSULE);
        return detect_capsule_vs_box(a_is_cap ? a : b, a_is_cap ? b : a, a_is_cap, out_m);
    }
    // 5. Sphere - Box
    if (a->shape != b->shape)
    {
        bool a_is_sph = (a->shape == PCORE_SHAPE_SPHERE);
        const PCoreBody *sph = a_is_sph ? a : b;
        const PCoreBody *box = a_is_sph ? b : a;
        Vec3 axes_box[AX_DIM];
        pcore_single_quat_axes(box->rot, axes_box);
        Vec3 closest = box_closest_point(box, axes_box, sph->pos);
        Vec3 diff = v3_sub(closest, sph->pos);
        double d2 = v3_len_sq(diff);
        if (d2 >= sph->radius * sph->radius || d2 < 1e-12)
            return false;
        double d = sqrt(d2);
        Vec3 n_sph_to_box = v3_scale(diff, 1.0 / d);
        out_m->normal = a_is_sph ? n_sph_to_box : v3_scale(n_sph_to_box, -1.0);
        build_tangent_basis(out_m->normal, &out_m->tangent1, &out_m->tangent2);
        manifold_add_point(out_m, closest, sph->radius - d);
        return true;
    }
    // 6. Box - Box (SAT + Sutherland-Hodgman Clipping)
    Vec3 ax_a[AX_DIM], ax_b[AX_DIM];
    pcore_single_quat_axes(a->rot, ax_a);
    pcore_single_quat_axes(b->rot, ax_b);
    Vec3 test_axes[SAT_MAX];
    int axis_edge_a[SAT_MAX];
    int axis_edge_b[SAT_MAX];
    int axis_count = 0;
    for (int i = 0; i < AX_DIM; ++i)
    {
        axis_edge_a[axis_count] = -1;
        axis_edge_b[axis_count] = -1;
        test_axes[axis_count++] = ax_a[i];
    }
    for (int i = 0; i < AX_DIM; ++i)
    {
        axis_edge_a[axis_count] = -1;
        axis_edge_b[axis_count] = -1;
        test_axes[axis_count++] = ax_b[i];
    }
    for (int i = 0; i < AX_DIM; ++i)
    {
        for (int j = 0; j < AX_DIM; ++j)
        {
            Vec3 c = v3_cross(ax_a[i], ax_b[j]);
            if (v3_len_sq(c) > 1e-8)
            {
                axis_edge_a[axis_count] = i;
                axis_edge_b[axis_count] = j;
                test_axes[axis_count++] = v3_norm(c);
            }
        }
    }
    Vec3 center_diff = v3_sub(b->pos, a->pos);
    double min_pen = 1e18;
    int best_idx = 0;
    Vec3 best_axis = {0, 1, 0};
    for (int i = 0; i < axis_count; ++i)
    {
        Vec3 axis = test_axes[i];
        double pen = (box_proj_radius(a, ax_a, axis) + box_proj_radius(b, ax_b, axis)) - fabs(v3_dot(center_diff, axis));
        if (pen <= 0.0)
            return false;
        if (pen < min_pen)
        {
            min_pen = pen;
            best_idx = i;
            best_axis = (v3_dot(center_diff, axis) >= 0.0) ? axis : v3_scale(axis, -1.0);
        }
    }
    out_m->normal = best_axis;
    build_tangent_basis(out_m->normal, &out_m->tangent1, &out_m->tangent2);
    if (axis_edge_a[best_idx] >= 0 && axis_edge_b[best_idx] >= 0)
    {
        int ea = axis_edge_a[best_idx];
        int eb = axis_edge_b[best_idx];
        double ha[AX_DIM] = {a->half_extents.x, a->half_extents.y, a->half_extents.z};
        double hb[AX_DIM] = {b->half_extents.x, b->half_extents.y, b->half_extents.z};
        Vec3 mid_a = a->pos;
        Vec3 mid_b = b->pos;
        for (int k = 0; k < AX_DIM; ++k)
        {
            if (k != ea)
            {
                double s = (v3_dot(ax_a[k], best_axis) > 0.0) ? 1.0 : -1.0;
                mid_a = v3_add(mid_a, v3_scale(ax_a[k], s * ha[k]));
            }
            if (k != eb)
            {
                double s = (v3_dot(ax_b[k], best_axis) < 0.0) ? 1.0 : -1.0;
                mid_b = v3_add(mid_b, v3_scale(ax_b[k], s * hb[k]));
            }
        }
        Vec3 p1 = v3_sub(mid_a, v3_scale(ax_a[ea], ha[ea]));
        Vec3 q1 = v3_add(mid_a, v3_scale(ax_a[ea], ha[ea]));
        Vec3 p2 = v3_sub(mid_b, v3_scale(ax_b[eb], hb[eb]));
        Vec3 q2 = v3_add(mid_b, v3_scale(ax_b[eb], hb[eb]));
        manifold_add_point(out_m, segment_closest_midpoint(p1, q1, p2, q2), min_pen);
        return true;
    }
    bool ref_is_a = (best_idx < 3);
    const PCoreBody *ref_b = ref_is_a ? a : b;
    const PCoreBody *inc_b = ref_is_a ? b : a;
    const Vec3 *ref_ax = ref_is_a ? ax_a : ax_b;
    const Vec3 *inc_ax = ref_is_a ? ax_b : ax_a;
    int ref_axis_idx = ref_is_a ? best_idx : (best_idx - 3);
    Vec3 ref_normal = ref_is_a ? best_axis : v3_scale(best_axis, -1.0);
    double ref_h[AX_DIM] = {ref_b->half_extents.x, ref_b->half_extents.y, ref_b->half_extents.z};
    double inc_h[AX_DIM] = {inc_b->half_extents.x, inc_b->half_extents.y, inc_b->half_extents.z};
    int inc_axis_idx = 0;
    double min_dot = 1e18;
    for (int i = 0; i < AX_DIM; ++i)
    {
        double d = v3_dot(inc_ax[i], ref_normal);
        if (d < min_dot)
        {
            min_dot = d;
            inc_axis_idx = i;
        }
        if (-d < min_dot)
        {
            min_dot = -d;
            inc_axis_idx = i;
        }
    }
    double inc_sign = (v3_dot(inc_ax[inc_axis_idx], ref_normal) > 0.0) ? -1.0 : 1.0;
    int inc_u = (inc_axis_idx + 1) % 3;
    int inc_v = (inc_axis_idx + 2) % 3;
    Vec3 inc_center = v3_add(inc_b->pos, v3_scale(inc_ax[inc_axis_idx], inc_sign * inc_h[inc_axis_idx]));
    Vec3 du = v3_scale(inc_ax[inc_u], inc_h[inc_u]);
    Vec3 dv = v3_scale(inc_ax[inc_v], inc_h[inc_v]);
    Vec3 poly[16];
    int poly_cnt = 4;
    poly[0] = v3_sub(v3_sub(inc_center, du), dv);
    poly[1] = v3_add(v3_sub(inc_center, du), dv);
    poly[2] = v3_add(v3_add(inc_center, du), dv);
    poly[3] = v3_sub(v3_add(inc_center, du), dv);
    int ref_u = (ref_axis_idx + 1) % 3;
    int ref_v = (ref_axis_idx + 2) % 3;
    int side_axes[2] = {ref_u, ref_v};
    for (int sa = 0; sa < 2; ++sa)
    {
        int ax_i = side_axes[sa];
        for (int sgn = -1; sgn <= 1; sgn += 2)
        {
            Vec3 plane_n = v3_scale(ref_ax[ax_i], (double)sgn);
            double plane_offset = v3_dot(ref_b->pos, plane_n) + ref_h[ax_i];
            Vec3 next_poly[16];
            int next_cnt = 0;
            for (int i = 0; i < poly_cnt; ++i)
            {
                Vec3 p1 = poly[i];
                Vec3 p2 = poly[(i + 1) % poly_cnt];
                double d1 = v3_dot(p1, plane_n) - plane_offset;
                double d2 = v3_dot(p2, plane_n) - plane_offset;
                if (d1 <= 0.0)
                    next_poly[next_cnt++] = p1;
                if ((d1 <= 0.0 && d2 > 0.0) || (d1 > 0.0 && d2 <= 0.0))
                {
                    double t = d1 / (d1 - d2);
                    next_poly[next_cnt++] = v3_add(p1, v3_scale(v3_sub(p2, p1), t));
                }
            }
            poly_cnt = next_cnt;
            for (int i = 0; i < poly_cnt; ++i)
                poly[i] = next_poly[i];
            if (poly_cnt == 0)
                break;
        }
        if (poly_cnt == 0)
            break;
    }
    double ref_plane_offset = v3_dot(ref_b->pos, ref_normal) + ref_h[ref_axis_idx];
    for (int i = 0; i < poly_cnt; ++i)
    {
        double pen = ref_plane_offset - v3_dot(poly[i], ref_normal);
        if (pen >= -0.005)
        {
            Vec3 proj_pt = v3_add(poly[i], v3_scale(ref_normal, pen * 0.5));
            manifold_add_point(out_m, proj_pt, pen > 0.0 ? pen : 0.0);
        }
    }
    if (out_m->point_count == 0)
    {
        Vec3 mid = v3_scale(v3_add(box_closest_point(a, ax_a, b->pos), box_closest_point(b, ax_b, a->pos)), 0.5);
        manifold_add_point(out_m, mid, min_pen);
    }
    return true;
}
static void eval_dir_terms(const PCoreBody *a, const PCoreBody *b, const Vec3 ax_a[AX_DIM], const Vec3 ax_b[AX_DIM],
                           Vec3 r_a, Vec3 r_b, Vec3 dir, double *out_prel, double *out_denom)
{
    bool a_dyn = (a && a->mass > 0.0);
    bool b_dyn = (b && b->mass > 0.0);
    Vec3 wa = a_dyn ? pcore_single_ang_vel(a, ax_a) : (Vec3){0, 0, 0};
    Vec3 wb = b_dyn ? pcore_single_ang_vel(b, ax_b) : (Vec3){0, 0, 0};
    Vec3 pa = a_dyn ? v3_add(a->mom, v3_scale(v3_cross(wa, r_a), a->mass)) : (Vec3){0, 0, 0};
    Vec3 pb = b_dyn ? v3_add(b->mom, v3_scale(v3_cross(wb, r_b), b->mass)) : (Vec3){0, 0, 0};
    if (a_dyn && b_dyn)
    {
        Vec3 prel = v3_sub(v3_scale(pa, b->mass), v3_scale(pb, a->mass));
        *out_prel = v3_dot(prel, dir);
        double rot = a->mass * b->mass * (pcore_single_rot_inv_inertia(a, ax_a, r_a, dir) + pcore_single_rot_inv_inertia(b, ax_b, r_b, dir));
        *out_denom = (a->mass + b->mass) + rot;
    }
    else if (a_dyn)
    {
        *out_prel = v3_dot(pa, dir);
        *out_denom = 1.0 + a->mass * pcore_single_rot_inv_inertia(a, ax_a, r_a, dir);
    }
    else
    {
        *out_prel = -v3_dot(pb, dir);
        *out_denom = 1.0 + b->mass * pcore_single_rot_inv_inertia(b, ax_b, r_b, dir);
    }
}
void pcore_pair_warm_start(PCoreBody *bodies, const PCoreManifold *m)
{
    PCoreBody *a = &bodies[m->body_a];
    PCoreBody *b = (m->body_b >= 0) ? &bodies[m->body_b] : NULL;
    bool a_dyn = (a && a->mass > 0.0 && !a->sleeping);
    bool b_dyn = (b && b->mass > 0.0 && !b->sleeping);
    if (!a_dyn && !b_dyn)
        return;
    for (int i = 0; i < m->point_count; ++i)
    {
        const PCoreContactPoint *cp = &m->points[i];
        if (cp->acc_jn <= 0.0 && cp->acc_jt1 == 0.0 && cp->acc_jt2 == 0.0)
            continue;
        Vec3 r_a = a_dyn ? v3_sub(cp->world_pt, a->pos) : (Vec3){0, 0, 0};
        Vec3 r_b = b_dyn ? v3_sub(cp->world_pt, b->pos) : (Vec3){0, 0, 0};
        Vec3 imp = v3_add(v3_scale(m->normal, cp->acc_jn),
                          v3_add(v3_scale(m->tangent1, cp->acc_jt1),
                                 v3_scale(m->tangent2, cp->acc_jt2)));
        if (a_dyn)
        {
            a->mom = v3_sub(a->mom, imp);
            a->ang_mom = v3_sub(a->ang_mom, v3_cross(r_a, imp));
        }
        if (b_dyn)
        {
            b->mom = v3_add(b->mom, imp);
            b->ang_mom = v3_add(b->ang_mom, v3_cross(r_b, imp));
        }
    }
}
void pcore_pair_solve_velocity(PCoreBody *bodies, PCoreManifold *m, double restitution_slop)
{
    PCoreBody *a = &bodies[m->body_a];
    PCoreBody *b = (m->body_b >= 0) ? &bodies[m->body_b] : NULL;
    bool a_dyn = (a && a->mass > 0.0);
    bool b_dyn = (b && b->mass > 0.0);
    if (!a_dyn && !b_dyn)
        return;
    Vec3 ax_a[AX_DIM], ax_b[AX_DIM];
    if (a_dyn)
        pcore_single_quat_axes(a->rot, ax_a);
    if (b_dyn)
        pcore_single_quat_axes(b->rot, ax_b);
    double base_m = (a_dyn && b_dyn) ? (a->mass + b->mass) : (a_dyn ? a->mass : b->mass);
    for (int i = 0; i < m->point_count; ++i)
    {
        PCoreContactPoint *cp = &m->points[i];
        Vec3 r_a = a_dyn ? v3_sub(cp->world_pt, a->pos) : (Vec3){0, 0, 0};
        Vec3 r_b = b_dyn ? v3_sub(cp->world_pt, b->pos) : (Vec3){0, 0, 0};
        double prel_n, denom_n;
        eval_dir_terms(a, b, ax_a, ax_b, r_a, r_b, m->normal, &prel_n, &denom_n);
        double rel_vn = prel_n / base_m;
        double eff_e = (cp->acc_jn == 0.0 && rel_vn > restitution_slop) ? (m->prop.e / (double)m->point_count) : 0.0;
        double d_jn = (1.0 + eff_e) * prel_n / denom_n;
        double old_jn = cp->acc_jn;
        cp->acc_jn = (old_jn + d_jn > 0.0) ? (old_jn + d_jn) : 0.0;
        d_jn = cp->acc_jn - old_jn;
        Vec3 imp_n = v3_scale(m->normal, d_jn);
        if (a_dyn)
        {
            a->mom = v3_sub(a->mom, imp_n);
            a->ang_mom = v3_sub(a->ang_mom, v3_cross(r_a, imp_n));
        }
        if (b_dyn)
        {
            b->mom = v3_add(b->mom, imp_n);
            b->ang_mom = v3_add(b->ang_mom, v3_cross(r_b, imp_n));
        }
    }
    for (int i = 0; i < m->point_count; ++i)
    {
        PCoreContactPoint *cp = &m->points[i];
        if (cp->acc_jn <= 0.0 || m->prop.mu <= 0.0)
            continue;
        Vec3 r_a = a_dyn ? v3_sub(cp->world_pt, a->pos) : (Vec3){0, 0, 0};
        Vec3 r_b = b_dyn ? v3_sub(cp->world_pt, b->pos) : (Vec3){0, 0, 0};
        double max_f = m->prop.mu * cp->acc_jn;
        double prel_t1, denom_t1, prel_t2, denom_t2;
        eval_dir_terms(a, b, ax_a, ax_b, r_a, r_b, m->tangent1, &prel_t1, &denom_t1);
        eval_dir_terms(a, b, ax_a, ax_b, r_a, r_b, m->tangent2, &prel_t2, &denom_t2);
        double new_jt1 = cp->acc_jt1 + prel_t1 / denom_t1;
        double new_jt2 = cp->acc_jt2 + prel_t2 / denom_t2;
        double len_jt = sqrt(new_jt1 * new_jt1 + new_jt2 * new_jt2);
        if (len_jt > max_f)
        {
            double scale = max_f / len_jt;
            new_jt1 *= scale;
            new_jt2 *= scale;
        }
        double d_jt1 = new_jt1 - cp->acc_jt1;
        double d_jt2 = new_jt2 - cp->acc_jt2;
        cp->acc_jt1 = new_jt1;
        cp->acc_jt2 = new_jt2;
        Vec3 imp_t = v3_add(v3_scale(m->tangent1, d_jt1), v3_scale(m->tangent2, d_jt2));
        if (a_dyn)
        {
            a->mom = v3_sub(a->mom, imp_t);
            a->ang_mom = v3_sub(a->ang_mom, v3_cross(r_a, imp_t));
        }
        if (b_dyn)
        {
            b->mom = v3_add(b->mom, imp_t);
            b->ang_mom = v3_add(b->ang_mom, v3_cross(r_b, imp_t));
        }
    }
}
void pcore_pair_solve_position(PCoreBody *bodies, const PCoreManifold *m)
{
    PCoreBody *a = &bodies[m->body_a];
    PCoreBody *b = (m->body_b >= 0) ? &bodies[m->body_b] : NULL;
    bool a_dyn = (a && a->mass > 0.0 && !a->sleeping);
    bool b_dyn = (b && b->mass > 0.0 && !b->sleeping);
    if (!a_dyn && !b_dyn)
        return;
    double max_pen = 0.0;
    for (int i = 0; i < m->point_count; ++i)
    {
        if (m->points[i].penetration > max_pen)
            max_pen = m->points[i].penetration;
    }
    double slop = 0.002;
    double corr = (max_pen > slop) ? ((max_pen - slop) * 0.45) : 0.0;
    if (corr <= 0.0)
        return;
    if (a_dyn && b_dyn)
    {
        double tm = a->mass + b->mass;
        a->pos = v3_sub(a->pos, v3_scale(m->normal, corr * (b->mass / tm)));
        b->pos = v3_add(b->pos, v3_scale(m->normal, corr * (a->mass / tm)));
    }
    else if (a_dyn)
    {
        a->pos = v3_sub(a->pos, v3_scale(m->normal, corr));
    }
    else
    {
        b->pos = v3_add(b->pos, v3_scale(m->normal, corr));
    }
}