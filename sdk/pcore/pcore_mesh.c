#include "pcore_mesh.h"
#include "pcore_single.h"
#include <math.h>
#include <string.h>

#define MESH_EPS 1e-12
#define MESH_TRI_PAD 0.01

static inline Vec3 v3_add(Vec3 a, Vec3 b) { return (Vec3){a.x + b.x, a.y + b.y, a.z + b.z}; }
static inline Vec3 v3_sub(Vec3 a, Vec3 b) { return (Vec3){a.x - b.x, a.y - b.y, a.z - b.z}; }
static inline Vec3 v3_scale(Vec3 a, double s) { return (Vec3){a.x * s, a.y * s, a.z * s}; }
static inline double v3_dot(Vec3 a, Vec3 b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
static inline double v3_len_sq(Vec3 a) { return v3_dot(a, a); }
static inline double v3_len(Vec3 a) { return sqrt(v3_len_sq(a)); }
static inline Vec3 v3_cross(Vec3 a, Vec3 b)
{
    return (Vec3){a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x};
}

static void build_tangent_basis(Vec3 n, Vec3 *t1, Vec3 *t2)
{
    Vec3 up = (fabs(n.x) < 0.7) ? (Vec3){1.0, 0.0, 0.0} : (Vec3){0.0, 1.0, 0.0};
    Vec3 a = v3_cross(n, up);
    double l = v3_len(a);
    *t1 = (l > MESH_EPS) ? v3_scale(a, 1.0 / l) : (Vec3){1.0, 0.0, 0.0};
    *t2 = v3_cross(n, *t1);
}

static inline Vec3 local_to_world(const PCoreBody *b, const Vec3 axes[3], Vec3 p)
{
    return (Vec3){
        b->pos.x + axes[0].x * p.x + axes[1].x * p.y + axes[2].x * p.z,
        b->pos.y + axes[0].y * p.x + axes[1].y * p.y + axes[2].y * p.z,
        b->pos.z + axes[0].z * p.x + axes[1].z * p.y + axes[2].z * p.z};
}

static inline Vec3 world_to_local(const PCoreBody *b, const Vec3 axes[3], Vec3 p)
{
    Vec3 d = v3_sub(p, b->pos);
    return (Vec3){v3_dot(d, axes[0]), v3_dot(d, axes[1]), v3_dot(d, axes[2])};
}

static inline Vec3 dir_local_to_world(const Vec3 axes[3], Vec3 d)
{
    return (Vec3){
        axes[0].x * d.x + axes[1].x * d.y + axes[2].x * d.z,
        axes[0].y * d.x + axes[1].y * d.y + axes[2].y * d.z,
        axes[0].z * d.x + axes[1].z * d.y + axes[2].z * d.z};
}

static inline Vec3 dir_world_to_local(const Vec3 axes[3], Vec3 d)
{
    return (Vec3){v3_dot(d, axes[0]), v3_dot(d, axes[1]), v3_dot(d, axes[2])};
}

// 空间点到三角形最近点（Ericson Voronoi 区域法）
static Vec3 closest_pt_on_triangle(Vec3 p, Vec3 a, Vec3 b, Vec3 c)
{
    Vec3 ab = v3_sub(b, a);
    Vec3 ac = v3_sub(c, a);
    Vec3 ap = v3_sub(p, a);
    double d1 = v3_dot(ab, ap);
    double d2 = v3_dot(ac, ap);
    if (d1 <= 0.0 && d2 <= 0.0)
        return a;

    Vec3 bp = v3_sub(p, b);
    double d3 = v3_dot(ab, bp);
    double d4 = v3_dot(ac, bp);
    if (d3 >= 0.0 && d4 <= d3)
        return b;

    double vc = d1 * d4 - d3 * d2;
    if (vc <= 0.0 && d1 >= 0.0 && d3 <= 0.0)
    {
        double v = d1 / (d1 - d3);
        return v3_add(a, v3_scale(ab, v));
    }

    Vec3 cp = v3_sub(p, c);
    double d5 = v3_dot(ab, cp);
    double d6 = v3_dot(ac, cp);
    if (d6 >= 0.0 && d5 <= d6)
        return c;

    double vb = d5 * d2 - d1 * d6;
    if (vb <= 0.0 && d2 >= 0.0 && d6 <= 0.0)
    {
        double w = d2 / (d2 - d6);
        return v3_add(a, v3_scale(ac, w));
    }

    double va = d3 * d6 - d5 * d4;
    if (va <= 0.0 && (d4 - d3) >= 0.0 && (d5 - d6) >= 0.0)
    {
        double w = (d4 - d3) / ((d4 - d3) + (d5 - d6));
        return v3_add(b, v3_scale(v3_sub(c, b), w));
    }

    double denom = 1.0 / (va + vb + vc);
    double v = vb * denom;
    double w = vc * denom;
    return v3_add(a, v3_add(v3_scale(ab, v), v3_scale(ac, w)));
}

static bool tri_aabb_overlap(const PCoreAABB *a, const PCoreAABB *b)
{
    return (a->min.x <= b->max.x && a->max.x >= b->min.x) &&
           (a->min.y <= b->max.y && a->max.y >= b->min.y) &&
           (a->min.z <= b->max.z && a->max.z >= b->min.z);
}

static void add_contact_unique(PCoreManifold *m, Vec3 pt, double pen)
{
    for (int i = 0; i < m->point_count; ++i)
    {
        if (v3_len_sq(v3_sub(m->points[i].world_pt, pt)) < 0.01 * 0.01)
        {
            if (pen > m->points[i].penetration)
                m->points[i].penetration = pen;
            return;
        }
    }
    if (m->point_count < PCORE_MAX_MANIFOLD_POINTS)
    {
        PCoreContactPoint *cp = &m->points[m->point_count++];
        memset(cp, 0, sizeof(PCoreContactPoint));
        cp->world_pt = pt;
        cp->penetration = pen;
    }
    else
    {
        int min_i = 0;
        for (int i = 1; i < PCORE_MAX_MANIFOLD_POINTS; ++i)
        {
            if (m->points[i].penetration < m->points[min_i].penetration)
                min_i = i;
        }
        if (pen > m->points[min_i].penetration)
        {
            PCoreContactPoint *cp = &m->points[min_i];
            memset(cp, 0, sizeof(PCoreContactPoint));
            cp->world_pt = pt;
            cp->penetration = pen;
        }
    }
}

bool pcore_mesh_detect_body(const PCoreBody *mesh_body, int mesh_idx,
                            const PCoreBody *other_body, int other_idx,
                            bool mesh_is_a, PCorePairProp prop, PCoreManifold *out_m)
{
    const PCoreShapeAsset *asset = mesh_body->shape_asset;
    if (!asset || !asset->triangles || asset->triangle_count <= 0)
        return false;

    Vec3 m_axes[3];
    pcore_single_quat_axes(mesh_body->rot, m_axes);

    // 将 other_body 变换到 mesh_body 局部坐标系下进行高效批量三角检测
    Vec3 o_pos_loc = world_to_local(mesh_body, m_axes, other_body->pos);

    double bound_r = other_body->radius + MESH_TRI_PAD;
    Vec3 o_axes_loc[3];
    if (other_body->shape == PCORE_SHAPE_CAPSULE)
    {
        Vec3 o_axes_w[3];
        pcore_single_quat_axes(other_body->rot, o_axes_w);
        for (int k = 0; k < 3; ++k)
            o_axes_loc[k] = dir_world_to_local(m_axes, o_axes_w[k]);
        bound_r += other_body->half_extents.y;
    }
    else if (other_body->shape == PCORE_SHAPE_BOX)
    {
        Vec3 o_axes_w[3];
        pcore_single_quat_axes(other_body->rot, o_axes_w);
        for (int k = 0; k < 3; ++k)
            o_axes_loc[k] = dir_world_to_local(m_axes, o_axes_w[k]);
        bound_r = v3_len(other_body->half_extents) + MESH_TRI_PAD;
    }

    PCoreAABB query_loc = {
        {o_pos_loc.x - bound_r, o_pos_loc.y - bound_r, o_pos_loc.z - bound_r},
        {o_pos_loc.x + bound_r, o_pos_loc.y + bound_r, o_pos_loc.z + bound_r}};

    memset(out_m, 0, sizeof(PCoreManifold));
    out_m->body_a = mesh_is_a ? mesh_idx : other_idx;
    out_m->body_b = mesh_is_a ? other_idx : mesh_idx;
    out_m->plane_idx = -1;
    out_m->prop = prop;

    Vec3 avg_n_loc = {0.0, 0.0, 0.0};
    double max_pen = 0.0;

    for (int t = 0; t < asset->triangle_count; ++t)
    {
        const PCoreTriangle *tri = &asset->triangles[t];
        if (!tri_aabb_overlap(&query_loc, &tri->aabb))
            continue;

        if (other_body->shape == PCORE_SHAPE_SPHERE)
        {
            Vec3 cp = closest_pt_on_triangle(o_pos_loc, tri->v0, tri->v1, tri->v2);
            Vec3 diff = v3_sub(o_pos_loc, cp);
            double d2 = v3_len_sq(diff);
            double r = other_body->radius;
            if (d2 <= r * r)
            {
                double d = sqrt(d2);
                Vec3 n_loc = (d > MESH_EPS) ? v3_scale(diff, 1.0 / d) : tri->normal;
                if (v3_dot(n_loc, tri->normal) < 0.0)
                    n_loc = tri->normal;
                double pen = r - d;
                Vec3 w_pt = local_to_world(mesh_body, m_axes, cp);
                add_contact_unique(out_m, w_pt, pen);
                avg_n_loc = v3_add(avg_n_loc, v3_scale(n_loc, pen));
                if (pen > max_pen)
                    max_pen = pen;
            }
        }
        else if (other_body->shape == PCORE_SHAPE_CAPSULE)
        {
            double h = other_body->half_extents.y;
            double r = other_body->radius;
            Vec3 seg_a = v3_sub(o_pos_loc, v3_scale(o_axes_loc[1], h));
            Vec3 seg_b = v3_add(o_pos_loc, v3_scale(o_axes_loc[1], h));

            // 沿胶囊体轴线采样 5 个球心与三角形求最近点，覆盖端盖与侧壁
            const int samples = 5;
            for (int s = 0; s < samples; ++s)
            {
                double frac = (double)s / (double)(samples - 1);
                Vec3 sc = v3_add(seg_a, v3_scale(v3_sub(seg_b, seg_a), frac));
                Vec3 cp = closest_pt_on_triangle(sc, tri->v0, tri->v1, tri->v2);
                Vec3 diff = v3_sub(sc, cp);
                double d2 = v3_len_sq(diff);
                if (d2 <= r * r)
                {
                    double d = sqrt(d2);
                    Vec3 n_loc = (d > MESH_EPS) ? v3_scale(diff, 1.0 / d) : tri->normal;
                    if (v3_dot(n_loc, tri->normal) < 0.0)
                        n_loc = tri->normal;
                    double pen = r - d;
                    Vec3 w_pt = local_to_world(mesh_body, m_axes, cp);
                    add_contact_unique(out_m, w_pt, pen);
                    avg_n_loc = v3_add(avg_n_loc, v3_scale(n_loc, pen));
                    if (pen > max_pen)
                        max_pen = pen;
                }
            }
        }
        else if (other_body->shape == PCORE_SHAPE_BOX)
        {
            // 对 OBB 8 个角点及面中心/棱中点（共 14 个采样点）向三角形投影求穿透
            Vec3 he = other_body->half_extents;
            Vec3 pts[14];
            int idx = 0;
            for (int sx = -1; sx <= 1; sx += 2)
            {
                for (int sy = -1; sy <= 1; sy += 2)
                {
                    for (int sz = -1; sz <= 1; sz += 2)
                    {
                        pts[idx++] = v3_add(o_pos_loc,
                                            v3_add(v3_scale(o_axes_loc[0], sx * he.x),
                                                   v3_add(v3_scale(o_axes_loc[1], sy * he.y),
                                                          v3_scale(o_axes_loc[2], sz * he.z))));
                    }
                }
            }
            for (int ax = 0; ax < 3; ++ax)
            {
                double ext = (ax == 0) ? he.x : ((ax == 1) ? he.y : he.z);
                pts[idx++] = v3_add(o_pos_loc, v3_scale(o_axes_loc[ax], ext));
                pts[idx++] = v3_sub(o_pos_loc, v3_scale(o_axes_loc[ax], ext));
            }

            for (int p = 0; p < 14; ++p)
            {
                Vec3 q = pts[p];
                double signed_dist = v3_dot(v3_sub(q, tri->v0), tri->normal);
                // 仅处理穿透在单侧表面厚度的点（防背面误吸）
                if (signed_dist <= 0.0 && signed_dist >= -0.35)
                {
                    Vec3 proj = v3_sub(q, v3_scale(tri->normal, signed_dist));
                    Vec3 cp = closest_pt_on_triangle(proj, tri->v0, tri->v1, tri->v2);
                    if (v3_len_sq(v3_sub(proj, cp)) <= 0.02 * 0.02)
                    {
                        double pen = -signed_dist;
                        Vec3 w_pt = local_to_world(mesh_body, m_axes, q);
                        add_contact_unique(out_m, w_pt, pen);
                        avg_n_loc = v3_add(avg_n_loc, v3_scale(tri->normal, pen));
                        if (pen > max_pen)
                            max_pen = pen;
                    }
                }
            }
        }
    }
    if (out_m->point_count == 0)
        return false;
    double nl = v3_len(avg_n_loc);
    Vec3 n_from_mesh_to_other = (nl > MESH_EPS)
                                    ? dir_local_to_world(m_axes, v3_scale(avg_n_loc, 1.0 / nl))
                                    : (Vec3){0.0, 1.0, 0.0};
    // out_m->normal 约定严格从 body_a 指向 body_b
    out_m->normal = mesh_is_a ? n_from_mesh_to_other : v3_scale(n_from_mesh_to_other, -1.0);
    build_tangent_basis(out_m->normal, &out_m->tangent1, &out_m->tangent2);
    return true;
}
bool pcore_mesh_raycast(const PCoreBody *mesh_body, Vec3 orig, Vec3 dir, double max_dist,
                        double *out_t, Vec3 *out_n)
{
    const PCoreShapeAsset *asset = mesh_body->shape_asset;
    if (!asset || !asset->triangles || asset->triangle_count <= 0)
        return false;
    Vec3 m_axes[3];
    pcore_single_quat_axes(mesh_body->rot, m_axes);
    Vec3 o_loc = world_to_local(mesh_body, m_axes, orig);
    Vec3 d_loc = dir_world_to_local(m_axes, dir);
    double best_t = max_dist;
    Vec3 best_n_loc = {0.0, 1.0, 0.0};
    bool hit = false;
    // Moller-Trumbore 射线-三角形快速相交算法
    for (int i = 0; i < asset->triangle_count; ++i)
    {
        const PCoreTriangle *tri = &asset->triangles[i];
        Vec3 e1 = v3_sub(tri->v1, tri->v0);
        Vec3 e2 = v3_sub(tri->v2, tri->v0);
        Vec3 h = v3_cross(d_loc, e2);
        double a = v3_dot(e1, h);
        if (fabs(a) <= MESH_EPS)
            continue;
        double f = 1.0 / a;
        Vec3 s = v3_sub(o_loc, tri->v0);
        double u = f * v3_dot(s, h);
        if (u < 0.0 || u > 1.0)
            continue;
        Vec3 q = v3_cross(s, e1);
        double v = f * v3_dot(d_loc, q);
        if (v < 0.0 || u + v > 1.0)
            continue;
        double t = f * v3_dot(e2, q);
        if (t >= 0.0 && t < best_t)
        {
            best_t = t;
            best_n_loc = (a < 0.0) ? tri->normal : v3_scale(tri->normal, -1.0);
            hit = true;
        }
    }
    if (hit)
    {
        *out_t = best_t;
        *out_n = dir_local_to_world(m_axes, best_n_loc);
    }
    return hit;
}
bool pcore_mesh_overlap_sphere(const PCoreBody *mesh_body, Vec3 center, double radius)
{
    const PCoreShapeAsset *asset = mesh_body->shape_asset;
    if (!asset || !asset->triangles || asset->triangle_count <= 0)
        return false;
    Vec3 m_axes[3];
    pcore_single_quat_axes(mesh_body->rot, m_axes);
    Vec3 c_loc = world_to_local(mesh_body, m_axes, center);
    PCoreAABB qbox = {
        {c_loc.x - radius, c_loc.y - radius, c_loc.z - radius},
        {c_loc.x + radius, c_loc.y + radius, c_loc.z + radius}};
    double r2 = radius * radius;
    for (int i = 0; i < asset->triangle_count; ++i)
    {
        const PCoreTriangle *tri = &asset->triangles[i];
        if (!tri_aabb_overlap(&qbox, &tri->aabb))
            continue;
        Vec3 cp = closest_pt_on_triangle(c_loc, tri->v0, tri->v1, tri->v2);
        if (v3_len_sq(v3_sub(c_loc, cp)) <= r2)
            return true;
    }
    return false;
}