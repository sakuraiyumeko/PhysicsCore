#include "pcore_pair.h"
#include "pcore_mesh.h"
#include "pcore_convex.h"
#include <math.h>
#include <string.h>
#include "pcore_math.h"

/* 接触求解与 SAT 里用到的标定常数（原来是散落的字面量） */


static void make_child_world_body(const PCoreBody *parent, const PCoreCompoundChild *ch,
                                  const PCoreShapeAsset *ch_asset, PCoreBody *out_child)
{
    Vec3 axes[3];
    pcore_single_quat_axes(parent->rot, axes);
    *out_child = *parent;
    out_child->shape_id = ch->child_shape_id;
    out_child->shape = ch_asset->type;
    out_child->shape_asset = ch_asset;
    out_child->radius = ch_asset->radius;
    out_child->half_extents = ch_asset->half_extents;
    out_child->pos = local_to_world(parent, axes, ch->local_pos);
    /* 子形状的朝向也必须合成：R_child = R_parent * R_local（以前只有平移，
       斜装的子形状会被当成轴对齐的，SAT/GJK 全错）。 */
    out_child->rot = pcore_quat_mul(parent->rot, ch->local_rot);
}

static void add_pt(PCoreManifold *m, Vec3 pt, double pen)
{
    if (m->point_count >= PCORE_MAX_MANIFOLD_POINTS)
        return;
    PCoreContactPoint *cp = &m->points[m->point_count++];
    memset(cp, 0, sizeof(PCoreContactPoint));
    cp->world_pt = pt;
    cp->penetration = pen;
}

static void capsule_world_segment(const PCoreBody *b, Vec3 *out_a, Vec3 *out_b)
{
    Vec3 axes[3];
    pcore_single_quat_axes(b->rot, axes);
    double h = b->half_extents.y;
    *out_a = v3_sub(b->pos, v3_scale(axes[1], h));
    *out_b = v3_add(b->pos, v3_scale(axes[1], h));
}

static Vec3 closest_pt_on_segment(Vec3 p, Vec3 a, Vec3 b)
{
    Vec3 ab = v3_sub(b, a);
    double len2 = v3_len_sq(ab);
    if (len2 <= 1e-14)
        return a;
    double t = clamp_d(v3_dot(v3_sub(p, a), ab) / len2, 0.0, 1.0);
    return v3_add(a, v3_scale(ab, t));
}

static void closest_pts_segments(Vec3 p1, Vec3 q1, Vec3 p2, Vec3 q2, Vec3 *c1, Vec3 *c2)
{
    Vec3 d1 = v3_sub(q1, p1);
    Vec3 d2 = v3_sub(q2, p2);
    Vec3 r = v3_sub(p1, p2);
    double a = v3_len_sq(d1);
    double e = v3_len_sq(d2);
    double f = v3_dot(d2, r);
    double s = 0.0, t = 0.0;

    if (a <= 1e-14 && e <= 1e-14)
    {
        *c1 = p1;
        *c2 = p2;
        return;
    }
    if (a <= 1e-14)
    {
        s = 0.0;
        t = clamp_d(f / e, 0.0, 1.0);
    }
    else
    {
        double c = v3_dot(d1, r);
        if (e <= 1e-14)
        {
            t = 0.0;
            s = clamp_d(-c / a, 0.0, 1.0);
        }
        else
        {
            double b = v3_dot(d1, d2);
            double denom = a * e - b * b;
            s = (denom != 0.0) ? clamp_d((b * f - c * e) / denom, 0.0, 1.0) : 0.0;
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
    *c1 = v3_add(p1, v3_scale(d1, s));
    *c2 = v3_add(p2, v3_scale(d2, t));
}

/* 4 点剪枝：保留最深点，其余按"拉开距离/面积"贪心挑三个，
   保证支撑多边形尽可能大（高层堆叠抗倾覆靠这个）。
   直接在候选数组上工作并返回保留数量，结果写回 pts[0..ret)。 */
int pcore_pair_select_points(const PCoreContactPoint *pts, int count, int *out_keep)
{
    if (count <= 0)
        return 0;
    if (count <= PCORE_MAX_MANIFOLD_POINTS)
    {
        for (int i = 0; i < count; ++i)
            out_keep[i] = i;
        return count;
    }
    int *keep = out_keep;
    int keep_n = 0;

    /* 1) 最深点 */
    int deepest = 0;
    for (int i = 1; i < count; ++i)
        if (pts[i].penetration > pts[deepest].penetration)
            deepest = i;
    keep[keep_n++] = deepest;

    /* 2) 距最深点最远 */
    int far_idx = -1;
    double far_d2 = -1.0;
    for (int i = 0; i < count; ++i)
    {
        if (i == deepest)
            continue;
        double d2 = v3_len_sq(v3_sub(pts[i].world_pt, pts[deepest].world_pt));
        if (d2 > far_d2)
        {
            far_d2 = d2;
            far_idx = i;
        }
    }
    if (far_idx >= 0)
        keep[keep_n++] = far_idx;

    /* 3) 离两点连线最远 */
    if (keep_n == 2)
    {
        Vec3 e = v3_sub(pts[keep[1]].world_pt, pts[keep[0]].world_pt);
        double best = -1.0;
        int pick = -1;
        for (int i = 0; i < count; ++i)
        {
            if (i == keep[0] || i == keep[1])
                continue;
            Vec3 r = v3_sub(pts[i].world_pt, pts[keep[0]].world_pt);
            double a = v3_len_sq(v3_cross(e, r));
            if (a > best)
            {
                best = a;
                pick = i;
            }
        }
        if (pick >= 0)
            keep[keep_n++] = pick;
    }

    /* 4) 与已知三角形成四边形面积最大的那个 */
    if (keep_n == 3)
    {
        Vec3 p0 = pts[keep[0]].world_pt;
        Vec3 p1 = pts[keep[1]].world_pt;
        Vec3 p2 = pts[keep[2]].world_pt;
        double best = -1.0;
        int pick = -1;
        for (int i = 0; i < count; ++i)
        {
            if (i == keep[0] || i == keep[1] || i == keep[2])
                continue;
            Vec3 q = pts[i].world_pt;
            double a1 = v3_len_sq(v3_cross(v3_sub(p1, p0), v3_sub(q, p0)));
            double a2 = v3_len_sq(v3_cross(v3_sub(p2, p1), v3_sub(q, p1)));
            double a = a1 + a2;
            if (a > best)
            {
                best = a;
                pick = i;
            }
        }
        if (pick >= 0)
            keep[keep_n++] = pick;
    }

    return keep_n;
}

/* 原地压缩版：只要热数据时用（窄相检测函数）。 */
int pcore_pair_prune_points(PCoreContactPoint *pts, int count)
{
    if (count <= PCORE_MAX_MANIFOLD_POINTS)
        return count;
    int keep[PCORE_MAX_MANIFOLD_POINTS];
    int keep_n = pcore_pair_select_points(pts, count, keep);
    PCoreContactPoint out[PCORE_MAX_MANIFOLD_POINTS];
    for (int i = 0; i < keep_n; ++i)
        out[i] = pts[keep[i]];
    for (int i = 0; i < keep_n; ++i)
        pts[i] = out[i];
    return keep_n;
}

bool pcore_pair_detect_plane(const PCoreBody *b, int body_idx, const PCorePlane *pl, int plane_idx, PCorePairProp prop, PCoreManifold *out_m)
{
    if (!b->active || b->mass <= 0.0)
        return false;

    if (b->shape == PCORE_SHAPE_COMPOUND && b->shape_asset)
    {
        memset(out_m, 0, sizeof(PCoreManifold));
        out_m->body_a = body_idx;
        out_m->body_b = -1;
        out_m->plane_idx = plane_idx;
        out_m->prop = prop;
        // 流形法线约定：从 body_a 指向 body_b（平面在 -1，所以朝下）
        out_m->normal = v3_scale(pl->normal, -1.0);
        build_tangent_basis(out_m->normal, &out_m->tangent1, &out_m->tangent2);
        /* 子形状的接触点先全部收进候选缓冲区，最后统一按支撑面积剪到 4 个。
           以前是"凑够 4 个就停"，等于按子形状遍历顺序截断——重心偏在一侧时
           留下的四点是歪的，位置求解会把物体往错误方向掰（倾覆偏斜）。 */
        PCoreContactPoint cand[64];
        int cand_n = 0;
        for (int c = 0; c < b->shape_asset->child_count && cand_n < 64; ++c)
        {
            const PCoreCompoundChild *ch = &b->shape_asset->children[c];
            if (!ch->child_asset)
                continue;
            PCoreBody sub_b;
            make_child_world_body(b, ch, ch->child_asset, &sub_b);
            PCoreManifold sub_m;
            if (pcore_pair_detect_plane(&sub_b, body_idx, pl, plane_idx, prop, &sub_m))
            {
                for (int p = 0; p < sub_m.point_count && cand_n < 64; ++p)
                    cand[cand_n++] = sub_m.points[p];
            }
        }
        if (cand_n == 0)
            return false;
        {
            int keep[64];
            int keep_n = pcore_pair_select_points(cand, cand_n, keep);
            out_m->point_count = keep_n;
            for (int i = 0; i < keep_n; ++i)
                out_m->points[i] = cand[keep[i]];
        }
        return out_m->point_count > 0;
    }

    if (b->shape == PCORE_SHAPE_CONVEX)
    {
        return pcore_convex_detect_plane(b, body_idx, pl, plane_idx, prop, out_m);
    }

    memset(out_m, 0, sizeof(PCoreManifold));
    out_m->body_a = body_idx;
    out_m->body_b = -1;
    out_m->plane_idx = plane_idx;
    out_m->prop = prop;
    out_m->normal = v3_scale(pl->normal, -1.0);
    build_tangent_basis(out_m->normal, &out_m->tangent1, &out_m->tangent2);

    if (b->shape == PCORE_SHAPE_SPHERE)
    {
        double dist = v3_dot(v3_sub(b->pos, pl->point), pl->normal) - b->radius;
        if (dist < 0.0)
        {
            Vec3 cp = v3_sub(b->pos, v3_scale(pl->normal, b->radius + dist * 0.5));
            add_pt(out_m, cp, -dist);
            return true;
        }
        return false;
    }
    else if (b->shape == PCORE_SHAPE_CAPSULE)
    {
        Vec3 pa, pb;
        capsule_world_segment(b, &pa, &pb);
        Vec3 ends[2] = {pa, pb};
        for (int i = 0; i < 2; ++i)
        {
            double dist = v3_dot(v3_sub(ends[i], pl->point), pl->normal) - b->radius;
            if (dist < 0.0)
            {
                Vec3 cp = v3_sub(ends[i], v3_scale(pl->normal, b->radius + dist * 0.5));
                add_pt(out_m, cp, -dist);
            }
        }
        return out_m->point_count > 0;
    }
    else
    {
        Vec3 axes[3];
        pcore_single_quat_axes(b->rot, axes);
        Vec3 h = b->half_extents;
        for (int sx = -1; sx <= 1; sx += 2)
        {
            for (int sy = -1; sy <= 1; sy += 2)
            {
                for (int sz = -1; sz <= 1; sz += 2)
                {
                    Vec3 wp = local_to_world(b, axes, (Vec3){sx * h.x, sy * h.y, sz * h.z});
                    double dist = v3_dot(v3_sub(wp, pl->point), pl->normal);
                    if (dist < 0.0)
                    {
                        add_pt(out_m, v3_sub(wp, v3_scale(pl->normal, dist * 0.5)), -dist);
                    }
                }
            }
        }
        return out_m->point_count > 0;
    }
}

static bool detect_sphere_sphere(const PCoreBody *a, int idx_a, const PCoreBody *b, int idx_b, PCorePairProp prop, PCoreManifold *m)
{
    Vec3 d = v3_sub(b->pos, a->pos);
    double r_sum = a->radius + b->radius;
    double dist2 = v3_len_sq(d);
    if (dist2 >= r_sum * r_sum)
        return false;
    double dist = sqrt(dist2);
    memset(m, 0, sizeof(PCoreManifold));
    m->body_a = idx_a;
    m->body_b = idx_b;
    m->plane_idx = -1;
    m->prop = prop;
    m->normal = (dist > 1e-12) ? v3_scale(d, 1.0 / dist) : (Vec3){0.0, 1.0, 0.0};
    build_tangent_basis(m->normal, &m->tangent1, &m->tangent2);
    double pen = r_sum - dist;
    Vec3 cp = v3_add(a->pos, v3_scale(m->normal, a->radius - pen * 0.5));
    add_pt(m, cp, pen);
    return true;
}

static bool detect_sphere_box(const PCoreBody *s, int idx_s, const PCoreBody *box, int idx_box, bool s_is_a, PCorePairProp prop, PCoreManifold *m)
{
    Vec3 axes[3];
    pcore_single_quat_axes(box->rot, axes);
    Vec3 rel = world_to_local(box, axes, s->pos);
    Vec3 h = box->half_extents;
    Vec3 clamped = {clamp_d(rel.x, -h.x, h.x), clamp_d(rel.y, -h.y, h.y), clamp_d(rel.z, -h.z, h.z)};
    Vec3 diff = v3_sub(rel, clamped);
    double dist2 = v3_len_sq(diff);
    if (dist2 >= s->radius * s->radius)
        return false;
    double dist = sqrt(dist2);
    Vec3 n_local;
    double pen;
    if (dist > 1e-12)
    {
        n_local = v3_scale(diff, 1.0 / dist);
        pen = s->radius - dist;
    }
    else
    {
        double dx = h.x - fabs(rel.x), dy = h.y - fabs(rel.y), dz = h.z - fabs(rel.z);
        if (dx <= dy && dx <= dz)
        {
            n_local = (Vec3){(rel.x >= 0.0) ? 1.0 : -1.0, 0, 0};
            pen = dx + s->radius;
        }
        else if (dy <= dz)
        {
            n_local = (Vec3){0, (rel.y >= 0.0) ? 1.0 : -1.0, 0};
            pen = dy + s->radius;
        }
        else
        {
            n_local = (Vec3){0, 0, (rel.z >= 0.0) ? 1.0 : -1.0};
            pen = dz + s->radius;
        }
    }
    Vec3 n_box_to_s = dir_local_to_world(axes, n_local);
    memset(m, 0, sizeof(PCoreManifold));
    m->body_a = s_is_a ? idx_s : idx_box;
    m->body_b = s_is_a ? idx_box : idx_s;
    m->plane_idx = -1;
    m->prop = prop;
    m->normal = s_is_a ? v3_scale(n_box_to_s, -1.0) : n_box_to_s;
    build_tangent_basis(m->normal, &m->tangent1, &m->tangent2);
    Vec3 closest_w = local_to_world(box, axes, clamped);
    add_pt(m, v3_add(closest_w, v3_scale(n_box_to_s, pen * 0.5)), pen);
    return true;
}
static bool detect_capsule_sphere(const PCoreBody *cap, int idx_cap, const PCoreBody *sph, int idx_sph, bool cap_is_a, PCorePairProp prop, PCoreManifold *m)
{
    Vec3 pa, pb;
    capsule_world_segment(cap, &pa, &pb);
    Vec3 closest = closest_pt_on_segment(sph->pos, pa, pb);
    Vec3 d = v3_sub(sph->pos, closest);
    double r_sum = cap->radius + sph->radius;
    double dist2 = v3_len_sq(d);
    if (dist2 >= r_sum * r_sum)
        return false;
    double dist = sqrt(dist2);
    Vec3 n_cap_to_sph = (dist > 1e-12) ? v3_scale(d, 1.0 / dist) : (Vec3){0.0, 1.0, 0.0};
    memset(m, 0, sizeof(PCoreManifold));
    m->body_a = cap_is_a ? idx_cap : idx_sph;
    m->body_b = cap_is_a ? idx_sph : idx_cap;
    m->plane_idx = -1;
    m->prop = prop;
    m->normal = cap_is_a ? n_cap_to_sph : v3_scale(n_cap_to_sph, -1.0);
    build_tangent_basis(m->normal, &m->tangent1, &m->tangent2);
    double pen = r_sum - dist;
    Vec3 cp = v3_add(closest, v3_scale(n_cap_to_sph, cap->radius - pen * 0.5));
    add_pt(m, cp, pen);
    return true;
}
static bool detect_capsule_capsule(const PCoreBody *a, int idx_a, const PCoreBody *b, int idx_b, PCorePairProp prop, PCoreManifold *m)
{
    Vec3 p1, q1, p2, q2, c1, c2;
    capsule_world_segment(a, &p1, &q1);
    capsule_world_segment(b, &p2, &q2);
    closest_pts_segments(p1, q1, p2, q2, &c1, &c2);
    Vec3 d = v3_sub(c2, c1);
    double r_sum = a->radius + b->radius;
    double dist2 = v3_len_sq(d);
    if (dist2 >= r_sum * r_sum)
        return false;
    double dist = sqrt(dist2);
    memset(m, 0, sizeof(PCoreManifold));
    m->body_a = idx_a;
    m->body_b = idx_b;
    m->plane_idx = -1;
    m->prop = prop;
    m->normal = (dist > 1e-12) ? v3_scale(d, 1.0 / dist) : (Vec3){0.0, 1.0, 0.0};
    build_tangent_basis(m->normal, &m->tangent1, &m->tangent2);
    double pen = r_sum - dist;
    Vec3 cp = v3_add(c1, v3_scale(m->normal, a->radius - pen * 0.5));
    add_pt(m, cp, pen);
    return true;
}
/* 线段 [pa,pb] 到轴对齐盒 [-h,+h] 的**精确**最近点（盒局部系）。
   精确含义：返回的是全局最近距离最优点，不是采样近似。

   做法：把 dist²(t) 看成 t∈[0,1] 的函数。每根轴上的"越界距离"分量是
   c_i(t) = max(0, |s_i(t)| - h_i)，而 |s_i(t)| 是分段线性的（在 s_i=0 处折一次，
   max(0,·) 又在 s_i=±h_i 处各折一次），所以 dist²(t) 是**分段凸二次**函数：
   在每一段里 c_i(t) 都是一次函数，dist² 是标准二次型，极小点有闭式解。

   实现就是"枚举全部折点 -> 逐段解二次 -> 取全局最小"。折点最多 3 轴 × 3 个 = 9 个，
   段数因此有硬上界（≤ 7 段 + 端点），整个函数是 O(1)、零迭代的常数时间，
   与"按 Voronoi 区域分类"给出的是同一个精确解，但不需要手写 26 个区域分支。

   三种退化都在闭式里自然处理：
   - 线段完全在盒内：dist²≡0，取 t=0（与改造前 best_seg 停在该点的语义一致）；
   - 线段与盒面平行：对应轴的 c_i 是常数，不产生折点；
   - 线段退化成点（d≈0）：只有一个候选 t=0。 */
static double seg_box_closest_t(Vec3 pa, Vec3 d, Vec3 h)
{
    double cand[11];
    int nc = 0;
    cand[nc++] = 0.0;
    cand[nc++] = 1.0;
    const double *p[3] = {&pa.x, &pa.y, &pa.z};
    const double *dd[3] = {&d.x, &d.y, &d.z};
    const double *hh[3] = {&h.x, &h.y, &h.z};
    for (int axis = 0; axis < 3; ++axis)
    {
        double p0 = *p[axis], dv = *dd[axis], hv = *hh[axis];
        if (fabs(dv) <= PCORE_GEOM_EPS)
            continue; /* 该轴恒定，不产生折点 */
        /* s_i(t) = p0 + t*dv 与 -hv / 0 / +hv 的交点（只收 (0,1) 内的） */
        const double targets[3] = {-hv, 0.0, hv};
        for (int k = 0; k < 3; ++k)
        {
            double t = (targets[k] - p0) / dv;
            if (t > 0.0 && t < 1.0 && nc < 11)
                cand[nc++] = t;
        }
    }

    /* 内联求值：距离平方 = Σ max(0,|s_i|-h_i)² */
    /* 折点是按轴顺序追加的，必须先排序；不排序就等于把 [0,1] 切成乱的区间，
       会漏掉真正的最优段（曾经因此把"线段穿过盒子"判成不相交）。 */
    for (int a = 1; a < nc; ++a)
    {
        double key = cand[a];
        int b = a - 1;
        while (b >= 0 && cand[b] > key)
        {
            cand[b + 1] = cand[b];
            b--;
        }
        cand[b + 1] = key;
    }

    double best_t = 0.0;
    double best_d2 = -1.0;
    for (int seg = 0; seg + 1 < nc; ++seg)
    {
        double ta = cand[seg], tb = cand[seg + 1];
        if (tb < ta)
        {
            double tmp = ta;
            ta = tb;
            tb = tmp;
        }
        if (tb - ta <= 0.0)
            continue;
        double mid = 0.5 * (ta + tb);
        /* 在段内定出每根轴的线性形式 c_i(t) = a_i t + b_i（或恒 0） */
        double A = 0.0, B = 0.0, C = 0.0;
        for (int axis = 0; axis < 3; ++axis)
        {
            double p0 = *p[axis], dv = *dd[axis], hv = *hh[axis];
            double sm = p0 + mid * dv;
            if (fabs(sm) <= hv)
                continue; /* 段内该轴在盒内 -> 贡献恒 0 */
            double sigma = (sm > 0.0) ? 1.0 : -1.0;
            double a = sigma * dv;
            double b = sigma * p0 - hv;
            A += a * a;
            B += 2.0 * a * b;
            C += b * b;
        }
        double cand_t[3] = {ta, tb, ta};
        int ntc = 2;
        if (A > PCORE_GEOM_EPS)
        {
            double tstar = -B / (2.0 * A);
            if (tstar > ta && tstar < tb)
                cand_t[ntc++] = tstar;
        }
        for (int k = 0; k < ntc; ++k)
        {
            double t = cand_t[k];
            Vec3 s = v3_add(pa, v3_scale(d, t));
            double dx = fabs(s.x) - h.x, dy = fabs(s.y) - h.y, dz = fabs(s.z) - h.z;
            double d2 = 0.0;
            if (dx > 0.0)
                d2 += dx * dx;
            if (dy > 0.0)
                d2 += dy * dy;
            if (dz > 0.0)
                d2 += dz * dz;
            /* 严格更小才换：完全在盒内时所有候选都是 0，于是保留 t=0 */
            if (best_d2 < 0.0 || d2 < best_d2)
            {
                best_d2 = d2;
                best_t = t;
            }
        }
    }
    return best_t;
}

static bool detect_capsule_box(const PCoreBody *cap, int idx_cap, const PCoreBody *box, int idx_box, bool cap_is_a, PCorePairProp prop, PCoreManifold *m)
{
    Vec3 axes[3];
    pcore_single_quat_axes(box->rot, axes);
    Vec3 pa_w, pb_w;
    capsule_world_segment(cap, &pa_w, &pb_w);
    Vec3 pa = world_to_local(box, axes, pa_w);
    Vec3 pb = world_to_local(box, axes, pb_w);
    Vec3 h = box->half_extents;
    Vec3 seg_d = v3_sub(pb, pa);
    /* 精确闭式：一次算出最近点参数（原来这里是 8 步均匀采样 + 4 轮交替投影，
       采样步长 1/8 会整段跳过"细胶囊斜擦棱角"那种又薄又偏的交集）。 */
    double t_best = seg_box_closest_t(pa, seg_d, h);
    Vec3 best_seg = v3_add(pa, v3_scale(seg_d, t_best));
    Vec3 best_box = (Vec3){clamp_d(best_seg.x, -h.x, h.x), clamp_d(best_seg.y, -h.y, h.y),
                           clamp_d(best_seg.z, -h.z, h.z)};
    Vec3 diff = v3_sub(best_seg, best_box);
    double dist2 = v3_len_sq(diff);
    if (dist2 >= cap->radius * cap->radius)
        return false;
    double dist = sqrt(dist2);
    Vec3 n_local;
    double pen;
    if (dist > 1e-12)
    {
        /* 常规情形：法线沿"盒表面最近点 -> 线段最近点" */
        n_local = v3_scale(diff, 1.0 / dist);
        pen = cap->radius - dist;
    }
    else
    {
        /* 线段已经穿进盒内：退回"最小推出面"。
           此时 dist=0，没有方向可用，只能取三条轴里离面最近的那一面对外推。 */
        double dx = h.x - fabs(best_seg.x), dy = h.y - fabs(best_seg.y), dz = h.z - fabs(best_seg.z);
        if (dx <= dy && dx <= dz)
        {
            n_local = (Vec3){(best_seg.x >= 0.0) ? 1.0 : -1.0, 0, 0};
            pen = dx + cap->radius;
        }
        else if (dy <= dz)
        {
            n_local = (Vec3){0, (best_seg.y >= 0.0) ? 1.0 : -1.0, 0};
            pen = dy + cap->radius;
        }
        else
        {
            n_local = (Vec3){0, 0, (best_seg.z >= 0.0) ? 1.0 : -1.0};
            pen = dz + cap->radius;
        }
    }
    Vec3 n_box_to_cap = dir_local_to_world(axes, n_local);
    memset(m, 0, sizeof(PCoreManifold));
    m->body_a = cap_is_a ? idx_cap : idx_box;
    m->body_b = cap_is_a ? idx_box : idx_cap;
    m->plane_idx = -1;
    m->prop = prop;
    m->normal = cap_is_a ? v3_scale(n_box_to_cap, -1.0) : n_box_to_cap;
    build_tangent_basis(m->normal, &m->tangent1, &m->tangent2);
    Vec3 closest_w = local_to_world(box, axes, best_box);
    add_pt(m, v3_add(closest_w, v3_scale(n_box_to_cap, pen * 0.5)), pen);
    return true;
}
static double project_box(Vec3 h, const Vec3 axes[3], Vec3 axis)
{
    return h.x * fabs(v3_dot(axes[0], axis)) + h.y * fabs(v3_dot(axes[1], axis)) + h.z * fabs(v3_dot(axes[2], axis));
}
static bool detect_box_box(const PCoreBody *a, int idx_a, const PCoreBody *b, int idx_b, PCorePairProp prop, PCoreManifold *m)
{
    Vec3 ax_a[3], ax_b[3];
    pcore_single_quat_axes(a->rot, ax_a);
    pcore_single_quat_axes(b->rot, ax_b);
    Vec3 d = v3_sub(b->pos, a->pos);
    Vec3 test_axes[15];
    int axis_count = 0;
    for (int i = 0; i < 3; ++i)
        test_axes[axis_count++] = ax_a[i];
    for (int i = 0; i < 3; ++i)
        test_axes[axis_count++] = ax_b[i];
    for (int i = 0; i < 3; ++i)
    {
        for (int j = 0; j < 3; ++j)
        {
            Vec3 cr = v3_cross(ax_a[i], ax_b[j]);
            double l = v3_len(cr);
            if (l > 1e-6)
                test_axes[axis_count++] = v3_scale(cr, 1.0 / l);
        }
    }
    double min_pen = 1e18;
    Vec3 best_axis = {0.0, 1.0, 0.0};
    int best_idx = 0;
    for (int i = 0; i < axis_count; ++i)
    {
        Vec3 axis = test_axes[i];
        double ra = project_box(a->half_extents, ax_a, axis);
        double rb = project_box(b->half_extents, ax_b, axis);
        double dist = fabs(v3_dot(d, axis));
        double pen = (ra + rb) - dist;
        if (pen <= 0.0)
            return false;
        double bias = (i < 6) ? PCORE_SAT_FACE_BIAS : 1.0;
        if (pen * bias < min_pen)
        {
            min_pen = pen;
            best_axis = (v3_dot(d, axis) >= 0.0) ? axis : v3_scale(axis, -1.0);
            best_idx = i;
        }
    }
    memset(m, 0, sizeof(PCoreManifold));
    m->body_a = idx_a;
    m->body_b = idx_b;
    m->plane_idx = -1;
    m->prop = prop;
    m->normal = best_axis;
    build_tangent_basis(m->normal, &m->tangent1, &m->tangent2);
    if (best_idx < 6)
    {
        const PCoreBody *inc = (best_idx < 3) ? b : a;
        const PCoreBody *ref = (best_idx < 3) ? a : b;
        const Vec3 *inc_ax = (best_idx < 3) ? ax_b : ax_a;
        const Vec3 *ref_ax = (best_idx < 3) ? ax_a : ax_b;
        Vec3 n_ref_to_inc = (best_idx < 3) ? best_axis : v3_scale(best_axis, -1.0);
        int face_ax = best_idx % 3;
        double ref_h = (face_ax == 0) ? ref->half_extents.x : ((face_ax == 1) ? ref->half_extents.y : ref->half_extents.z);
        Vec3 hi = inc->half_extents;
        /* 面裁剪最多能产出 8 个候选点（入射盒 8 个角），先全收进临时缓冲区，
           超过 4 个再按支撑面积剪枝——直接截前 4 个会让支撑面退化成一条边。 */
        PCoreContactPoint cand[8];
        int cand_n = 0;
        for (int sx = -1; sx <= 1; sx += 2)
        {
            for (int sy = -1; sy <= 1; sy += 2)
            {
                for (int sz = -1; sz <= 1; sz += 2)
                {
                    Vec3 wp = local_to_world(inc, inc_ax, (Vec3){sx * hi.x, sy * hi.y, sz * hi.z});
                    Vec3 rel = world_to_local(ref, ref_ax, wp);
                    double depth = ref_h - v3_dot(v3_sub(wp, ref->pos), n_ref_to_inc);
                    if (depth > -PCORE_BOX_CLIP_DEPTH_SLOP &&
                        fabs(rel.x) <= ref->half_extents.x + PCORE_BOX_CLIP_EXTENT_SLOP &&
                        fabs(rel.y) <= ref->half_extents.y + PCORE_BOX_CLIP_EXTENT_SLOP &&
                        fabs(rel.z) <= ref->half_extents.z + PCORE_BOX_CLIP_EXTENT_SLOP)
                    {
                        PCoreContactPoint *cp = &cand[cand_n++];
                        memset(cp, 0, sizeof(*cp));
                        cp->world_pt = v3_add(wp, v3_scale(n_ref_to_inc, depth * 0.5));
                        cp->penetration = (depth > 0.0) ? depth : 0.001;
                    }
                }
            }
        }
        int keep_n = pcore_pair_prune_points(cand, cand_n);
        m->point_count = keep_n;
        for (int i = 0; i < keep_n; ++i)
            m->points[i] = cand[i];
    }
    if (m->point_count == 0)
    {
        Vec3 supp_a = a->pos;
        Vec3 supp_b = b->pos;
        double ha[3] = {a->half_extents.x, a->half_extents.y, a->half_extents.z};
        double hb[3] = {b->half_extents.x, b->half_extents.y, b->half_extents.z};
        for (int i = 0; i < 3; ++i)
        {
            double sa = (v3_dot(ax_a[i], best_axis) >= 0.0) ? ha[i] : -ha[i];
            double sb = (v3_dot(ax_b[i], best_axis) <= 0.0) ? hb[i] : -hb[i];
            supp_a = v3_add(supp_a, v3_scale(ax_a[i], sa));
            supp_b = v3_add(supp_b, v3_scale(ax_b[i], sb));
        }
        add_pt(m, v3_scale(v3_add(supp_a, supp_b), 0.5), min_pen);
    }
    return true;
}
bool pcore_pair_detect_bodies(const PCoreBody *a, int idx_a, const PCoreBody *b, int idx_b, PCorePairProp prop, PCoreManifold *out_m)
{
    if (!a->active || !b->active)
        return false;
    if (a->mass <= 0.0 && b->mass <= 0.0)
        return false;
    if (a->shape == PCORE_SHAPE_COMPOUND && a->shape_asset)
    {
        memset(out_m, 0, sizeof(PCoreManifold));
        out_m->body_a = idx_a;
        out_m->body_b = idx_b;
        out_m->plane_idx = -1;
        out_m->prop = prop;
        Vec3 sum_n = {0.0, 0.0, 0.0};
        PCoreContactPoint cand[64];
        Vec3 cand_sub_n[64];
        int cand_n = 0;
        for (int c = 0; c < a->shape_asset->child_count; ++c)
        {
            const PCoreCompoundChild *ch = &a->shape_asset->children[c];
            if (!ch->child_asset)
                continue;
            PCoreBody sub_a;
            make_child_world_body(a, ch, ch->child_asset, &sub_a);
            PCoreManifold sub_m;
            if (pcore_pair_detect_bodies(&sub_a, idx_a, b, idx_b, prop, &sub_m))
            {
                for (int p = 0; p < sub_m.point_count && cand_n < 64; ++p)
                {
                    cand[cand_n] = sub_m.points[p];
                    cand_sub_n[cand_n] = sub_m.normal;
                    cand_n++;
                }
            }
        }
        /* 各子形状的点全收齐，再按支撑面积剪枝到 4 个 */
        if (cand_n == 0)
            return false;
        {
            int keep[64];
            int keep_n = pcore_pair_select_points(cand, cand_n, keep);
            out_m->point_count = keep_n;
            sum_n = (Vec3){0.0, 0.0, 0.0};
            for (int i = 0; i < keep_n; ++i)
            {
                out_m->points[i] = cand[keep[i]];
                sum_n.x += cand_sub_n[keep[i]].x * cand[keep[i]].penetration;
                sum_n.y += cand_sub_n[keep[i]].y * cand[keep[i]].penetration;
                sum_n.z += cand_sub_n[keep[i]].z * cand[keep[i]].penetration;
            }
        }
        double nl = v3_len(sum_n);
        out_m->normal = (nl > 1e-12) ? v3_scale(sum_n, 1.0 / nl) : (Vec3){0.0, 1.0, 0.0};
        build_tangent_basis(out_m->normal, &out_m->tangent1, &out_m->tangent2);
        return true;
    }
    if (b->shape == PCORE_SHAPE_COMPOUND && b->shape_asset)
    {
        PCoreManifold rev_m;
        if (!pcore_pair_detect_bodies(b, idx_b, a, idx_a, prop, &rev_m))
            return false;
        *out_m = rev_m;
        out_m->body_a = idx_a;
        out_m->body_b = idx_b;
        out_m->normal = v3_scale(rev_m.normal, -1.0);
        build_tangent_basis(out_m->normal, &out_m->tangent1, &out_m->tangent2);
        return true;
    }
    if (a->shape == PCORE_SHAPE_MESH || b->shape == PCORE_SHAPE_MESH)
    {
        if (a->shape == PCORE_SHAPE_MESH && b->shape == PCORE_SHAPE_MESH)
            return false;
        if (a->shape == PCORE_SHAPE_MESH)
            return pcore_mesh_detect_body(a, idx_a, b, idx_b, true, prop, out_m);
        else
            return pcore_mesh_detect_body(b, idx_b, a, idx_a, false, prop, out_m);
    }
    if (a->shape == PCORE_SHAPE_CONVEX || b->shape == PCORE_SHAPE_CONVEX)
    {
        return pcore_convex_detect_bodies(a, idx_a, b, idx_b, prop, out_m);
    }
    if (a->shape == PCORE_SHAPE_SPHERE && b->shape == PCORE_SHAPE_SPHERE)
        return detect_sphere_sphere(a, idx_a, b, idx_b, prop, out_m);
    if (a->shape == PCORE_SHAPE_SPHERE && b->shape == PCORE_SHAPE_BOX)
        return detect_sphere_box(a, idx_a, b, idx_b, true, prop, out_m);
    if (a->shape == PCORE_SHAPE_BOX && b->shape == PCORE_SHAPE_SPHERE)
        return detect_sphere_box(b, idx_b, a, idx_a, false, prop, out_m);
    if (a->shape == PCORE_SHAPE_CAPSULE && b->shape == PCORE_SHAPE_SPHERE)
        return detect_capsule_sphere(a, idx_a, b, idx_b, true, prop, out_m);
    if (a->shape == PCORE_SHAPE_SPHERE && b->shape == PCORE_SHAPE_CAPSULE)
        return detect_capsule_sphere(b, idx_b, a, idx_a, false, prop, out_m);
    if (a->shape == PCORE_SHAPE_CAPSULE && b->shape == PCORE_SHAPE_CAPSULE)
        return detect_capsule_capsule(a, idx_a, b, idx_b, prop, out_m);
    if (a->shape == PCORE_SHAPE_CAPSULE && b->shape == PCORE_SHAPE_BOX)
        return detect_capsule_box(a, idx_a, b, idx_b, true, prop, out_m);
    if (a->shape == PCORE_SHAPE_BOX && b->shape == PCORE_SHAPE_CAPSULE)
        return detect_capsule_box(b, idx_b, a, idx_a, false, prop, out_m);
    return detect_box_box(a, idx_a, b, idx_b, prop, out_m);
}

/* 只算动量空间下的相对速度投影；分母已经由 contact_cache 预计算好了。 */
static inline double eval_prel(const PCoreBody *a, const PCoreBody *b, const PCoreSolverInertia *si_a,
                               const PCoreSolverInertia *si_b, Vec3 r_a, Vec3 r_b, Vec3 dir)
{
    bool a_dyn = (a && a->mass > 0.0);
    bool b_dyn = (b && b->mass > 0.0);
    Vec3 wa = a_dyn ? pcore_inertia_mul(si_a, a->ang_mom) : (Vec3){0, 0, 0};
    Vec3 wb = b_dyn ? pcore_inertia_mul(si_b, b->ang_mom) : (Vec3){0, 0, 0};
    Vec3 pa = a_dyn ? v3_add(a->mom, v3_scale(v3_cross(wa, r_a), a->mass)) : (Vec3){0, 0, 0};
    Vec3 pb = b_dyn ? v3_add(b->mom, v3_scale(v3_cross(wb, r_b), b->mass)) : (Vec3){0, 0, 0};
    if (a_dyn && b_dyn)
    {
        Vec3 prel = v3_sub(v3_scale(pa, b->mass), v3_scale(pb, a->mass));
        return v3_dot(prel, dir);
    }
    if (a_dyn)
        return v3_dot(pa, dir);
    return -v3_dot(pb, dir);
}

void pcore_pair_warm_start(PCoreBody *bodies, PCoreManifold *m)
{
    PCoreBody *a = &bodies[m->body_a];
    PCoreBody *b = (m->body_b >= 0) ? &bodies[m->body_b] : NULL;
    bool a_dyn = (a && a->mass > 0.0 && !a->sleeping);
    bool b_dyn = (b && b->mass > 0.0 && !b->sleeping);
    if (!a_dyn && !b_dyn)
        return;
    for (int i = 0; i < m->point_count; ++i)
    {
        PCoreContactPoint *cp = &m->points[i];
        if (cp->acc_jn <= 0.0 && cp->acc_jt1 == 0.0 && cp->acc_jt2 == 0.0)
            continue;
        /* 衰减后再施加，并把缩放后的值写回累计量：后续 clamp(acc≥0) 与摩擦上限
           mu*acc_jn 必须和真正施加出去的初值一致，否则第一轮就解出错误增量。 */
        cp->acc_jn *= PCORE_WARM_START_FACTOR;
        cp->acc_jt1 *= PCORE_WARM_START_FACTOR;
        cp->acc_jt2 *= PCORE_WARM_START_FACTOR;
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
/* 两点交叉角向耦合：(r0×n)·I⁻¹(r1×n)。I⁻¹ 是对称张量，所以这个量对 (r0,r1) 对称，
   与对角元共用同一份 pcore_inertia_mul，口径不会漂。 */
static inline double cross_rot_term(const PCoreSolverInertia *si, Vec3 r0, Vec3 r1, Vec3 n)
{
    Vec3 c0 = v3_cross(r0, n);
    Vec3 c1 = v3_cross(r1, n);
    return v3_dot(c0, pcore_inertia_mul(si, c1));
}

/* 接触法向的 2×2 块求解（LCP 4 分支闭式）。
   ---------------------------------------------------------------------------
   符号口径（与 eval_prel 严格一致，别照搬速度空间的公式）：
     prel_n > 0 = 正在靠近；施加正的法向冲量 j≥0 会让 prel_n **减少** K·j。
     累计冲量 j_new ≥ 0 为变量，目标右端
        b_i = (1+eff_e_i)·prel_i + Σ_k K_ik j_old_k
     互补问题： w = K j_new - b ≥ 0,  j_new ≥ 0,  j_newᵀ w = 0。
   验证与 1D 路径一致：单点时 j_new = b/K 等价于 j_old + (1+e)prel/K（现有代码就是这么写的）。

   K 的构造（两种动态性口径，与 build_contact_cache 的分母**逐字对齐**）：
     双动态： K_ii = denom_free_n_i（缓存），K_01 = (m_a+m_b) + m_a m_b·(rotA+rotB)
     单动态： K_ii = denom_free_n_i（缓存），K_01 = 1 + m·rot
   （缓存里 diag 已经是这个尺度，所以交叉项必须乘同样的质量因子。）

   只在自由模式（非冲击传播锁定）、点数 ≥2、两点都不触发恢复系数时启用；
   病态（det 相对太小 / 条件数差）或四分支都不成立时返回 false，调用方退回 1D PGS。 */
static bool solve_normal_block2(const PCoreBody *a, const PCoreBody *b, const PCoreSolverInertia *si_a,
                                const PCoreSolverInertia *si_b, bool a_dyn, bool b_dyn, double base_m,
                                PCoreManifold *m, const PCoreContactCache *cc, double restitution_slop,
                                double *out_j0, double *out_j1)
{
    const PCoreContactCache *c0 = &cc[0];
    const PCoreContactCache *c1 = &cc[1];
    Vec3 ra0 = a_dyn ? c0->r_a : (Vec3){0, 0, 0};
    Vec3 rb0 = b_dyn ? c0->r_b : (Vec3){0, 0, 0};
    Vec3 ra1 = a_dyn ? c1->r_a : (Vec3){0, 0, 0};
    Vec3 rb1 = b_dyn ? c1->r_b : (Vec3){0, 0, 0};

    double prel0 = eval_prel(a, b, si_a, si_b, ra0, rb0, m->normal);
    double prel1 = eval_prel(a, b, si_a, si_b, ra1, rb1, m->normal);

    /* 恢复系数：与 1D 路径完全同一个判据；只要有一点会弹，整块退回 PGS */
    double rel_vn0 = prel0 / base_m;
    double rel_vn1 = prel1 / base_m;
    double inv_pc = 1.0 / (double)m->point_count;
    double e0 = (m->points[0].acc_jn == 0.0 && rel_vn0 > restitution_slop) ? (m->prop.e * inv_pc) : 0.0;
    double e1 = (m->points[1].acc_jn == 0.0 && rel_vn1 > restitution_slop) ? (m->prop.e * inv_pc) : 0.0;
    if (e0 != 0.0 || e1 != 0.0)
        return false;

    double K00 = c0->denom_free_n;
    double K11 = c1->denom_free_n;
    double rot_cross = 0.0;
    if (a_dyn)
        rot_cross += cross_rot_term(si_a, ra0, ra1, m->normal);
    if (b_dyn)
        rot_cross += cross_rot_term(si_b, rb0, rb1, m->normal);
    double K01;
    if (a_dyn && b_dyn)
        K01 = (a->mass + b->mass) + a->mass * b->mass * rot_cross;
    else
        K01 = 1.0 + (a_dyn ? a->mass : b->mass) * rot_cross;

    double det = K00 * K11 - K01 * K01;
    /* 病态保护：行列式相对太小、或者条件数差（K00² 远大于 det）都不要用块解。
       两点几乎重合时 K01→K00，det→0，正好被这条挡住。 */
    if (!(K00 > PCORE_JOINT_INV_MASS_EPS) || !(K11 > PCORE_JOINT_INV_MASS_EPS))
        return false;
    if (det <= PCORE_BLOCK_LCP_DET_REL * K00 * K11)
        return false;
    if (K00 * K00 > PCORE_BLOCK_LCP_COND_MAX * det || K11 * K11 > PCORE_BLOCK_LCP_COND_MAX * det)
        return false;

    double j0_old = m->points[0].acc_jn;
    double j1_old = m->points[1].acc_jn;
    double b0 = (1.0 + e0) * prel0 + K00 * j0_old + K01 * j1_old;
    double b1 = (1.0 + e1) * prel1 + K01 * j0_old + K11 * j1_old;
    if (!isfinite(b0) || !isfinite(b1))
        return false;

    double inv_det = 1.0 / det;
    /* 分支 1：双点接触（K 可逆） */
    double j0 = (K11 * b0 - K01 * b1) * inv_det;
    double j1 = (K00 * b1 - K01 * b0) * inv_det;
    if (j0 >= 0.0 && j1 >= 0.0)
    {
        *out_j0 = j0;
        *out_j1 = j1;
        return true;
    }
    /* 分支 2：点 0 接触、点 1 分离 */
    j0 = b0 / K00;
    if (j0 >= 0.0 && (K01 * j0 - b1) >= 0.0)
    {
        *out_j0 = j0;
        *out_j1 = 0.0;
        return true;
    }
    /* 分支 3：点 1 接触、点 0 分离 */
    j1 = b1 / K11;
    if (j1 >= 0.0 && (K01 * j1 - b0) >= 0.0)
    {
        *out_j0 = 0.0;
        *out_j1 = j1;
        return true;
    }
    /* 分支 4：双点分离（w = -b ≥ 0 即 b ≤ 0 才成立） */
    if (b0 <= 0.0 && b1 <= 0.0)
    {
        *out_j0 = 0.0;
        *out_j1 = 0.0;
        return true;
    }
    return false; /* 浮点边界情况：退回 1D PGS */
}

static double solve_velocity_impl(PCoreBody *bodies, const PCoreSolverInertia *iner, const PCoreContactCache *cc,
                                  PCoreManifold *m, double restitution_slop, bool lock_a, bool lock_b)
{
    PCoreBody *a = &bodies[m->body_a];
    PCoreBody *b = (m->body_b >= 0) ? &bodies[m->body_b] : NULL;
    /* lock_* 用于冲击传播：把下层刚体临时当成静态支撑，只把冲量单向传给上层 */
    bool a_dyn = (a && a->mass > 0.0 && !lock_a);
    bool b_dyn = (b && b->mass > 0.0 && !lock_b);
    if (!a_dyn && !b_dyn)
        return 0.0;
    /* 本调用产生的最大冲量修正，供按岛残差早退统计 */
    double max_d = 0.0;
    /* 世界逆惯量从缓存取（1:1 下标），不再每轮调 pcore_single_quat_axes。
       注意这里的取值条件是"是否为动态体"，**不含 lock**：锁定只决定冲量施加给谁，
       不改变 denom 的双体口径（锁定侧在 denom 里仍然按动态算，这是原有行为，
       8 遍冲击传播就是靠这个口径收敛的）。无限平面 body_b == -1 时 b_dyn 已为 false。 */
    const PCoreSolverInertia *si_a = (a && a->mass > 0.0) ? &iner[m->body_a] : NULL;
    const PCoreSolverInertia *si_b = (b && b->mass > 0.0) ? &iner[m->body_b] : NULL;
    double base_m = (a_dyn && b_dyn) ? (a->mass + b->mass) : (a_dyn ? a->mass : b->mass);
    /* ---- 两点法向走 2×2 块求解（LCP 4 分支闭式）----
       启用条件是**恰好两点**，不是"前两点"，这是按实测收益定的（见提交信息）：
         · 4 点面接触（平躺的盒子/塔）里块求解和 PGS 抢着分配冲量，反而更差：
           零重力微弹残余 9.23e-4 → 1.04e-3（越了标定线）、塔 |x| 0.0013 → 0.0026；
         · 真正的两点接触（盒子用**一条棱**压在平面上、长木板偏载倾倒）里块求解
           才是有意义的：木板倾角 3.578° → 0.884°，板心回到正确高度 0.0255。
       其余条件：非冲击传播锁定、两点都不触发恢复系数、矩阵良态。
       任何一条不满足就 pgs_start 保持 0，整条流形照旧逐点 PGS。 */
    int pgs_start = 0;
    if (!lock_a && !lock_b && m->point_count == 2)
    {
        double j0_new, j1_new;
        if (solve_normal_block2(a, b, si_a, si_b, a_dyn, b_dyn, base_m, m, cc, restitution_slop, &j0_new, &j1_new))
        {
            for (int i = 0; i < 2; ++i)
            {
                PCoreContactPoint *cp = &m->points[i];
                const PCoreContactCache *c = &cc[i];
                Vec3 r_a = a_dyn ? c->r_a : (Vec3){0, 0, 0};
                Vec3 r_b = b_dyn ? c->r_b : (Vec3){0, 0, 0};
                double d_jn = ((i == 0) ? j0_new : j1_new) - cp->acc_jn;
                cp->acc_jn = (i == 0) ? j0_new : j1_new;
                if (fabs(d_jn) > max_d)
                    max_d = fabs(d_jn);
                if (d_jn != 0.0)
                {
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
            }
            pgs_start = 2;
        }
    }
    /* 锁定模式的力臂为 0（和 4d1a1d6 完全一致），所以这里按 lock 选值而不是重算叉乘 */
    for (int i = pgs_start; i < m->point_count; ++i)
    {
        PCoreContactPoint *cp = &m->points[i];
        const PCoreContactCache *c = &cc[i];
        Vec3 r_a = a_dyn ? c->r_a : (Vec3){0, 0, 0};
        Vec3 r_b = b_dyn ? c->r_b : (Vec3){0, 0, 0};
        double prel_n = eval_prel(a, b, si_a, si_b, r_a, r_b, m->normal);
        double denom_n = (lock_a || lock_b) ? c->denom_lock_n : c->denom_free_n;
        double rel_vn = prel_n / base_m;
        double eff_e = (cp->acc_jn == 0.0 && rel_vn > restitution_slop) ? (m->prop.e / (double)m->point_count) : 0.0;
        double d_jn = (1.0 + eff_e) * prel_n / denom_n;
        double old_jn = cp->acc_jn;
        cp->acc_jn = (old_jn + d_jn > 0.0) ? (old_jn + d_jn) : 0.0;
        d_jn = cp->acc_jn - old_jn;
        if (fabs(d_jn) > max_d)
            max_d = fabs(d_jn);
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
        const PCoreContactCache *c = &cc[i];
        Vec3 r_a = a_dyn ? c->r_a : (Vec3){0, 0, 0};
        Vec3 r_b = b_dyn ? c->r_b : (Vec3){0, 0, 0};
        double max_f = m->prop.mu * cp->acc_jn;
        double prel_t1 = eval_prel(a, b, si_a, si_b, r_a, r_b, m->tangent1);
        double prel_t2 = eval_prel(a, b, si_a, si_b, r_a, r_b, m->tangent2);
        double denom_t1 = (lock_a || lock_b) ? c->denom_lock_t1 : c->denom_free_t1;
        double denom_t2 = (lock_a || lock_b) ? c->denom_lock_t2 : c->denom_free_t2;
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
        if (fabs(d_jt1) > max_d)
            max_d = fabs(d_jt1);
        if (fabs(d_jt2) > max_d)
            max_d = fabs(d_jt2);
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
    return max_d;
}
/* Split Impulse（伪速度法）位置求解。
   不再直接改 pos 注入位置能量，而是把穿透深度转成"法向伪速度目标"，
   按和速度求解器一致的雅可比分配到两个刚体的 pseudo_vel 上；
   冲量累计做非负钳位，避免多点互相过纠偏。
   真正的位姿积分在 pcore_pair_apply_pseudo 里统一做一次。

   伪冲量只作用在平动上（曾经试过 PCORE_SPLIT_IMPULSE_ANGULAR：让伪冲量也带动
   pseudo_ang_vel，四角接触会解出非零净角速度，盒子被推歪，5 层塔 300 步内就倒；
   只走平动时同一座塔 1500 步竖向变化只有 0.04）。那条实验分支已经删除。 */
static void solve_position_impl(PCoreBody *bodies, PCoreManifold *m, double dt,
                               bool lock_a, bool lock_b)
{
    PCoreBody *a = &bodies[m->body_a];
    PCoreBody *b = (m->body_b >= 0) ? &bodies[m->body_b] : NULL;
    bool a_dyn = (a && a->mass > 0.0 && !a->sleeping && !lock_a);
    bool b_dyn = (b && b->mass > 0.0 && !b->sleeping && !lock_b);
    if (!a_dyn && !b_dyn)
        return;

    /* 目标法向伪速度：负值表示"应该互相分离"（单位 m/s，下面还要乘 dt） */
    Vec3 n = m->normal;

    /* 单点流形 = 曲率接触（球/胶囊/尖角）。它的残余穿透会被球面几何放大：
       两个半径 r 的球拉开 d 后，中心距 sqrt(d² + 横向²)，只要还 < 2r 接触就不算断，
       所以穿透 pen 直接换来 sqrt(2·(2r)·pen) 的横向"套筒"余量：
       pen = 2.8 mm、r = 0.2 m 时是 4.6 cm，一串球就能当刚性斜杆用（糖葫芦）。
       面接触（多点）没有这个放大，依旧用 2 mm 死区保 20 层塔的防抖标定。 */
    const double pos_slop = (m->point_count == 1) ? PCORE_CONTACT_POS_SLOP_POINT : PCORE_CONTACT_POS_SLOP;
    const double pos_beta = (m->point_count == 1) ? PCORE_POSITION_BETA_POINT : PCORE_POSITION_BETA;

    for (int i = 0; i < m->point_count; ++i)
    {
        PCoreContactPoint *cp = &m->points[i];
        double pen = cp->penetration - pos_slop;
        if (pen <= 0.0)
        {
            cp->acc_push = 0.0;
            continue;
        }
        /* 法线 n 由 A 指向 B，分离意味着 A 沿 -n、B 沿 +n 运动，
           即"B 相对 A 沿 n 的速度"为正。所以目标伪速度取正值：
           本步要消掉 beta*pen 的穿透量，换算成速度就是 beta*pen/dt。 */
        double corr = pos_beta * pen;
        if (corr > PCORE_POSITION_MAX_CORRECTION)
            corr = PCORE_POSITION_MAX_CORRECTION;
        double target = corr / dt;

        /* 当前接触点的相对法向伪速度 */
        double vn = 0.0;
        if (a_dyn)
            vn -= v3_dot(a->pseudo_vel, n);
        if (b_dyn)
            vn += v3_dot(b->pseudo_vel, n);

        /* 有效质量（沿法线，只算平动项） */
        double denom = 0.0;
        if (a_dyn)
            denom += 1.0 / a->mass;
        if (b_dyn)
            denom += 1.0 / b->mass;
        if (denom <= PCORE_GEOM_EPS)
            continue;

        double d_lambda = (target - vn) / denom;
        double old = cp->acc_push;
        double lam = old + d_lambda;
        if (lam < 0.0)
            lam = 0.0;
        cp->acc_push = lam;
        d_lambda = lam - old;
        if (d_lambda == 0.0)
            continue;

        Vec3 imp = v3_scale(n, d_lambda);
        if (a_dyn)
            a->pseudo_vel = v3_sub(a->pseudo_vel, v3_scale(imp, 1.0 / a->mass));
        if (b_dyn)
            b->pseudo_vel = v3_add(b->pseudo_vel, v3_scale(imp, 1.0 / b->mass));
    }
}

/* 把伪速度积分成位姿，然后清零。伪速度的单位是 m/s，所以乘 dt 正好是位移。 */
void pcore_pair_apply_pseudo(PCoreBody *b, double dt)
{
    if (!b)
        return;
    if (b->pseudo_vel.x != 0.0 || b->pseudo_vel.y != 0.0 || b->pseudo_vel.z != 0.0)
        b->pos = v3_add(b->pos, v3_scale(b->pseudo_vel, dt));
    b->pseudo_vel = (Vec3){0.0, 0.0, 0.0};
}

double pcore_pair_solve_velocity(PCoreBody *bodies, const PCoreSolverInertia *iner, const PCoreContactCache *cc,
                                 PCoreManifold *m, double restitution_slop)
{
    return solve_velocity_impl(bodies, iner, cc, m, restitution_slop, false, false);
}

/* 冲击传播用：把某一侧临时视作静态支撑 */
double pcore_pair_solve_velocity_shock(PCoreBody *bodies, const PCoreSolverInertia *iner,
                                       const PCoreContactCache *cc, PCoreManifold *m, double restitution_slop,
                                       bool lock_a, bool lock_b)
{
    return solve_velocity_impl(bodies, iner, cc, m, restitution_slop, lock_a, lock_b);
}

void pcore_pair_solve_position(PCoreBody *bodies, PCoreManifold *m, double dt)
{
    solve_position_impl(bodies, m, dt, false, false);
}

/* 冲击传播用：位置层同样可以单向推开 */
void pcore_pair_solve_position_shock(PCoreBody *bodies, PCoreManifold *m, double dt, bool lock_a, bool lock_b)
{
    solve_position_impl(bodies, m, dt, lock_a, lock_b);
}
