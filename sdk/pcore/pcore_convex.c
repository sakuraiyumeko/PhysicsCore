#include "pcore_convex.h"
#include "pcore_single.h"
#include <math.h>
#include <string.h>
#include "pcore_math.h"
#include "pcore_pair.h"


/* 参与碰撞的两个物体的特征尺度：各自包围盒半尺寸最大分量之和。
   极小几何体（毫米级）如果沿用 1e-5 的绝对容差，EPA 会立刻判定收敛并给出
   粗得离谱的穿透量，所以容差和退化穿透量都按尺度缩放。 */
static double body_char_scale(const PCoreBody *b)
{
    double m = fmax(b->half_extents.x, fmax(b->half_extents.y, b->half_extents.z));
    if (b->shape == PCORE_SHAPE_SPHERE && b->radius > m)
        m = b->radius;
    return m;
}

/* 凸包的最小半尺寸（板厚方向），用**局部** AABB 算：旋转一块薄板时世界 AABB 会变厚，
   但板厚没变。射线步进的采样间距靠它定，所以不能拿最大分量。 */
static double hull_min_half_extent(const PCoreBody *b)
{
    const PCoreShapeAsset *as = b->shape_asset;
    double hx, hy, hz;
    if (as && as->local_aabb.max.x > as->local_aabb.min.x)
    {
        hx = 0.5 * (as->local_aabb.max.x - as->local_aabb.min.x);
        hy = 0.5 * (as->local_aabb.max.y - as->local_aabb.min.y);
        hz = 0.5 * (as->local_aabb.max.z - as->local_aabb.min.z);
    }
    else
    {
        hx = b->half_extents.x;
        hy = b->half_extents.y;
        hz = b->half_extents.z;
    }
    double m = fmin(hx, fmin(hy, hz));
    return (m > PCORE_GEOM_EPS) ? m : body_char_scale(b);
}

static double pair_char_scale(const PCoreBody *a, const PCoreBody *b)
{
    double s = body_char_scale(a) + body_char_scale(b);
    return (s < 1e-6) ? 1e-6 : s;
}

static inline double epa_tolerance_for(double char_scale)
{
    double t = PCORE_EPA_TOLERANCE_REL * char_scale;
    return (t > PCORE_EPA_TOLERANCE_MIN) ? t : PCORE_EPA_TOLERANCE_MIN;
}

static inline double epa_pen_floor_for(double char_scale)
{
    double f = PCORE_EPA_PEN_FLOOR_REL * char_scale;
    return (f < PCORE_EPA_PEN_FLOOR_MAX) ? f : PCORE_EPA_PEN_FLOOR_MAX;
}

static Vec3 convex_support(const PCoreBody *b, const Vec3 axes[3], Vec3 dir)
{
    double dl = v3_len(dir);
    Vec3 nd = (dl > PCORE_GEOM_EPS) ? v3_scale(dir, 1.0 / dl) : (Vec3){1.0, 0.0, 0.0};

    if (b->shape == PCORE_SHAPE_SPHERE)
    {
        return v3_add(b->pos, v3_scale(nd, b->radius));
    }
    else if (b->shape == PCORE_SHAPE_BOX)
    {
        Vec3 ld = dir_world_to_local(axes, nd);
        Vec3 lp = {
            (ld.x >= 0.0) ? b->half_extents.x : -b->half_extents.x,
            (ld.y >= 0.0) ? b->half_extents.y : -b->half_extents.y,
            (ld.z >= 0.0) ? b->half_extents.z : -b->half_extents.z};
        return local_to_world(b, axes, lp);
    }
    else if (b->shape == PCORE_SHAPE_CAPSULE)
    {
        double h = b->half_extents.y;
        double sign_y = (v3_dot(nd, axes[1]) >= 0.0) ? 1.0 : -1.0;
        Vec3 cap_center = v3_add(b->pos, v3_scale(axes[1], sign_y * h));
        return v3_add(cap_center, v3_scale(nd, b->radius));
    }
    else if (b->shape == PCORE_SHAPE_CONVEX && b->shape_asset && b->shape_asset->convex_verts)
    {
        Vec3 ld = dir_world_to_local(axes, nd);
        const Vec3 *verts = b->shape_asset->convex_verts;
        int n = b->shape_asset->convex_vert_count;
        int best_i = 0;
        double best_d = v3_dot(verts[0], ld);
        for (int i = 1; i < n; ++i)
        {
            double d = v3_dot(verts[i], ld);
            if (d > best_d)
            {
                best_d = d;
                best_i = i;
            }
        }
        return local_to_world(b, axes, verts[best_i]);
    }
    return b->pos;
}

typedef struct
{
    Vec3 p;
    Vec3 a;
    Vec3 b;
} SupportPt;

static SupportPt minkowski_support(const PCoreBody *a, const Vec3 ax_a[3],
                                   const PCoreBody *b, const Vec3 ax_b[3], Vec3 dir)
{
    SupportPt sp;
    sp.a = convex_support(a, ax_a, dir);
    sp.b = convex_support(b, ax_b, v3_scale(dir, -1.0));
    sp.p = v3_sub(sp.a, sp.b);
    return sp;
}

static bool handle_simplex_line(SupportPt s[4], int *n, Vec3 *dir)
{
    Vec3 a = s[1].p, b = s[0].p;
    Vec3 ab = v3_sub(b, a);
    Vec3 ao = v3_scale(a, -1.0);
    if (v3_dot(ab, ao) > 0.0)
    {
        *dir = v3_cross(v3_cross(ab, ao), ab);
        if (v3_len_sq(*dir) <= PCORE_GEOM_EPS)
            *dir = (Vec3){0.0, 1.0, 0.0};
    }
    else
    {
        s[0] = s[1];
        *n = 1;
        *dir = ao;
    }
    return false;
}

static bool handle_simplex_tri(SupportPt s[4], int *n, Vec3 *dir)
{
    Vec3 a = s[2].p, b = s[1].p, c = s[0].p;
    Vec3 ab = v3_sub(b, a);
    Vec3 ac = v3_sub(c, a);
    Vec3 ao = v3_scale(a, -1.0);
    Vec3 abc = v3_cross(ab, ac);

    if (v3_dot(v3_cross(abc, ac), ao) > 0.0)
    {
        if (v3_dot(ac, ao) > 0.0)
        {
            s[1] = s[2];
            *n = 2;
            *dir = v3_cross(v3_cross(ac, ao), ac);
        }
        else
        {
            s[0] = s[1];
            s[1] = s[2];
            *n = 2;
            return handle_simplex_line(s, n, dir);
        }
    }
    else
    {
        if (v3_dot(v3_cross(ab, abc), ao) > 0.0)
        {
            s[0] = s[1];
            s[1] = s[2];
            *n = 2;
            return handle_simplex_line(s, n, dir);
        }
        else
        {
            if (v3_dot(abc, ao) > 0.0)
            {
                *dir = abc;
            }
            else
            {
                SupportPt tmp = s[0];
                s[0] = s[1];
                s[1] = tmp;
                *dir = v3_scale(abc, -1.0);
            }
        }
    }
    return false;
}

static bool handle_simplex_tet(SupportPt s[4], int *n, Vec3 *dir)
{
    Vec3 a = s[3].p, b = s[2].p, c = s[1].p, d = s[0].p;
    Vec3 ab = v3_sub(b, a);
    Vec3 ac = v3_sub(c, a);
    Vec3 ad = v3_sub(d, a);
    Vec3 ao = v3_scale(a, -1.0);

    Vec3 abc = v3_cross(ab, ac);
    Vec3 acd = v3_cross(ac, ad);
    Vec3 adb = v3_cross(ad, ab);

    if (v3_dot(abc, ao) > 0.0)
    {
        s[0] = s[1];
        s[1] = s[2];
        s[2] = s[3];
        *n = 3;
        return handle_simplex_tri(s, n, dir);
    }
    if (v3_dot(acd, ao) > 0.0)
    {
        s[2] = s[3];
        *n = 3;
        return handle_simplex_tri(s, n, dir);
    }
    if (v3_dot(adb, ao) > 0.0)
    {
        s[1] = s[0];
        s[0] = s[2];
        s[2] = s[3];
        *n = 3;
        return handle_simplex_tri(s, n, dir);
    }
    return true;
}

static bool gjk_intersect(const PCoreBody *a, const Vec3 ax_a[3],
                          const PCoreBody *b, const Vec3 ax_b[3],
                          SupportPt simplex[4], int *simplex_n)
{
    Vec3 dir = v3_sub(b->pos, a->pos);
    if (v3_len_sq(dir) <= PCORE_GEOM_EPS)
        dir = (Vec3){1.0, 0.0, 0.0};

    simplex[0] = minkowski_support(a, ax_a, b, ax_b, dir);
    *simplex_n = 1;
    dir = v3_scale(simplex[0].p, -1.0);

    for (int iter = 0; iter < PCORE_GJK_MAX_ITERS; ++iter)
    {
        if (v3_len_sq(dir) <= PCORE_GEOM_EPS)
            return true;
        SupportPt next = minkowski_support(a, ax_a, b, ax_b, dir);
        if (v3_dot(next.p, dir) < 0.0)
            return false;

        simplex[(*simplex_n)++] = next;
        bool hit = false;
        if (*simplex_n == 2)
            hit = handle_simplex_line(simplex, simplex_n, &dir);
        else if (*simplex_n == 3)
            hit = handle_simplex_tri(simplex, simplex_n, &dir);
        else if (*simplex_n == 4)
            hit = handle_simplex_tet(simplex, simplex_n, &dir);

        if (hit)
            return true;
    }
    return false;
}

typedef struct
{
    SupportPt v[3];
    Vec3 normal;
    double dist;
} EpaFace;

static void make_epa_face(EpaFace *f, SupportPt a, SupportPt b, SupportPt c)
{
    f->v[0] = a;
    f->v[1] = b;
    f->v[2] = c;
    Vec3 n = v3_cross(v3_sub(b.p, a.p), v3_sub(c.p, a.p));
    double l = v3_len(n);
    if (l > PCORE_GEOM_EPS)
    {
        f->normal = v3_scale(n, 1.0 / l);
        f->dist = v3_dot(f->normal, a.p);
        if (f->dist < 0.0)
        {
            f->normal = v3_scale(f->normal, -1.0);
            f->dist = -f->dist;
            SupportPt tmp = f->v[1];
            f->v[1] = f->v[2];
            f->v[2] = tmp;
        }
    }
    else
    {
        f->normal = (Vec3){0.0, 1.0, 0.0};
        f->dist = 1e9;
    }
}

static bool epa_penetration(const PCoreBody *a, const Vec3 ax_a[3],
                            const PCoreBody *b, const Vec3 ax_b[3],
                            SupportPt simplex[4], int simplex_n,
                            Vec3 *out_normal, double *out_pen, Vec3 *out_contact)
{
    double char_scale = pair_char_scale(a, b);
    double epa_tol = epa_tolerance_for(char_scale);
    /* 两个去重阈值必须跟特征尺度跑：写死的 1e-6 / 1e-8 是**长度平方**的绝对值，
       即"1 mm / 0.1 mm 以内算同一个点"——毫米级凸包会上整个单形判重而直接失败，
       10 m 大物体又嫌紧。 */
    const double dup_tol_sq = (PCORE_EPA_DUP_REL * char_scale) * (PCORE_EPA_DUP_REL * char_scale);
    const double edge_tol_sq = (PCORE_EPA_EDGE_REL * char_scale) * (PCORE_EPA_EDGE_REL * char_scale);
    if (simplex_n < 4)
    {
        Vec3 fallback_dirs[6] = {
            {1, 0, 0}, {-1, 0, 0}, {0, 1, 0}, {0, -1, 0}, {0, 0, 1}, {0, 0, -1}};
        for (int k = 0; k < 6 && simplex_n < 4; ++k)
        {
            SupportPt cand = minkowski_support(a, ax_a, b, ax_b, fallback_dirs[k]);
            bool dup = false;
            for (int m = 0; m < simplex_n; ++m)
            {
                if (v3_len_sq(v3_sub(cand.p, simplex[m].p)) < dup_tol_sq)
                    dup = true;
            }
            if (!dup)
                simplex[simplex_n++] = cand;
        }
        if (simplex_n < 4)
            return false;
    }

    EpaFace faces[PCORE_EPA_MAX_FACES];
    int face_count = 0;
    make_epa_face(&faces[face_count++], simplex[0], simplex[1], simplex[2]);
    make_epa_face(&faces[face_count++], simplex[0], simplex[2], simplex[3]);
    make_epa_face(&faces[face_count++], simplex[0], simplex[3], simplex[1]);
    make_epa_face(&faces[face_count++], simplex[1], simplex[3], simplex[2]);

    for (int iter = 0; iter < PCORE_EPA_MAX_ITERS; ++iter)
    {
        int best_f = 0;
        for (int i = 1; i < face_count; ++i)
        {
            if (faces[i].dist < faces[best_f].dist)
                best_f = i;
        }

        Vec3 search_dir = faces[best_f].normal;
        SupportPt p_new = minkowski_support(a, ax_a, b, ax_b, search_dir);
        double d_new = v3_dot(p_new.p, search_dir);

        if (d_new - faces[best_f].dist <= epa_tol || face_count + 8 >= PCORE_EPA_MAX_FACES)
        {
            EpaFace *bf = &faces[best_f];
            Vec3 proj = v3_scale(bf->normal, bf->dist);
            Vec3 v0 = v3_sub(bf->v[1].p, bf->v[0].p);
            Vec3 v1 = v3_sub(bf->v[2].p, bf->v[0].p);
            Vec3 v2 = v3_sub(proj, bf->v[0].p);
            double d00 = v3_dot(v0, v0), d01 = v3_dot(v0, v1), d11 = v3_dot(v1, v1);
            double d20 = v3_dot(v2, v0), d21 = v3_dot(v2, v1);
            double denom = d00 * d11 - d01 * d01;
            double v = 0.333, w = 0.333, u = 0.334;
            if (fabs(denom) > PCORE_GEOM_EPS)
            {
                v = (d11 * d20 - d01 * d21) / denom;
                w = (d00 * d21 - d01 * d20) / denom;
                u = 1.0 - v - w;
            }
            Vec3 pt_a = v3_add(v3_scale(bf->v[0].a, u), v3_add(v3_scale(bf->v[1].a, v), v3_scale(bf->v[2].a, w)));
            Vec3 pt_b = v3_add(v3_scale(bf->v[0].b, u), v3_add(v3_scale(bf->v[1].b, v), v3_scale(bf->v[2].b, w)));
            *out_normal = bf->normal;
            *out_pen = (bf->dist > 0.0) ? bf->dist : epa_pen_floor_for(char_scale);
            *out_contact = v3_scale(v3_add(pt_a, pt_b), 0.5);
            return true;
        }
        SupportPt loose_edges[PCORE_EPA_MAX_FACES][2];
        int edge_count = 0;
        for (int i = 0; i < face_count;)
        {
            if (v3_dot(faces[i].normal, v3_sub(p_new.p, faces[i].v[0].p)) > 0.0)
            {
                for (int e = 0; e < 3; ++e)
                {
                    SupportPt ea = faces[i].v[e];
                    SupportPt eb = faces[i].v[(e + 1) % 3];
                    bool shared = false;
                    for (int k = 0; k < edge_count; ++k)
                    {
                        if (v3_len_sq(v3_sub(loose_edges[k][0].p, eb.p)) < edge_tol_sq &&
                            v3_len_sq(v3_sub(loose_edges[k][1].p, ea.p)) < edge_tol_sq)
                        {
                            loose_edges[k][0] = loose_edges[edge_count - 1][0];
                            loose_edges[k][1] = loose_edges[edge_count - 1][1];
                            edge_count--;
                            shared = true;
                            break;
                        }
                    }
                    if (!shared && edge_count < PCORE_EPA_MAX_FACES)
                    {
                        loose_edges[edge_count][0] = ea;
                        loose_edges[edge_count][1] = eb;
                        edge_count++;
                    }
                }
                faces[i] = faces[--face_count];
            }
            else
            {
                i++;
            }
        }
        for (int k = 0; k < edge_count && face_count < PCORE_EPA_MAX_FACES; ++k)
        {
            make_epa_face(&faces[face_count++], loose_edges[k][0], loose_edges[k][1], p_new);
        }
    }
    return false;
}
/* 沿单位轴 n（方向 A -> B）量两个凸体的重叠深度：n·(support_a(n) - support_b(-n))。
   叠得越浅值越小，完全分开时为负。 */
static double convex_axis_overlap(const PCoreBody *a, const Vec3 ax_a[3], const PCoreBody *b,
                                 const Vec3 ax_b[3], Vec3 n, Vec3 *out_pa, Vec3 *out_pb)
{
    Vec3 pa = convex_support(a, ax_a, n);
    Vec3 pb = convex_support(b, ax_b, v3_scale(n, -1.0));
    if (out_pa)
        *out_pa = pa;
    if (out_pb)
        *out_pb = pb;
    return v3_dot(n, v3_sub(pa, pb));
}

/* 候选轴去重追加：归一化后与已收集的轴近共线（含反号）就跳过。 */
static void convex_push_axis(Vec3 *dst, int *count, int max, Vec3 n)
{
    double L = v3_len(n);
    if (L <= PCORE_GEOM_EPS || *count >= max)
        return;
    n = v3_scale(n, 1.0 / L);
    for (int i = 0; i < *count; ++i)
    {
        if (fabs(v3_dot(dst[i], n)) > 1.0 - 1e-6)
            return;
    }
    dst[(*count)++] = n;
}

/* EPA 在"顶点/棱正好接触"这类退化几何上会构不出四面体。
   谎报"没有碰撞"比给一个粗略法线危险得多（物体会直接穿过去），所以必须回退。

   【回退策略】不再只用质心连线：扁平/薄片凸包在退化接触时，质心连线几乎与真实接触
   法线垂直（两片薄板面对面叠在一起，质心连线恰好躺在板面内），用它当法线会把物体
   沿错误方向推开——这就是"扁平凸包弹飞"的根因。
   改成在候选轴里取**重叠最浅**的那根（MTV 近似）：
     世界六轴 + 刚体自身三轴 + 质心连线 + 两侧凸包面法线（吃满预算为止）。

   单独导出（而不是留成 static）是为了能直接单测：否则这条路径只能靠"造一个 EPA 必失败
   的退化用例"碰运气，实际永远测不到。 */
void pcore_convex_fallback_contact(const PCoreBody *a, const Vec3 ax_a[3], const PCoreBody *b,
                                   const Vec3 ax_b[3], Vec3 *out_normal, double *out_pen,
                                   Vec3 *out_contact)
{
    double char_scale = pair_char_scale(a, b);
    Vec3 cand[PCORE_EPA_FALLBACK_MAX_AXES];
    int nc = 0;
    const Vec3 world_axes[3] = {{1, 0, 0}, {0, 1, 0}, {0, 0, 1}};
    for (int k = 0; k < 3; ++k)
    {
        convex_push_axis(cand, &nc, PCORE_EPA_FALLBACK_MAX_AXES, world_axes[k]);
        convex_push_axis(cand, &nc, PCORE_EPA_FALLBACK_MAX_AXES, v3_scale(world_axes[k], -1.0));
    }
    convex_push_axis(cand, &nc, PCORE_EPA_FALLBACK_MAX_AXES, v3_sub(b->pos, a->pos));
    for (int k = 0; k < 3; ++k)
    {
        convex_push_axis(cand, &nc, PCORE_EPA_FALLBACK_MAX_AXES, ax_a[k]);
        convex_push_axis(cand, &nc, PCORE_EPA_FALLBACK_MAX_AXES, ax_b[k]);
    }
    /* 凸包的面法线：局部系 -> 世界系 */
    for (int t = 0; t < 2; ++t)
    {
        const PCoreBody *body = (t == 0) ? a : b;
        const Vec3 *ax = (t == 0) ? ax_a : ax_b;
        const PCoreShapeAsset *as = body->shape_asset;
        if (!as || !as->convex_planes)
            continue;
        for (int i = 0; i < as->convex_plane_count && nc < PCORE_EPA_FALLBACK_MAX_AXES; ++i)
            convex_push_axis(cand, &nc, PCORE_EPA_FALLBACK_MAX_AXES,
                             dir_local_to_world(ax, as->convex_planes[i].normal));
    }

    int best = -1;
    double best_ov = 1e300;
    Vec3 best_pa = {0, 0, 0}, best_pb = {0, 0, 0};
    for (int i = 0; i < nc; ++i)
    {
        Vec3 pa, pb;
        double ov = convex_axis_overlap(a, ax_a, b, ax_b, cand[i], &pa, &pb);
        if (ov < best_ov)
        {
            best_ov = ov;
            best = i;
            best_pa = pa;
            best_pb = pb;
        }
    }
    if (best >= 0 && best_ov > 0.0)
    {
        *out_normal = cand[best];
        *out_contact = v3_scale(v3_add(best_pa, best_pb), 0.5);
        /* 重叠比特征尺度还深时说明这堆候选轴估计已经不可信，夹到尺度上限 */
        *out_pen = (best_ov < char_scale) ? best_ov : char_scale;
        return;
    }
    Vec3 sep = v3_sub(b->pos, a->pos);
    double sl = v3_len(sep);
    *out_normal = (sl > PCORE_GEOM_EPS) ? v3_scale(sep, 1.0 / sl) : (Vec3){0.0, 1.0, 0.0};
    Vec3 pa = convex_support(a, ax_a, *out_normal);
    Vec3 pb = convex_support(b, ax_b, v3_scale(*out_normal, -1.0));
    *out_contact = v3_scale(v3_add(pa, pb), 0.5);
    *out_pen = epa_pen_floor_for(char_scale);
}

bool pcore_convex_detect_bodies(const PCoreBody *a, int idx_a,
                                const PCoreBody *b, int idx_b,
                                PCorePairProp prop, PCoreManifold *out_m)
{
    Vec3 ax_a[3], ax_b[3];
    pcore_single_quat_axes(a->rot, ax_a);
    pcore_single_quat_axes(b->rot, ax_b);
    SupportPt simplex[4];
    int simplex_n = 0;
    if (!gjk_intersect(a, ax_a, b, ax_b, simplex, &simplex_n))
        return false;
    Vec3 normal, contact_pt;
    double pen = 0.0;
    if (!epa_penetration(a, ax_a, b, ax_b, simplex, simplex_n, &normal, &pen, &contact_pt))
    {
        pcore_convex_fallback_contact(a, ax_a, b, ax_b, &normal, &pen, &contact_pt);
    }
    memset(out_m, 0, sizeof(PCoreManifold));
    out_m->body_a = idx_a;
    out_m->body_b = idx_b;
    out_m->plane_idx = -1;
    out_m->prop = prop;
    out_m->normal = normal;
    build_tangent_basis(out_m->normal, &out_m->tangent1, &out_m->tangent2);
    out_m->point_count = 1;
    out_m->points[0].world_pt = contact_pt;
    out_m->points[0].penetration = pen;
    return true;
}
bool pcore_convex_detect_plane(const PCoreBody *b, int body_idx,
                               const PCorePlane *pl, int plane_idx,
                               PCorePairProp prop, PCoreManifold *out_m)
{
    const PCoreShapeAsset *asset = b->shape_asset;
    if (!asset || !asset->convex_verts || asset->convex_vert_count <= 0)
        return false;
    Vec3 axes[3];
    pcore_single_quat_axes(b->rot, axes);
    memset(out_m, 0, sizeof(PCoreManifold));
    out_m->body_a = body_idx;
    out_m->body_b = -1;
    out_m->plane_idx = plane_idx;
    out_m->prop = prop;
    // 流形法线约定：从 body_a 指向 body_b（平面在 -1，所以朝下）
    out_m->normal = v3_scale(pl->normal, -1.0);
    build_tangent_basis(out_m->normal, &out_m->tangent1, &out_m->tangent2);
    /* 所有落在平面下方的顶点都是候选（半空间是凸的，落在下面的面一定是个多边形）。
       先全收进缓冲区，再按支撑面积剪枝到 4 个，避免"顶点表顺序"决定支撑面。 */
    PCoreContactPoint cand[PCORE_CONVEX_FACET_MAX_VERTS];
    int cand_n = 0;
    for (int i = 0; i < asset->convex_vert_count; ++i)
    {
        Vec3 wp = local_to_world(b, axes, asset->convex_verts[i]);
        double dist = v3_dot(v3_sub(wp, pl->point), pl->normal);
        if (dist < 0.0 && cand_n < PCORE_CONVEX_FACET_MAX_VERTS)
        {
            PCoreContactPoint *cp = &cand[cand_n++];
            memset(cp, 0, sizeof(*cp));
            cp->world_pt = v3_sub(wp, v3_scale(pl->normal, dist * 0.5));
            cp->penetration = -dist;
        }
    }
    int keep_n = pcore_pair_prune_points(cand, cand_n);
    out_m->point_count = keep_n;
    for (int i = 0; i < keep_n; ++i)
        out_m->points[i] = cand[i];
    return out_m->point_count > 0;
}
static bool point_inside_convex(const PCoreBody *hull, const Vec3 axes[3], Vec3 p)
{
    /* 把查询点退化成一个半径 0 的球体，与凸包做 GJK 相交测试 */
    PCoreBody pt = *hull;
    pt.shape = PCORE_SHAPE_SPHERE;
    pt.radius = 0.0;
    pt.pos = p;
    SupportPt simplex[4];
    int simplex_n = 0;
    return gjk_intersect(&pt, axes, hull, axes, simplex, &simplex_n);
}

/* 射线与 body AABB 求交，得到参数区间 [t0, t1]（单位：dir 的长度） */
static bool convex_ray_slab(const PCoreAABB *box, Vec3 orig, Vec3 dir, double max_dist,
                            double *out_t0, double *out_t1)
{
    double t0 = 0.0;
    double t1 = max_dist;
    double o[3] = {orig.x, orig.y, orig.z};
    double d[3] = {dir.x, dir.y, dir.z};
    double bmin[3] = {box->min.x, box->min.y, box->min.z};
    double bmax[3] = {box->max.x, box->max.y, box->max.z};
    for (int i = 0; i < 3; ++i)
    {
        if (fabs(d[i]) < PCORE_GEOM_EPS)
        {
            if (o[i] < bmin[i] || o[i] > bmax[i])
                return false;
        }
        else
        {
            double inv_d = 1.0 / d[i];
            double ta = (bmin[i] - o[i]) * inv_d;
            double tb = (bmax[i] - o[i]) * inv_d;
            if (ta > tb)
            {
                double tmp = ta;
                ta = tb;
                tb = tmp;
            }
            if (ta > t0)
                t0 = ta;
            if (tb < t1)
                t1 = tb;
            if (t0 > t1)
                return false;
        }
    }
    *out_t0 = t0;
    *out_t1 = t1;
    return true;
}

/* 在 [t0, t1] 里采样 + 二分，求出凸包表面的入射参数（采样是为了绕过 AABB 里空出来的部分）。
   t 与 dir 同尺度：调用方传进来的 dir 必须是**单位向量**，所以 t 就是世界距离。 */
static bool convex_ray_march(const PCoreBody *b, const Vec3 axes[3], Vec3 orig, Vec3 dir,
                             double t0, double t1, double *out_t)
{
    double lo = t0;
    double hi = t1;
    bool found = false;

    if (point_inside_convex(b, axes, v3_add(orig, v3_scale(dir, t0))))
    {
        *out_t = t0;
        return true;
    }

    /* 采样步数自适应：薄片凸包的 AABB 弦长可达板厚的上千倍，
       固定步数会让间距远大于壳层厚度，整段跳过去直接判"没打中"。
       间距尺度用局部最小半尺寸（板厚），而不是最大尺寸。 */
    int march_steps = PCORE_HULL_RAY_MARCH_STEPS;
    double chord = t1 - t0;
    double feat = hull_min_half_extent(b);
    if (chord > 0.0 && feat > PCORE_GEOM_EPS)
    {
        double spacing = PCORE_HULL_RAY_MARCH_FEATURE_FRAC * feat;
        double need = ceil(chord / spacing);
        if (need > (double)march_steps)
        {
            double capped = fmin(need, (double)PCORE_HULL_RAY_MARCH_STEPS_MAX);
            march_steps = (int)capped;
        }
    }

    double prev = t0;
    for (int i = 1; i <= march_steps; ++i)
    {
        double t = t0 + (t1 - t0) * ((double)i / (double)march_steps);
        if (point_inside_convex(b, axes, v3_add(orig, v3_scale(dir, t))))
        {
            lo = prev;
            hi = t;
            found = true;
            break;
        }
        prev = t;
    }
    if (!found)
        return false;

    /* 二分：迭代上限 + 长度容差提前退出。
       写死 20 次时精度天花板 = 弦长/2^20，2 m 弦长只到 2 µm，
       和解析分支（Cyrus-Beck）对不齐。 */
    for (int i = 0; i < PCORE_HULL_RAY_BISECT_STEPS_MAX; ++i)
    {
        if (i >= PCORE_HULL_RAY_BISECT_STEPS && (hi - lo) <= PCORE_HULL_RAY_BISECT_TOL)
            break;
        double mid = 0.5 * (lo + hi);
        if (point_inside_convex(b, axes, v3_add(orig, v3_scale(dir, mid))))
            hi = mid;
        else
            lo = mid;
    }
    *out_t = hi;
    return true;
}

/* Cyrus-Beck：把射线变换到刚体局部空间，对所有半空间平面做裁剪。
   n·x <= offset（n 朝外），进入面用 denom < 0 判定。 */
static bool convex_ray_cyrus_beck(const PCoreBody *b, const Vec3 axes[3], Vec3 orig, Vec3 nd,
                                 double t_limit, double *out_t, Vec3 *out_n)
{
    const PCoreShapeAsset *asset = b->shape_asset;
    Vec3 o = world_to_local(b, axes, orig);
    Vec3 d = dir_world_to_local(axes, nd);

    double t_enter = 0.0;
    double t_exit = t_limit;
    int enter_plane = -1;

    for (int i = 0; i < asset->convex_plane_count; ++i)
    {
        const PCoreConvexPlane *pl = &asset->convex_planes[i];
        double denom = v3_dot(pl->normal, d);
        double num = pl->offset - v3_dot(pl->normal, o);
        if (fabs(denom) < PCORE_GEOM_EPS)
        {
            /* 射线平行于这个面：只要起点在面外侧就永远进不去 */
            if (num < 0.0)
                return false;
            continue;
        }
        double t = num / denom;
        if (denom < 0.0)
        {
            if (t > t_enter)
            {
                t_enter = t;
                enter_plane = i;
            }
        }
        else if (t < t_exit)
        {
            t_exit = t;
        }
        if (t_enter > t_exit)
            return false;
    }
    if (t_enter > t_limit || t_enter > t_exit)
        return false;

    Vec3 nrm;
    if (enter_plane >= 0)
    {
        nrm = dir_local_to_world(axes, asset->convex_planes[enter_plane].normal);
        double L = v3_len(nrm);
        nrm = (L > PCORE_GEOM_EPS) ? v3_scale(nrm, 1.0 / L) : v3_scale(nd, -1.0);
    }
    else
    {
        /* 起点已经在凸包内部（没有任何进入面被更新）：退回质心向外方向 */
        Vec3 outward = v3_sub(orig, b->pos);
        double L = v3_len(outward);
        nrm = (L > PCORE_GEOM_EPS) ? v3_scale(outward, 1.0 / L) : v3_scale(nd, -1.0);
    }
    *out_t = t_enter;
    *out_n = nrm;
    return true;
}

bool pcore_convex_raycast(const PCoreBody *b, Vec3 orig, Vec3 dir, double max_dist,
                          double *out_t, Vec3 *out_n)
{
    if (!b->shape_asset || !b->shape_asset->convex_verts || b->shape_asset->convex_vert_count <= 0)
        return false;
    double dir_len = v3_len(dir);
    if (dir_len <= PCORE_GEOM_EPS)
        return false;
    Vec3 nd = v3_scale(dir, 1.0 / dir_len);
    double t_limit = max_dist; /* nd 是单位向量，所以参数即世界距离 */

    double t0 = 0.0;
    double t1 = 0.0;
    if (!convex_ray_slab(&b->aabb, orig, nd, t_limit, &t0, &t1))
        return false;

    Vec3 axes[3];
    pcore_single_quat_axes(b->rot, axes);

    /* 有平面表就走解析裁剪（快且精确），否则回退到采样 + 二分的 GJK 步进 */
    if (b->shape_asset->convex_planes && b->shape_asset->convex_plane_count > 0)
    {
        double t_cb = 0.0;
        Vec3 n_cb;
        if (!convex_ray_cyrus_beck(b, axes, orig, nd, t_limit, &t_cb, &n_cb))
            return false;
        /* 【语义】convex_ray_cyrus_beck 吃的是已归一化的 nd，所以它给出的 t_cb 已经是
           世界距离。原来这里多除了一次 dir_len，非单位 dir 会让返回距离缩小 dir_len 倍
           （SDK 层总是先归一化再进来，所以旧 bug 一直隐身在测试里）。
           本函数的契约：dir 允许非单位长度，max_dist 与 out_t 一律是世界空间距离。 */
        *out_t = t_cb;
        *out_n = n_cb;
        return true;
    }

    double t_hit = 0.0;
    if (!convex_ray_march(b, axes, orig, nd, t0, t1, &t_hit))
        return false;

    /* 法线用横向差分求：把射线原点沿两个切向平移 eps，看入射参数怎么变 */
    Vec3 t1v, t2v;
    build_tangent_basis(nd, &t1v, &t2v);
    double diag = v3_len(v3_sub(b->aabb.max, b->aabb.min));
    double eps = (diag > PCORE_GEOM_EPS) ? (1e-3 * diag) : 1e-3;

    double slope[2] = {0.0, 0.0};
    Vec3 tangents[2] = {t1v, t2v};
    bool ok = true;
    for (int k = 0; k < 2 && ok; ++k)
    {
        double tp = 0.0;
        double tm = 0.0;
        Vec3 o_p = v3_add(orig, v3_scale(tangents[k], eps));
        Vec3 o_m = v3_sub(orig, v3_scale(tangents[k], eps));
        double a0 = 0.0, a1 = 0.0, b0 = 0.0, b1 = 0.0;
        if (convex_ray_slab(&b->aabb, o_p, nd, t_limit, &a0, &a1) &&
            convex_ray_slab(&b->aabb, o_m, nd, t_limit, &b0, &b1) &&
            convex_ray_march(b, axes, o_p, nd, a0, a1, &tp) &&
            convex_ray_march(b, axes, o_m, nd, b0, b1, &tm))
        {
            slope[k] = (tp - tm) / (2.0 * eps);
        }
        else
        {
            ok = false;
        }
    }

    Vec3 hit_pt = v3_add(orig, v3_scale(nd, t_hit));
    Vec3 normal;
    if (ok)
    {
        /* n ∝ dir - (dt/ds1)*t1 - (dt/ds2)*t2 */
        normal = v3_sub(nd, v3_add(v3_scale(t1v, slope[0]), v3_scale(t2v, slope[1])));
        /* 差分只给出法线所在的直线，再按“法线必须迎着射线”定向 */
        if (v3_dot(normal, nd) > 0.0)
            normal = v3_scale(normal, -1.0);
        double nl = v3_len(normal);
        if (nl > PCORE_GEOM_EPS)
        {
            normal = v3_scale(normal, 1.0 / nl);
        }
        else
        {
            ok = false;
        }
    }
    if (!ok)
    {
        Vec3 outward = v3_sub(hit_pt, b->pos);
        double ol = v3_len(outward);
        normal = (ol > PCORE_GEOM_EPS) ? v3_scale(outward, 1.0 / ol) : v3_scale(nd, -1.0);
    }

    *out_t = t_hit; /* 世界距离 */
    *out_n = normal;
    return true;
}

bool pcore_convex_overlap_sphere(const PCoreBody *hull, Vec3 center, double radius)
{
    if (!hull || !hull->shape_asset || !hull->shape_asset->convex_verts || hull->shape_asset->convex_vert_count <= 0)
        return false;
    if (radius < 0.0)
        return false;
    /* 球本身也是合法的凸体（support = center + r*dir），所以直接拿 GJK 判相交 */
    PCoreBody sph = *hull;
    sph.shape = PCORE_SHAPE_SPHERE;
    sph.radius = radius;
    sph.pos = center;
    sph.half_extents = (Vec3){0.0, 0.0, 0.0};
    PCoreManifold m;
    PCorePairProp prop = {0.0, 0.0};
    return pcore_convex_detect_bodies(&sph, -1, hull, -1, prop, &m);
}
