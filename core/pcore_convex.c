#include "pcore_convex.h"
#include <math.h>
#include <string.h>
#include "pcore_math.h"


/* Characteristic scale of the two colliding bodies: the sum of each one's largest bounding-box
   half-extent. For tiny geometry (millimetre scale), keeping the absolute 1e-5 tolerance makes EPA
   declare convergence immediately and return a grossly coarse penetration, so both the tolerance
   and the degenerate-penetration floor scale with size. */
static double body_char_scale(const PCoreBody *b)
{
    double m = fmax(b->half_extents.x, fmax(b->half_extents.y, b->half_extents.z));
    if (b->shape == PCORE_SHAPE_SPHERE && b->radius > m)
        m = b->radius;
    return m;
}

/* Minimum half-extent of the hull (the plate-thickness direction), computed from the **local** AABB:
   rotating a thin plate thickens the world AABB but the plate thickness does not change. The
   ray-march sample spacing comes from this, so the largest component must not be used. */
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
    return (s < PCORE_CHAR_SCALE_MIN) ? PCORE_CHAR_SCALE_MIN : s;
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
    /* Both dedup thresholds must follow the characteristic scale: hard-coded 1e-6 / 1e-8 are
       absolute values of **squared length**, i.e. "within 1 mm / 0.1 mm counts as the same point" --
       a millimetre-scale hull would dedup the whole simplex and fail outright, while a 10 m body
       finds them too tight. */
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
/* Measure the overlap depth of two convex bodies along unit axis n (direction A -> B):
   n*(support_a(n) - support_b(-n)). Shallower overlap = smaller value; negative when fully apart. */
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

/* Append a candidate axis with dedup: skip when, once normalized, it is nearly collinear
   (either sign) with an axis already collected. */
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

/* EPA cannot build a tetrahedron on degenerate geometry such as "vertex/edge exactly touching".
   Falsely reporting "no collision" is far more dangerous than handing out a rough normal (the body
   goes straight through), so a fallback is mandatory.

   [FALLBACK STRATEGY] No longer centroid-line only: for flat/thin hulls in degenerate contact the
   centroid line is almost perpendicular to the true contact normal (two thin plates face to face
   put the centroid line right inside the plate plane), so using it as the normal pushes bodies
   apart in the wrong direction -- that is the root cause of "flat hulls get launched".
   Instead take the **shallowest overlap** axis among the candidates (MTV approximation):
     world six axes + each body's own three axes + centroid line + both hulls' face normals
     (until the budget is exhausted).

   Exported separately (instead of staying static) so it can be unit-tested directly: otherwise the
   only way to reach this path is to get lucky building "a degenerate case where EPA must fail",
   which in practice is never covered. */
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
    /* Face normals of the hulls: local frame -> world frame */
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
        /* Overlap deeper than the characteristic scale means the candidate-axis estimate is no
           longer trustworthy: clamp to the scale upper bound */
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


/* ============================ T3.1: GJK closest point ============================
   Round shapes (sphere / capsule) are contracted to their core skeleton first -- a point and a
   segment -- so the GJK loop only ever works on polytopes. That removes the sliding-support
   problem that makes curved shapes converge slowly, and it makes the answer exact in a few
   iterations. The radii are added back along the separating direction at the end. */

static double convex_core_radius(const PCoreBody *b)
{
    if (b->shape == PCORE_SHAPE_SPHERE || b->shape == PCORE_SHAPE_CAPSULE)
        return b->radius;
    return 0.0;
}

static Vec3 convex_core_support(const PCoreBody *b, const Vec3 axes[3], Vec3 dir)
{
    if (b->shape == PCORE_SHAPE_SPHERE)
        return b->pos; /* the core of a sphere is its centre */
    if (b->shape == PCORE_SHAPE_CAPSULE)
    {
        double h = b->half_extents.y;
        double sg = (v3_dot(dir, axes[1]) >= 0.0) ? 1.0 : -1.0;
        return v3_add(b->pos, v3_scale(axes[1], sg * h)); /* core is the segment, no radius */
    }
    return convex_support(b, axes, dir);
}

typedef struct
{
    Vec3 p; /* Minkowski difference point */
    Vec3 a; /* witness on A */
    Vec3 b; /* witness on B */
} DistVert;

/* Closest point on a triangle to the origin, plus its barycentric weights (Ericson, RTCD 5.1.5). */
static void closest_triangle(Vec3 a, Vec3 b, Vec3 c, Vec3 *out, double w[3])
{
    Vec3 ab = v3_sub(b, a);
    Vec3 ac = v3_sub(c, a);
    Vec3 ap = v3_scale(a, -1.0);
    double d1 = v3_dot(ab, ap);
    double d2 = v3_dot(ac, ap);
    if (d1 <= 0.0 && d2 <= 0.0)
    {
        *out = a;
        w[0] = 1.0;
        w[1] = 0.0;
        w[2] = 0.0;
        return;
    }
    Vec3 bp = v3_scale(b, -1.0);
    double d3 = v3_dot(ab, bp);
    double d4 = v3_dot(ac, bp);
    if (d3 >= 0.0 && d4 <= d3)
    {
        *out = b;
        w[0] = 0.0;
        w[1] = 1.0;
        w[2] = 0.0;
        return;
    }
    double vc = d1 * d4 - d3 * d2;
    if (vc <= 0.0 && d1 >= 0.0 && d3 <= 0.0)
    {
        double v = (d1 - d3 > 0.0) ? (d1 / (d1 - d3)) : 0.0;
        *out = v3_add(a, v3_scale(ab, v));
        w[0] = 1.0 - v;
        w[1] = v;
        w[2] = 0.0;
        return;
    }
    Vec3 cp = v3_scale(c, -1.0);
    double d5 = v3_dot(ab, cp);
    double d6 = v3_dot(ac, cp);
    if (d6 >= 0.0 && d5 <= d6)
    {
        *out = c;
        w[0] = 0.0;
        w[1] = 0.0;
        w[2] = 1.0;
        return;
    }
    double vb = d5 * d2 - d1 * d6;
    if (vb <= 0.0 && d2 >= 0.0 && d6 <= 0.0)
    {
        double v = (d2 - d6 > 0.0) ? (d2 / (d2 - d6)) : 0.0;
        *out = v3_add(a, v3_scale(ac, v));
        w[0] = 1.0 - v;
        w[1] = 0.0;
        w[2] = v;
        return;
    }
    double va = d3 * d6 - d5 * d4;
    if (va <= 0.0 && (d4 - d3) >= 0.0 && (d5 - d6) >= 0.0)
    {
        double den = (d4 - d3) + (d5 - d6);
        double v = (den > 0.0) ? ((d4 - d3) / den) : 0.0;
        *out = v3_add(b, v3_scale(v3_sub(c, b), v));
        w[0] = 0.0;
        w[1] = 1.0 - v;
        w[2] = v;
        return;
    }
    double den = va + vb + vc;
    if (den <= 0.0)
    {
        *out = a;
        w[0] = 1.0;
        w[1] = 0.0;
        w[2] = 0.0;
        return;
    }
    double v = vb / den;
    double ww = vc / den;
    *out = v3_add(a, v3_add(v3_scale(ab, v), v3_scale(ac, ww)));
    w[0] = 1.0 - v - ww;
    w[1] = v;
    w[2] = ww;
}

/* Closest point on the convex hull of n (<=4) Minkowski points, and the barycentric weights.
   Returns the number of vertices kept in the supporting subset (they are written back to v/mask). */
static int closest_on_simplex(const DistVert *v, int n, Vec3 *out_p, double w[4], int keep[4])
{
    double best = 1e300;
    Vec3 bp = {0, 0, 0};
    double bw[4] = {0, 0, 0, 0};
    int bkeep[4] = {-1, -1, -1, -1};
    int bn = 0;

    for (int i = 0; i < n; ++i) /* points */
    {
        double d = v3_len_sq(v[i].p);
        if (d < best)
        {
            best = d;
            bp = v[i].p;
            bw[0] = 1.0;
            bkeep[0] = i;
            bn = 1;
        }
    }
    for (int i = 0; i < n; ++i) /* edges */
        for (int j = i + 1; j < n; ++j)
        {
            Vec3 ab = v3_sub(v[j].p, v[i].p);
            double l2 = v3_len_sq(ab);
            double t = (l2 > PCORE_GEOM_EPS) ? (-v3_dot(v[i].p, ab) / l2) : 0.0;
            if (t < 0.0)
                t = 0.0;
            if (t > 1.0)
                t = 1.0;
            Vec3 p = v3_add(v[i].p, v3_scale(ab, t));
            double d = v3_len_sq(p);
            if (d < best - 1e-18)
            {
                best = d;
                bp = p;
                bw[0] = 1.0 - t;
                bw[1] = t;
                bw[2] = 0.0;
                bw[3] = 0.0;
                bkeep[0] = i;
                bkeep[1] = j;
                bn = 2;
            }
        }
    if (n >= 3)
        for (int i = 0; i < n; ++i)
            for (int j = i + 1; j < n; ++j)
                for (int k = j + 1; k < n; ++k)
                {
                    Vec3 p;
                    double tw[3];
                    closest_triangle(v[i].p, v[j].p, v[k].p, &p, tw);
                    double d = v3_len_sq(p);
                    if (d < best - 1e-18)
                    {
                        best = d;
                        bp = p;
                        bw[0] = tw[0];
                        bw[1] = tw[1];
                        bw[2] = tw[2];
                        bw[3] = 0.0;
                        bkeep[0] = i;
                        bkeep[1] = j;
                        bkeep[2] = k;
                        bkeep[3] = -1;
                        bn = 3;
                    }
                }
    if (n == 4) /* inside the tetrahedron -> the cores already overlap */
    {
        /* origin inside iff the four face triangles all face it; a cheap test is that the closest
           point cannot beat 0, so run the tetra test only when every face keeps the origin inside */
        double d0 = v3_dot(v[0].p, v3_cross(v3_sub(v[1].p, v[0].p), v3_sub(v[2].p, v[0].p)));
        double d1 = v3_dot(v[0].p, v3_cross(v3_sub(v[2].p, v[0].p), v3_sub(v[3].p, v[0].p)));
        double d2 = v3_dot(v[0].p, v3_cross(v3_sub(v[3].p, v[0].p), v3_sub(v[1].p, v[0].p)));
        double d3 = v3_dot(v[1].p, v3_cross(v3_sub(v[3].p, v[1].p), v3_sub(v[2].p, v[1].p)));
        int inside = (d0 > 0.0) == (d1 > 0.0) && (d1 > 0.0) == (d2 > 0.0) && (d2 > 0.0) == (d3 > 0.0);
        if (inside && best > 1e-24)
        {
            best = 0.0;
            bp = (Vec3){0, 0, 0};
            bw[0] = 0.25;
            bw[1] = 0.25;
            bw[2] = 0.25;
            bw[3] = 0.25;
            bkeep[0] = 0;
            bkeep[1] = 1;
            bkeep[2] = 2;
            bkeep[3] = 3;
            bn = 4;
        }
    }
    *out_p = bp;
    for (int i = 0; i < 4; ++i)
    {
        w[i] = bw[i];
        keep[i] = bkeep[i];
    }
    return bn;
}

/* GJK separation of the two *core* skeletons. Returns the core distance (0 when they overlap). */
static double gjk_core_distance(const PCoreBody *a, const Vec3 ax_a[3], const PCoreBody *b, const Vec3 ax_b[3],
                                Vec3 *out_ca, Vec3 *out_cb, Vec3 *out_n, bool *out_overlap)
{
    DistVert v[4];
    Vec3 d0 = v3_sub(b->pos, a->pos);
    if (v3_len_sq(d0) <= PCORE_GEOM_EPS)
        d0 = (Vec3){1.0, 0.0, 0.0};
    v[0].a = convex_core_support(a, ax_a, d0);
    v[0].b = convex_core_support(b, ax_b, v3_scale(d0, -1.0));
    v[0].p = v3_sub(v[0].a, v[0].b);
    int n = 1;
    Vec3 closest = v[0].p;
    double w[4] = {1, 0, 0, 0};

    int kept = 1;

    *out_overlap = false;
    for (int iter = 0; iter < PCORE_GJK_MAX_ITERS; ++iter)
    {
        Vec3 cp;
        double cw[4];
        int ck[4];
        int cn = closest_on_simplex(v, n, &cp, cw, ck);

        /* compact the simplex down to the supporting subset */
        DistVert nv[4];
        for (int i = 0; i < cn; ++i)
        {
            nv[i] = v[ck[i]];
            w[i] = cw[i];

        }
        for (int i = 0; i < cn; ++i)
            v[i] = nv[i];
        n = cn;
        closest = cp;
        kept = cn;

        if (v3_len(closest) <= PCORE_GJK_CORE_EPS)
        {
            *out_overlap = true;
            return 0.0;
        }
        Vec3 dir = v3_scale(closest, -1.0); /* search towards the origin */
        double dl = v3_len(dir);
        dir = v3_scale(dir, 1.0 / dl);

        DistVert s;
        s.a = convex_core_support(a, ax_a, dir);
        s.b = convex_core_support(b, ax_b, v3_scale(dir, -1.0));
        s.p = v3_sub(s.a, s.b);

        /* Progress along the search direction. If the new support cannot get closer than the
           current closest point, the simplex already holds the answer. */
        double progress = dl - (-v3_dot(s.p, dir));
        if (progress <= PCORE_GJK_REL_TOL)
            break;
        if (n >= 4)
        {
            /* Replace the vertex that contributes least to the current closest point. */
            int worst = 0;
            double worst_w = w[0];
            for (int i = 1; i < 4; ++i)
                if (w[i] < worst_w)
                {
                    worst_w = w[i];
                    worst = i;
                }
            v[worst] = s;
        }
        else
        {
            v[n++] = s;
        }
    }

    /* Witness points from the barycentric weights of the final subset. */
    Vec3 ca = {0, 0, 0}, cb = {0, 0, 0};
    double wsum = 0.0;
    for (int i = 0; i < kept; ++i)
    {
        ca = v3_add(ca, v3_scale(v[i].a, w[i]));
        cb = v3_add(cb, v3_scale(v[i].b, w[i]));
        wsum += w[i];
    }
    if (wsum > PCORE_GEOM_EPS)
    {
        ca = v3_scale(ca, 1.0 / wsum);
        cb = v3_scale(cb, 1.0 / wsum);
    }
    Vec3 diff = v3_sub(cb, ca);
    double len = v3_len(diff);
    if (len <= PCORE_GEOM_EPS)
    {
        *out_overlap = true;
        return 0.0;
    }
    *out_n = v3_scale(diff, 1.0 / len);
    *out_ca = ca;
    *out_cb = cb;
    return len;
}

double pcore_convex_distance(const PCoreBody *a, const PCoreBody *b, Vec3 *out_pt_a, Vec3 *out_pt_b, Vec3 *out_normal)
{
    Vec3 pa = {0, 0, 0}, pb = {0, 0, 0}, nn = {0, 1, 0};
    if (!a || !b)
    {
        if (out_pt_a)
            *out_pt_a = pa;
        if (out_pt_b)
            *out_pt_b = pb;
        if (out_normal)
            *out_normal = nn;
        return 0.0;
    }
    Vec3 ax_a[3], ax_b[3];
    pcore_single_quat_axes(a->rot, ax_a);
    pcore_single_quat_axes(b->rot, ax_b);
    (void)ax_b;

    double ra = convex_core_radius(a);
    double rb = convex_core_radius(b);

    Vec3 ca, cb, nrm;
    bool overlap = false;
    double core = gjk_core_distance(a, ax_a, b, ax_b, &ca, &cb, &nrm, &overlap);
    double surface = overlap ? -(ra + rb) : (core - (ra + rb));

    if (surface > 0.0)
    {
        pa = v3_add(ca, v3_scale(nrm, ra));
        pb = v3_sub(cb, v3_scale(nrm, rb));
        if (out_pt_a)
            *out_pt_a = pa;
        if (out_pt_b)
            *out_pt_b = pb;
        if (out_normal)
            *out_normal = nrm;
        return surface;
    }

    /* Penetrating (or exactly touching): reuse the existing narrow phase, which owns EPA. This is
       the single penetration solver in the engine -- no second copy is allowed to appear here. */
    PCoreManifold m;
    memset(&m, 0, sizeof(m));
    m.prop.e = 0.0;
    m.prop.mu = 0.0;
    if (pcore_convex_detect_bodies(a, 0, b, 1, m.prop, &m) && m.point_count > 0)
    {
        Vec3 n = m.normal;
        double nl = v3_len(n);
        if (nl > PCORE_GEOM_EPS)
            n = v3_scale(n, 1.0 / nl);
        else
            n = (Vec3){0, 1, 0};
        double depth = 0.0;
        for (int i = 0; i < m.point_count; ++i)
            if (m.points[i].penetration > depth)
                depth = m.points[i].penetration;
        pa = m.points[0].world_pt; /* world contact point, owned by the narrow phase */
        pb = v3_add(pa, v3_scale(n, depth));
        if (out_pt_a)
            *out_pt_a = pa;
        if (out_pt_b)
            *out_pt_b = pb;
        if (out_normal)
            *out_normal = n;
        return (surface < 0.0) ? -depth : 0.0;
    }
    if (out_pt_a)
        *out_pt_a = ca;
    if (out_pt_b)
        *out_pt_b = cb;
    if (out_normal)
        *out_normal = nrm;
    return (surface < 0.0) ? surface : 0.0;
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
    // Manifold normal convention: from body_a to body_b (the plane is -1, so it points down)
    out_m->normal = v3_scale(pl->normal, -1.0);
    build_tangent_basis(out_m->normal, &out_m->tangent1, &out_m->tangent2);
    /* Every vertex below the plane is a candidate (a half-space is convex, so the part below it is
       certainly a polygon). Collect them all into the buffer first, then prune to 4 by support area,
       so the vertex-table order cannot decide the support face. */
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
    /* Degenerate the query point into a radius-0 sphere and run the GJK intersection test */
    PCoreBody pt = *hull;
    pt.shape = PCORE_SHAPE_SPHERE;
    pt.radius = 0.0;
    pt.pos = p;
    SupportPt simplex[4];
    int simplex_n = 0;
    return gjk_intersect(&pt, axes, hull, axes, simplex, &simplex_n);
}

/* Intersect the ray with the body AABB to get the parameter interval [t0, t1] (in units of dir length) */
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

/* Sample + bisect over [t0, t1] to find the entry parameter on the hull surface (sampling skips the
   empty part of the AABB). t shares dir's scale: the caller's dir must be a **unit vector**, so t is
   the world distance. */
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

    /* Adaptive sample count: a thin hull's AABB chord can be a thousand times the plate thickness,
       and a fixed step count puts the spacing far above the shell thickness, jumping the whole span
       and reporting "missed". The spacing scale comes from the local minimum half-extent (plate
       thickness), not from the maximum. */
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

    /* Bisection: iteration cap plus early exit on length tolerance. With a hard-coded 20 steps the
       accuracy ceiling is chord/2^20 -- only 2 um for a 2 m chord, which does not line up with the
       analytic branch (Cyrus-Beck). */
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

/* Cyrus-Beck: transform the ray into body-local space and clip against every half-space plane.
   n*x <= offset (n faces outward); the entry face is the one with denom < 0. */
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
            /* Ray parallel to this face: if the origin is outside it, the ray can never get in */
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
        /* Origin already inside the hull (no entry face was updated): fall back to the centroid-outward direction */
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
    double t_limit = max_dist; /* nd is a unit vector, so the parameter is the world distance */

    double t0 = 0.0;
    double t1 = 0.0;
    if (!convex_ray_slab(&b->aabb, orig, nd, t_limit, &t0, &t1))
        return false;

    Vec3 axes[3];
    pcore_single_quat_axes(b->rot, axes);

    /* Use analytic clipping when a plane table exists (fast and exact), otherwise fall back to the
       sample + bisect GJK march */
    if (b->shape_asset->convex_planes && b->shape_asset->convex_plane_count > 0)
    {
        double t_cb = 0.0;
        Vec3 n_cb;
        if (!convex_ray_cyrus_beck(b, axes, orig, nd, t_limit, &t_cb, &n_cb))
            return false;
        /* [SEMANTICS] convex_ray_cyrus_beck consumes the already normalized nd, so the t_cb it
           returns is already a world distance. This spot used to divide by dir_len once more, so a
           non-unit dir shrank the returned distance by dir_len (the SDK layer always normalizes
           before coming in, which is why the old bug stayed hidden in tests).
           Contract of this function: dir may be non-unit length, max_dist and out_t are always
           world-space distances. */
        *out_t = t_cb;
        *out_n = n_cb;
        return true;
    }

    double t_hit = 0.0;
    if (!convex_ray_march(b, axes, orig, nd, t0, t1, &t_hit))
        return false;

    /* Normal via transverse differencing: shift the ray origin by eps along both tangents and see
       how the entry parameter moves */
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
        /* n is proportional to dir - (dt/ds1)*t1 - (dt/ds2)*t2 */
        normal = v3_sub(nd, v3_add(v3_scale(t1v, slope[0]), v3_scale(t2v, slope[1])));
        /* Differencing only fixes the line the normal lies on; orient it so the normal faces the ray */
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

    *out_t = t_hit; /* world distance */
    *out_n = normal;
    return true;
}

bool pcore_convex_overlap_sphere(const PCoreBody *hull, Vec3 center, double radius)
{
    if (!hull || !hull->shape_asset || !hull->shape_asset->convex_verts || hull->shape_asset->convex_vert_count <= 0)
        return false;
    if (radius < 0.0)
        return false;
    /* A sphere is itself a valid convex body (support = center + r*dir), so just run GJK */
    PCoreBody sph = *hull;
    sph.shape = PCORE_SHAPE_SPHERE;
    sph.radius = radius;
    sph.pos = center;
    sph.half_extents = (Vec3){0.0, 0.0, 0.0};
    PCoreManifold m;
    PCorePairProp prop = {0.0, 0.0};
    return pcore_convex_detect_bodies(&sph, -1, hull, -1, prop, &m);
}
