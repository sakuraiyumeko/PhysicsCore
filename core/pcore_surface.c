#include "pcore_surface.h"

#if PCORE_ENABLE_SURFACE

#include <math.h>
#include <string.h>

#include "pcore_math.h"
#include "pcore_shape.h"
#include "pcore_world.h"

/* ============================================================================
   Analytic height-field terrain (y = f(x, z)) — see pcore_surface.h for the
   coordinate convention. Everything here is pure geometry: no allocation, no
   solver knowledge, no rendering coupling.
   ============================================================================ */

/* ---------- domain / evaluation ---------- */

bool surface_in_domain(const PCoreShapeAsset *asset, Vec3 b_pos, double x, double z)
{
    if (!asset)
        return false;
    double lx = x - b_pos.x;
    double lz = z - b_pos.z;
    if (lx < asset->local_aabb.min.x || lx > asset->local_aabb.max.x)
        return false;
    if (lz < asset->local_aabb.min.z || lz > asset->local_aabb.max.z)
        return false;
    if (asset->func_domain && !asset->func_domain(x, z, asset->func_ctx))
        return false;
    return true;
}

void surface_eval(const PCoreShapeAsset *asset, double x, double z, double *out_h, Vec3 *out_normal)
{
    double h = 0.0;
    double dhdx = 0.0;
    double dhdz = 0.0;
    if (asset && asset->func_height)
    {
        h = asset->func_height(x, z, asset->func_ctx);
        if (asset->func_grad)
        {
            asset->func_grad(x, z, &dhdx, &dhdz, asset->func_ctx);
        }
        else
        {
            /* Central difference. One-sided differences would bias the normal by O(step), and the
               acceptance bar for the ray cast is "aligned to the analytic height", so the
               symmetric stencil is the only defensible default. */
            const double e = PCORE_SURFACE_FD_STEP;
            double hx_p = asset->func_height(x + e, z, asset->func_ctx);
            double hx_m = asset->func_height(x - e, z, asset->func_ctx);
            double hz_p = asset->func_height(x, z + e, asset->func_ctx);
            double hz_m = asset->func_height(x, z - e, asset->func_ctx);
            dhdx = (hx_p - hx_m) / (2.0 * e);
            dhdz = (hz_p - hz_m) / (2.0 * e);
        }
    }
    Vec3 n = {-dhdx, 1.0, -dhdz};
    double nl = v3_len(n);
    /* nl is NaN when the user's gradient is NaN; the comparison then falls through to "up",
       which keeps a broken callback from poisoning the whole contact manifold. */
    *out_h = h;
    *out_normal = (nl > PCORE_MATH_EPS) ? v3_scale(n, 1.0 / nl) : (Vec3){0.0, 1.0, 0.0};
}

/* Is the declared height band wide enough to contain h? A function that wanders outside its own
   declared box would otherwise generate contacts far outside the AABB that the broad phase agreed
   on. PCORE_SURFACE_BAND_SLOP absorbs the last-bit round-off of a peak that sits exactly on the
   declared bound. NaN heights are rejected (all comparisons false). */
static bool surface_height_in_band(const PCoreShapeAsset *asset, Vec3 b_pos, double h)
{
    double lo = b_pos.y + asset->local_aabb.min.y - PCORE_SURFACE_BAND_SLOP;
    double hi = b_pos.y + asset->local_aabb.max.y + PCORE_SURFACE_BAND_SLOP;
    return (h >= lo) && (h <= hi);
}

/* ---------- AABB ---------- */

void aabb_func_surface(PCoreBody *b)
{
    const PCoreShapeAsset *a = b->shape_asset;
    if (!a)
    {
        b->aabb.min = (Vec3){b->pos.x - PCORE_AABB_MARGIN, b->pos.y - PCORE_AABB_MARGIN, b->pos.z - PCORE_AABB_MARGIN};
        b->aabb.max = (Vec3){b->pos.x + PCORE_AABB_MARGIN, b->pos.y + PCORE_AABB_MARGIN, b->pos.z + PCORE_AABB_MARGIN};
        return;
    }
    /* Nothing here may depend on b->rot: an analytic terrain is not rotatable (set_rotation
       ignores this shape), and pretending otherwise would shear the domain rectangle. */
    b->aabb.min = (Vec3){b->pos.x + a->local_aabb.min.x - PCORE_AABB_MARGIN,
                         b->pos.y + a->local_aabb.min.y - PCORE_AABB_MARGIN,
                         b->pos.z + a->local_aabb.min.z - PCORE_AABB_MARGIN};
    b->aabb.max = (Vec3){b->pos.x + a->local_aabb.max.x + PCORE_AABB_MARGIN,
                         b->pos.y + a->local_aabb.max.y + PCORE_AABB_MARGIN,
                         b->pos.z + a->local_aabb.max.z + PCORE_AABB_MARGIN};
}

/* ---------- narrowphase ---------- */

/* One sphere centre against the height field.
   Fills the contact point (on the sheet), the outward unit normal and the penetration depth.
   Returns false when the sphere does not touch this surface. */
static bool surface_sphere_probe(const PCoreShapeAsset *asset, Vec3 b_pos, Vec3 c, double r, Vec3 *out_pt,
                                 Vec3 *out_n, double *out_pen)
{
    double qx = c.x;
    double qz = c.z;
    if (!surface_in_domain(asset, b_pos, qx, qz))
    {
        /* Cliff-edge fallback: the centre has just left the rectangle but the sphere still
           overhangs the sheet. Clamp the query point onto the rectangle and re-check the domain;
           without this the body loses all support the instant its centre crosses the boundary
           and snaps into the terrain (the classic "roller stumbles at the edge" artefact). */
        double cx = clamp_d(qx, b_pos.x + asset->local_aabb.min.x, b_pos.x + asset->local_aabb.max.x);
        double cz = clamp_d(qz, b_pos.z + asset->local_aabb.min.z, b_pos.z + asset->local_aabb.max.z);
        double dx = qx - cx;
        double dz = qz - cz;
        if (dx * dx + dz * dz >= r * r)
            return false; /* too far outside to overhang anything */
        if (!surface_in_domain(asset, b_pos, cx, cz))
            return false; /* the clamped point itself is clipped away by domain_fn: a real hole */
        qx = cx;
        qz = cz;
    }

    double h;
    Vec3 n;
    surface_eval(asset, qx, qz, &h, &n);
    if (!surface_height_in_band(asset, b_pos, h))
        return false;

    Vec3 ps = {qx, h, qz};
    double d = (c.x - ps.x) * n.x + (c.y - ps.y) * n.y + (c.z - ps.z) * n.z;
    if (!(d < r))
        return false; /* also rejects NaN */

    *out_pt = ps;
    *out_n = n;
    *out_pen = r - d;
    return true;
}

/* Append a candidate, skipping near-duplicates (a capsule with zero half-height would otherwise
   produce the same point twice, which the 4-point pruner cannot resolve). */
static void surface_add_candidate(PCoreContactPoint *cand, int *count, Vec3 pt, double pen)
{
    for (int i = 0; i < *count; ++i)
    {
        Vec3 d = v3_sub(cand[i].world_pt, pt);
        if (v3_len_sq(d) <= PCORE_SURFACE_POINT_DEDUP_SQ)
        {
            if (pen > cand[i].penetration)
                cand[i].penetration = pen;
            return;
        }
    }
    if (*count < PCORE_SURFACE_MAX_CANDIDATES)
    {
        cand[*count].world_pt = pt;
        cand[*count].penetration = pen;
        cand[*count].acc_jn = 0.0;
        cand[*count].acc_jt1 = 0.0;
        cand[*count].acc_jt2 = 0.0;
        cand[*count].acc_push = 0.0;
        (*count)++;
        return;
    }
    /* Buffer full (a hull with more vertices than PCORE_SURFACE_MAX_CANDIDATES): replace the
       shallowest candidate when this one is deeper. Bounded memory, deterministic outcome. */
    int worst = 0;
    for (int i = 1; i < *count; ++i)
    {
        if (cand[i].penetration < cand[worst].penetration)
            worst = i;
    }
    if (pen > cand[worst].penetration)
    {
        cand[worst].world_pt = pt;
        cand[worst].penetration = pen;
    }
}

/* Vertex-based test shared by box and convex hull: only vertices inside the domain can touch the
   sheet, and the signed distance to the local tangent plane is the penetration. */
static int surface_vertex_probe(const PCoreShapeAsset *asset, Vec3 b_pos, const Vec3 *verts, int vcount,
                                PCoreContactPoint *cand, int *count, Vec3 *n_accum)
{
    int added = 0;
    for (int i = 0; i < vcount; ++i)
    {
        const Vec3 v = verts[i];
        if (!surface_in_domain(asset, b_pos, v.x, v.z))
            continue;
        double h;
        Vec3 n;
        surface_eval(asset, v.x, v.z, &h, &n);
        if (!surface_height_in_band(asset, b_pos, h))
            continue;
        Vec3 ps = {v.x, h, v.z};
        double pen = (ps.x - v.x) * n.x + (ps.y - v.y) * n.y + (ps.z - v.z) * n.z;
        if (!(pen > 0.0))
            continue;
        surface_add_candidate(cand, count, ps, pen);
        *n_accum = v3_add(*n_accum, v3_scale(n, pen));
        added++;
    }
    return added;
}

bool pcore_surface_detect_body(const PCoreBody *surface_body, int surface_idx, const PCoreBody *other,
                               int other_idx, bool surface_is_a, PCorePairProp prop, PCoreManifold *out_m)
{
    const PCoreShapeAsset *asset = surface_body->shape_asset;
    if (!asset || !asset->func_height || !other)
        return false;
    /* Two height fields never collide: "which one is on top" is not a well-posed contact. */
    if (other->shape == PCORE_SHAPE_FUNC_SURFACE)
        return false;

    memset(out_m, 0, sizeof(PCoreManifold));
    out_m->body_a = surface_is_a ? surface_idx : other_idx;
    out_m->body_b = surface_is_a ? other_idx : surface_idx;
    out_m->plane_idx = -1;
    out_m->prop = prop;

    PCoreContactPoint cand[PCORE_SURFACE_MAX_CANDIDATES];
    int cand_n = 0;
    Vec3 n_accum = {0.0, 0.0, 0.0};

    if (other->shape == PCORE_SHAPE_SPHERE)
    {
        Vec3 pt, n;
        double pen;
        if (surface_sphere_probe(asset, surface_body->pos, other->pos, other->radius, &pt, &n, &pen))
        {
            surface_add_candidate(cand, &cand_n, pt, pen);
            n_accum = v3_scale(n, pen);
        }
    }
    else if (other->shape == PCORE_SHAPE_CAPSULE)
    {
        Vec3 axes[AX_DIM];
        pcore_single_quat_axes(other->rot, axes);
        double hh = other->half_extents.y;
        Vec3 ends[2] = {v3_sub(other->pos, v3_scale(axes[AX_Y], hh)), v3_add(other->pos, v3_scale(axes[AX_Y], hh))};
        for (int e = 0; e < 2; ++e)
        {
            Vec3 pt, n;
            double pen;
            if (surface_sphere_probe(asset, surface_body->pos, ends[e], other->radius, &pt, &n, &pen))
            {
                surface_add_candidate(cand, &cand_n, pt, pen);
                n_accum = v3_add(n_accum, v3_scale(n, pen));
            }
        }
    }
    else if (other->shape == PCORE_SHAPE_BOX)
    {
        Vec3 axes[AX_DIM];
        pcore_single_quat_axes(other->rot, axes);
        Vec3 he = other->half_extents;
        Vec3 verts[8];
        int vi = 0;
        for (int sx = -1; sx <= 1; sx += 2)
        {
            for (int sy = -1; sy <= 1; sy += 2)
            {
                for (int sz = -1; sz <= 1; sz += 2)
                {
                    verts[vi++] = v3_add(other->pos,
                                         v3_add(v3_scale(axes[AX_X], (double)sx * he.x),
                                                v3_add(v3_scale(axes[AX_Y], (double)sy * he.y),
                                                       v3_scale(axes[AX_Z], (double)sz * he.z))));
                }
            }
        }
        surface_vertex_probe(asset, surface_body->pos, verts, 8, cand, &cand_n, &n_accum);
    }
    else if (other->shape == PCORE_SHAPE_CONVEX)
    {
        /* asset itself is already proven non-NULL at function entry */
        if (!other->shape_asset || !other->shape_asset->convex_verts || other->shape_asset->convex_vert_count <= 0)
            return false;
        Vec3 axes[AX_DIM];
        pcore_single_quat_axes(other->rot, axes);
        const PCoreShapeAsset *hull = other->shape_asset;
        /* Transform in place, chunk by chunk, so no temporary array proportional to the vertex
           count is needed (a 4096-vertex hull must not blow the stack). */
        Vec3 chunk[32];
        int done = 0;
        while (done < hull->convex_vert_count)
        {
            int n_chunk = hull->convex_vert_count - done;
            if (n_chunk > 32)
                n_chunk = 32;
            for (int i = 0; i < n_chunk; ++i)
                chunk[i] = local_to_world(other, axes, hull->convex_verts[done + i]);
            surface_vertex_probe(asset, surface_body->pos, chunk, n_chunk, cand, &cand_n, &n_accum);
            done += n_chunk;
        }
    }
    else
    {
        return false; /* mesh / compound / surface-vs-surface: handled elsewhere or meaningless */
    }

    if (cand_n == 0)
        return false;

    /* Narrow-phase output is capped at 4 points by the same support-area pruner the rest of the
       engine uses; the manifold normal is the penetration-weighted mean of the local normals. */
    out_m->point_count = pcore_pair_prune_points(cand, cand_n);
    for (int i = 0; i < out_m->point_count; ++i)
        out_m->points[i] = cand[i];

    double nl = v3_len(n_accum);
    Vec3 n_from_surface_to_other = (nl > PCORE_MATH_EPS) ? v3_scale(n_accum, 1.0 / nl) : (Vec3){0.0, 1.0, 0.0};
    /* Convention: out_m->normal is strictly body_a -> body_b (identical to the mesh path) */
    out_m->normal = surface_is_a ? n_from_surface_to_other : v3_scale(n_from_surface_to_other, -1.0);
    build_tangent_basis(out_m->normal, &out_m->tangent1, &out_m->tangent2);
    return true;
}

/* Sphere overlap: reuse the contact test with a throw-away probe sphere. Keeps one single
   implementation of "does this sphere touch the sheet", so the query and the simulation cannot
   disagree about it. */
bool pcore_surface_overlap_sphere(const PCoreBody *b, Vec3 center, double radius)
{
    if (!b || radius < 0.0)
        return false;
    PCoreBody probe;
    memset(&probe, 0, sizeof(probe));
    probe.active = true;
    probe.shape = PCORE_SHAPE_SPHERE;
    probe.pos = center;
    probe.radius = radius;
    probe.rot = (Quat){1.0, 0.0, 0.0, 0.0};
    probe.mass = 1.0;
    PCoreManifold m;
    PCorePairProp prop = {0.0, 0.0};
    return pcore_surface_detect_body(b, -1, &probe, -1, true, prop, &m);
}

/* ---------- raycast ---------- */

/* Slab test against an AABB; dir must be a unit vector, so t is a world distance. */
static bool surface_ray_slab(const PCoreAABB *box, Vec3 orig, Vec3 dir, double max_t, double *out_t0, double *out_t1)
{
    double t0 = 0.0;
    double t1 = max_t;
    const double o[3] = {orig.x, orig.y, orig.z};
    const double d[3] = {dir.x, dir.y, dir.z};
    const double lo[3] = {box->min.x, box->min.y, box->min.z};
    const double hi[3] = {box->max.x, box->max.y, box->max.z};
    for (int k = 0; k < 3; ++k)
    {
        if (fabs(d[k]) < PCORE_MATH_EPS)
        {
            if (o[k] < lo[k] || o[k] > hi[k])
                return false; /* parallel and outside the slab */
            continue;
        }
        double inv = 1.0 / d[k];
        double ta = (lo[k] - o[k]) * inv;
        double tb = (hi[k] - o[k]) * inv;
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
    *out_t0 = t0;
    *out_t1 = t1;
    return true;
}

/* Smallest positive dimension of the local box: the finest structure the sheet can carry.
   A zero-height band (a plateau declared as [h, h]) falls through to "no feature" and the march
   then simply uses the minimum sample count. */
static double surface_feature_size(const PCoreShapeAsset *a)
{
    double ex = a->local_aabb.max.x - a->local_aabb.min.x;
    double ez = a->local_aabb.max.z - a->local_aabb.min.z;
    double ey = a->local_aabb.max.y - a->local_aabb.min.y;
    double f = 0.0;
    if (ex > PCORE_GEOM_EPS)
        f = ex;
    if (ez > PCORE_GEOM_EPS && (f == 0.0 || ez < f))
        f = ez;
    if (ey > PCORE_GEOM_EPS && (f == 0.0 || ey < f))
        f = ey;
    return f;
}

/* y(t) - f(x(t), z(t)) along the ray */
static double surface_ray_gap(const PCoreShapeAsset *asset, Vec3 orig, Vec3 dir, double t)
{
    double x = orig.x + dir.x * t;
    double y = orig.y + dir.y * t;
    double z = orig.z + dir.z * t;
    return y - asset->func_height(x, z, asset->func_ctx);
}

bool pcore_surface_raycast(const PCoreBody *b, Vec3 orig, Vec3 dir, double max_dist, double *out_t, Vec3 *out_n)
{
    const PCoreShapeAsset *asset = b->shape_asset;
    if (!asset || !asset->func_height || max_dist <= 0.0)
        return false;
    double dl = v3_len(dir);
    if (dl <= PCORE_GEOM_EPS)
        return false;
    Vec3 nd = v3_scale(dir, 1.0 / dl);

    double t0, t1;
    if (!surface_ray_slab(&b->aabb, orig, nd, max_dist, &t0, &t1))
        return false;
    if (t1 <= 0.0)
        return false;
    if (t0 < 0.0)
        t0 = 0.0;
    const double chord = t1 - t0;
    if (chord <= 0.0)
        return false;

    /* Adaptive sample count: the spacing is capped at a fraction of the local feature size, so a
       tall thin sheet is not skipped and a huge flat one does not pay for thousands of samples. */
    int steps = PCORE_SURFACE_RAY_STEPS_MIN;
    double feat = surface_feature_size(asset);
    if (feat > PCORE_GEOM_EPS)
    {
        double wanted = chord / (PCORE_SURFACE_RAY_STEP_FRAC * feat);
        if (wanted >= (double)PCORE_SURFACE_RAY_STEPS_MAX)
            steps = PCORE_SURFACE_RAY_STEPS_MAX;
        else if (wanted > (double)steps)
            steps = (int)ceil(wanted);
    }

    double prev_t = t0;
    bool prev_ok = surface_in_domain(asset, b->pos, orig.x + nd.x * prev_t, orig.z + nd.z * prev_t);
    double prev_g = surface_ray_gap(asset, orig, nd, prev_t);

    for (int i = 1; i <= steps; ++i)
    {
        double t = t0 + chord * ((double)i / (double)steps);
        bool cur_ok = surface_in_domain(asset, b->pos, orig.x + nd.x * t, orig.z + nd.z * t);
        double cur_g = surface_ray_gap(asset, orig, nd, t);
        /* Only a + -> - crossing counts: the sheet is one-sided, an upward ray from underneath
           does not "hit" it. Both ends must be inside the domain, so a chord that merely passes
           through a hole in the middle never reports a hit. */
        if (prev_ok && cur_ok && prev_g > 0.0 && cur_g <= 0.0)
        {
            double lo = prev_t;
            double hi = t;
            for (int k = 0; k < PCORE_SURFACE_RAY_BISECT_STEPS_MAX && (hi - lo) > PCORE_SURFACE_RAY_BISECT_TOL; ++k)
            {
                double mid = 0.5 * (lo + hi);
                double g = surface_ray_gap(asset, orig, nd, mid);
                if (g > 0.0)
                    lo = mid;
                else
                    hi = mid;
            }
            double th = 0.5 * (lo + hi);
            /* Second check: the converged point must really be inside the domain (a hole boundary
               can sit inside the bisection bracket even though both ends passed). */
            if (!surface_in_domain(asset, b->pos, orig.x + nd.x * th, orig.z + nd.z * th))
            {
                th = lo;
                if (!surface_in_domain(asset, b->pos, orig.x + nd.x * th, orig.z + nd.z * th))
                    return false;
            }
            double h;
            Vec3 n;
            surface_eval(asset, orig.x + nd.x * th, orig.z + nd.z * th, &h, &n);
            *out_t = th;
            *out_n = n;
            return (th <= max_dist);
        }
        prev_t = t;
        prev_ok = cur_ok;
        prev_g = cur_g;
        /* Normals stay untouched on a miss: the caller keeps its own default. */
    }
    return false;
}

/* ---------- factory ---------- */

int pcore_surface_create_shape(PCoreWorld *w, PCoreSurfaceHeightHook height, PCoreSurfaceGradHook grad,
                               PCoreSurfaceDomainHook domain, void *ctx, Vec3 bounds_min, Vec3 bounds_max)
{
    if (!w || !height)
        return PCORE_INVALID_INDEX;
    if (!isfinite(bounds_min.x) || !isfinite(bounds_min.y) || !isfinite(bounds_min.z) ||
        !isfinite(bounds_max.x) || !isfinite(bounds_max.y) || !isfinite(bounds_max.z))
        return PCORE_INVALID_INDEX;
    if (!(bounds_max.x > bounds_min.x) || !(bounds_max.z > bounds_min.z))
        return PCORE_INVALID_INDEX; /* a zero-area horizontal domain carries no surface */
    if (!(bounds_max.y >= bounds_min.y))
        return PCORE_INVALID_INDEX;

    int id = pcore_shape_alloc_slot(w);
    if (id < 0)
        return PCORE_INVALID_INDEX;
    PCoreShapeAsset *s = &w->shapes[id];
    s->type = PCORE_SHAPE_FUNC_SURFACE;
    s->func_height = height;
    s->func_grad = grad;
    s->func_domain = domain;
    s->func_ctx = ctx;
    s->local_aabb.min = bounds_min;
    s->local_aabb.max = bounds_max;
    return id;
}

#endif /* PCORE_ENABLE_SURFACE */

/* ISO C forbids an empty translation unit: with the switch at 0 everything above is
   compiled out, and -Wpedantic then reports "ISO C forbids an empty translation unit". This
   typedef is always compiled and costs nothing. */
typedef int pcore_surface_empty_unit_guard;

