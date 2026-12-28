/* Reference OBB-OBB SAT; check GJK/EPA booleans and penetration depth against it */
#include "pcore_types.h"
#include "pcore_convex.h"
#include "pcore_math.h"   /* quat_axes / ang_vel already promoted to the math layer */
#include "pcore_single.h"
#include <math.h>
#include <stdio.h>

static const Vec3 cube[] = {
    {-0.4, -0.4, -0.4}, {0.4, -0.4, -0.4}, {0.4, 0.4, -0.4}, {-0.4, 0.4, -0.4},
    {-0.4, -0.4, 0.4},  {0.4, -0.4, 0.4},  {0.4, 0.4, 0.4},  {-0.4, 0.4, 0.4},
};
static PCoreShapeAsset g_asset;

static unsigned long g_seed = 12345;
static double rnd(void)
{
    g_seed = (g_seed * 1103515245UL + 12345UL) & 0x7FFFFFFFUL;
    return (double)g_seed / (double)0x7FFFFFFFUL;
}

static Quat rnd_quat(void)
{
    /* uniform random quaternion */
    double u1 = rnd(), u2 = rnd() * 6.283185307179586, u3 = rnd() * 6.283185307179586;
    double s1 = sqrt(1.0 - u1), s2 = sqrt(u1);
    return (Quat){s1 * sin(u2), s1 * cos(u2), s2 * sin(u3), s2 * cos(u3)};
}

static double dot(Vec3 a, Vec3 b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
static Vec3 cross(Vec3 a, Vec3 b)
{
    return (Vec3){a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x};
}
static double len(Vec3 a) { return sqrt(dot(a, a)); }

/* reference impl: OBB-OBB SAT, returns minimum overlap and its axis */
static int sat_obb(const Vec3 ca, const Vec3 ax[3], Vec3 ha, const Vec3 cb, const Vec3 bx[3], Vec3 hb,
                   double *out_pen, Vec3 *out_n)
{
    Vec3 axes[15];
    int n = 0;
    for (int i = 0; i < 3; ++i)
        axes[n++] = ax[i];
    for (int i = 0; i < 3; ++i)
        axes[n++] = bx[i];
    for (int i = 0; i < 3; ++i)
        for (int j = 0; j < 3; ++j)
        {
            Vec3 c = cross(ax[i], bx[j]);
            double l = len(c);
            if (l > 1e-6)
            {
                axes[n++] = (Vec3){c.x / l, c.y / l, c.z / l};
            }
        }
    Vec3 d = {cb.x - ca.x, cb.y - ca.y, cb.z - ca.z};
    double best = 1e18;
    Vec3 best_axis = {0, 1, 0};
    for (int i = 0; i < n; ++i)
    {
        Vec3 a = axes[i];
        double ra = fabs(dot(ax[0], a)) * ha.x + fabs(dot(ax[1], a)) * ha.y + fabs(dot(ax[2], a)) * ha.z;
        double rb = fabs(dot(bx[0], a)) * hb.x + fabs(dot(bx[1], a)) * hb.y + fabs(dot(bx[2], a)) * hb.z;
        double dist = fabs(dot(d, a));
        double ov = ra + rb - dist;
        if (ov <= 0.0)
            return 0;
        if (ov < best)
        {
            best = ov;
            best_axis = (dot(d, a) >= 0.0) ? a : (Vec3){-a.x, -a.y, -a.z};
        }
    }
    *out_pen = best;              /* min translation distance = 2x half-penetration */
    *out_n = best_axis;
    return 1;
}

int main(void)
{
    g_asset = (PCoreShapeAsset){0};
    g_asset.active = true;
    g_asset.type = PCORE_SHAPE_CONVEX;
    g_asset.convex_verts = (Vec3 *)cube;
    g_asset.convex_vert_count = 8;

    Vec3 h = {0.4, 0.4, 0.4};
    PCorePairProp prop = {0.1, 0.7};

    int cases = 0, miss = 0, false_pos = 0;
    double worst_pen_err = 0.0, worst_ang_err = 0.0;
    double sum_pen_err = 0.0;
    int pen_cases = 0;

    for (int it = 0; it < 4000; ++it)
    {
        double sep = 0.0;
        Vec3 ca = {0, 0, 0};
        Vec3 cb = {(rnd() - 0.5) * 2.4, (rnd() - 0.5) * 2.4, (rnd() - 0.5) * 2.4};
        Quat qa = rnd_quat(), qb = rnd_quat();
        Vec3 axa[3], axb[3];
        pcore_single_quat_axes(qa, axa);
        pcore_single_quat_axes(qb, axb);

        double sat_pen = 0.0;
        Vec3 sat_n;
        int sat_hit = sat_obb(ca, axa, h, cb, axb, h, &sat_pen, &sat_n);
        (void)sep;

        PCoreBody a = {0}, b = {0};
        a.active = b.active = true;
        a.shape = b.shape = PCORE_SHAPE_CONVEX;
        a.shape_asset = b.shape_asset = &g_asset;
        a.half_extents = b.half_extents = h;
        a.pos = ca;
        b.pos = cb;
        a.rot = qa;
        b.rot = qb;
        a.mass = b.mass = 1.0;
        a.inv_inertia_b = b.inv_inertia_b = (Vec3){6.6, 6.6, 6.6};

        PCoreManifold m;
        int gjk_hit = pcore_convex_detect_bodies(&a, 0, &b, 1, prop, &m);

        /* compare only unambiguous cases; skip the tolerance band near face contact */
        int sat_clear = sat_hit && sat_pen > 0.01;
        int sep_clear = !sat_hit;
        if (!sat_clear && !sep_clear)
            continue; /* tangential/ambiguous config, skip */

        cases++;
        if (sat_hit && !gjk_hit)
        {
            miss++;
            if (miss <= 5)
                printf("MISS  d=(%+.3f %+.3f %+.3f) sat_pen=%.4f\n", cb.x, cb.y, cb.z, sat_pen);
        }
        else if (!sat_hit && gjk_hit)
        {
            false_pos++;
            if (false_pos <= 5)
                printf("FALSE POS d=(%+.3f %+.3f %+.3f) gjk_pen=%.4f n=(%.2f %.2f %.2f)\n", cb.x, cb.y, cb.z,
                       m.points[0].penetration, m.normal.x, m.normal.y, m.normal.z);
        }
        else if (sat_hit && gjk_hit)
        {
            /* EPA depth must be comparable to SAT min-translation (a constant factor is still
             * a failure; differing single-point conventions give a 2x gap) */
            double err = fabs(m.points[0].penetration - sat_pen);
            sum_pen_err += err;
            pen_cases++;
            if (err > worst_pen_err)
                worst_pen_err = err;
            /* normal angle */
            double c = fabs(dot(m.normal, sat_n));
            if (c > 1.0)
                c = 1.0;
            double ang = acos(c) * 57.29577951308232;
            if (ang > worst_ang_err)
                worst_ang_err = ang;
        }
    }

    printf("\nclear cases %d: misses %d (%.2f%%)  false positives %d (%.2f%%)\n", cases, miss,
           100.0 * miss / (cases ? cases : 1), false_pos, 100.0 * false_pos / (cases ? cases : 1));
    printf("penetration depth error: mean %.4f  max %.4f (%d cases)\n", sum_pen_err / (pen_cases ? pen_cases : 1),
           worst_pen_err, pen_cases);
    printf("max normal angle %.2f deg\n", worst_ang_err);
    return 0;
}
