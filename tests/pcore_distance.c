/* Batch TC · T3.1: GJK closest-point / separation distance.
 *
 * Contract under test (see core/pcore_convex.h):
 *   dist > 0  separated, out_normal points from A to B, out_pt_* are the surface points
 *   dist == 0 exactly touching
 *   dist < 0  penetrating, |dist| is the depth (reused from EPA)
 * Shapes with a round radius (sphere, capsule) are contracted to their core skeleton before GJK,
 * so every case below has an exact closed form to compare against.
 */
#include "pcore_api.h"
#include "pcore_convex.h"
#include "pcore_world.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

static int g_pass = 0, g_fail = 0;
#define CHECK(cond, ...)                                                                                               \
    do                                                                                                                 \
    {                                                                                                                  \
        if (cond)                                                                                                      \
            ++g_pass;                                                                                                  \
        else                                                                                                           \
        {                                                                                                              \
            ++g_fail;                                                                                                  \
            printf("FAIL %s:%d  ", __FILE__, __LINE__);                                                                \
            printf(__VA_ARGS__);                                                                                       \
            printf("\n");                                                                                              \
        }                                                                                                              \
    } while (0)

static PCoreWorld *g_w;

static void init(void)
{
    g_w = pcore_sdk_create_world(0.0, 0.0);
    pcore_sdk_init_tables(g_w);
    pcore_sdk_register_material(g_w, 0, 0.5, 0.0, 0.0, 0.0, 0.0);
}

/* Build a body with an explicit pose (the solver is not involved, so writing the internal struct
   directly keeps the test free of step noise). */
static PCoreBody *pose(int id, PCoreVec3 p, PCoreQuat q, double radius, PCoreVec3 half)
{
    PCoreBody *b = &g_w->bodies[id];
    b->active = true;
    b->shape = PCORE_SHAPE_BOX;
    b->pos = (Vec3){p.x, p.y, p.z};
    (void)q;
    b->rot = (Quat){q.w, q.x, q.y, q.z};
    b->radius = radius;
    b->half_extents = (Vec3){half.x, half.y, half.z};
    return b;
}

static double dist_of(const PCoreBody *a, const PCoreBody *b, Vec3 *pa, Vec3 *pb, Vec3 *n)
{
    return pcore_convex_distance(a, b, pa, pb, n);
}

/* ---- sphere / sphere ---- */
static void t3_sphere_sphere(void)
{
    init();
    PCoreBody *a = pose(0, (PCoreVec3){0, 0, 0}, (PCoreQuat){1, 0, 0, 0}, 0.75, (PCoreVec3){0, 0, 0});
    a->shape = PCORE_SHAPE_SPHERE;
    PCoreBody *b = pose(1, (PCoreVec3){4.0, 0, 0}, (PCoreQuat){1, 0, 0, 0}, 0.25, (PCoreVec3){0, 0, 0});
    b->shape = PCORE_SHAPE_SPHERE;
    Vec3 pa, pb, n;
    double d = dist_of(a, b, &pa, &pb, &n);
    double expect = 4.0 - 0.75 - 0.25;
    CHECK(fabs(d - expect) / expect < 1e-12, "T3 sphere-sphere d=%.15g expect=%.15g", d, expect);
    CHECK(fabs(n.x - 1.0) < 1e-12 && fabs(n.y) < 1e-12, "T3 sphere-sphere normal=(%.3f,%.3f,%.3f)", n.x, n.y, n.z);
    CHECK(fabs(pa.x - 0.75) < 1e-12 && fabs(pb.x - 3.75) < 1e-12, "T3 sphere-sphere pts %.6f %.6f", pa.x, pb.x);
    printf("  T3.1 sphere-sphere  d=%.15g (expect %.15g)\n", d, expect);
    pcore_sdk_destroy_world(g_w);
}

/* ---- sphere / box ---- */
static void t3_sphere_box(void)
{
    init();
    PCoreBody *box = pose(0, (PCoreVec3){0, 0, 0}, (PCoreQuat){1, 0, 0, 0}, 0.0, (PCoreVec3){1, 1, 1});
    PCoreBody *sph = pose(1, (PCoreVec3){3.0, 0, 0}, (PCoreQuat){1, 0, 0, 0}, 0.5, (PCoreVec3){0, 0, 0});
    sph->shape = PCORE_SHAPE_SPHERE;
    Vec3 pa, pb, n;
    double d = dist_of(box, sph, &pa, &pb, &n);
    double expect = 3.0 - 1.0 - 0.5;
    CHECK(fabs(d - expect) < 1e-12, "T3 sphere-box d=%.15g expect=%.15g", d, expect);
    /* corner case: off-axis sphere, closed form is |p - closest corner| - r */
    sph->pos = (Vec3){3.0, 3.0, 3.0};
    d = dist_of(box, sph, &pa, &pb, &n);
    expect = sqrt(3.0 * 4.0) - 0.5;
    CHECK(fabs(d - expect) < 1e-12, "T3 sphere-box corner d=%.15g expect=%.15g", d, expect);
    printf("  T3.1 sphere-box     d=%.15g (expect %.15g)\n", d, expect);
    pcore_sdk_destroy_world(g_w);
}

/* ---- box / box + capsule / box ---- */
static void t3_box_box_capsule(void)
{
    init();
    PCoreBody *a = pose(0, (PCoreVec3){0, 0, 0}, (PCoreQuat){1, 0, 0, 0}, 0.0, (PCoreVec3){1, 1, 1});
    PCoreBody *b = pose(1, (PCoreVec3){4.0, 0, 0}, (PCoreQuat){1, 0, 0, 0}, 0.0, (PCoreVec3){1, 1, 1});
    Vec3 pa, pb, n;
    double d = dist_of(a, b, &pa, &pb, &n);
    CHECK(fabs(d - 2.0) < 1e-12, "T3 box-box d=%.15g expect 2", d);

    PCoreBody *c = pose(2, (PCoreVec3){3.0, 0, 0}, (PCoreQuat){1, 0, 0, 0}, 0.25, (PCoreVec3){0.0, 0.5, 0.0});
    c->shape = PCORE_SHAPE_CAPSULE;
    d = dist_of(a, c, &pa, &pb, &n);
    double expect = 3.0 - 1.0 - 0.25;
    CHECK(fabs(d - expect) < 1e-12, "T3 capsule-box d=%.15g expect=%.15g", d, expect);

    /* capsule standing on end above the box: the *segment end* must drive the answer */
    c->pos = (Vec3){0.0, 2.0, 0.0};
    d = dist_of(a, c, &pa, &pb, &n);
    expect = 2.0 - 0.5 - 1.0 - 0.25;
    CHECK(fabs(d - expect) < 1e-12, "T3 capsule-end d=%.15g expect=%.15g", d, expect);
    printf("  T3.1 box-box/capsule  d=%.15g %.15g\n", 2.0, d);
    pcore_sdk_destroy_world(g_w);
}

/* ---- penetration reuses EPA ---- */
static void t3_penetration(void)
{
    init();
    PCoreBody *a = pose(0, (PCoreVec3){0, 0, 0}, (PCoreQuat){1, 0, 0, 0}, 1.0, (PCoreVec3){0, 0, 0});
    a->shape = PCORE_SHAPE_SPHERE;
    PCoreBody *b = pose(1, (PCoreVec3){1.5, 0, 0}, (PCoreQuat){1, 0, 0, 0}, 1.0, (PCoreVec3){0, 0, 0});
    b->shape = PCORE_SHAPE_SPHERE;
    Vec3 pa, pb, n;
    double d = dist_of(a, b, &pa, &pb, &n);
    CHECK(d < 0.0, "T3 penetration should be negative, got %.6f", d);
    CHECK(fabs(d + 0.5) < 1e-9, "T3 penetration depth %.15g expect -0.5", d);
    CHECK(isfinite(pa.x) && isfinite(pb.x) && isfinite(n.x), "T3 penetration produced non-finite output");
    printf("  T3.1 penetration    d=%.15g (expect -0.5)\n", d);
    pcore_sdk_destroy_world(g_w);
}

/* ---- exact tangency ---- */
static void t3_tangency(void)
{
    init();
    PCoreBody *a = pose(0, (PCoreVec3){0, 0, 0}, (PCoreQuat){1, 0, 0, 0}, 1.0, (PCoreVec3){0, 0, 0});
    a->shape = PCORE_SHAPE_SPHERE;
    PCoreBody *b = pose(1, (PCoreVec3){2.0, 0, 0}, (PCoreQuat){1, 0, 0, 0}, 1.0, (PCoreVec3){0, 0, 0});
    b->shape = PCORE_SHAPE_SPHERE;
    Vec3 pa, pb, n;
    double d = dist_of(a, b, &pa, &pb, &n);
    CHECK(fabs(d) < 1e-12, "T3 tangency d=%.15g", d);
    CHECK(isfinite(n.x), "T3 tangency normal non-finite");
    printf("  T3.1 tangency       d=%.15g\n", d);
    pcore_sdk_destroy_world(g_w);
}



/* ---- 1e5 random poses: never NaN / Inf ---- */
static uint32_t g_seed = 0x12345678u;
static double rnd(void)
{
    g_seed = g_seed * 1664525u + 1013904223u;
    return (double)(g_seed >> 8) / 16777216.0;
}
static double rnd_range(double lo, double hi) { return lo + (hi - lo) * rnd(); }

static void t3_degenerate_fuzz(void)
{
    init();
    int bad = 0, neg = 0, pos = 0;
    PCoreBody *a = pose(0, (PCoreVec3){0, 0, 0}, (PCoreQuat){1, 0, 0, 0}, 0.0, (PCoreVec3){1, 1, 1});
    PCoreBody *b = pose(1, (PCoreVec3){0, 0, 0}, (PCoreQuat){1, 0, 0, 0}, 0.0, (PCoreVec3){1, 1, 1});
    for (int i = 0; i < 100000; ++i)
    {
        int sa = i % 3, sb = (i / 3) % 3;
        a->shape = (sa == 0) ? PCORE_SHAPE_BOX : (sa == 1 ? PCORE_SHAPE_SPHERE : PCORE_SHAPE_CAPSULE);
        b->shape = (sb == 0) ? PCORE_SHAPE_BOX : (sb == 1 ? PCORE_SHAPE_SPHERE : PCORE_SHAPE_CAPSULE);
        a->half_extents = (Vec3){rnd_range(0.0, 2.0), rnd_range(0.0, 2.0), rnd_range(0.0, 2.0)};
        b->half_extents = (Vec3){rnd_range(0.0, 2.0), rnd_range(0.0, 2.0), rnd_range(0.0, 2.0)};
        a->radius = rnd_range(0.0, 1.0);
        b->radius = rnd_range(0.0, 1.0);
        a->pos = (Vec3){rnd_range(-3, 3), rnd_range(-3, 3), rnd_range(-3, 3)};
        b->pos = (Vec3){rnd_range(-3, 3), rnd_range(-3, 3), rnd_range(-3, 3)};
        Vec3 pa, pb, n;
        double d = dist_of(a, b, &pa, &pb, &n);
        if (!isfinite(d) || !isfinite(pa.x) || !isfinite(pb.x) || !isfinite(n.x) || !isfinite(n.y) ||
            !isfinite(n.z))
            ++bad;
        if (d < 0)
            ++neg;
        else
            ++pos;
    }
    CHECK(bad == 0, "T3 fuzz produced %d non-finite results out of 100000", bad);
    printf("  T3.1 fuzz           100000 poses, non-finite=%d (sep %d / pen %d)\n", bad, pos, neg);
    pcore_sdk_destroy_world(g_w);
}


static void t3_cross_sat(void)
{
    init();
    int mism = 0, sep = 0, pen = 0;
    PCoreBody *a = pose(0, (PCoreVec3){0, 0, 0}, (PCoreQuat){1, 0, 0, 0}, 0.0, (PCoreVec3){1, 1, 1});
    PCoreBody *b = pose(1, (PCoreVec3){0, 0, 0}, (PCoreQuat){1, 0, 0, 0}, 0.0, (PCoreVec3){1, 1, 1});
    for (int i = 0; i < 20000; ++i)
    {
        a->half_extents = (Vec3){rnd_range(0.2, 1.5), rnd_range(0.2, 1.5), rnd_range(0.2, 1.5)};
        b->half_extents = (Vec3){rnd_range(0.2, 1.5), rnd_range(0.2, 1.5), rnd_range(0.2, 1.5)};
        a->pos = (Vec3){rnd_range(-1, 1), rnd_range(-1, 1), rnd_range(-1, 1)};
        b->pos = (Vec3){rnd_range(-2, 2), rnd_range(-2, 2), rnd_range(-2, 2)};
        for (int k = 0; k < 2; ++k)
        {
            double ax2 = rnd_range(-1, 1), ay2 = rnd_range(-1, 1), az2 = rnd_range(-1, 1);
            double ang = rnd_range(0.0, 3.14159265358979);
            double nn2 = sqrt(ax2 * ax2 + ay2 * ay2 + az2 * az2);
            if (nn2 < 1e-6)
                nn2 = 1.0;
            double sh = sin(ang / 2) / nn2;
            Quat q = (Quat){cos(ang / 2), ax2 * sh, ay2 * sh, az2 * sh};
            if (k == 0)
                a->rot = q;
            else
                b->rot = q;
        }
        Vec3 pa, pb, nn;
        double d = pcore_convex_distance(a, b, &pa, &pb, &nn);
        PCoreManifold m;
        memset(&m, 0, sizeof(m));
        m.prop.e = 0.0;
        m.prop.mu = 0.0;
        int overlap_sat = pcore_convex_detect_bodies(a, 0, b, 1, m.prop, &m) ? 1 : 0;
        int overlap_gjk = (d <= 1e-9) ? 1 : 0;
        if (overlap_sat != overlap_gjk)
            ++mism;
        if (overlap_gjk)
            ++pen;
        else
            ++sep;
    }
    CHECK(mism == 0, "T3 cross-check with narrow phase: %d mismatches / 20000", mism);
    printf("  T3.1 cross-SAT      20000 pairs, mismatches=%d (sep %d / pen %d)\n", mism, sep, pen);
    pcore_sdk_destroy_world(g_w);
}

int main(void)
{
    printf("pcore_distance\n");
    t3_sphere_sphere();
    t3_sphere_box();
    t3_box_box_capsule();
    t3_penetration();
    t3_tangency();
    t3_degenerate_fuzz();
    t3_cross_sat();
    printf("passed %d, failed %d\n", g_pass, g_fail);
    return g_fail == 0 ? 0 : 1;
}
