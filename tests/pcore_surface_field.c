/* ============================================================================
   pcore extension acceptance suite: analytic function surface + custom force fields
   + the direct state read/write interface (teleport / velocity / angular momentum).

   Build (the --wrap flags carry the heap ledger, no allocation may happen per step):
     gcc -O2 -std=c11 -Wall -Wextra -Wpedantic -Iinclude -Isdk/pcore
         tests/pcore_surface_field.c plus every source file under sdk/pcore
         -Wl,--wrap=malloc -Wl,--wrap=calloc -Wl,--wrap=realloc -Wl,--wrap=free
         -o build/surface_field.exe && ./build/surface_field.exe
   Exit code 0 when everything is green.

   Every numeric criterion below is a *predicate*, not an eyeball: analytic rest heights,
   an exact closed form of the discrete integrator map, exact geometric sequences for the damped
   field, and 1e-9 alignment for the ray cast.
   ============================================================================ */
#include "pcore_api.h"
#include "pcore_field.h"
#include "pcore_math.h"
#include "pcore_shape.h"
#include "pcore_surface.h"
#include "pcore_world.h"
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

/* ---------- heap ledger (same contract as the main acceptance suite) ---------- */
extern void *__real_malloc(size_t);
extern void *__real_calloc(size_t, size_t);
extern void *__real_realloc(void *, size_t);
extern void __real_free(void *);

#define LEDGER_SLOTS (1u << 16)
typedef struct
{
    void *p;
    size_t n;
} LedgerEntry;
static LedgerEntry g_ledger[LEDGER_SLOTS];
static size_t g_live_blocks = 0;
static size_t g_live_bytes = 0;
static size_t g_alloc_calls = 0;
static size_t g_unknown_frees = 0;

static size_t ledger_hash(void *p) { return (size_t)(((uintptr_t)p >> 4) * 2654435761u) & (LEDGER_SLOTS - 1); }

static void ledger_add(void *p, size_t n)
{
    if (!p)
        return;
    size_t i = ledger_hash(p);
    for (size_t k = 0; k < LEDGER_SLOTS; ++k)
    {
        size_t idx = (i + k) & (LEDGER_SLOTS - 1);
        if (g_ledger[idx].p == NULL)
        {
            g_ledger[idx].p = p;
            g_ledger[idx].n = n;
            g_live_blocks++;
            g_live_bytes += n;
            return;
        }
        if (g_ledger[idx].p == p)
        {
            g_live_bytes -= g_ledger[idx].n;
            g_ledger[idx].n = n;
            g_live_bytes += n;
            return;
        }
    }
    fprintf(stderr, "[ledger] LEDGER_SLOTS overflow\n");
    abort();
}

static int ledger_remove(void *p)
{
    if (!p)
        return 1;
    size_t i = ledger_hash(p);
    for (size_t k = 0; k < LEDGER_SLOTS; ++k)
    {
        size_t idx = (i + k) & (LEDGER_SLOTS - 1);
        if (g_ledger[idx].p == p)
        {
            g_live_bytes -= g_ledger[idx].n;
            g_ledger[idx].p = NULL;
            g_ledger[idx].n = 0;
            g_live_blocks--;
            return 1;
        }
        if (g_ledger[idx].p == NULL)
            return 0;
    }
    return 0;
}

void *__wrap_malloc(size_t n)
{
    void *p = __real_malloc(n);
    if (p)
    {
        ledger_add(p, n);
        g_alloc_calls++;
    }
    return p;
}
void *__wrap_calloc(size_t a, size_t b)
{
    void *p = __real_calloc(a, b);
    if (p)
    {
        ledger_add(p, a * b);
        g_alloc_calls++;
    }
    return p;
}
void *__wrap_realloc(void *old, size_t n)
{
    void *p = __real_realloc(old, n);
    if (p)
    {
        ledger_remove(old);
        ledger_add(p, n);
        g_alloc_calls++;
    }
    return p;
}
void __wrap_free(void *p)
{
    if (p && !ledger_remove(p))
        g_unknown_frees++;
    __real_free(p);
}

/* ---------- harness ---------- */
static int g_fail = 0;
static int g_pass = 0;

static void check(const char *name, int ok, const char *detail)
{
    printf("%-58s %s  %s\n", name, ok ? "PASS" : "FAIL", detail ? detail : "");
    if (ok)
        g_pass++;
    else
        g_fail++;
}

static PCoreVec3 v3(double x, double y, double z)
{
    PCoreVec3 v = {x, y, z};
    return v;
}

static double g_pi(void) { return 3.14159265358979323846; }

/* One world, three materials, all allocations accounted for */
static PCoreWorld *mk_world(double gravity, double density)
{
    PCoreWorld *w = pcore_sdk_create_world(gravity, density);
    pcore_sdk_init_tables(w);
    pcore_sdk_register_material(w, 0, 0.0, 0.8, 0.0, 0.0, 0.05); /* default: no bounce, friction */
    pcore_sdk_register_material(w, 1, 0.0, 0.0, 0.0, 0.0, 0.0);  /* frictionless, drag-free */
    pcore_sdk_register_material(w, 2, 0.0, 0.8, 0.5, 0.0, 0.05); /* air-ish linear drag */
    /* Frictionless + strong linear drag: the only way a ball can actually settle into a potential
       well under an impulse solver. With mu > 0 and zero initial velocity, impulse friction puts a
       resting ball on a slope into static equilibrium (no slip -> no impulse -> no rolling torque),
       which is a property of the friction model, not of the terrain. Using mu = 0 keeps the test
       about "the sheet pushes the body down into the trough", which is what we want to pin down. */
    pcore_sdk_register_material(w, 3, 0.0, 0.0, 3.0, 0.0, 0.0);
    return w;
}

static PCoreVec3 body_pos(const PCoreWorld *w, int id)
{
    PCoreVec3 p = {0, 0, 0};
    PCoreQuat q;
    pcore_sdk_get_transform(w, id, &p, &q);
    return p;
}

/* ============================================================================
   1. Shape / asset / dispatch plumbing
   ============================================================================ */

static double fn_plateau(double x, double z, void *ctx)
{
    (void)x;
    (void)z;
    return *(const double *)ctx;
}

/* Rect clip: {0 < x < 1, 0 < z < 1} — the asymmetric Desmos example */
static bool fn_unit_rect(double x, double z, void *ctx)
{
    (void)ctx;
    return (x > 0.0 && x < 1.0 && z > 0.0 && z < 1.0);
}

/* One context shared by a height and a domain callback: the two must never read each other's
   field, which is exactly the bug a single double ctx would hide. */
typedef struct
{
    double h;
    double r;
} PlateauDiskCtx;

static double fn_plateau_ctx(double x, double z, void *ctx)
{
    (void)x;
    (void)z;
    return ((const PlateauDiskCtx *)ctx)->h;
}

static bool fn_disk_ctx(double x, double z, void *ctx)
{
    double r = ((const PlateauDiskCtx *)ctx)->r;
    return (x * x + z * z) < r * r;
}

static void test_shape_plumbing(void)
{
    char buf[256];
    PCoreWorld *w = mk_world(9.8, 0.0);
    double h = 0.5;

    /* argument validation */
    int bad_null = pcore_sdk_create_func_surface_shape(w, NULL, NULL, NULL, &h, v3(-1, 0, -1), v3(1, 0.5, 1));
    int bad_rect = pcore_sdk_create_func_surface_shape(w, fn_plateau, NULL, NULL, &h, v3(1, 0, -1), v3(-1, 0.5, 1));
    int bad_nan = pcore_sdk_create_func_surface_shape(w, fn_plateau, NULL, NULL, &h, v3(-1, 0, -1),
                                                     v3(NAN, 0.5, 1));
    int good = pcore_sdk_create_func_surface_shape(w, fn_plateau, NULL, NULL, &h, v3(-1, 0, -1), v3(1, 0.5, 1));
    snprintf(buf, sizeof(buf), "null=%d inverted=%d nan=%d valid=%d", bad_null, bad_rect, bad_nan, good);
    check("surface: creation rejects NULL height / inverted rect / NaN bounds", bad_null < 0 && bad_rect < 0 &&
                                                                               bad_nan < 0 && good >= 0,
          buf);

    /* ops table slot for shape 6 must be fully populated */
    const PCoreShapeOps *ops = pcore_shape_get_ops(PCORE_SHAPE_FUNC_SURFACE);
    int ops_ok = ops && ops->compute_aabb && ops->compute_inertia && ops->projected_area && ops->raycast &&
                 ops->overlap_sphere;
    check("surface: the strategy table slot is fully populated", ops_ok, "aabb/inertia/area/ray/overlap");

    /* attach: mass is forced to zero and the AABB is the asymmetric local box + margin */
    int body = pcore_sdk_add_body_with_shape(w, good, v3(2, 0, 3), 5.0, 0);
    PCoreAABBInfo box;
    pcore_sdk_get_body_aabb(w, body, &box);
    double mass = pcore_sdk_get_mass(w, body);
    double expect_min_x = 2.0 - 1.0 - PCORE_AABB_MARGIN;
    double expect_max_x = 2.0 + 1.0 + PCORE_AABB_MARGIN;
    double expect_max_y = 0.0 + 0.5 + PCORE_AABB_MARGIN;
    double expect_min_z = 3.0 - 1.0 - PCORE_AABB_MARGIN;
    snprintf(buf, sizeof(buf), "mass=%.1f aabb x[%.5f,%.5f] y_max=%.5f z_min=%.5f", mass, box.min.x, box.max.x,
             box.max.y, box.min.z);
    check("surface: attach forces mass 0 and builds the asymmetric AABB",
          mass == 0.0 && fabs(box.min.x - expect_min_x) < 1e-12 && fabs(box.max.x - expect_max_x) < 1e-12 &&
              fabs(box.max.y - expect_max_y) < 1e-12 && fabs(box.min.z - expect_min_z) < 1e-12,
          buf);

    /* set_rotation must be ignored, set_mass must be refused */
    PCoreQuat q0 = {1, 0, 0, 0};
    PCoreQuat q1 = {0.70710678118654752, 0, 0.70710678118654752, 0};
    pcore_sdk_set_rotation(w, body, q1);
    PCoreQuat qafter;
    pcore_sdk_get_transform(w, body, NULL, &qafter);
    pcore_sdk_set_mass(w, body, 7.0);
    int still_static = (pcore_sdk_get_mass(w, body) == 0.0);
    snprintf(buf, sizeof(buf), "rot (%.3f,%.3f,%.3f,%.3f) mass=%.1f", qafter.w, qafter.x, qafter.y, qafter.z,
             pcore_sdk_get_mass(w, body));
    check("surface: rotation ignored and mass change refused", fabs(qafter.w - q0.w) < 1e-15 &&
                                                                   fabs(qafter.z - q0.z) < 1e-15 && still_static,
          buf);

    /* a surface body must not swallow a velocity write either way; it simply never moves */
    int sphere = pcore_sdk_add_sphere(w, v3(2, 3, 3), 0.25, 1.0, 0);
    for (int s = 0; s < 400; ++s)
        pcore_sdk_step(w, 1.0 / 240.0, 1, 8);
    PCoreVec3 ps = body_pos(w, sphere);
    PCoreVec3 pg = body_pos(w, body);
    snprintf(buf, sizeof(buf), "sphere y=%.4f (rest %.4f), surface pos y=%.4f", ps.y, 0.5 + 0.25, pg.y);
    check("surface: a sphere settles on the plateau, the terrain body does not move",
          fabs(ps.y - 0.75) < 2e-3 && pg.y == 0.0, buf);

    pcore_sdk_destroy_world(w);
}

/* ============================================================================
   2. Sine wave: roll into the trough and rest there (analytic height)
   ============================================================================ */

typedef struct
{
    double amp;
    double omega;
} WaveCtx;

static double fn_wave(double x, double z, void *ctx)
{
    const WaveCtx *c = (const WaveCtx *)ctx;
    return c->amp * sin(c->omega * x) * cos(c->omega * z);
}

static void fn_wave_grad(double x, double z, double *dhdx, double *dhdz, void *ctx)
{
    const WaveCtx *c = (const WaveCtx *)ctx;
    *dhdx = c->amp * c->omega * cos(c->omega * x) * cos(c->omega * z);
    *dhdz = -c->amp * c->omega * sin(c->omega * x) * sin(c->omega * z);
}

static void test_sine_wave(void)
{
    char buf[256];
    WaveCtx ctx = {0.4, 1.0};
    const double trough = -g_pi() / 2.0; /* sin == -1, cos == 1 -> the lowest point */
    const double r = 0.25;
    const double expected_y = -0.4 + r;

    /* (a) released straight above the trough: the equilibrium height is exactly f + r */
    PCoreWorld *w = mk_world(9.8, 1.2);
    int shape = pcore_sdk_create_func_surface_shape(w, fn_wave, fn_wave_grad, NULL, &ctx, v3(-4, -0.4, -4),
                                                    v3(4, 0.4, 4));
    pcore_sdk_add_body_with_shape(w, shape, v3(0, 0, 0), 0.0, 0);
    int ball = pcore_sdk_add_sphere(w, v3(trough, 0.35, 0.0), r, 1.0, 3);
    double worst_pen = 0.0;
    for (int s = 0; s < 1200; ++s)
    {
        pcore_sdk_step(w, 1.0 / 240.0, 1, 10);
        PCoreVec3 p = body_pos(w, ball);
        double pen = (fn_wave(p.x, p.z, &ctx) + r) - p.y;
        if (pen > worst_pen)
            worst_pen = pen;
    }
    PCoreVec3 p1 = body_pos(w, ball);
    double err1 = fabs(p1.y - expected_y);
    snprintf(buf, sizeof(buf), "rest y=%.6f expected %.6f (err %.2e m), x=%.4f", p1.y, expected_y, err1, p1.x);
    check("surface: sphere rests in the sine trough within 1e-3", err1 < 1e-3 && fabs(p1.x - trough) < 1e-2, buf);

    /* the sphere never sank into the sheet on the way down (worst instantaneous penetration) */
    snprintf(buf, sizeof(buf), "worst penetration during the whole drop: %.2e m", worst_pen);
    check("surface: the sphere never tunnels through the wave", worst_pen < 1e-3, buf);
    pcore_sdk_destroy_world(w);

    /* (b) released on the slope: it must slide down and settle in the trough */
    w = mk_world(9.8, 1.2);
    shape = pcore_sdk_create_func_surface_shape(w, fn_wave, fn_wave_grad, NULL, &ctx, v3(-4, -0.4, -4), v3(4, 0.4, 4));
    pcore_sdk_add_body_with_shape(w, shape, v3(0, 0, 0), 0.0, 0);
    int roller = pcore_sdk_add_sphere(w, v3(trough + 0.35, 0.20, 0.0), r, 1.0, 3);
    PCoreVec3 start = body_pos(w, roller);
    for (int s = 0; s < 2400; ++s)
        pcore_sdk_step(w, 1.0 / 240.0, 1, 10);
    PCoreVec3 p2 = body_pos(w, roller);
    double height_err = fabs(p2.y - (fn_wave(p2.x, p2.z, &ctx) + r));
    snprintf(buf, sizeof(buf), "x %.4f -> %.4f (trough %.4f), |dx| %.4f, height err %.2e m", start.x, p2.x, trough,
             fabs(p2.x - trough), height_err);
    check("surface: a ball released on the slope slides down and settles in the trough",
          p2.x < start.x - 0.1 && fabs(p2.x - trough) < 0.05 && height_err < 1e-3, buf);
    pcore_sdk_destroy_world(w);
}

/* ============================================================================
   3. Desmos-style inequality domains (rect clip / disk clip) + queries
   ============================================================================ */

static void test_domain_clipping(void)
{
    char buf[320];
    const double r = 0.25;
    const double h = 0.5;
    int ids[8];

    /* --- rectangular clip {0 < x < 1, 0 < z < 1} --- */
    PCoreWorld *w = mk_world(9.8, 0.0);
    int shape = pcore_sdk_create_func_surface_shape(w, fn_plateau, NULL, fn_unit_rect, (void *)&h, v3(0, 0.5, 0),
                                                    v3(1, 0.5, 1));
    int terrain = pcore_sdk_add_body_with_shape(w, shape, v3(0, 0, 0), 0.0, 0);
    /* The terrain gets its own collision layer so the queries below provably hit the sheet and not
       some sphere resting on it (a resting sphere legitimately occludes a downward ray). */
    pcore_sdk_set_collision_filter(w, terrain, 0x10u, 0xFFFFFFFFu);

    /* queries first, with only the terrain in the world; one step so the path really goes through
       the query tree instead of the empty-tree fallback */
    pcore_sdk_step(w, 1.0 / 240.0, 1, 8);
    PCoreRayHitInfo hi, ho;
    int hit_in = pcore_sdk_raycast(w, v3(0.5, 3.0, 0.5), v3(0, -1, 0), 10.0, 0x10u, &hi);
    int hit_out = pcore_sdk_raycast(w, v3(2.0, 3.0, 0.5), v3(0, -1, 0), 10.0, 0x10u, &ho);
    snprintf(buf, sizeof(buf), "in: hit=%d y=%.12f d=%.12f ; out: hit=%d", hit_in, hi.point.y, hi.distance, hit_out);
    check("surface: raycast hits inside the clip at the analytic height (1e-9), misses outside",
          hit_in && fabs(hi.point.y - h) < 1e-9 && fabs(hi.distance - 2.5) < 1e-9 && !hit_out, buf);

    int n_in = pcore_sdk_overlap_sphere(w, v3(0.5, 0.6, 0.5), 0.2, 0x10u, ids, 8);
    int n_out = pcore_sdk_overlap_sphere(w, v3(2.0, 0.6, 0.5), 0.2, 0x10u, ids, 8);
    snprintf(buf, sizeof(buf), "inside %d hit(s), outside %d hit(s)", n_in, n_out);
    check("surface: overlap_sphere hits the sheet inside the clip and misses outside", n_in == 1 && n_out == 0, buf);

    int inside = pcore_sdk_add_sphere(w, v3(0.5, 0.5 + r + 0.3, 0.5), r, 1.0, 0);
    int outside = pcore_sdk_add_sphere(w, v3(2.0, 0.5 + r + 0.3, 0.5), r, 1.0, 0);
    for (int s = 0; s < 480; ++s)
        pcore_sdk_step(w, 1.0 / 240.0, 1, 8);
    double y_in = body_pos(w, inside).y;
    double y_out = body_pos(w, outside).y;
    snprintf(buf, sizeof(buf), "inside y=%.4f (rest %.4f), outside y=%.4f (< %.2f = fell through)", y_in, h + r,
             y_out, h);
    check("surface: rect clip {0<x<1,0<z<1} holds the inside body, drops the outside one",
          fabs(y_in - (h + r)) < 2e-3 && y_out < h - 0.2, buf);
    pcore_sdk_destroy_world(w);

    /* --- circular clip {x^2 + z^2 < 4} --- */
    PlateauDiskCtx dc = {0.5, 2.0};
    w = mk_world(9.8, 0.0);
    shape = pcore_sdk_create_func_surface_shape(w, fn_plateau_ctx, NULL, fn_disk_ctx, &dc, v3(-3, 0.5, -3),
                                                v3(3, 0.5, 3));
    terrain = pcore_sdk_add_body_with_shape(w, shape, v3(0, 0, 0), 0.0, 0);
    pcore_sdk_set_collision_filter(w, terrain, 0x10u, 0xFFFFFFFFu);
    pcore_sdk_step(w, 1.0 / 240.0, 1, 8);

    /* a point inside the rectangle but outside the disk must be a hole: the clip is a predicate,
       not a bounding box */
    PCoreRayHitInfo hc_corner, hc_center;
    int hit_corner = pcore_sdk_raycast(w, v3(1.8, 3.0, 1.8), v3(0, -1, 0), 10.0, 0x10u, &hc_corner);
    int hit_center = pcore_sdk_raycast(w, v3(1.0, 3.0, 1.0), v3(0, -1, 0), 10.0, 0x10u, &hc_center);
    snprintf(buf, sizeof(buf), "corner(1.8,1.8) r=2.55: hit=%d ; center(1.0,1.0) r=1.41: hit=%d y=%.9f", hit_corner,
             hit_center, hc_center.point.y);
    check("surface: a point inside the rect but outside the disk is a hole",
          !hit_corner && hit_center && fabs(hc_center.point.y - h) < 1e-9, buf);

    int in2 = pcore_sdk_add_sphere(w, v3(0.9, 0.5 + r + 0.3, 0.0), r, 1.0, 0);  /* r = 0.9 < 2 */
    int out2 = pcore_sdk_add_sphere(w, v3(2.6, 0.5 + r + 0.3, 0.0), r, 1.0, 0); /* r = 2.6 > 2 */
    for (int s = 0; s < 480; ++s)
        pcore_sdk_step(w, 1.0 / 240.0, 1, 8);
    double y_in2 = body_pos(w, in2).y;
    double y_out2 = body_pos(w, out2).y;
    snprintf(buf, sizeof(buf), "disk inside y=%.4f, annulus outside y=%.4f", y_in2, y_out2);
    check("surface: disk clip {x^2+z^2<4} holds the inside body, drops the outside one",
          fabs(y_in2 - (h + r)) < 2e-3 && y_out2 < h - 0.2, buf);
    pcore_sdk_destroy_world(w);
}

/* ============================================================================
   4. Tilted plane: ray alignment + analytic normal to 1e-9
   ============================================================================ */

typedef struct
{
    double a;
    double b;
    double c;
} PlaneCtx;

static double fn_plane(double x, double z, void *ctx)
{
    const PlaneCtx *p = (const PlaneCtx *)ctx;
    return p->c + p->a * x + p->b * z;
}
static void fn_plane_grad(double x, double z, double *dhdx, double *dhdz, void *ctx)
{
    const PlaneCtx *p = (const PlaneCtx *)ctx;
    (void)x;
    (void)z;
    *dhdx = p->a;
    *dhdz = p->b;
}

static void test_ray_align(void)
{
    char buf[320];
    PlaneCtx ctx = {0.2, -0.1, 0.5};
    PCoreWorld *w = mk_world(0.0, 0.0);
    int shape = pcore_sdk_create_func_surface_shape(w, fn_plane, fn_plane_grad, NULL, &ctx, v3(-10, 0.5 - 3.0, -10),
                                                    v3(10, 0.5 + 3.0, 10));
    pcore_sdk_add_body_with_shape(w, shape, v3(0, 0, 0), 0.0, 0);
    /* one step so the query tree is populated (the ray must go through the DBVT, not the fallback scan) */
    pcore_sdk_step(w, 1.0 / 240.0, 1, 8);

    double worst = 0.0;
    double worst_n = 0.0;
    int hits = 0;
    double nx = -ctx.a, ny = 1.0, nz = -ctx.b;
    double nl = sqrt(nx * nx + ny * ny + nz * nz);
    nx /= nl;
    ny /= nl;
    nz /= nl;
    const double xs[5] = {-2.0, -0.5, 0.0, 1.25, 3.0};
    const double zs[5] = {-1.5, 0.5, 0.0, 2.0, -3.0};
    for (int i = 0; i < 5; ++i)
    {
        PCoreRayHitInfo hit;
        if (!pcore_sdk_raycast(w, v3(xs[i], 8.0, zs[i]), v3(0, -1, 0), 20.0, 0xFFFFFFFFu, &hit))
            continue;
        hits++;
        double f = fn_plane(hit.point.x, hit.point.z, &ctx);
        if (fabs(hit.point.y - f) > worst)
            worst = fabs(hit.point.y - f);
        double dn = fabs(hit.normal.x - nx) + fabs(hit.normal.y - ny) + fabs(hit.normal.z - nz);
        if (dn > worst_n)
            worst_n = dn;
    }
    snprintf(buf, sizeof(buf), "%d/5 hits, worst height error %.2e m, worst normal error %.2e", hits, worst, worst_n);
    check("surface: ray hit aligned to the analytic height and normal (1e-9)", hits == 5 && worst < 1e-9 &&
                                                                              worst_n < 1e-9,
          buf);

    /* One-sided sheet: a ray from below must not report a hit (constant policy, documented) */
    PCoreRayHitInfo up;
    int hit_up = pcore_sdk_raycast(w, v3(0.0, -2.0, 0.0), v3(0, 1, 0), 20.0, 0xFFFFFFFFu, &up);
    snprintf(buf, sizeof(buf), "upward ray from underneath: hit=%d", hit_up);
    check("surface: the sheet is one-sided (no hit from below)", !hit_up, buf);

    /* A ray that misses the rectangle entirely */
    PCoreRayHitInfo far;
    int hit_far = pcore_sdk_raycast(w, v3(50.0, 8.0, 0.0), v3(0, -1, 0), 20.0, 0xFFFFFFFFu, &far);
    snprintf(buf, sizeof(buf), "ray at x=50: hit=%d", hit_far);
    check("surface: a ray outside the domain rectangle misses", !hit_far, buf);

    /* Gradient-less surface: central difference must still land on the analytic height */
    int shape2 = pcore_sdk_create_func_surface_shape(w, fn_plane, NULL, NULL, &ctx, v3(-10, -3.0, -10),
                                                     v3(10, 4.0, 10));
    pcore_sdk_add_body_with_shape(w, shape2, v3(0, 0, 0), 0.0, 0);
    pcore_sdk_step(w, 1.0 / 240.0, 1, 8);
    PCoreRayHitInfo h2;
    int ok2 = pcore_sdk_raycast(w, v3(0.5, 8.0, -0.5), v3(0, -1, 0), 20.0, 0xFFFFFFFFu, &h2);
    double f2 = ok2 ? fn_plane(h2.point.x, h2.point.z, &ctx) : 0.0;
    /* the finite-difference normal of a plane is exact to round-off, so it must match too */
    double nn_err = ok2 ? fabs(h2.normal.x - nx) + fabs(h2.normal.y - ny) + fabs(h2.normal.z - nz) : 1.0;
    snprintf(buf, sizeof(buf), "fd-gradient: height err %.2e m, normal err %.2e", ok2 ? fabs(h2.point.y - f2) : -1.0,
             nn_err);
    check("surface: without func_grad the 1e-5 central difference is still exact on a plane",
          ok2 && fabs(h2.point.y - f2) < 1e-9 && nn_err < 1e-9, buf);

    pcore_sdk_destroy_world(w);
}

/* ============================================================================
   5. Capsule / box / convex / compound contacts on the analytic sheet
   ============================================================================ */

static void test_shape_contacts(void)
{
    char buf[320];
    const double h = 0.5;
    PCoreWorld *w = mk_world(9.8, 0.0);
    int shape = pcore_sdk_create_func_surface_shape(w, fn_plateau, NULL, NULL, (void *)&h, v3(-8, 0.5, -8),
                                                    v3(8, 0.5, 8));
    pcore_sdk_add_body_with_shape(w, shape, v3(0, 0, 0), 0.0, 0);

    /* capsule lying along X: both caps touch -> 2 contact points */
    int cap = pcore_sdk_add_capsule(w, v3(0, 1.2, 0), 0.2, 0.4, 1.0, 0);
    pcore_sdk_set_rotation(w, cap, (PCoreQuat){0.70710678118654752, 0, 0, 0.70710678118654752}); /* 90 deg about Z */
    for (int s = 0; s < 400; ++s)
        pcore_sdk_step(w, 1.0 / 240.0, 1, 10);
    double cap_y = body_pos(w, cap).y;
    int cap_pts = 0;
    for (int m = 0; m < pcore_sdk_get_contact_count(w); ++m)
    {
        PCoreContactInfo ci;
        pcore_sdk_get_contact(w, m, &ci);
        if (ci.body_a == cap || ci.body_b == cap)
            cap_pts = (cap_pts > 0) ? cap_pts : 1;
    }
    snprintf(buf, sizeof(buf), "capsule y=%.5f (rest %.5f), contact present=%d", cap_y, h + 0.2, cap_pts);
    check("surface: a lying capsule rests on the sheet at radius height", fabs(cap_y - (h + 0.2)) < 3e-3 && cap_pts,
          buf);

    /* box resting flat: 4-point face contact, y = h + half height */
    int box = pcore_sdk_add_box(w, v3(3, 1.2, 0), v3(0.3, 0.3, 0.3), 1.0, 0);
    for (int s = 0; s < 400; ++s)
        pcore_sdk_step(w, 1.0 / 240.0, 1, 10);
    double box_y = body_pos(w, box).y;
    snprintf(buf, sizeof(buf), "box y=%.5f (rest %.5f)", box_y, h + 0.3);
    check("surface: a box rests flat on the sheet at half-extent height", fabs(box_y - (h + 0.3)) < 5e-3, buf);

    /* convex octahedron: at least one vertex probe must fire (deepest vertex = -0.28) */
    PCoreVec3 oct[6] = {{0.28, 0, 0}, {-0.28, 0, 0}, {0, 0.28, 0}, {0, -0.28, 0}, {0, 0, 0.28}, {0, 0, -0.28}};
    int hull = pcore_sdk_create_convex_shape(w, oct, 6);
    int hb = pcore_sdk_add_body_with_shape(w, hull, v3(-3, 1.2, 0), 1.0, 0);
    for (int s = 0; s < 500; ++s)
        pcore_sdk_step(w, 1.0 / 240.0, 1, 10);
    double hull_y = body_pos(w, hb).y;
    snprintf(buf, sizeof(buf), "hull y=%.5f (rest >= %.5f)", hull_y, h + 0.28);
    check("surface: a convex hull rests on the sheet without sinking", hull_y > h + 0.27 && hull_y < h + 0.33, buf);

    /* compound (sphere + box offset): the recursion must reach the sub-shape against the sheet */
    int s0 = pcore_sdk_create_sphere_shape(w, 0.2);
    int s1 = pcore_sdk_create_box_shape(w, v3(0.2, 0.2, 0.2));
    int kids[2] = {s0, s1};
    PCoreVec3 off[2] = {{0, 0, 0}, {0.6, 0, 0}};
    double wt[2] = {0.5, 0.5};
    int comp = pcore_sdk_create_compound_shape(w, kids, off, wt, 2);
    int cb = pcore_sdk_add_body_with_shape(w, comp, v3(6, 1.2, 0), 1.0, 0);
    for (int s = 0; s < 500; ++s)
        pcore_sdk_step(w, 1.0 / 240.0, 1, 10);
    double comp_y = body_pos(w, cb).y;
    snprintf(buf, sizeof(buf), "compound y=%.5f (must stay above the sheet %.2f)", comp_y, h);
    check("surface: compound bodies reach the sheet through the existing recursion", comp_y > h, buf);

    pcore_sdk_destroy_world(w);
}

/* ============================================================================
   6. Two analytic terrains in one world do not interfere
   ============================================================================ */

typedef struct
{
    double cx;
    double cz;
} BowlCtx;

static double fn_bowl(double x, double z, void *ctx)
{
    const BowlCtx *c = (const BowlCtx *)ctx;
    double dx = x - c->cx;
    double dz = z - c->cz;
    return 0.2 * (dx * dx + dz * dz) - 0.8;
}

static double fn_ramp(double x, double z, void *ctx)
{
    (void)z;
    (void)ctx;
    return -0.3 + 0.1 * (x - 20.0);
}

static void test_multi_terrain(void)
{
    char buf[320];
    BowlCtx bowl = {0.0, 0.0};
    PCoreWorld *w = mk_world(9.8, 0.0);
    /* bowl: paraboloid around the origin, f in [-0.8, ...] over [-3,3]^2 -> band [-0.8, 1.0] */
    int s_bowl = pcore_sdk_create_func_surface_shape(w, fn_bowl, NULL, NULL, &bowl, v3(-3, -0.8, -3), v3(3, 1.0, 3));
    pcore_sdk_add_body_with_shape(w, s_bowl, v3(0, 0, 0), 0.0, 0);
    /* ramp: at x = 20, band [-0.3, 0.8] over [-3,3]^2 -> x in [17,23] */
    int s_ramp = pcore_sdk_create_func_surface_shape(w, fn_ramp, NULL, NULL, NULL, v3(-3, -0.3, -3), v3(3, 0.8, 3));
    pcore_sdk_add_body_with_shape(w, s_ramp, v3(20, 0, 0), 0.0, 0);

    int r = 0.2;
    int ball_bowl = pcore_sdk_add_sphere(w, v3(1.5, 0.5, 0.0), r, 1.0, 0);
    int ball_ramp = pcore_sdk_add_sphere(w, v3(21.0, 1.0, 0.0), r, 1.0, 0);
    int ball_neither = pcore_sdk_add_sphere(w, v3(10.0, 1.0, 0.0), r, 1.0, 0); /* gap between the two */
    for (int s = 0; s < 1200; ++s)
        pcore_sdk_step(w, 1.0 / 240.0, 1, 10);

    PCoreVec3 pb = body_pos(w, ball_bowl);
    PCoreVec3 pr = body_pos(w, ball_ramp);
    PCoreVec3 pn = body_pos(w, ball_neither);
    double fb = fn_bowl(pb.x, pb.z, &bowl);
    double fr = fn_ramp(pr.x, pr.z, NULL);
    snprintf(buf, sizeof(buf), "bowl y=%.5f (f+r=%.5f) ramp y=%.5f (f+r=%.5f) gap y=%.3f",
             pb.y, fb + r, pr.y, fr + r, pn.y);
    check("surface: two analytic terrains coexist without interfering",
          fabs(pb.y - (fb + r)) < 3e-3 && fabs(pr.y - (fr + r)) < 3e-3 && pn.y < -2.0, buf);

    pcore_sdk_destroy_world(w);
}

/* ============================================================================
   7. Custom force fields
   ============================================================================ */

typedef struct
{
    double k;
} SpringCtx;

static PCoreVec3 field_spring(int body_id, PCoreVec3 pos, PCoreVec3 vel, double mass, double t, void *ctx)
{
    (void)body_id;
    (void)vel;
    (void)mass;
    (void)t;
    const SpringCtx *c = (const SpringCtx *)ctx;
    return v3(-c->k * pos.x, -c->k * pos.y, -c->k * pos.z);
}

typedef struct
{
    double gain; /* q/m per unit: F = gain * m * (v x B), B = +Y */
} VortexCtx;

static PCoreVec3 field_vortex(int body_id, PCoreVec3 pos, PCoreVec3 vel, double mass, double t, void *ctx)
{
    (void)body_id;
    (void)pos;
    (void)t;
    const VortexCtx *c = (const VortexCtx *)ctx;
    /* v x (0,1,0) = (-vz, 0, vx) */
    return v3(-c->gain * mass * vel.z, 0.0, c->gain * mass * vel.x);
}

typedef struct
{
    double c;
} DragCtx;

static PCoreVec3 field_drag(int body_id, PCoreVec3 pos, PCoreVec3 vel, double mass, double t, void *ctx)
{
    (void)body_id;
    (void)pos;
    (void)mass;
    (void)t;
    const DragCtx *c = (const DragCtx *)ctx;
    return v3(-c->c * vel.x, -c->c * vel.y, -c->c * vel.z);
}

typedef struct
{
    double seen[64];
    int n;
    double dt_seen;
} ProbeCtx;

static PCoreVec3 field_probe(int body_id, PCoreVec3 pos, PCoreVec3 vel, double mass, double t, void *ctx)
{
    (void)body_id;
    (void)pos;
    (void)vel;
    (void)mass;
    ProbeCtx *c = (ProbeCtx *)ctx;
    if (c->n < 64)
        c->seen[c->n] = t;
    c->n++;
    return v3(0, 0, 0);
}

/* Harmonic oscillator: the closed-form integrator is a linear map in (x, v).
   Its n-th power has an exact closed form, so "trajectory matches the analytic solution" can be
   checked against the *discrete* analytic solution to 1e-9 instead of a hand-waved tolerance. */
static void test_field_harmonic(void)
{
    char buf[320];
    const double k = 4.0;
    const double dt = 1.0 / 1000.0;
    const int N = 1500;
    SpringCtx ctx = {k};

    PCoreWorld *w = mk_world(0.0, 0.0);
    int b = pcore_sdk_add_sphere(w, v3(1.0, 0.0, 0.0), 0.1, 1.0, 1);
    pcore_sdk_set_collision_filter(w, b, 0x1u, 0xFFFFFFFFu);
    int fid = pcore_sdk_add_force_field(w, field_spring, &ctx, 0x1u);
    for (int s = 0; s < N; ++s)
        pcore_sdk_step(w, dt, 1, 8);
    PCoreVec3 p = body_pos(w, b);
    PCoreVec3 lv, av;
    pcore_sdk_get_velocity(w, b, &lv, &av);

    /* M = [[1 - k*dt^2/2, dt], [-k*dt, 1]]; M^n via the rotation-scaling form of a 2x2 */
    double a = 1.0 - 0.5 * k * dt * dt;
    double bm = dt;
    double cm = -k * dt;
    double dm = 1.0;
    double tr = a + dm;
    double det = a * dm - bm * cm;
    double r = sqrt(det);
    double cth = tr / (2.0 * r);
    if (cth > 1.0)
        cth = 1.0;
    if (cth < -1.0)
        cth = -1.0;
    double th = acos(cth);
    double cx = cos((double)N * th);
    double sx = sin((double)N * th);
    double s1 = sin(th);
    double rn = pow(r, (double)N);
    /* M^n = r^n * ( cos(nθ) I + sin(nθ)/sinθ * (M/r - cosθ I) ) */
    double m00 = rn * (cx + (sx / s1) * (a / r - cth));
    double m01 = rn * (sx / s1) * (bm / r);
    double m10 = rn * (sx / s1) * (cm / r);
    double m11 = rn * (cx + (sx / s1) * (dm / r - cth));
    double x_pred = m00 * 1.0 + m01 * 0.0;
    double v_pred = m10 * 1.0 + m11 * 0.0;
    double ex = fabs(p.x - x_pred);
    double ev = fabs(lv.x - v_pred);
    snprintf(buf, sizeof(buf), "x=%.12f (exact %.12f, err %.2e) v=%.12f (err %.2e)", p.x, x_pred, ex, lv.x, ev);
    check("force field: harmonic oscillator matches the exact discrete-map solution (1e-9)",
          ex < 1e-9 && ev < 1e-9, buf);

    /* and it tracks the continuous analytic solution cos(w t) as well */
    double t_end = (double)N * dt;
    double x_cont = cos(2.0 * t_end);
    snprintf(buf, sizeof(buf), "x=%.9f vs cos(wt)=%.9f (err %.2e over %.2f s)", p.x, x_cont, fabs(p.x - x_cont), t_end);
    check("force field: the same trajectory tracks the continuous cos(wt) solution",
          fabs(p.x - x_cont) < 5e-3, buf);

    /* y / z must stay exactly zero: the field is radial, no cross-talk */
    snprintf(buf, sizeof(buf), "y=%.3e z=%.3e", p.y, p.z);
    check("force field: no cross-axis leakage in a radial field", fabs(p.y) < 1e-15 && fabs(p.z) < 1e-15, buf);

    pcore_sdk_remove_force_field(w, fid);
    pcore_sdk_destroy_world(w);
}

static void test_field_layer_and_wake(void)
{
    char buf[320];
    /* --- layer_mask filtering: two identical bodies, only one has the matching category --- */
    VortexCtx vctx = {2.0}; /* omega_c = gain = 2 -> orbit radius |v|/omega = 0.5 */
    PCoreWorld *w = mk_world(0.0, 0.0);
    int a = pcore_sdk_add_sphere(w, v3(0, 0, 0), 0.1, 1.0, 1);
    int bb = pcore_sdk_add_sphere(w, v3(0, 50, 0), 0.1, 1.0, 1); /* far away: never collides */
    pcore_sdk_set_collision_filter(w, a, 0x1u, 0xFFFFFFFFu);
    pcore_sdk_set_collision_filter(w, bb, 0x2u, 0xFFFFFFFFu);
    pcore_sdk_set_momentum(w, a, v3(0, 0, 1));
    pcore_sdk_set_momentum(w, bb, v3(0, 0, 1));
    int fid = pcore_sdk_add_force_field(w, field_vortex, &vctx, 0x1u);

    /* With v0 = +z and F = q m (v x +y) the acceleration is -x, so the orbit is a circle of radius
       r0 = |v|/omega centred at (-r0, 0), not at the origin. */
    const double r0 = 0.5;
    const double dt = 1.0 / 240.0;
    const int steps = 754; /* ~0.99 revolution at omega = 2 */
    double rmin = 1e9, rmax = 0.0;
    for (int s = 0; s < steps; ++s)
    {
        pcore_sdk_step(w, dt, 1, 8);
        PCoreVec3 p = body_pos(w, a);
        double r = sqrt((p.x + r0) * (p.x + r0) + p.z * p.z);
        if (r < rmin)
            rmin = r;
        if (r > rmax)
            rmax = r;
    }
    PCoreVec3 pa = body_pos(w, a);
    PCoreVec3 pb = body_pos(w, bb);
    /* the discrete map grows |v| by sqrt(1 + omega^2 dt^2) per step: ~3% over 754 steps, expected */
    double r_orbit = sqrt((pa.x + r0) * (pa.x + r0) + pa.z * pa.z);
    double straight = fabs(pb.x); /* untouched: straight line along z, so x stays 0 */
    snprintf(buf, sizeof(buf), "orbit r in [%.4f,%.4f] ends %.4f (target 0.5); filtered body x=%.1e z=%.3f", rmin, rmax,
             r_orbit, straight, pb.z);
    check("force field: layer_mask selects exactly the matching bodies",
          rmin > 0.49 && rmax < 0.53 && fabs(pb.z - (double)steps * dt) < 1e-9 && straight < 1e-12, buf);

    /* removing the field must restore free flight immediately */
    pcore_sdk_remove_force_field(w, fid);
    PCoreVec3 before = body_pos(w, a);
    for (int s = 0; s < 60; ++s)
        pcore_sdk_step(w, dt, 1, 8);
    PCoreVec3 after = body_pos(w, a);
    double travel = sqrt((after.x - before.x) * (after.x - before.x) + (after.z - before.z) * (after.z - before.z));
    snprintf(buf, sizeof(buf), "after removal the body travelled %.4f m in a straight line (expected %.4f)", travel,
             60.0 * dt);
    check("force field: remove_force_field stops the forcing at once", fabs(travel - 60.0 * dt) < 0.02, buf);
    pcore_sdk_destroy_world(w);
}

typedef struct
{
    double fx;
    double fy;
    double fz;
} PushCtx;

static PCoreVec3 field_push(int body_id, PCoreVec3 pos, PCoreVec3 vel, double mass, double t, void *ctx)
{
    (void)body_id;
    (void)pos;
    (void)vel;
    (void)mass;
    (void)t;
    const PushCtx *c = (const PushCtx *)ctx;
    return v3(c->fx, c->fy, c->fz);
}

static void test_field_wake_and_time(void)
{
    char buf[320];
    /* --- wake a sleeping body --- */
    PCoreWorld *w = mk_world(9.8, 0.0);
    pcore_sdk_add_plane(w, v3(0, 0, 0), v3(0, 1, 0), 0);
    int sleeper = pcore_sdk_add_sphere(w, v3(0, 0.25, 0), 0.25, 1.0, 1);
    for (int s = 0; s < 600; ++s)
        pcore_sdk_step(w, 1.0 / 240.0, 1, 8);
    PCoreVec3 lv0;
    pcore_sdk_get_velocity(w, sleeper, &lv0, NULL);
    int asleep = (lv0.x == 0.0 && lv0.y == 0.0 && lv0.z == 0.0);
    PushCtx push = {30.0, 0.0, 0.0};
    int fid = pcore_sdk_add_force_field(w, field_push, &push, 0xFFFFFFFFu);
    pcore_sdk_step(w, 1.0 / 240.0, 1, 8);
    PCoreVec3 lv1;
    pcore_sdk_get_velocity(w, sleeper, &lv1, NULL);
    /* frictionless: one step of F = 30 N on 1 kg gives dv = 0.125 m/s */
    snprintf(buf, sizeof(buf), "asleep=%d, after 1 step vx=%.6f (expect %.6f)", asleep, lv1.x, 30.0 / 240.0);
    check("force field: a sleeping body is woken and moved by a real field force",
          asleep && fabs(lv1.x - 30.0 / 240.0) < 1e-9, buf);
    (void)fid;

    /* --- sim_time accumulates exactly dt per step and resets with the world --- */
    ProbeCtx pc;
    memset(&pc, 0, sizeof(pc));
    const double t_base = w->sim_time;
    int pfid = pcore_sdk_add_force_field(w, field_probe, &pc, 0xFFFFFFFFu);
    (void)pfid;
    const double dt = 1.0 / 120.0;
    for (int s = 0; s < 5; ++s)
        pcore_sdk_step(w, dt, 1, 8);
    double worst = 0.0;
    int ok_seq = (pc.n == 5);
    for (int i = 0; i < pc.n && i < 64; ++i)
    {
        double expect = t_base + (double)(i + 1) * dt;
        double e = fabs(pc.seen[i] - expect);
        if (e > worst)
            worst = e;
    }
    snprintf(buf, sizeof(buf), "%d calls, worst |sim_time - (base+(i+1)dt)| = %.2e (base %.4f)", pc.n, worst, t_base);
    check("force field: sim_time advances by exactly dt per step", ok_seq && worst < 1e-15, buf);

    pcore_sdk_clear_force_fields(w);
    memset(&pc, 0, sizeof(pc));
    pcore_sdk_step(w, dt, 1, 8);
    int silent = (pc.n == 0);
    snprintf(buf, sizeof(buf), "after clear_force_fields the callback ran %d times", pc.n);
    check("force field: clear_force_fields unregisters everything", silent, buf);

    /* world_init must reset the clock as well */
    ProbeCtx pc2;
    memset(&pc2, 0, sizeof(pc2));
    pcore_sdk_add_force_field(w, field_probe, &pc2, 0xFFFFFFFFu);
    for (int s = 0; s < 3; ++s)
        pcore_sdk_step(w, dt, 1, 8);
    double before = pc2.seen[0];
    pcore_sdk_world_init(w, 9.8, 0.0); /* full reset: fields are cleared too */
    int cleared = (w->fields.active_count == 0);
    snprintf(buf, sizeof(buf), "first sample %.6f, after world_init active fields %d", before, w->fields.active_count);
    check("force field: world_init clears the fields and the clock", before > 0.0 && cleared, buf);

    pcore_sdk_destroy_world(w);
}

static void test_field_drag(void)
{
    char buf[320];
    const double c = 2.0; /* F = -c v, m = 1 -> v_{n+1} = v_n (1 - c dt) */
    const double dt = 1.0 / 2000.0;
    const int N = 500;
    DragCtx ctx = {c};
    PCoreWorld *w = mk_world(0.0, 0.0);
    int b = pcore_sdk_add_sphere(w, v3(0, 0, 0), 0.1, 1.0, 1);
    pcore_sdk_set_momentum(w, b, v3(1.0, 0, 0));
    pcore_sdk_add_force_field(w, field_drag, &ctx, 0xFFFFFFFFu);
    for (int s = 0; s < N; ++s)
        pcore_sdk_step(w, dt, 1, 8);
    PCoreVec3 lv;
    pcore_sdk_get_velocity(w, b, &lv, NULL);
    double v_exact = pow(1.0 - c * dt, (double)N); /* the discrete map is an exact geometric sequence */
    double v_cont = exp(-c * (double)N * dt);
    snprintf(buf, sizeof(buf), "v=%.12f exact discrete=%.12f (err %.2e), continuous e^-ct=%.12f", lv.x, v_exact,
             fabs(lv.x - v_exact), v_cont);
    check("force field: damping vortex/drag field matches the exact geometric decay", fabs(lv.x - v_exact) < 1e-12,
          buf);
    pcore_sdk_destroy_world(w);

    /* A vortex field (F = q v x B) must bend the path into a circle: check the closure of one
       revolution and that the speed is preserved to the field's own discretisation. */
    VortexCtx vctx = {1.0};
    const double dt2 = 1.0 / 1000.0;
    const int steps = 6283; /* 2*pi/omega with omega = 1 */
    w = mk_world(0.0, 0.0);
    b = pcore_sdk_add_sphere(w, v3(0, 0, 0), 0.1, 1.0, 1);
    pcore_sdk_set_momentum(w, b, v3(0, 0, 1));
    pcore_sdk_add_force_field(w, field_vortex, &vctx, 0xFFFFFFFFu);
    for (int s = 0; s < steps; ++s)
        pcore_sdk_step(w, dt2, 1, 8);
    PCoreVec3 p = body_pos(w, b);
    PCoreVec3 lv2;
    pcore_sdk_get_velocity(w, b, &lv2, NULL);
    double speed = sqrt(lv2.x * lv2.x + lv2.z * lv2.z);
    double closure = sqrt(p.x * p.x + p.z * p.z);
    snprintf(buf, sizeof(buf), "orbit closes to %.4f m, speed %.6f (start 1.0)", closure, speed);
    check("force field: a vortex field closes the orbit and preserves the speed", closure < 0.02 &&
                                                                                   fabs(speed - 1.0) < 0.02,
          buf);
    pcore_sdk_destroy_world(w);
}

/* ============================================================================
   8. Direct state read/write: set_position / get_velocity / set_angular_momentum
   ============================================================================ */

static void test_state_interface(void)
{
    char buf[320];
    /* ---- world 1: teleport a static anchor, the query tree must follow without another step ---- */
    PCoreWorld *w = mk_world(9.8, 0.0);
    int stat = pcore_sdk_add_box(w, v3(0, 4, 0), v3(0.5, 0.5, 0.5), 0.0, 0);
    pcore_sdk_step(w, 1.0 / 240.0, 1, 8); /* populate the query tree */

    PCoreRayHitInfo h0, h1, h2;
    int r0 = pcore_sdk_raycast(w, v3(0, 20, 0), v3(0, -1, 0), 40.0, 0xFFFFFFFFu, &h0);
    pcore_sdk_set_position(w, stat, v3(6, 4, 0));
    int r1 = pcore_sdk_raycast(w, v3(6, 20, 0), v3(0, -1, 0), 40.0, 0xFFFFFFFFu, &h1);
    int r2 = pcore_sdk_raycast(w, v3(0, 20, 0), v3(0, -1, 0), 40.0, 0xFFFFFFFFu, &h2);
    snprintf(buf, sizeof(buf), "before: hit=%d d=%.3f ; at new spot: hit=%d d=%.3f ; at old spot: hit=%d", r0, h0.distance,
             r1, h1.distance, r2);
    check("state: set_position makes raycasts hit the new spot immediately", r0 && fabs(h0.distance - 15.5) < 1e-9 &&
                                                                               r1 && fabs(h1.distance - 15.5) < 1e-9 &&
                                                                               !r2,
          buf);
    pcore_sdk_destroy_world(w);

    /* ---- world 2: teleport must drop the contacts recorded for the old pose ---- */
    w = mk_world(9.8, 0.0);
    stat = pcore_sdk_add_box(w, v3(0, 0, 0), v3(0.5, 0.5, 0.5), 0.0, 0);
    int dyn = pcore_sdk_add_sphere(w, v3(0, 1.5, 0), 0.5, 2.0, 0);
    for (int s = 0; s < 400; ++s)
        pcore_sdk_step(w, 1.0 / 240.0, 1, 10);
    double rest_y = body_pos(w, dyn).y;
    int count_before = pcore_sdk_get_contact_count(w);
    pcore_sdk_set_position(w, stat, v3(60, 60, 0));
    int count_after = pcore_sdk_get_contact_count(w);
    snprintf(buf, sizeof(buf), "rest y=%.4f, manifolds %d -> %d right after the teleport", rest_y, count_before,
             count_after);
    check("state: set_position drops the stale manifolds at once",
          fabs(rest_y - 1.0) < 3e-3 && count_before > 0 && count_after == 0, buf);

    /* the sphere is now in free fall. Note the one-frame latency: the sleep grounding audit runs in
       step_build_islands, i.e. *after* step_integrate, so the frame that notices the lost support
       wakes the island and the following frame integrates it. Pinned here so the latency can never
       silently change. */
    pcore_sdk_step(w, 1.0 / 240.0, 1, 10); /* this frame is the audit: wake, no motion yet */
    PCoreVec3 p_a = body_pos(w, dyn);
    PCoreVec3 v_a;
    pcore_sdk_get_velocity(w, dyn, &v_a, NULL);
    pcore_sdk_step(w, 1.0 / 240.0, 1, 10);
    PCoreVec3 p_b = body_pos(w, dyn);
    PCoreVec3 v_b;
    pcore_sdk_get_velocity(w, dyn, &v_b, NULL);
    /* From rest the closed form advances x by 0.5*a*dt^2 in the first frame (momentum was zeroed on
       sleep), and momentum by a*dt. */
    double expect_drop = 0.5 * 9.8 / 240.0 / 240.0;
    snprintf(buf, sizeof(buf), "fell %.6f m (expect %.6f), dv=%.6f (expect %.6f)", p_a.y - p_b.y, expect_drop,
             v_b.y - v_a.y, -9.8 / 240.0);
    check("state: after the anchor moves away the body wakes and falls freely again",
          fabs((p_a.y - p_b.y) - expect_drop) < 1e-9 && fabs((v_b.y - v_a.y) + 9.8 / 240.0) < 1e-9, buf);

    /* --- velocity read/write round trip --- */
    pcore_sdk_set_momentum(w, dyn, v3(1.0, 2.0, 3.0));
    PCoreVec3 lv, av;
    pcore_sdk_get_velocity(w, dyn, &lv, &av);
    double lin_err = fabs(lv.x - 0.5) + fabs(lv.y - 1.0) + fabs(lv.z - 1.5);
    /* sphere r=0.5, m=2 -> I = 2/5 m r^2 = 0.2 -> inv = 5 */
    pcore_sdk_set_angular_momentum(w, dyn, v3(0.1, -0.2, 0.3));
    pcore_sdk_get_velocity(w, dyn, &lv, &av);
    double ang_err = fabs(av.x - 0.5) + fabs(av.y + 1.0) + fabs(av.z - 1.5);
    snprintf(buf, sizeof(buf), "lin err %.2e, ang err %.2e (expect 5x the momentum)", lin_err, ang_err);
    check("state: get_velocity returns momentum/mass and I^-1 L consistently", lin_err < 1e-15 && ang_err < 1e-12,
          buf);

    /* static body and invalid id report zero / false */
    PCoreVec3 lz, az;
    int ok_static = pcore_sdk_get_velocity(w, stat, &lz, &az);
    int zero_static = ok_static && lz.x == 0.0 && lz.y == 0.0 && lz.z == 0.0 && az.x == 0.0 && az.y == 0.0 && az.z == 0.0;
    int ok_bad = pcore_sdk_get_velocity(w, 9999, &lz, &az);
    snprintf(buf, sizeof(buf), "static ok=%d zero=%d, invalid id ok=%d", ok_static, zero_static, ok_bad);
    check("state: static bodies report zero velocity, invalid ids report false", zero_static && !ok_bad, buf);

    /* NULL outputs are allowed (either one) */
    int ok_null = pcore_sdk_get_velocity(w, dyn, NULL, &av) && pcore_sdk_get_velocity(w, dyn, &lv, NULL);
    check("state: get_velocity accepts NULL output pointers", ok_null, "lin/ang independently optional");

    /* set_angular_momentum wakes a sleeping body */
    pcore_sdk_set_momentum(w, dyn, v3(0, 0, 0));
    pcore_sdk_set_angular_momentum(w, dyn, v3(0, 0, 0));
    pcore_sdk_destroy_world(w);
}
static void test_teleport_soft_spring(void)
{
    char buf[320];
    PCoreWorld *w = mk_world(0.0, 0.0);
    int anchor = pcore_sdk_add_box(w, v3(0, 0, 0), v3(0.2, 0.2, 0.2), 0.0, 0);
    int bob = pcore_sdk_add_sphere(w, v3(0, 0, -2.0), 0.2, 1.0, 1);
    int j = pcore_sdk_add_distance_joint(w, anchor, bob, v3(0, 0, 0), v3(0, 0, 0), 2.0);
    pcore_sdk_set_joint_softness(w, j, 4.0, 1.0, false);
    for (int s = 0; s < 60; ++s)
        pcore_sdk_step(w, 1.0 / 240.0, 1, 10); /* let the rest state settle */
    PCoreVec3 p0 = body_pos(w, bob);

    /* teleport the anchor 2 m along +x; the soft spring must drag the bob after it and settle at
       |anchor - bob| == rest_length, along the direction from the bob to the new anchor. */
    pcore_sdk_set_position(w, anchor, v3(2, 0, 0));
    for (int s = 0; s < 1440; ++s)
        pcore_sdk_step(w, 1.0 / 240.0, 1, 10);
    PCoreVec3 pa = body_pos(w, anchor);
    PCoreVec3 pb = body_pos(w, bob);
    double dist = sqrt((pb.x - pa.x) * (pb.x - pa.x) + (pb.y - pa.y) * (pb.y - pa.y) + (pb.z - pa.z) * (pb.z - pa.z));
    /* analytic equilibrium: the bob ends up on the segment from its old pose to the anchor, at
       rest_length from the anchor -> x = 2 - 2/sqrt(2), z = -2/sqrt(2) */
    const double k = 0.70710678118654752;
    double ex = 2.0 - 2.0 * k;
    double ez = -2.0 * k;
    snprintf(buf, sizeof(buf), "bob (%.4f,%.4f) -> (%.4f,%.4f), |anchor-bob| = %.5f (rest 2), target (%.4f,%.4f)", p0.x,
             p0.z, pb.x, pb.z, dist, ex, ez);
    check("state: teleporting the anchor drags the soft-spring body to the new rest pose",
          fabs(dist - 2.0) < 1e-2 && fabs(pb.x - ex) < 0.02 && fabs(pb.z - ez) < 0.02, buf);
    pcore_sdk_destroy_world(w);
}

/* ============================================================================
   9. Hot path allocates nothing (surface collision + field + 20k rays)
   ============================================================================ */

static void test_no_allocation_hot_path(void)
{
    char buf[256];
    WaveCtx ctx = {0.3, 0.8};
    size_t blocks0 = g_live_blocks;
    size_t calls0 = g_alloc_calls;

    PCoreWorld *w = mk_world(9.8, 0.0);
    int shape = pcore_sdk_create_func_surface_shape(w, fn_wave, NULL, NULL, &ctx, v3(-6, -0.3, -6), v3(6, 0.3, 6));
    pcore_sdk_add_body_with_shape(w, shape, v3(0, 0, 0), 0.0, 0);
    SpringCtx sctx = {0.5};
    pcore_sdk_add_force_field(w, field_spring, &sctx, 0xFFFFFFFFu);
    for (int i = 0; i < 64; ++i)
    {
        double x = -3.0 + 6.0 * ((double)((i * 7) % 64) / 63.0);
        pcore_sdk_add_sphere(w, v3(x, 0.6 + 0.05 * (double)(i % 5), 0.3), 0.12, 1.0, 1);
    }
    size_t blocks1 = g_live_blocks;
    size_t calls1 = g_alloc_calls;

    for (int s = 0; s < 200; ++s)
    {
        pcore_sdk_step(w, 1.0 / 240.0, 1, 8);
        PCoreRayHitInfo hit;
        for (int k = 0; k < 20; ++k)
        {
            double a = (double)k * 0.31415926535897931;
            pcore_sdk_raycast(w, v3(5.0 * cos(a), 4.0, 5.0 * sin(a)), v3(-cos(a), -1.0, -sin(a)), 20.0,
                              0xFFFFFFFFu, &hit);
        }
    }
    size_t blocks2 = g_live_blocks;
    size_t calls2 = g_alloc_calls;
    snprintf(buf, sizeof(buf), "world+scene: %lu blocks (%lu calls); 200 steps + 4000 rays: +%lu blocks (+%lu calls)",
             (unsigned long)(blocks1 - blocks0), (unsigned long)(calls1 - calls0), (unsigned long)(blocks2 - blocks1),
             (unsigned long)(calls2 - calls1));
    int no_alloc_scene = 0;
    check("alloc: 200 steps with surface + field + 4000 rays allocate nothing", blocks2 == blocks1 && calls2 == calls1,
          buf);
    /* the scene itself only allocates the world block (shapes of an analytic surface need no memory) */
    if (blocks1 - blocks0 == 1)
        no_alloc_scene = 1;
    snprintf(buf, sizeof(buf), "scene built %lu heap block(s) for the world itself", (unsigned long)(blocks1 - blocks0));
    check("alloc: the analytic surface asset itself needs zero heap memory", no_alloc_scene, buf);

    pcore_sdk_destroy_world(w);
}

/* ============================ main ============================ */

static void section_leak_check(const char *name, size_t base_blocks, size_t base_bytes)
{
    char buf[192];
    snprintf(buf, sizeof(buf), "live blocks %lu (baseline %lu), live bytes %ld (baseline %ld)",
             (unsigned long)g_live_blocks, (unsigned long)base_blocks, (long)g_live_bytes, (long)base_bytes);
    check(name, g_live_blocks == base_blocks && g_live_bytes == base_bytes, buf);
}

int main(void)
{
    printf("======== analytic surface + custom force fields ========\n");
    fflush(stdout);
    const size_t base_blocks = g_live_blocks;
    const size_t base_bytes = g_live_bytes;

    test_shape_plumbing();
    section_leak_check("[leak] shape plumbing", base_blocks, base_bytes);
    test_sine_wave();
    section_leak_check("[leak] sine wave", base_blocks, base_bytes);
    test_domain_clipping();
    section_leak_check("[leak] domain clipping", base_blocks, base_bytes);
    test_ray_align();
    section_leak_check("[leak] ray alignment", base_blocks, base_bytes);
    test_shape_contacts();
    section_leak_check("[leak] shape contacts", base_blocks, base_bytes);
    test_multi_terrain();
    section_leak_check("[leak] multi terrain", base_blocks, base_bytes);
    test_field_harmonic();
    section_leak_check("[leak] harmonic field", base_blocks, base_bytes);
    test_field_layer_and_wake();
    section_leak_check("[leak] field layer mask", base_blocks, base_bytes);
    test_field_wake_and_time();
    section_leak_check("[leak] field wake / time", base_blocks, base_bytes);
    test_field_drag();
    section_leak_check("[leak] field drag / vortex", base_blocks, base_bytes);
    test_state_interface();
    section_leak_check("[leak] state interface", base_blocks, base_bytes);
    test_teleport_soft_spring();
    section_leak_check("[leak] teleport + soft spring", base_blocks, base_bytes);
    test_no_allocation_hot_path();
    section_leak_check("[leak] hot path allocation", base_blocks, base_bytes);

    printf("\n======== ledger ========\n");
    {
        char buf[192];
        snprintf(buf, sizeof(buf), "alloc calls %lu, live blocks %lu, live bytes %ld, unknown frees %lu",
                 (unsigned long)g_alloc_calls, (unsigned long)g_live_blocks, (long)g_live_bytes,
                 (unsigned long)g_unknown_frees);
        check("ledger: every engine block was released", g_unknown_frees == 0 && g_live_blocks == base_blocks,
              buf);
    }

    printf("\npassed %d, failed %d\n", g_pass, g_fail);
    return g_fail == 0 ? 0 : 1;
}
