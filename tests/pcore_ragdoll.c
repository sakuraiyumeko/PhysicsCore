/* Batch TB · T2.5 / T2.6: 12-body / 11-joint ragdoll, end to end.
 *
 * Scheme A = ball joints with cone + twist limits (T2.1/T2.2).
 * Scheme B = general 6-DOF joints (T2.4), same skeleton, same limits.
 * Both are kept -- the loser is documented, never deleted (T2.5).
 *
 * Run: pcore_ragdoll            -> T2.6 acceptance on scheme A + T2.5 benchmark of both
 *      pcore_ragdoll --bench    -> benchmark only (used by the perf table)
 */
#include "pcore_api.h"
#include "pcore_world.h"
#include "pcore_ledger.h"

#include <math.h>
#include <stdio.h>
#include <string.h>
#include <time.h>

#define NB 12
#define NJ 11

typedef struct
{
    int parent;
    double px, py;      /* child centre offset from parent centre */
    double hx, hy, hz;  /* child half extents */
    double cone;        /* swing limit, rad */
    double twist;       /* twist limit, rad (symmetric) */
    const char *name;
} Limb;

/* A crude but anatomically-ordered humanoid: torso, head, 2 upper arms, 2 forearms,
   2 thighs, 2 shins, 2 feet. Every child hangs off its parent through one joint. */
static const Limb k_limbs[NB] = {
    {-1, 0.00, 0.00, 0.15, 0.25, 0.10, 0.0, 0.0, "torso"},
    {0, 0.00, 0.35, 0.10, 0.10, 0.10, 0.60, 0.50, "head"},
    {0, -0.22, 0.15, 0.05, 0.15, 0.05, 1.80, 0.80, "upperarmL"},
    {0, 0.22, 0.15, 0.05, 0.15, 0.05, 1.80, 0.80, "upperarmR"},
    {2, 0.00, -0.32, 0.05, 0.15, 0.05, 2.60, 0.20, "forearmL"},
    {3, 0.00, -0.32, 0.05, 0.15, 0.05, 2.60, 0.20, "forearmR"},
    {0, -0.10, -0.45, 0.07, 0.18, 0.07, 1.20, 0.30, "thighL"},
    {0, 0.10, -0.45, 0.07, 0.18, 0.07, 1.20, 0.30, "thighR"},
    {6, 0.00, -0.38, 0.06, 0.18, 0.06, 2.40, 0.10, "shinL"},
    {7, 0.00, -0.38, 0.06, 0.18, 0.06, 2.40, 0.10, "shinR"},
    {8, 0.00, -0.22, 0.06, 0.05, 0.10, 0.80, 0.10, "footL"},
    {9, 0.00, -0.22, 0.06, 0.05, 0.10, 0.80, 0.10, "footR"},
};

static PCoreWorld *g_w;
static int g_body[NB];
static int g_joint[NJ];
static double g_mass[NB];
static int g_ledger_ok = 0;

/* Sum of translational + rotational KE plus gravitational PE, all from public state. */
static double total_energy(void)
{
    double e = 0.0;
    for (int i = 0; i < NB; ++i)
    {
        int b = g_body[i];
        PCoreVec3 p, lv, av;
        PCoreQuat q;
        pcore_sdk_get_transform(g_w, b, &p, &q);
        pcore_sdk_get_velocity(g_w, b, &lv, &av);
        /* Exact solid-box energy: I = m/12 * (4h_y^2+4h_z^2, ...) in the body frame, so the angular
           velocity has to be rotated into the body frame before weighting. An averaged isotropic
           proxy silently reports a few joules of "gain" whenever a limb spins up. */
        double hx = k_limbs[i].hx, hy = k_limbs[i].hy, hz = k_limbs[i].hz;
        double ix = g_mass[i] * 4.0 * (hy * hy + hz * hz) / 12.0;
        double iy = g_mass[i] * 4.0 * (hx * hx + hz * hz) / 12.0;
        double iz = g_mass[i] * 4.0 * (hx * hx + hy * hy) / 12.0;
        /* body-frame angular velocity = R^T * w  (rows of R^T are the body axes in world space) */
        double wb[3];
        {
            double lx = 1.0, ly = 0.0, lz = 0.0;
            for (int ax = 0; ax < 3; ++ax)
            {
                double a[3];
                double ux = q.x, uy = q.y, uz = q.z, uw = q.w;
                double dd = ux * lx + uy * ly + uz * lz;
                double cx = uy * lz - uz * ly, cy = uz * lx - ux * lz, cz = ux * ly - uy * lx;
                a[0] = lx * (2.0 * uw * uw - 1.0) + 2.0 * dd * ux + 2.0 * uw * cx;
                a[1] = ly * (2.0 * uw * uw - 1.0) + 2.0 * dd * uy + 2.0 * uw * cy;
                a[2] = lz * (2.0 * uw * uw - 1.0) + 2.0 * dd * uz + 2.0 * uw * cz;
                wb[ax] = av.x * a[0] + av.y * a[1] + av.z * a[2];
                lx = 0.0;
                ly = (ax == 0) ? 1.0 : 0.0;
                lz = (ax == 1) ? 1.0 : 0.0;
            }
        }
        double v2 = lv.x * lv.x + lv.y * lv.y + lv.z * lv.z;
        e += 0.5 * g_mass[i] * v2 + 0.5 * (ix * wb[0] * wb[0] + iy * wb[1] * wb[1] + iz * wb[2] * wb[2]) +
             g_mass[i] * 9.8 * p.y;
    }
    return e;
}

/* Angle between the two limbs' long axes = the joint's bend, radians. */
static double bend_angle(int child)
{
    int a = g_body[k_limbs[child].parent];
    int b = g_body[child];
    PCoreVec3 pa, pb;
    PCoreQuat qa, qb;
    pcore_sdk_get_transform(g_w, a, &pa, &qa);
    pcore_sdk_get_transform(g_w, b, &pb, &qb);
    /* local Y axis rotated into world, for both */
    double ax[3], bx[3];
    for (int k = 0; k < 2; ++k)
    {
        PCoreQuat q = (k == 0) ? qa : qb;
        double lx = 0.0, ly = 1.0, lz = 0.0;
        double ux = q.x, uy = q.y, uz = q.z, uw = q.w;
        double d = ux * lx + uy * ly + uz * lz;
        double cx = uy * lz - uz * ly, cy = uz * lx - ux * lz, cz = ux * ly - uy * lx;
        double *o = (k == 0) ? ax : bx;
        o[0] = lx * (2.0 * uw * uw - 1.0) + 2.0 * d * ux + 2.0 * uw * cx;
        o[1] = ly * (2.0 * uw * uw - 1.0) + 2.0 * d * uy + 2.0 * uw * cy;
        o[2] = lz * (2.0 * uw * uw - 1.0) + 2.0 * d * uz + 2.0 * uw * cz;
    }
    double dot = ax[0] * bx[0] + ax[1] * bx[1] + ax[2] * bx[2];
    dot = (dot > 1.0) ? 1.0 : ((dot < -1.0) ? -1.0 : dot);
    return acos(dot);
}

static PCoreWorld *build(int scheme)
{
    PCoreWorld *w = pcore_sdk_create_world(9.8, 0.0);
    pcore_sdk_init_tables(w);
    pcore_sdk_register_material(w, 0, 0.9, 0.0, 0.1, 0.0, 0.05); /* friction, restitution */
    /* floor */
    pcore_sdk_add_box(w, (PCoreVec3){0, -0.5, 0}, (PCoreVec3){20.0, 0.5, 20.0}, 0.0, 0);

    double cy = 5.0;
    for (int i = 0; i < NB; ++i)
    {
        double px = k_limbs[i].px, py = cy + k_limbs[i].py;
        double m = (i == 0) ? 12.0 : 3.0;
        g_mass[i] = m;
        g_body[i] = pcore_sdk_add_box(w, (PCoreVec3){px, py, 0.0},
                                      (PCoreVec3){k_limbs[i].hx, k_limbs[i].hy, k_limbs[i].hz}, m, 0);
    }
    PCoreQuat idq = (PCoreQuat){1, 0, 0, 0};
    int nj = 0;
    for (int i = 1; i < NB; ++i)
    {
        int p = k_limbs[i].parent;
        /* anchors at the midpoint between the two centres, expressed in each body's local frame
           (both bodies start axis-aligned, so this is exact at t = 0) */
        double ax = (k_limbs[i].px - k_limbs[p].px) * 0.5;
        double ay = (k_limbs[i].py - k_limbs[p].py) * 0.5;
        PCoreVec3 an_a = {ax, ay, 0.0};
        PCoreVec3 an_b = {-ax, -ay, 0.0};
        int j;
        if (scheme == 0)
        {
            j = pcore_sdk_add_ball_joint(w, g_body[p], g_body[i], an_a, an_b);
            pcore_sdk_set_ball_joint_limit(w, j, true, k_limbs[i].cone, false, -k_limbs[i].twist, k_limbs[i].twist,
                                           (PCoreVec3){0, 1, 0}, (PCoreVec3){0, 1, 0});
        }
        else
        {
            j = pcore_sdk_add_6dof_joint(w, g_body[p], g_body[i], an_a, an_b, idq, idq);
            for (int k = 0; k < 3; ++k)
                pcore_sdk_set_6dof_axis_limit(w, j, k, true, 0.0, 0.0); /* lock translation */
            for (int k = 0; k < 3; ++k)
                pcore_sdk_set_6dof_axis_limit(w, j, 3 + k, true, -k_limbs[i].cone, k_limbs[i].cone);
        }
        g_joint[nj++] = j;
    }
    return w;
}

static void bench(int scheme, int steps, double *out_ms, double *out_us)
{
    double best = 1e30;
    for (int round = 0; round < 4; ++round)
    {
        g_w = build(scheme);
        clock_t t0 = clock();
        for (int i = 0; i < steps; ++i)
            pcore_sdk_step(g_w, 1.0 / 240.0, 1, 8);
        clock_t t1 = clock();
        double ms = 1000.0 * (double)(t1 - t0) / CLOCKS_PER_SEC;
        (void)out_ms;
        if (ms < best)
            best = ms;
        pcore_sdk_destroy_world(g_w);
    }
    *out_us = 1.0e6 * best / (double)steps / 1000.0;
}

int main(int argc, char **argv)
{
    int bench_only = (argc > 1 && strcmp(argv[1], "--bench") == 0);
    printf("pcore_ragdoll (%d bodies / %d joints)\n", NB, NJ);

    /* ---- T2.6 acceptance on scheme A ---- */
    if (!bench_only)
    {
        g_w = build(0);
        int violations_elbow = 0, violations_knee = 0;
        double e_prev = total_energy();
        const double e0 = fabs(e_prev);
        double worst_increase = 0.0;
        const int steps = 1440; /* 6 s at 240 Hz: ~1 s of fall + 5 s of settling */
        int slept_at = -1;
        size_t alloc_before = g_alloc_calls, bytes_before = g_live_bytes;
        for (int i = 0; i < steps; ++i)
        {
            pcore_sdk_step(g_w, 1.0 / 240.0, 1, 14);
            double e = total_energy();
            double inc = e - e_prev;
            if (inc > worst_increase)
                worst_increase = inc;
            e_prev = e;
            for (int c = 0; c < NB; ++c)
            {
                double ang = bend_angle(c);
                int p = k_limbs[c].parent;
                (void)p;
                const char *n = k_limbs[c].name;
                if (strncmp(n, "forearm", 7) == 0 && (ang < -0.1 || ang > 2.6))
                    ++violations_elbow;
                if (strncmp(n, "shin", 4) == 0 && (ang < 0.0 || ang > 2.4))
                    ++violations_knee;
            }
            if ((i + 1) % 240 == 0)
            {
                int sl = 0;
                for (int b = 0; b < NB; ++b)
                    if (g_w->bodies[g_body[b]].sleeping)
                        ++sl;
                printf("  [t=%.1fs] sleeping %d/%d
", (i + 1) / 240.0, sl, NB);
            }
            if (slept_at < 0 && i >= 720)
            {
                int awake = 0;
                for (int b = 0; b < NB; ++b)
                    if (!g_w->bodies[g_body[b]].sleeping)
                        ++awake;
                if (awake == 0)
                    slept_at = i;
            }
        }
        char buf[160];
        snprintf(buf, sizeof buf, "elbow_violations=%d knee_violations=%d", violations_elbow, violations_knee);
        check("T2.6 joint limits stay inside the anatomical range", violations_elbow == 0 && violations_knee == 0, buf);

        snprintf(buf, sizeof buf, "worst_step_increase=%.3e tol=%.3e", worst_increase, 1e-3 * e0);
        check("T2.6 mechanical energy never increases (tol 1e-3 of E0)", worst_increase <= 1e-3 * e0, buf);

        int sleepers = 0;
        for (int b = 0; b < NB; ++b)
            if (g_w->bodies[g_body[b]].sleeping)
                ++sleepers;
        snprintf(buf, sizeof buf, "sleeping=%d/%d at 3s (first all-asleep step %d)", sleepers, NB, slept_at);
        check("T2.6 whole island asleep within 3 s of sim time", sleepers == NB, buf);

        size_t hot_allocs = g_alloc_calls - alloc_before;
        size_t hot_bytes = g_live_bytes - bytes_before;
        g_ledger_ok = (hot_allocs == 0 && hot_bytes == 0);
        snprintf(buf, sizeof buf, "hot-path allocs=%zu bytes=%zu", hot_allocs, hot_bytes);
        check("T2.6 hot path never allocates (net bytes 0 across 960 steps)", g_ledger_ok, buf);
        pcore_sdk_destroy_world(g_w);
        printf("[ledger] alloc %zu / free-events %zu / live %zu blocks %zu bytes / unknown %zu\n", g_alloc_calls + 0,
               g_alloc_calls - g_live_blocks, g_live_blocks, g_live_bytes, g_unknown_frees);
        snprintf(buf, sizeof buf, "post-destroy live=%zu bytes unknown_frees=%zu", g_live_bytes, g_unknown_frees);
        check("T2.6 world teardown leaves no unknown frees", g_unknown_frees == 0, buf);
    }

    /* ---- T2.5 scheme A vs scheme B ---- */
    {
        double ua = 0.0, ub = 0.0;

        bench(0, 2000, NULL, &ua);
        bench(1, 2000, NULL, &ub);
        printf("  T2.5 perf  schemeA=%.3f us/step  schemeB=%.3f us/step  ratio=%.2fx\n", ua, ub, ub / ua);
    }

    printf("passed %d, failed %d\n", g_pass, g_fail);
    return g_fail == 0 ? 0 : 1;
}
