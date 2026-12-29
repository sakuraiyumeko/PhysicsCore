/* Batch TC acceptance: five numeric boundary fixes. Every assertion is a direct quantity. */
#include "pcore_api.h"
#include "pcore_gravity_api.h"
#include "pcore_optics_api.h"
#include "pcore_world.h"
#include "pcore_pair.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

static int g_pass = 0, g_fail = 0;
static void check(const char *n, int ok, const char *d)
{
    printf("%-58s %s  %s\n", n, ok ? "PASS" : "FAIL", d ? d : "");
    if (ok) ++g_pass; else ++g_fail;
}
static PCoreWorld *mk(double g)
{
    PCoreWorld *w = pcore_sdk_create_world(g, 0.0);
    pcore_sdk_init_tables(w);
    pcore_sdk_register_material(w, 0, 0.0, 0.9, 0.0, 0.0, 0.0);
    return w;
}

/* ---- TC1: compound contacts, bounded deepest-first retention ---- */
static void tc1_unit_68_points(void)
{
    /* 68 candidates into a 64-slot buffer, the last one deepest: the deepest point must displace the
       shallowest incumbent. Driven directly because 16 children x 4 points is the structural maximum
       and faking 17 children would index past PCoreShapeAsset::children[16] (UBSan bounds trap). */
    PCoreContactPoint cand[64];
    memset(cand, 0, sizeof cand);
    int n = 0;
    PCoreContactPoint pt;
    for (int i = 0; i < 68; ++i)
    {
        memset(&pt, 0, sizeof pt);
        pt.penetration = 0.01 + 0.001 * (double)i;
        pt.world_pt = (Vec3){(double)i, 0.0, 0.0};
        pair_push_deepest(cand, &n, &pt, 64);
    }
    double best = 0.0;
    int best_i = -1;
    for (int i = 0; i < n; ++i)
        if (cand[i].penetration > best) { best = cand[i].penetration; best_i = i; }
    const double deepest = 0.01 + 0.001 * 67.0;
    char buf[200];
    snprintf(buf, sizeof buf, "slots=%d max_pen=%.6f expect=%.6f (world x=%.0f)", n, best, deepest,
             best_i >= 0 ? cand[best_i].world_pt.x : -1.0);
    check("TC1 unit: 68th (deepest) point survives the 64-slot buffer",
          n == 64 && fabs(best - deepest) < 1e-15 &&
              (best_i >= 0 && cand[best_i].world_pt.x == 67.0), buf);
}

static void tc1_compound_e2e(void)
{
    PCoreWorld *w = mk(9.8);
    pcore_sdk_add_plane(w, (PCoreVec3){0, 0, 0}, (PCoreVec3){0, 1, 0}, 0);
    int kids[16];
    PCoreVec3 lpos[16];
    double wt[16];
    for (int i = 0; i < 16; ++i)
    {
        kids[i] = pcore_sdk_create_box_shape(w, (PCoreVec3){0.25, 0.25, 0.25});
        lpos[i] = (PCoreVec3){(double)i * 0.51, 0.0, 0.0};
        wt[i] = 1.0;
    }
    int comp = pcore_sdk_create_compound_shape(w, kids, lpos, wt, 16);
    /* bottom of every child is 0.05 m below the plane: 16 children x 4 points = exactly the cap */
    int body = pcore_sdk_add_body_with_shape(w, comp, (PCoreVec3){0, 0.20, 0}, 1.0, 0);
    pcore_sdk_step(w, 1.0 / 240.0, 1, 8);

    PCoreContactInfo ci;
    int n = pcore_sdk_get_contact_count(w);
    double best = 0.0;
    for (int i = 0; i < n; ++i)
        if (pcore_sdk_get_contact(w, i, &ci) && ci.penetration > best) best = ci.penetration;
    char buf[210];
    snprintf(buf, sizeof buf, "comp=%d body=%d mass=%.2f manifolds=%d deepest=%.6f", comp, body,
             w->bodies[body].mass, n, best);
    check("TC1 e2e: 16-child compound on a plane keeps every child's contact",
          n == 1 && best > 0.045, buf);
    pcore_sdk_destroy_world(w);
}

/* ---- TC2: polariser axis must be projected onto the wavefront plane ---- */
static void tc2_polariser_projection(void)
{
    PCoreWorld *w = mk(0.0);
    /* plane at z = 0, normal +Z, material 1 = polariser whose axis is 45 deg out of the wavefront */
    int mi = 1;
    pcore_sdk_register_material(w, mi, 0.0, 0.0, 0.0, 0.0, 0.0);
    pcore_sdk_add_plane(w, (PCoreVec3){0, 0, 0}, (PCoreVec3){0, 0, -1}, mi); /* facing the light */

    PCoreOpticsContext *o = pcore_optics_create(NULL, NULL, NULL);
    const double s = sqrt(0.5);
    pcore_optics_set_material(o, mi, OPTICS_MAT_POLARIZER, 0.0, 1.0, 0.0,
                              (PCoreVec3){s, 0.0, s}); /* 45 deg between X and Z */
    PCoreOpticsRaySeg segs[16];
    /* light travelling along +Z, linearly polarised along X */
    int n = pcore_optics_trace_beam(o, w, (PCoreVec3){0, 0, -1.0}, (PCoreVec3){0, 0, 1}, 550.0, 1.0,
                                    (PCoreVec3){1, 0, 0}, 4, segs, 16);
    double after = -1.0;
    for (int i = 0; i < n; ++i)
        if (segs[i].p0.z > 0.0 && segs[i].intensity > after) after = segs[i].intensity;
    char buf[200];
    snprintf(buf, sizeof buf, "segs=%d transmitted intensity=%.6f expect=1.0 (axis in-plane)", n, after);
    check("TC2 polariser: transmission axis projected onto the wavefront", fabs(after - 1.0) < 1e-9, buf);
    pcore_optics_destroy(o);
    pcore_sdk_destroy_world(w);
}

/* ---- TC3: TIR margin stops the grazing-angle band from transmitting ---- */
static void tc3_tir_margin(void)
{
    PCoreWorld *w = mk(0.0);
    int mi = 1;
    pcore_sdk_register_material(w, mi, 0.0, 0.0, 0.0, 0.0, 0.0);
    int box = pcore_sdk_create_box_shape(w, (PCoreVec3){5, 5, 5});
    pcore_sdk_add_body_with_shape(w, box, (PCoreVec3){0, 0, 0}, 1.0, mi);

    PCoreOpticsContext *o = pcore_optics_create(NULL, NULL, NULL);
    pcore_optics_set_environment(o, 1.0);
    pcore_optics_set_material(o, mi, OPTICS_MAT_DIELECTRIC, 0.0, 1.5, 0.0, (PCoreVec3){0, 0, 0});

    /* start inside the glass, incidence just inside the critical angle: eta^2 * sin^2 = 1 - 5e-13 */
    const double eta = 1.5;
    const double sin_t = sqrt((1.0 - 5e-13) / (eta * eta));
    const double cos_t = sqrt(1.0 - sin_t * sin_t);
    PCoreOpticsRaySeg segs[32];
    int n = pcore_optics_trace_beam(o, w, (PCoreVec3){0, 0, 0}, (PCoreVec3){sin_t, 0, cos_t}, 550.0, 1.0,
                                    (PCoreVec3){1, 0, 0}, 4, segs, 32);
    double back = 0.0, fwd = 0.0;
    for (int i = 0; i < n; ++i)
    {
        if (segs[i].p0.z >= 4.9 && segs[i].p1.z < segs[i].p0.z) back += segs[i].intensity;
        if (segs[i].p0.z >= 4.9 && segs[i].p1.z > segs[i].p0.z) fwd += segs[i].intensity;
    }
    char buf[200];
    snprintf(buf, sizeof buf, "segs=%d reflected=%.6f transmitted=%.3e", n, back, fwd);
    check("TC3 TIR: grazing band reflects (margin applied)", back > 0.9 && fwd < 1e-9, buf);
    pcore_optics_destroy(o);
    pcore_sdk_destroy_world(w);
}

/* ---- TC4: inverse-square gravity must not jump when r -> 0 with softening 0 ---- */
static double gravity_accel_at(double r)
{
    PCoreWorld *w = mk(0.0);
    pcore_sdk_add_gravity_source(w, (PCoreVec3){0, 0, 0}, 1.0);
    int b = pcore_sdk_add_sphere(w, (PCoreVec3){r, 0, 0}, 0.5, 1.0, 0);
    const double dt = 1e-6;
    pcore_sdk_step(w, dt, 1, 4);
    PCoreVec3 vl, va;
    pcore_sdk_get_velocity(w, b, &vl, &va);
    pcore_sdk_destroy_world(w);
    return fabs(vl.x) / dt;
}

static void tc4_gravity_softening(void)
{
    const double a1 = gravity_accel_at(9e-7);
    const double a2 = gravity_accel_at(1e-6);
    char buf[200];
    const double ratio = (a1 > 0.0) ? a2 / a1 : 0.0;
    snprintf(buf, sizeof buf, "a(9e-7)=%.6e  a(1e-6)=%.6e  ratio=%.3f (want ~1, no cliff)", a1, a2, ratio);
    check("TC4 gravity: acceleration is continuous through r ~ 1e-6",
          a1 > 0.0 && ratio > 0.5 && ratio < 2.0, buf);
}

/* ---- TC5: quadratic drag with a tiny force must not produce Inf/NaN ---- */
static void tc5_drag_tiny_force(void)
{
    PCoreWorld *w = pcore_sdk_create_world(0.0, 1.0); /* medium density 1 */
    pcore_sdk_init_tables(w);
    pcore_sdk_register_material(w, 0, 0.0, 0.0, 0.0, 1.0, 0.0); /* pure quadratic drag */
    int b = pcore_sdk_add_sphere(w, (PCoreVec3){0, 0, 0}, 0.5, 1.0, 0);
    int ok = 1;
    char buf[200];
    for (int i = 0; i < 64; ++i)
    {
        pcore_sdk_apply_force(w, b, (PCoreVec3){1e-300, 0, 0}, (PCoreVec3){0, 0, 0});
        pcore_sdk_step(w, 0.5, 1, 4);
        PCoreVec3 p, lv, av;
        PCoreQuat q;
        pcore_sdk_get_transform(w, b, &p, &q);
        pcore_sdk_get_velocity(w, b, &lv, &av);
        if (!isfinite(p.x) || !isfinite(lv.x)) { ok = 0; break; }
    }
    PCoreVec3 p, lv, av;
    PCoreQuat q;
    pcore_sdk_get_transform(w, b, &p, &q);
    pcore_sdk_get_velocity(w, b, &lv, &av);
    snprintf(buf, sizeof buf, "x=%.6e v=%.6e finite=%d", p.x, lv.x, ok);
    check("TC5 drag: tiny force keeps the closed form finite", ok && isfinite(p.x), buf);
    pcore_sdk_destroy_world(w);
}

int main(void)
{
    tc1_unit_68_points();
    tc1_compound_e2e();
    tc2_polariser_projection();
    tc3_tir_margin();
    tc4_gravity_softening();
    tc5_drag_tiny_force();
    printf("\npassed %d, failed %d\n", g_pass, g_fail);
    return g_fail == 0 ? 0 : 1;
}
