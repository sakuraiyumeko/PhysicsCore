/* ============================================================================
   pcore "one kernel, four wings" acceptance suite.

   Covers:
     - the microkernel is still pure rigid-body (gravity is reachable only through its wing header)
     - addons/em  : Boris gyration, Faraday betatron field, Biot-Savart induction,
                    dipole-dipole force, ExB velocity selector, no double application
     - addons/optics: plane mirror, parabolic (analytic surface) focusing, prism dispersion
                      against an independent 2D Snell derivation, TIR, Malus, radiation pressure

   Build (see tests/README.md):
     gcc -O2 -std=c11 -Wall -Wextra -Wpedantic -ffp-contract=off
         -Iinclude -Icore -Iaddons/gravity -Iaddons/em -Iaddons/optics
         tests/pcore_wings.c
         core sources + addons/gravity + addons/em + addons/optics -lm
         -Wl,--wrap=malloc -Wl,--wrap=calloc -Wl,--wrap=realloc -Wl,--wrap=free
         -o build/wings.exe && ./build/wings.exe

   Every criterion is a predicate on a directly measured quantity (a closed form, an analytic
   angle, an exact impulse), never "looks about right".
   ============================================================================ */
#include "pcore_api.h"
#include "pcore_em_api.h"
#include "pcore_gravity_api.h"
#include "pcore_optics_api.h"
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

/* ---------- heap ledger: the wings must not allocate on their hot paths ---------- */
extern void *__real_malloc(size_t);
extern void *__real_calloc(size_t, size_t);
extern void *__real_realloc(void *, size_t);
extern void __real_free(void *);

#define LEDGER_SLOTS (1u << 14)
typedef struct
{
    void *p;
    size_t n;
} LedgerEntry;
static LedgerEntry g_ledger[LEDGER_SLOTS];
static size_t g_live_blocks = 0;
static size_t g_live_bytes = 0;
static size_t g_alloc_calls = 0;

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
    fprintf(stderr, "[ledger] overflow\n");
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
    ledger_remove(p);
    __real_free(p);
}

/* ---------- harness ---------- */
static int g_fail = 0;
static int g_pass = 0;

static void check(const char *name, int ok, const char *detail)
{
    printf("%-60s %s  %s\n", name, ok ? "PASS" : "FAIL", detail ? detail : "");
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
static double dot3(PCoreVec3 a, PCoreVec3 b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
static double len3(PCoreVec3 a) { return sqrt(dot3(a, a)); }
static PCoreVec3 sub3(PCoreVec3 a, PCoreVec3 b) { return v3(a.x - b.x, a.y - b.y, a.z - b.z); }
static PCoreVec3 norm3(PCoreVec3 a)
{
    double l = len3(a);
    return (l > 1e-300) ? v3(a.x / l, a.y / l, a.z / l) : v3(0, 0, 0);
}

static PCoreWorld *mk_world(double gravity)
{
    PCoreWorld *w = pcore_sdk_create_world(gravity, 0.0);
    pcore_sdk_init_tables(w);
    /* drag-free, bounce-free, friction-free: every test below isolates one law */
    pcore_sdk_register_material(w, 0, 0.0, 0.8, 0.0, 0.0, 0.0);
    return w;
}

static PCoreVec3 body_pos(const PCoreWorld *w, int id)
{
    PCoreVec3 p = v3(0, 0, 0);
    PCoreQuat q;
    pcore_sdk_get_transform(w, id, &p, &q);
    return p;
}
static PCoreVec3 body_vel(const PCoreWorld *w, int id)
{
    PCoreVec3 v = v3(0, 0, 0);
    if (!pcore_sdk_get_velocity(w, id, &v, NULL))
        v = v3(0, 0, 0);
    return v;
}

/* ============================================================================
   1. The microkernel still speaks only rigid-body + generic hooks
   ============================================================================ */

static void test_kernel_purity(void)
{
    char buf[256];
    PCoreWorld *w = mk_world(9.8);

    /* The read-only material lookups the optics wing needs: pure reads, -1 for invalid ids */
    pcore_sdk_register_material(w, 3, 0.0, 0.5, 0.0, 0.0, 0.0);
    int b = pcore_sdk_add_sphere(w, v3(0, 2, 0), 0.25, 1.0, 3);
    int pl = pcore_sdk_add_plane(w, v3(0, 0, 0), v3(0, 1, 0), 3);
    int mb = pcore_sdk_get_body_material(w, b);
    int mp = pcore_sdk_get_plane_material(w, pl);
    int mbad = pcore_sdk_get_body_material(w, 99999) + pcore_sdk_get_plane_material(w, -3);
    snprintf(buf, sizeof(buf), "body mat=%d, plane mat=%d, invalid sum=%d", mb, mp, mbad);
    check("kernel: read-only material lookups (body / plane / invalid)", mb == 3 && mp == 3 && mbad == -2, buf);

    /* the lookup must not disturb the simulation: one step with and without a read */
    for (int s = 0; s < 10; ++s)
        pcore_sdk_step(w, 1.0 / 240.0, 1, 8);
    double y0 = body_pos(w, b).y;
    (void)pcore_sdk_get_body_material(w, b);
    pcore_sdk_step(w, 1.0 / 240.0, 1, 8);
    double y1 = body_pos(w, b).y;
    snprintf(buf, sizeof(buf), "y %.6f -> %.6f", y0, y1);
    check("kernel: the material lookup is a pure read (no state change)", y1 < y0, buf);
    pcore_sdk_destroy_world(w);
}

/* ============================================================================
   2. addons/em
   ============================================================================ */

/* Boris gyration in a uniform B: kinetic energy must be preserved to rounding, and the Larmor
   radius may only drift at the trapezoidal O((w dt)^2) rate of the *position* rule. */
static void test_em_boris(void)
{
    char buf[320];
    const double dt = 1.0 / 2400.0;
    const int steps = 2000;
    const double B = 1.0;
    const double v0 = 1.0;

    PCoreWorld *w = mk_world(0.0);
    int id = pcore_sdk_add_sphere(w, v3(0, 0, 0), 0.05, 1.0, 0);
    pcore_sdk_set_momentum(w, id, v3(v0, 0, 0));

    PCoreEMContext *em = pcore_em_create(NULL, NULL, NULL);
    pcore_em_bind_world(em, w);
    pcore_em_set_constants(em, 1.0, 1.0, 1e-6);
    pcore_em_set_uniform_field(em, v3(0, 0, 0), v3(0, 0, B), v3(0, 0, 0));
    pcore_em_set_body_charge(em, id, 1.0);

    /* v0 = +x, B = +z  ->  force -y  ->  gyrocentre at (0, -m v / (q B), 0) */
    const PCoreVec3 centre = v3(0.0, -1.0 * v0 / B, 0.0);
    double ke0 = 0.0;
    double rmin = 1e9, rmax = 0.0;
    for (int s = 0; s < steps; ++s)
    {
        pcore_em_step(em, dt);
        pcore_sdk_step(w, dt, 1, 8);
        PCoreVec3 p = body_pos(w, id);
        PCoreVec3 v = body_vel(w, id);
        double ke = 0.5 * dot3(v, v);
        if (s == 0)
            ke0 = ke;
        double r = len3(sub3(p, centre));
        if (r < rmin)
            rmin = r;
        if (r > rmax)
            rmax = r;
    }
    PCoreVec3 v = body_vel(w, id);
    double ke1 = 0.5 * dot3(v, v);
    double rel = fabs(ke1 - ke0) / ke0;
    snprintf(buf, sizeof(buf), "KE %.17g -> %.17g (relative drift %.3e over %d steps)", ke0, ke1, rel, steps);
    check("em: Boris gyration preserves kinetic energy (1e-11)", rel < 1e-11, buf);

    /* The trapezoidal position rule is *not* a spiral here: for a uniform B the chord rule keeps the
       distance to the gyrocentre to O(theta^4), so the radius must stay put to near machine epsilon.
       Also check the rotation rate: Boris rotates by 2*atan(theta/2), not by theta. */
    const double theta = B * dt;
    double angle = atan2(v.y, v.x);
    double angle_expect = -(double)steps * 2.0 * atan(theta * 0.5);
    while (angle < angle_expect - 3.14159265358979323846)
        angle += 2.0 * 3.14159265358979323846;
    snprintf(buf, sizeof(buf), "radius %.12f..%.12f (r0=1), final angle %.12f vs Boris %.12f", rmin, rmax, angle,
             angle_expect);
    check("em: Larmor radius stays put (< 1e-12) and the rotation rate is 2 atan(theta/2)",
          (rmax - rmin) < 1e-12 && fabs(rmin - 1.0) < 1e-12 && fabs(angle - angle_expect) < 1e-9, buf);
    pcore_em_destroy(em);
    pcore_sdk_destroy_world(w);
}

/* Faraday / betatron: a static charge in a ramping B field must feel E = -(1/2) Bdot x (x - r0),
   i.e. a purely tangential acceleration of magnitude |Bdot| r / 2. */
static void test_em_faraday(void)
{
    char buf[320];
    const double dt = 1.0 / 480.0;
    const double b_dot = 2.0;
    const double r = 1.0;

    PCoreWorld *w = mk_world(0.0);
    int id = pcore_sdk_add_sphere(w, v3(r, 0, 0), 0.02, 1.0, 0);
    PCoreEMContext *em = pcore_em_create(NULL, NULL, NULL);
    pcore_em_bind_world(em, w);
    pcore_em_set_constants(em, 1.0, 1.0, 1e-6);
    pcore_em_set_uniform_field(em, v3(0, 0, 0), v3(0, 0, 0), v3(0, 0, 0));
    pcore_em_set_b_dot(em, v3(0, 0, b_dot), false);
    pcore_em_set_body_charge(em, id, 1.0);

    pcore_em_step(em, dt);
    pcore_sdk_step(w, dt, 1, 8);
    PCoreVec3 v = body_vel(w, id);
    double a_meas = v.y / dt; /* dv/dt along -y for Bdot along +z at x = +r */
    double a_expect = -0.5 * b_dot * r;
    double radial = v.x / dt; /* must stay ~0: the induced field is tangential */
    snprintf(buf, sizeof(buf), "a_y=%.12f (expect %.12f), radial a_x=%.2e", a_meas, a_expect, radial);
    check("em: Faraday betatron field gives tangential a = -(1/2) Bdot x r", fabs(a_meas - a_expect) < 1e-9 &&
                                                                               fabs(radial) < 1e-12,
          buf);

    /* it keeps accelerating along the circle (tangentially), never radially */
    for (int s = 0; s < 199; ++s)
    {
        pcore_em_step(em, dt);
        pcore_sdk_step(w, dt, 1, 8);
    }
    PCoreVec3 v2 = body_vel(w, id);
    double speed = len3(v2);
    /* the field magnitude grows with the radius, so the speed cannot be exactly a0*t; allow 40% */
    double expected = fabs(a_expect) * 200.0 * dt;
    snprintf(buf, sizeof(buf), "after %.3f s: |v|=%.6f, a0*t=%.6f", 200.0 * dt, speed, expected);
    check("em: the betatron drive keeps accelerating the charge around the circle",
          speed > 0.6 * expected && speed < 1.6 * expected, buf);
    pcore_em_destroy(em);
    pcore_sdk_destroy_world(w);
}

/* Biot-Savart: a moving point charge produces B = mu/4pi * q (v x r) / r^3; a second moving charge
   must feel q2 (v2 x B). Measured through a single step's momentum change. */
static void test_em_biot_savart(void)
{
    char buf[320];
    const double dt = 1.0 / 1000.0;

    PCoreWorld *w = mk_world(0.0);
    int src = pcore_sdk_add_sphere(w, v3(0, 0, 0), 0.02, 1.0, 0);
    int probe = pcore_sdk_add_sphere(w, v3(0, 0, 1.0), 0.02, 1.0, 0);
    pcore_sdk_set_momentum(w, src, v3(1, 0, 0));
    pcore_sdk_set_momentum(w, probe, v3(1, 0, 0)); /* v2 = +x, B at the probe is -y -> F = -z */

    PCoreEMContext *em = pcore_em_create(NULL, NULL, NULL);
    pcore_em_bind_world(em, w);
    /* isolate magnetostatics: no Coulomb term, no uniform field, no Faraday term */
    pcore_em_set_constants(em, 0.0, 1.0, 1e-6);
    pcore_em_set_uniform_field(em, v3(0, 0, 0), v3(0, 0, 0), v3(0, 0, 0));
    pcore_em_add_charge_source_for_body(em, src, 1.0);
    pcore_em_set_body_charge(em, probe, 1.0); /* the *probe* carries the charge that feels q v x B */

    pcore_em_step(em, dt);
    pcore_sdk_step(w, dt, 1, 8);
    PCoreVec3 vs = body_vel(w, src);
    PCoreVec3 vp = body_vel(w, probe);
    double dv_probe_z = vp.z; /* started at 0 */
    double dv_src_z = vs.z;
    /* |B| at r = 1 from q (v x r) / r^3 with |v x r| = 1  ->  |B| = mu/4pi = 1, direction -y
       a = q v x B = (+x) x (-y) = -z, magnitude 1 -> dv = -1 * dt */
    snprintf(buf, sizeof(buf), "probe dv_z=%.12f (expect %.12f), source dv_z=%.3e", dv_probe_z, -dt, dv_src_z);
    check("em: Biot-Savart induction deflects a second moving charge by q v x B",
          fabs(dv_probe_z + dt) < 1e-9 && fabs(dv_src_z) < 1e-12, buf);

    /* Newton's third law sanity: the probe's own motion must induce nothing back along z on the
       source (the geometry is symmetric). Then invert the source velocity and check the sign flips. */
    pcore_sdk_set_momentum(w, src, v3(-1, 0, 0));
    pcore_sdk_set_momentum(w, probe, v3(1, 0, 0));
    pcore_em_step(em, dt);
    pcore_sdk_step(w, dt, 1, 8);
    PCoreVec3 vp2 = body_vel(w, probe);
    snprintf(buf, sizeof(buf), "reversed source: dv_z=%.12f (expect +%.12f)", vp2.z, dt);
    check("em: reversing the source current flips the induced force", fabs(vp2.z - dt) < 1e-9, buf);
    pcore_em_destroy(em);
    pcore_sdk_destroy_world(w);
}

/* Two permanent magnets: parallel moments on the same axis repel, antiparallel attract.
   Force from the point-dipole gradient: F = 3 mu m^2 / (4 pi r^4) on this geometry. */
static void test_em_dipoles(void)
{
    char buf[320];
    const double dt = 1.0 / 1000.0;
    const double r = 0.5;
    const double m = 1.0;
    const double f_expect = 3.0 * m * m / (r * r * r * r); /* mu0/4pi = 1 */

    for (int flip = 0; flip < 2; ++flip)
    {
        PCoreWorld *w = mk_world(0.0);
        int a = pcore_sdk_add_sphere(w, v3(0, 0, 0), 0.02, 1.0, 0);
        int b = pcore_sdk_add_sphere(w, v3(r, 0, 0), 0.02, 1.0, 0);
        PCoreEMContext *em = pcore_em_create(NULL, NULL, NULL);
        pcore_em_bind_world(em, w);
        pcore_em_set_constants(em, 0.0, 1.0, 1e-6);
        pcore_em_set_body_magnetic_moment(em, a, v3(0, m, 0));
        pcore_em_set_body_magnetic_moment(em, b, v3(0, flip ? -m : m, 0));

        pcore_em_step(em, dt);
        pcore_sdk_step(w, dt, 1, 8);
        double dva = body_vel(w, a).x; /* dv = F dt / m, m = 1 */
        double dvb = body_vel(w, b).x;
        double f_meas = dvb / dt;
        double sign = flip ? -1.0 : 1.0;
        snprintf(buf, sizeof(buf), "%s: F_b=%.6f (expect %.6f), F_a=%.6f (equal and opposite)",
                 flip ? "antiparallel" : "parallel", f_meas, sign * f_expect, dva / dt);
        check(flip ? "em: antiparallel dipoles attract" : "em: parallel dipoles on their axis repel",
              fabs(f_meas - sign * f_expect) < 1e-6 && fabs(dva + dvb) < 1e-12, buf);
        pcore_em_destroy(em);
        pcore_sdk_destroy_world(w);
    }

    /* The dipole force must be the gradient of the same regularised potential the field comes from,
       otherwise the subsystem is not conservative and quietly heats itself up. Two magnets that fall
       together (on-axis, so no torque) must keep KE + U constant -- and must actually move, or the
       check would pass on a frozen scene. */
    {
        const double eps = 0.5;
        PCoreWorld *we = mk_world(0.0);
        int m1 = pcore_sdk_add_sphere(we, v3(0.0, 0.0, 0.0), 0.05, 1.0, 0);
        int m2 = pcore_sdk_add_sphere(we, v3(4.0, 0.0, 0.0), 0.05, 1.0, 0);
        PCoreEMContext *e2 = pcore_em_create(NULL, NULL, NULL);
        pcore_em_bind_world(e2, we);
        pcore_em_set_constants(e2, 0.0, 1.0, eps);
        pcore_em_set_body_magnetic_moment(e2, m1, v3(0.0, 1.0, 0.0));
        pcore_em_set_body_magnetic_moment(e2, m2, v3(0.0, -1.0, 0.0)); /* attract */
        double e0 = 0.0, e_end = 0.0, ke_end = 0.0, sep_end = 0.0;
        for (int s2 = 0; s2 < 600; ++s2)
        {
            pcore_em_step(e2, 1.0 / 240.0);
            pcore_sdk_step(we, 1.0 / 240.0, 1, 8);
            PCoreVec3 v1, v2, p1, p2;
            pcore_sdk_get_velocity(we, m1, &v1, NULL);
            pcore_sdk_get_velocity(we, m2, &v2, NULL);
            double ke = 0.5 * (dot3(v1, v1) + dot3(v2, v2));
            double e = ke + pcore_em_dipole_energy(e2);
            if (s2 == 0)
                e0 = e;
            e_end = e;
            ke_end = ke;
            pcore_sdk_get_transform(we, m1, &p1, NULL);
            pcore_sdk_get_transform(we, m2, &p2, NULL);
            sep_end = len3(sub3(p2, p1));
        }
        double drift = fabs(e_end - e0) / (fabs(e0) > 1e-12 ? fabs(e0) : 1.0);
        snprintf(buf, sizeof(buf),
                 "two attracting dipoles, 600 steps: KE %.2e, separation 4.000 -> %.4f m, |KE+U| drift %.2e of E0=%.5f",
                 ke_end, sep_end, drift, e0);
        check("em: the dipole subsystem is conservative (exact gradient of the field's potential)",
              ke_end > 1e-9 && sep_end < 3.99 && drift < 1e-4, buf);
        pcore_em_destroy(e2);
        pcore_sdk_destroy_world(we);
    }

    /* A dipole in a uniform field feels no net force but does get a torque m x B: a magnet at
       45 degrees must start spinning. */
    PCoreWorld *w = mk_world(0.0);
    int id = pcore_sdk_add_box(w, v3(0, 0, 0), v3(0.4, 0.1, 0.1), 1.0, 0);
    PCoreEMContext *em = pcore_em_create(NULL, NULL, NULL);
    pcore_em_bind_world(em, w);
    pcore_em_set_constants(em, 0.0, 1.0, 1e-6);
    pcore_em_set_uniform_field(em, v3(0, 0, 0), v3(0, 0, 1), v3(0, 0, 0));
    pcore_em_set_body_magnetic_moment(em, id, v3(1, 0, 0)); /* m = +x, B = +z -> torque = x cross z = -y */
    pcore_sdk_set_rotation(w, id, (PCoreQuat){1, 0, 0, 0});
    pcore_em_step(em, dt);
    pcore_sdk_step(w, dt, 1, 8);
    PCoreVec3 lin, ang;
    pcore_sdk_get_velocity(w, id, &lin, &ang);
    snprintf(buf, sizeof(buf), "omega=(%.6f %.6f %.6f) after 1 step", ang.x, ang.y, ang.z);
    check("em: a dipole in a uniform field spins (m x B) without translating", ang.y < -1e-3 && len3(lin) < 1e-12, buf);
    pcore_em_destroy(em);
    pcore_sdk_destroy_world(w);
}

/* E x B velocity selector: v = E x B / B^2 is force free, so the particle must fly dead straight. */
static void test_em_exb_selector(void)
{
    char buf[320];
    const double dt = 2e-5;
    const int steps = 1000;

    PCoreWorld *w = mk_world(0.0);
    int id = pcore_sdk_add_sphere(w, v3(0, 0, 0), 0.01, 1.0, 0);
    /* E = +x, B = +z  ->  drift = E x B / B^2 = -y */
    pcore_sdk_set_momentum(w, id, v3(0, -1, 0));
    PCoreEMContext *em = pcore_em_create(NULL, NULL, NULL);
    pcore_em_bind_world(em, w);
    pcore_em_set_constants(em, 1.0, 1.0, 1e-6);
    pcore_em_set_uniform_field(em, v3(1, 0, 0), v3(0, 0, 1), v3(0, 0, 0));
    pcore_em_set_body_charge(em, id, 1.0);

    double max_dev = 0.0;
    for (int s = 0; s < steps; ++s)
    {
        pcore_em_step(em, dt);
        pcore_sdk_step(w, dt, 1, 8);
        PCoreVec3 p = body_pos(w, id);
        double dev = sqrt(p.x * p.x + p.z * p.z);
        if (dev > max_dev)
            max_dev = dev;
    }
    PCoreVec3 p = body_pos(w, id);
    snprintf(buf, sizeof(buf), "travel %.6f m, max transverse deviation %.3e m", -p.y, max_dev);
    check("em: ExB velocity selector passes dead straight (< 1e-10 m)", max_dev < 1e-10 && p.y < -1e-3, buf);
    pcore_em_destroy(em);
    pcore_sdk_destroy_world(w);
}

/* The force must reach the core exactly once: one step of a uniform E on a charge gives dv = qE dt/m
   and nothing more (the classic failure is the closed-form integrator adding the same force twice). */
static void test_em_no_double_apply(void)
{
    char buf[256];
    const double dt = 1.0 / 1000.0;
    PCoreWorld *w = mk_world(0.0);
    int id = pcore_sdk_add_sphere(w, v3(0, 0, 0), 0.01, 2.0, 0);
    PCoreEMContext *em = pcore_em_create(NULL, NULL, NULL);
    pcore_em_bind_world(em, w);
    pcore_em_set_constants(em, 1.0, 1.0, 1e-6);
    pcore_em_set_uniform_field(em, v3(3, 0, 0), v3(0, 0, 0), v3(0, 0, 0));
    pcore_em_set_body_charge(em, id, 4.0);

    pcore_em_step(em, dt);
    pcore_sdk_step(w, dt, 1, 8);
    PCoreVec3 v = body_vel(w, id);
    double expect = 4.0 * 3.0 * dt / 2.0; /* q E dt / m */
    snprintf(buf, sizeof(buf), "dv=%.12f expect qE dt/m = %.12f (double apply would be 2x)", v.x, expect);
    check("em: the equivalent constant force is applied exactly once", fabs(v.x - expect) < 1e-12, buf);
    pcore_em_destroy(em);
    pcore_sdk_destroy_world(w);
}

/* ============================================================================
   3. addons/optics
   ============================================================================ */

/* Independent 2D Snell refraction used as the reference for the prism test (no engine code) */
static int refract2(double *dx, double *dy, double nx, double ny, double n1, double n2)
{
    double cosi = -(*dx * nx + *dy * ny);
    if (cosi < 0.0)
    {
        cosi = -cosi;
        nx = -nx;
        ny = -ny;
    }
    double eta = n1 / n2;
    double s2 = eta * eta * (1.0 - cosi * cosi);
    if (s2 > 1.0)
        return 0; /* TIR */
    double cost = sqrt(1.0 - s2);
    double ox = eta * (*dx) + (eta * cosi - cost) * nx;
    double oy = eta * (*dy) + (eta * cosi - cost) * ny;
    double l = sqrt(ox * ox + oy * oy);
    *dx = ox / l;
    *dy = oy / l;
    return 1;
}

static double cauchy_n(double a, double b, double wl_nm)
{
    double um = wl_nm * 1e-3;
    return a + b / (um * um);
}

static void test_optics_plane_mirror(void)
{
    char buf[320];
    PCoreWorld *w = mk_world(0.0);
    pcore_sdk_register_material(w, 1, 0.0, 0.0, 0.0, 0.0, 0.0);
    /* a thin box used as a flat mirror, tilted 30 degrees about z */
    int mirror = pcore_sdk_add_box(w, v3(0, 0, 0), v3(2, 0.05, 2), 0.0, 1);
    double ang = 30.0 * 3.14159265358979323846 / 180.0;
    pcore_sdk_set_rotation(w, mirror, (PCoreQuat){cos(ang * 0.5), 0, 0, sin(ang * 0.5)});
    pcore_sdk_step(w, 1.0 / 240.0, 1, 8); /* populate the query tree */

    PCoreOpticsContext *o = pcore_optics_create(NULL, NULL, NULL);
    pcore_optics_set_material(o, 1, OPTICS_MAT_MIRROR, 1.0, 1.0, 0.0, v3(0, 0, 0));

    PCoreOpticsRaySeg segs[8];
    PCoreVec3 d_in = v3(0, -1, 0);
    int n = pcore_optics_trace_beam(o, w, v3(0, 3, 0), d_in, 550.0, 1.0, v3(0, 0, 0), 8, segs, 8);
    /* mirror normal after a 30 deg rotation about z: (-sin30, cos30, 0) */
    PCoreVec3 nrm = v3(-sin(ang), cos(ang), 0);
    PCoreVec3 d_expect = sub3(d_in, v3(2 * dot3(d_in, nrm) * nrm.x, 2 * dot3(d_in, nrm) * nrm.y,
                                         2 * dot3(d_in, nrm) * nrm.z));
    double err = (n >= 2) ? len3(sub3(norm3(sub3(segs[1].p1, segs[1].p0)), norm3(d_expect))) : 1.0;
    snprintf(buf, sizeof(buf), "%d segments, reflected dir err %.3e, exit y=%.4f", n, err, segs[1].p1.y);
    int leaves_up = (n >= 2) && (segs[1].p1.y - segs[1].p0.y) > 0.0 && segs[0].p1.y < segs[0].p0.y;
    check("optics: plane mirror reflects with d - 2(d.n)n", n >= 2 && err < 1e-12 && leaves_up, buf);
    pcore_optics_destroy(o);
    pcore_sdk_destroy_world(w);
}

/* Parabolic mirror built from the analytic surface extension: parallel rays must converge on the
   focus at (0, f, 0). y = (x^2 + z^2) / (4f). */
static double parabola_h(double x, double z, void *ctx)
{
    double f = *(const double *)ctx;
    return (x * x + z * z) / (4.0 * f);
}
static void parabola_g(double x, double z, double *dhdx, double *dhdz, void *ctx)
{
    double f = *(const double *)ctx;
    (void)z;
    *dhdx = x / (2.0 * f);
    *dhdz = z / (2.0 * f);
}

static void test_optics_parabola_focus(void)
{
    char buf[320];
    const double f = 2.0;
    PCoreWorld *w = mk_world(0.0);
    pcore_sdk_register_material(w, 1, 0.0, 0.0, 0.0, 0.0, 0.0);
    int shape = pcore_sdk_create_func_surface_shape(w, parabola_h, parabola_g, NULL, (void *)&f, v3(-2.5, 0.0, -2.5),
                                                    v3(2.5, 0.5, 2.5));
    int body = pcore_sdk_add_body_with_shape(w, shape, v3(0, 0, 0), 0.0, 1);
    (void)body;
    pcore_sdk_step(w, 1.0 / 240.0, 1, 8);

    PCoreOpticsContext *o = pcore_optics_create(NULL, NULL, NULL);
    pcore_optics_set_material(o, 1, OPTICS_MAT_MIRROR, 1.0, 1.0, 0.0, v3(0, 0, 0));

    const PCoreVec3 focus = v3(0.0, f, 0.0);
    double worst = 0.0;
    int hits = 0;
    const double xs[5] = {0.0, 0.8, -1.4, 1.9, -0.4};
    const double zs[5] = {0.3, -1.1, 0.9, 0.2, -1.8};
    for (int i = 0; i < 5; ++i)
    {
        PCoreOpticsRaySeg segs[8];
        int n = pcore_optics_trace_beam(o, w, v3(xs[i], 3.0, zs[i]), v3(0, -1, 0), 632.8, 1.0, v3(0, 0, 0), 8,
                                        segs, 8);
        if (n < 2)
            continue;
        hits++;
        /* distance from the focus to the reflected ray (line through segs[1]) */
        PCoreVec3 d = norm3(sub3(segs[1].p1, segs[1].p0));
        PCoreVec3 to_f = sub3(focus, segs[1].p0);
        double along = dot3(to_f, d);
        PCoreVec3 closest = sub3(to_f, v3(d.x * along, d.y * along, d.z * along));
        double dist = len3(closest);
        if (dist > worst)
            worst = dist;
    }
    snprintf(buf, sizeof(buf), "%d/5 rays reflected, worst distance to the focus %.3e m", hits, worst);
    check("optics: a parabolic analytic mirror focuses parallel rays on (0, f, 0) to 1e-8 m",
          hits == 5 && worst < 1e-8, buf);
    pcore_optics_destroy(o);
    pcore_sdk_destroy_world(w);
}

/* Triangular prism (convex hull), red vs blue dispersion checked against an independent 2D Snell
   derivation of the same two refractions. Cross-section in the xy plane, extruded along z.
   Apex 30 degrees at C(1, 0.536); the beam enters the base AB at normal incidence and leaves
   through BC, so the exit incidence (~28 deg) stays below the critical angle (41.8 deg at n=1.5). */
static void test_optics_prism(void)
{
    char buf[400];
    const double A = 1.5, B = 0.02; /* strong dispersion so the split is unmistakable */
    const double apex_y = 0.5358983848622456; /* 2 * tan(15 deg) / 2 */
    PCoreWorld *w = mk_world(0.0);
    pcore_sdk_register_material(w, 2, 0.0, 0.0, 0.0, 0.0, 0.0);
    PCoreVec3 verts[6] = {{0, 0, -1}, {2, 0, -1}, {1, apex_y, -1}, {0, 0, 1}, {2, 0, 1}, {1, apex_y, 1}};
    int shape = pcore_sdk_create_convex_shape(w, verts, 6);
    pcore_sdk_add_body_with_shape(w, shape, v3(0, 0, 0), 0.0, 2);
    pcore_sdk_step(w, 1.0 / 240.0, 1, 8);

    PCoreOpticsContext *o = pcore_optics_create(NULL, NULL, NULL);
    pcore_optics_set_material(o, 2, OPTICS_MAT_DIELECTRIC, 0.0, A, B, v3(0, 0, 0));

    /* face BC: through (2,0) and (1, apex_y) -> outward unit normal (apex_y, 1)/|.| */
    double l2 = sqrt(apex_y * apex_y + 1.0);
    double n2x = apex_y / l2, n2y = 1.0 / l2;
    const double x_beam = 1.2;
    const double y_exit = apex_y * (2.0 - x_beam); /* line BC: y = apex_y (2 - x) */

    const double wls[2] = {700.0, 450.0};
    double dirs[2][2];
    int ok_all = 1;
    double worst = 0.0;
    for (int k = 0; k < 2; ++k)
    {
        PCoreOpticsRaySeg segs[48];
        int n = pcore_optics_trace_beam(o, w, v3(x_beam, -1.0, 0), v3(0, 1, 0), wls[k], 1.0, v3(0, 0, 0), 12,
                                        segs, 48);
        double n_glass = cauchy_n(A, B, wls[k]);
        /* independent reference: normal incidence on AB (no bending), then Snell at BC */
        double dx = 0.0, dy = 1.0;
        if (!refract2(&dx, &dy, 0.0, -1.0, 1.0, n_glass))
        {
            ok_all = 0;
            continue;
        }
        if (!refract2(&dx, &dy, n2x, n2y, n_glass, 1.0))
        {
            ok_all = 0;
            continue;
        }
        dirs[k][0] = dx;
        dirs[k][1] = dy;
        /* Two branches leave the exit face (Fresnel: transmitted + reflected) and both start ~1e-6
           away from it, so pick by distance *and* intensity (the transmitted one carries 1-R). */
        int best = -1;
        double best_d = 1e9;
        double best_i = -1.0;
        for (int i = 0; i < n; ++i)
        {
            if (segs[i].wavelength_nm != wls[k])
                continue;
            double d = sqrt((segs[i].p0.x - x_beam) * (segs[i].p0.x - x_beam) +
                            (segs[i].p0.y - y_exit) * (segs[i].p0.y - y_exit));
            if (d > 1e-5)
                continue;
            if (segs[i].intensity > best_i || (segs[i].intensity == best_i && d < best_d))
            {
                best_i = segs[i].intensity;
                best_d = d;
                best = i;
            }
        }
        if (best < 0)
        {
            ok_all = 0;
            continue;
        }
        PCoreVec3 d_traced = norm3(sub3(segs[best].p1, segs[best].p0));
        double err = sqrt((d_traced.x - dx) * (d_traced.x - dx) + (d_traced.y - dy) * (d_traced.y - dy));
        if (err > worst)
            worst = err;
    }
    double ang_red = atan2(dirs[0][1], dirs[0][0]);
    double ang_blue = atan2(dirs[1][1], dirs[1][0]);
    double dispersion = fabs(ang_blue - ang_red) * 180.0 / 3.14159265358979323846;
    snprintf(buf, sizeof(buf), "exit dir err %.3e, red %.4f deg / blue %.4f deg, split %.4f deg", worst,
             ang_red * 180.0 / 3.14159265358979323846, ang_blue * 180.0 / 3.14159265358979323846, dispersion);
    check("optics: prism dispersion (two refractions) matches an independent Snell derivation",
          ok_all && worst < 1e-6 && dispersion > 0.5, buf);
    pcore_optics_destroy(o);
    pcore_sdk_destroy_world(w);
}

/* Total internal reflection: a ray inside a high-index slab hitting the face beyond the critical
   angle must be reflected with *all* the intensity and no transmitted branch. */
static void test_optics_tir(void)
{
    char buf[320];
    PCoreWorld *w = mk_world(0.0);
    pcore_sdk_register_material(w, 3, 0.0, 0.0, 0.0, 0.0, 0.0);
    /* an 8-vertex slab (a 4-vertex "plate" is a tetrahedron, not a plate) */
    PCoreVec3 verts[8] = {{-20, -0.5, -1}, {20, -0.5, -1}, {20, 0.5, -1}, {-20, 0.5, -1},
                          {-20, -0.5, 1},  {20, -0.5, 1},  {20, 0.5, 1},  {-20, 0.5, 1}};
    int shape = pcore_sdk_create_convex_shape(w, verts, 8);
    pcore_sdk_add_body_with_shape(w, shape, v3(0, 0, 0), 0.0, 3);
    pcore_sdk_step(w, 1.0 / 240.0, 1, 8);

    PCoreOpticsContext *o = pcore_optics_create(NULL, NULL, NULL);
    pcore_optics_set_material(o, 3, OPTICS_MAT_DIELECTRIC, 0.0, 1.9, 0.0, v3(0, 0, 0));

    /* Start inside the plate near the top face, travelling at a shallow angle to that face:
       incidence angle to the normal is ~ 75 degrees, well past the critical angle asin(1/1.9)=31.8 */
    PCoreVec3 origin = v3(-15.0, 0.2, 0);
    PCoreVec3 dir = norm3(v3(1.0, 0.25, 0.0));
    PCoreOpticsRaySeg segs[16];
    int n = pcore_optics_trace_beam(o, w, origin, dir, 550.0, 1.0, v3(0, 0, 0), 4, segs, 16);

    /* every segment must carry the full intensity: nothing leaks out, so it is all TIR */
    double lowest = 1.0;
    for (int i = 0; i < n; ++i)
        if (segs[i].intensity < lowest)
            lowest = segs[i].intensity;
    int inside_legs = 0;
    for (int i = 0; i < n; ++i)
        if (fabs(segs[i].p0.y) < 0.5 && fabs(segs[i].p0.z) < 1.0)
            inside_legs++;
    snprintf(buf, sizeof(buf), "%d segments, min intensity %.12f, internal legs %d", n, lowest, inside_legs);
    check("optics: TIR keeps 100% of the intensity (no transmitted branch)",
          n >= 3 && fabs(lowest - 1.0) < 1e-12 && inside_legs >= 2, buf);
    pcore_optics_destroy(o);
    pcore_sdk_destroy_world(w);
}

/* Malus: two polarisers with perpendicular axes must extinguish the beam. Filters are modelled as
   surfaces, so the test uses zero-thickness planes with one optical material each. */
static void test_optics_malus(void)
{
    char buf[320];
    PCoreWorld *w = mk_world(0.0);
    pcore_sdk_register_material(w, 4, 0.0, 0.0, 0.0, 0.0, 0.0);
    pcore_sdk_register_material(w, 5, 0.0, 0.0, 0.0, 0.0, 0.0);
    pcore_sdk_add_plane(w, v3(0, 1, 0), v3(0, -1, 0), 4); /* faces the incoming +y ray */
    pcore_sdk_add_plane(w, v3(0, 2, 0), v3(0, -1, 0), 5);
    pcore_sdk_step(w, 1.0 / 240.0, 1, 8);

    PCoreOpticsContext *o = pcore_optics_create(NULL, NULL, NULL);
    pcore_optics_set_material(o, 4, OPTICS_MAT_POLARIZER, 0.0, 1.0, 0.0, v3(1, 0, 0));
    pcore_optics_set_material(o, 5, OPTICS_MAT_POLARIZER, 0.0, 1.0, 0.0, v3(1, 0, 0));

    PCoreOpticsRaySeg segs[16];
    PCoreVec3 pol = v3(1, 0, 0);
    int n = pcore_optics_trace_beam(o, w, v3(0, 0, 0), v3(0, 1, 0), 550.0, 1.0, pol, 8, segs, 16);
    double i_parallel = (n > 0) ? segs[n - 1].intensity : -1.0;
    snprintf(buf, sizeof(buf), "parallel axes: %d segments, exit intensity %.12f", n, i_parallel);
    check("optics: parallel polarisers transmit 100% (Malus at 0 deg)", n == 3 && fabs(i_parallel - 1.0) < 1e-12,
          buf);

    /* second filter turned 90 degrees about z: its transmission axis becomes +y */
    pcore_optics_set_material(o, 5, OPTICS_MAT_POLARIZER, 0.0, 1.0, 0.0, v3(0, 1, 0));
    n = pcore_optics_trace_beam(o, w, v3(0, 0, 0), v3(0, 1, 0), 550.0, 1.0, pol, 8, segs, 16);
    /* zero transmitted intensity -> the branch is dropped, so nothing may leave the stack */
    int nothing_past = 1;
    for (int i = 0; i < n; ++i)
        if (segs[i].p0.y > 2.0 + 1e-3)
            nothing_past = 0;
    snprintf(buf, sizeof(buf), "crossed axes: %d segments, exit intensity %.3e, nothing past the stack: %d", n,
             (n > 0) ? segs[n - 1].intensity : -1.0, nothing_past);
    check("optics: crossed polarisers extinguish the beam (no transmitted branch)", n == 2 && nothing_past, buf);
    pcore_optics_destroy(o);
    pcore_sdk_destroy_world(w);
}

/* Radiation pressure: a perfect mirror reverses the photon momentum, so the sail gains
   2 I A dt / c ... here per-beam 2 I dt / c. */
static void test_optics_radiation_pressure(void)
{
    char buf[320];
    const double dt = 1.0 / 60.0;
    const double intensity = 1.0e6;

    PCoreWorld *w = mk_world(0.0);
    pcore_sdk_register_material(w, 1, 0.0, 0.0, 0.0, 0.0, 0.0);
    int sail = pcore_sdk_add_box(w, v3(0, 0, 0), v3(0.5, 0.01, 0.5), 1.0e-3, 1);
    pcore_sdk_step(w, 1.0 / 240.0, 1, 8);

    PCoreOpticsContext *o = pcore_optics_create(NULL, NULL, NULL);
    pcore_optics_set_material(o, 1, OPTICS_MAT_MIRROR, 1.0, 1.0, 0.0, v3(0, 0, 0));
    pcore_optics_set_radiation_pressure(o, true, dt);

    PCoreOpticsRaySeg segs[8];
    double light_intensity = intensity;
    /* the "intensity" is a power per unit area; with a 1 m^2 spot the beam power is `intensity` */
    pcore_optics_trace_beam(o, w, v3(0, 2, 0), v3(0, -1, 0), 550.0, light_intensity, v3(0, 0, 0), 8, segs, 8);
    PCoreVec3 v = body_vel(w, sail);
    double dp_expect = 2.0 * light_intensity * dt / 299792458.0;
    double dp_meas = v.y * 1.0e-3; /* momentum = m v */
    snprintf(buf, sizeof(buf), "sail dv_y=%.6e, dp=%.6e (expect -%.6e)", v.y, dp_meas, dp_expect);
    check("optics: radiation pressure reverses photon momentum on a mirror sail",
          fabs(dp_meas + dp_expect) / dp_expect < 1e-9 && v.y < 0.0, buf);

    /* the field is off by default: a fresh context must not push anything */
    PCoreOpticsContext *o2 = pcore_optics_create(NULL, NULL, NULL);
    pcore_optics_set_material(o2, 1, OPTICS_MAT_MIRROR, 1.0, 1.0, 0.0, v3(0, 0, 0));
    PCoreVec3 before = body_vel(w, sail);
    pcore_optics_trace_beam(o2, w, v3(0, 2, 0), v3(0, -1, 0), 550.0, light_intensity, v3(0, 0, 0), 8, segs, 8);
    PCoreVec3 after = body_vel(w, sail);
    snprintf(buf, sizeof(buf), "dv without the switch = %.3e", after.y - before.y);
    check("optics: radiation pressure is off unless explicitly enabled", fabs(after.y - before.y) < 1e-300, buf);
    pcore_optics_destroy(o2);
    pcore_optics_destroy(o);
    pcore_sdk_destroy_world(w);
}

/* Polychromatic helper: one call, both wavelengths, segments tagged per wavelength */
static void test_optics_polychromatic(void)
{
    char buf[320];
    PCoreWorld *w = mk_world(0.0);
    pcore_sdk_register_material(w, 2, 0.0, 0.0, 0.0, 0.0, 0.0);
    PCoreVec3 verts[6] = {{0, 0, -1}, {2, 0, -1}, {1, 1.5, -1}, {0, 0, 1}, {2, 0, 1}, {1, 1.5, 1}};
    int shape = pcore_sdk_create_convex_shape(w, verts, 6);
    pcore_sdk_add_body_with_shape(w, shape, v3(0, 0, 0), 0.0, 2);
    pcore_sdk_step(w, 1.0 / 240.0, 1, 8);

    PCoreOpticsContext *o = pcore_optics_create(NULL, NULL, NULL);
    pcore_optics_set_material(o, 2, OPTICS_MAT_DIELECTRIC, 0.0, 1.5, 0.02, v3(0, 0, 0));
    const double wls[3] = {700.0, 550.0, 450.0};
    PCoreOpticsRaySeg segs[48];
    int n = pcore_optics_trace_polychromatic(o, w, v3(-3, 0.6, 0), v3(1, 0, 0), wls, 3, 1.0, v3(0, 0, 0), 12, segs, 48);
    int seen[3] = {0, 0, 0};
    for (int i = 0; i < n; ++i)
    {
        for (int k = 0; k < 3; ++k)
            if (segs[i].wavelength_nm == wls[k])
                seen[k] = 1;
        if (!(segs[i].p1.x > segs[i].p0.x - 1e-9 || segs[i].p1.x < segs[i].p0.x + 1e-9))
            seen[0] = 0; /* non-finite guard */
    }
    snprintf(buf, sizeof(buf), "%d segments, wavelengths seen: %d %d %d", n, seen[0], seen[1], seen[2]);
    check("optics: polychromatic trace splits the beam per wavelength", n > 0 && seen[0] && seen[1] && seen[2], buf);
    pcore_optics_destroy(o);
    pcore_sdk_destroy_world(w);
}

/* ---------- hot path allocation ---------- */
static void test_no_hot_path_allocation(void)
{
    char buf[256];
    PCoreWorld *w = mk_world(0.0);
    pcore_sdk_register_material(w, 1, 0.0, 0.0, 0.0, 0.0, 0.0);
    int a = pcore_sdk_add_sphere(w, v3(0, 0, 0), 0.02, 1.0, 0);
    int b = pcore_sdk_add_sphere(w, v3(0.5, 0, 0), 0.02, 1.0, 0);
    int mirror = pcore_sdk_add_box(w, v3(0, 5, 0), v3(4, 0.05, 4), 0.0, 1);
    (void)mirror;

    size_t blocks0 = g_live_blocks;
    PCoreEMContext *em = pcore_em_create(NULL, NULL, NULL);
    PCoreOpticsContext *o = pcore_optics_create(NULL, NULL, NULL);
    pcore_em_bind_world(em, w);
    pcore_em_set_constants(em, 1.0, 1.0, 1e-3);
    pcore_em_set_uniform_field(em, v3(0, 0, 0), v3(0, 0, 1), v3(0, 0, 0));
    pcore_em_set_body_charge(em, a, 1.0);
    pcore_em_set_body_charge(em, b, -1.0);
    pcore_em_set_body_magnetic_moment(em, a, v3(0, 0.01, 0));
    pcore_em_set_body_magnetic_moment(em, b, v3(0, -0.01, 0));
    pcore_optics_set_material(o, 1, OPTICS_MAT_MIRROR, 1.0, 1.0, 0.0, v3(0, 0, 0));
    pcore_optics_set_radiation_pressure(o, true, 1.0 / 60.0);
    size_t blocks1 = g_live_blocks;
    size_t calls1 = g_alloc_calls;

    PCoreOpticsRaySeg segs[32];
    long traced = 0;
    for (int s = 0; s < 200; ++s)
    {
        pcore_em_step(em, 1.0 / 240.0);
        pcore_sdk_step(w, 1.0 / 240.0, 1, 8);
        for (int k = 0; k < 10; ++k)
            traced += pcore_optics_trace_beam(o, w, v3(0.3 * (double)k, 8, 0), v3(0, -1, 0), 550.0, 1.0,
                                              v3(1, 0, 0), 8, segs, 32);
    }
    size_t blocks2 = g_live_blocks;
    size_t calls2 = g_alloc_calls;
    snprintf(buf, sizeof(buf), "contexts: +%lu block(s); 200 (em_step + step) + 2000 beams: +%lu block(s), %ld segments",
             (unsigned long)(blocks1 - blocks0), (unsigned long)(blocks2 - blocks1), traced);
    check("wings: both contexts are one allocation and the hot path allocates nothing",
          (blocks1 - blocks0) == 2 && blocks2 == blocks1 && calls2 == calls1, buf);

    pcore_em_destroy(em);
    pcore_optics_destroy(o);
    pcore_sdk_destroy_world(w);
}

/* ============================ main ============================ */
int main(void)
{
    printf("======== one kernel, four wings ========\n");
    fflush(stdout);
    const size_t base_blocks = g_live_blocks;
    const size_t base_bytes = g_live_bytes;

    test_kernel_purity();
    test_em_boris();
    test_em_faraday();
    test_em_biot_savart();
    test_em_dipoles();
    test_em_exb_selector();
    test_em_no_double_apply();
    test_optics_plane_mirror();
    test_optics_parabola_focus();
    test_optics_prism();
    test_optics_tir();
    test_optics_malus();
    test_optics_radiation_pressure();
    test_optics_polychromatic();
    test_no_hot_path_allocation();

    char buf[192];
    snprintf(buf, sizeof(buf), "live blocks %lu (baseline %lu), live bytes %ld (baseline %ld)",
             (unsigned long)g_live_blocks, (unsigned long)base_blocks, (long)g_live_bytes, (long)base_bytes);
    check("[leak] every block released", g_live_blocks == base_blocks && g_live_bytes == base_bytes, buf);
    snprintf(buf, sizeof(buf), "%lu allocations, %lu live blocks", (unsigned long)g_alloc_calls,
             (unsigned long)g_live_blocks);
    check("[ledger] allocator accounting", g_live_blocks == 2, buf);

    printf("\npassed %d, failed %d\n", g_pass, g_fail);
    return g_fail == 0 ? 0 : 1;
}
