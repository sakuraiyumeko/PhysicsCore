/* Batch TA acceptance: per-body SDK controls (sleep / gravity scale / damping).
 *
 * Everything here is a直接量 assertion: analytic closed forms or exact ratios, never "looks fine".
 * Internal state (PCoreBody.sleeping) is read directly on purpose -- the whole point of T1.1 is
 * *when* a body enters sleep, and there is no public "is asleep" query.
 */
#include "pcore_api.h"
#include "pcore_gravity_api.h"
#include "pcore_integrator.h"
#include "pcore_world.h"

#include <math.h>
#include <stdio.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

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

static int g_pass = 0, g_fail = 0;

static void check(const char *name, int ok, const char *detail)
{
    printf("%-56s %s  %s\n", name, ok ? "PASS" : "FAIL", detail ? detail : "");
    if (ok)
        ++g_pass;
    else
        ++g_fail;
}

static PCoreWorld *mk(double g)
{
    PCoreWorld *w = pcore_sdk_create_world(g, 0.0);
    pcore_sdk_init_tables(w);
    pcore_sdk_register_material(w, 0, 0.0, 0.9, 0.0, 0.0, 0.0);
    return w;
}

/* ---------- T1.1 sleep policy ---------- */
static void test_allow_sleep(void)
{
    /* Two boxes side by side on the floor, just touching so they share one island, but neither
       carries the other's weight. (A stacked pair is the wrong fixture: a body that never sleeps
       resting on top of a neighbour makes that neighbour re-solve a live load forever, and the
       whole-island rule would then be fighting the physics rather than the policy.) */
    PCoreWorld *w = mk(9.8);
    pcore_sdk_add_plane(w, (PCoreVec3){0, 0, 0}, (PCoreVec3){0, 1, 0}, 0);
    int free_body = pcore_sdk_add_box(w, (PCoreVec3){0, 0.3, 0}, (PCoreVec3){0.3, 0.3, 0.3},
                                      1.0, 0);
    int pinned = pcore_sdk_add_box(w, (PCoreVec3){0.59, 0.3, 0}, (PCoreVec3){0.3, 0.3, 0.3},
                                   1.0, 0);
    pcore_sdk_set_body_allow_sleep(w, pinned, false);

    for (int i = 0; i < 1200; ++i)
        pcore_sdk_step(w, 1.0 / 120.0, 4, 14);

    PCoreVec3 pa;
    PCoreQuat q;
    pcore_sdk_get_transform(w, pinned, &pa, &q);

    char buf[200];
    snprintf(buf, sizeof buf, "pinned.sleeping=%d free.sleeping=%d  pinned dy=%.2e",
             (int)w->bodies[pinned].sleeping, (int)w->bodies[free_body].sleeping,
             fabs(pa.y - 0.3));
    check("T1.1 allow_sleep=false stays awake after 1200 steps", !w->bodies[pinned].sleeping, buf);
    check("T1.1 allow_sleep=false does not drag its island awake",
          w->bodies[free_body].sleeping && fabs(pa.y - 0.3) < 5e-3, buf);
    pcore_sdk_destroy_world(w);
}

/* ---------- T1.2 gravity scale ---------- */
static int g_symplectic_engaged = 0;

static double free_fall_drop(double gravity, double scale, int with_source)
{
    PCoreWorld *w = mk(gravity);
    if (with_source)
    {
        /* A **real** source (mu != 0) is what flips the world onto the Yoshida/symplectic path --
           integrator_select() ignores mu == 0 sources. Put it far away so its own contribution is
           ~1e-13 m over 1 s and the uniform-gravity part can be isolated by differencing. */
        pcore_sdk_add_gravity_source(w, (PCoreVec3){1e6, 1e6, 1e6}, 1.0);
        /* uniform_g must now report 0: stage A owns the uniform term on this path. */
        g_symplectic_engaged = (w->integration && w->integration->uniform_g(w) == 0.0);
    }
    int b = pcore_sdk_add_sphere(w, (PCoreVec3){0, 1000.0, 0}, 0.5, 2.0, 0);
    pcore_sdk_set_body_gravity_scale(w, b, scale);
    for (int i = 0; i < 240; ++i)
        pcore_sdk_step(w, 1.0 / 240.0, 1, 14);
    PCoreVec3 p;
    PCoreQuat q;
    pcore_sdk_get_transform(w, b, &p, &q);
    pcore_sdk_destroy_world(w);
    return 1000.0 - p.y;
}

static void test_gravity_scale(void)
{
    const double g = 9.8, T = 1.0;
    const double expect = 0.5 * 2.0 * g * T * T; /* scale 2 */
    char buf[192];

    double d2 = free_fall_drop(g, 2.0, 0);
    snprintf(buf, sizeof buf, "drop=%.15g expect=%.15g rel=%.2e", d2, expect,
             fabs(d2 - expect) / expect);
    check("T1.2 scale=2 free fall = 2g t^2/2 (<1e-12)", fabs(d2 - expect) / expect < 1e-12, buf);

    double d0 = free_fall_drop(g, 0.0, 0);
    snprintf(buf, sizeof buf, "drop=%.3e", fabs(d0));
    check("T1.2 scale=0 does not fall at all (<1e-12)", fabs(d0) < 1e-12, buf);

    double d1 = free_fall_drop(g, 1.0, 0);
    double r = d2 / d1;
    snprintf(buf, sizeof buf, "scale2=%.15g scale1=%.15g ratio=%.15g", d2, d1, r);
    check("T1.2 displacement ratio scale2/scale1 = 2 (uniform path)",
          fabs(r - 2.0) < 1e-12, buf);

    /* mixed field: uniform g folded into the 4th-order symplectic wing */
    double s2 = free_fall_drop(g, 2.0, 1);
    double s1 = free_fall_drop(g, 1.0, 1);
    double s0 = free_fall_drop(g, 0.0, 1);
    double rm = s2 - s1;
    snprintf(buf, sizeof buf, "engaged=%d  d(scale2)-d(scale1)=%.15g expect=%.15g  scale0 drop=%.3e",
             g_symplectic_engaged, rm, 0.5 * g * T * T, fabs(s0));
    check("T1.2 the mixed-field run really is on the symplectic path",
          g_symplectic_engaged == 1, buf);
    check("T1.2 symplectic path honours gravity_scale (delta = g t^2/2, <1e-9)",
          fabs(rm - 0.5 * g * T * T) < 1e-9, buf);
    check("T1.2 scale=0 stays still on the symplectic path (<1e-6)", fabs(s0) < 1e-6, buf);
}

/* ---------- T1.3 damping override ---------- */
static void test_damping(void)
{
    char buf[192];

    /* linear: constant force F, effective drag k -> v(t) = (F/k) (1 - exp(-k t / m)) */
    {
        PCoreWorld *w = mk(0.0);
        int b = pcore_sdk_add_sphere(w, (PCoreVec3){0, 0, 0}, 0.5, 2.0, 0);
        const double F = 10.0, k = 5.0, m = 2.0, dt = 1.0 / 240.0;
        const int N = 240;
        pcore_sdk_set_body_damping(w, b, k, -1.0);
        for (int i = 0; i < N; ++i)
        {
            pcore_sdk_apply_force(w, b, (PCoreVec3){F, 0, 0}, (PCoreVec3){0, 0, 0});
            pcore_sdk_step(w, dt, 1, 14);
        }
        PCoreVec3 vl, va;
        pcore_sdk_get_velocity(w, b, &vl, &va);
        const double t = dt * N;
        const double expect = (F / k) * (1.0 - exp(-k * t / m));
        snprintf(buf, sizeof buf, "v=%.15g expect=%.15g rel=%.2e", vl.x, expect,
                 fabs(vl.x - expect) / expect);
        check("T1.3 linear damping v(t) vs analytic (<1e-12)",
              fabs(vl.x - expect) / expect < 1e-12, buf);
        /* long run: terminal velocity F/k */
        for (int i = 0; i < 2400; ++i)
        {
            pcore_sdk_apply_force(w, b, (PCoreVec3){F, 0, 0}, (PCoreVec3){0, 0, 0});
            pcore_sdk_step(w, dt, 1, 14);
        }
        pcore_sdk_get_velocity(w, b, &vl, &va);
        snprintf(buf, sizeof buf, "v_term=%.12g expect=%.12g", vl.x, F / k);
        check("T1.3 linear damping terminal velocity = F/k (<1e-6)",
              fabs(vl.x - F / k) < 1e-6, buf);
        pcore_sdk_destroy_world(w);
    }

    /* angular: no torque, rate gamma -> |L(t)| / |L0| = exp(-gamma t) */
    {
        PCoreWorld *w = mk(0.0);
        int b = pcore_sdk_add_box(w, (PCoreVec3){0, 0, 0}, (PCoreVec3){0.4, 0.2, 0.1}, 3.0, 0);
        const double gamma = 0.5, dt = 1.0 / 240.0;
        const int N = 240;
        pcore_sdk_set_body_damping(w, b, -1.0, gamma);
        pcore_sdk_set_angular_momentum(w, b, (PCoreVec3){3.0, 4.0, 0.0});
        const double L0 = 5.0;
        for (int i = 0; i < N; ++i)
            pcore_sdk_step(w, dt, 1, 14);
        const Vec3 L = w->bodies[b].ang_mom; /* internal type on purpose: ang_mom has no public getter */
        const double ratio = sqrt(L.x * L.x + L.y * L.y + L.z * L.z) / L0;
        const double expect = exp(-gamma * dt * N);
        snprintf(buf, sizeof buf, "ratio=%.15g expect=%.15g rel=%.2e", ratio, expect,
                 fabs(ratio - expect) / expect);
        check("T1.3 angular damping |L| ratio = exp(-gamma t) (<1e-12)",
              fabs(ratio - expect) / expect < 1e-12, buf);
        pcore_sdk_destroy_world(w);
    }
}

int main(void)
{
    test_allow_sleep();
    test_gravity_scale();
    test_damping();
    printf("[ledger] alloc %zu / free-events %zu / live %zu blocks %zu bytes / unknown %zu\n",
           g_alloc_calls, g_alloc_calls - g_live_blocks, g_live_blocks, g_live_bytes,
           g_unknown_frees);
    printf("\npassed %d, failed %d\n", g_pass, g_fail);
    return g_fail == 0 ? 0 : 1;
}
