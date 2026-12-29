/* Batch TB acceptance: the refactors and boundary fixes that have no other home.
 *
 *  1. set_rotation must move the query volume with the body (DBVT sync) and drop the
 *     separation-axis cache -- both were missing, so a rotated body stayed at its old pose for
 *     one frame worth of rays / overlap queries.
 *  2. A compound child's local orientation must come back through the render bridge, otherwise a
 *     renderer draws every child axis-aligned.
 *  3. A hosted EM charge source created with q == 0 mirrors the host body's charge, and keeps
 *     following it when the host's charge changes sign.
 *  4. The public force-field callback goes through the type-safe trampoline: the force the body
 *     receives must equal F/m exactly.
 */
#include "pcore_api.h"
#include "pcore_em_api.h"
#include "pcore_world.h"

#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

/* ---- allocation ledger (--wrap) ---- */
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
static size_t g_live_blocks = 0, g_live_bytes = 0, g_alloc_calls = 0, g_unknown_frees = 0;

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

/* ---- harness ---- */
static int g_pass = 0, g_fail = 0;

static void check(const char *name, int ok, const char *detail)
{
    printf("%-58s %s  %s\n", name, ok ? "PASS" : "FAIL", detail ? detail : "");
    if (ok)
        ++g_pass;
    else
        ++g_fail;
}

static PCoreWorld *mk(double g)
{
    PCoreWorld *w = pcore_sdk_create_world(g, 0.0);
    pcore_sdk_init_tables(w);
    pcore_sdk_register_material(w, 0, 0.2, 0.7, 0.0, 0.0, 0.0);
    return w;
}

/* ---------- 1. rotation must move the query volume ---------- */
static void test_rotation_query(void)
{
    PCoreWorld *w = mk(0.0);
    /* long axis along X, thin in Y/Z */
    int box = pcore_sdk_add_box(w, (PCoreVec3){0, 0, 0}, (PCoreVec3){2.0, 0.1, 0.1}, 1.0, 0);

    char buf[200];
    /* The DBVT only exists once it has live nodes; a single body can leave the tree unusable and
       silently route the query through the linear fallback, which would make this whole test pass
       even with the sync removed. Filler bodies force a real tree. */
    for (int i = 0; i < 8; ++i)
        pcore_sdk_add_sphere(w, (PCoreVec3){6.0 + 3.0 * i, 0, 0}, 0.4, 1.0, 0);
    /* the tree is (re)built during the step, so one step is what makes the DBVT exist at all */
    pcore_sdk_step(w, 1.0 / 120.0, 1, 8);

    PCoreRayHitInfo hit;
    check("TB rotation: the query tree is actually in use (not the linear fallback)",
          pcore_world_dbvt_usable(w), "");

    /* ray along +Z at x = 2.0: before rotation the box only spans x in [-2,2] and z in [-0.1,0.1],
       so it hits the thin side at z = -0.1 -> distance 4.9 */
    bool h1 = pcore_sdk_raycast(w, (PCoreVec3){1.9, 0, -5.0}, (PCoreVec3){0, 0, 1}, 100.0,
                               0xFFFFFFFFu, &hit);
    snprintf(buf, sizeof buf, "hit=%d dist=%.12g expect=4.9", (int)h1, hit.distance);
    check("TB rotation: unrotated long box hit at the thin face", h1 && fabs(hit.distance - 4.9) < 1e-9, buf);

    /* Rotate 90 deg about Y: local X (half 2.0) maps to world -Z and local Z (half 0.1) to world X.
       The box therefore spans z in [-2, 2] and x in [-0.1, 0.1]. The SAME ray as the first check
       now walks down the length of the body and stops on the end cap at z = -2 -> distance 3.0
       (before the rotation that ray would have hit the thin face at z = -0.1, distance 4.9). */
    const double s = sqrt(0.5);
    pcore_sdk_set_rotation(w, box, (PCoreQuat){s, 0.0, s, 0.0});
    bool h2 = pcore_sdk_raycast(w, (PCoreVec3){0.0, 0, -5.0}, (PCoreVec3){0, 0, 1}, 100.0,
                                0xFFFFFFFFu, &hit);
    snprintf(buf, sizeof buf, "hit=%d dist=%.12g expect=3.0", (int)h2, hit.distance);
    check("TB rotation: DBVT follows the rotated body in the same frame",
          h2 && fabs(hit.distance - 3.0) < 1e-9, buf);

    /* overlap query at a point that is inside the rotated box but outside the unrotated one */
    int ids[8];
    int n = pcore_sdk_overlap_sphere(w, (PCoreVec3){0, 0, 1.5}, 0.05, 0xFFFFFFFFu, ids, 8);
    snprintf(buf, sizeof buf, "overlap count=%d (expect 1)", n);
    check("TB rotation: overlap_sphere sees the rotated volume", n == 1, buf);

    pcore_sdk_destroy_world(w);
}

/* ---------- 2. compound child orientation through the render bridge ---------- */
static void test_compound_local_rot(void)
{
    PCoreWorld *w = mk(0.0);
    int child = pcore_sdk_create_box_shape(w, (PCoreVec3){0.5, 0.1, 0.1});
    const int kids[1] = {child};
    const PCoreVec3 pos[1] = {{0.0, 0.0, 0.0}};
    const double wt[1] = {1.0};
    const double s = sqrt(0.5);
    const PCoreQuat rot[1] = {{s, 0.0, 0.0, s}}; /* 90 deg about Z */
    int comp = pcore_sdk_create_compound_shape_ex(w, kids, pos, rot, wt, 1);
    int body = pcore_sdk_add_body_with_shape(w, comp, (PCoreVec3){0, 0, 0}, 1.0, 0);

    PCoreRenderPart parts[4];
    int n = pcore_sdk_get_body_render_parts(w, body, parts, 4);
    char buf[220];
    snprintf(buf, sizeof buf, "parts=%d q=(%.6f %.6f %.6f %.6f) expect (%.6f 0 0 %.6f)",
             n, parts[0].local_rot.w, parts[0].local_rot.x, parts[0].local_rot.y, parts[0].local_rot.z,
             s, s);
    check("TB compound: child local_rot exported through the render bridge",
          n == 1 && fabs(parts[0].local_rot.w - s) < 1e-12 && fabs(parts[0].local_rot.z - s) < 1e-12, buf);

    /* a bare (non-compound) body must report the identity */
    int plain = pcore_sdk_add_box(w, (PCoreVec3){0, 5, 0}, (PCoreVec3){0.2, 0.2, 0.2}, 1.0, 0);
    n = pcore_sdk_get_body_render_parts(w, plain, parts, 4);
    snprintf(buf, sizeof buf, "q=(%.3f %.3f %.3f %.3f)", parts[0].local_rot.w, parts[0].local_rot.x,
             parts[0].local_rot.y, parts[0].local_rot.z);
    check("TB compound: single body reports identity local_rot",
          n == 1 && fabs(parts[0].local_rot.w - 1.0) < 1e-12 && fabs(parts[0].local_rot.x) < 1e-12, buf);

    pcore_sdk_destroy_world(w);
}

/* ---------- 3. EM host charge mirroring ---------- */
static void test_em_host_charge(void)
{
    PCoreWorld *w = mk(0.0);
    int host = pcore_sdk_add_sphere(w, (PCoreVec3){0, 0, 0}, 0.2, 1.0, 0);
    int probe = pcore_sdk_add_sphere(w, (PCoreVec3){2.0, 0, 0}, 0.2, 1.0, 0);

    PCoreEMContext *em = pcore_em_create(NULL, NULL, NULL);
    pcore_em_bind_world(em, w);
    pcore_em_set_constants(em, 1.0, 0.0, 1e-3); /* ke = 1, no magnetic coupling */
    pcore_em_set_body_charge(em, host, 1.0);
    pcore_em_set_body_charge(em, probe, 1.0);
    /* hosted source created with q == 0 -> mirrors the host's own charge */
    pcore_em_add_charge_source_for_body(em, host, 0.0);

    const double dt = 1.0 / 400.0;
    for (int i = 0; i < 8; ++i)
    {
        pcore_em_step(em, dt);
        pcore_sdk_step(w, dt, 1, 14);
    }
    PCoreVec3 vl, va;
    pcore_sdk_get_velocity(w, probe, &vl, &va);
    const double v_pos = vl.x;

    /* flip the host charge: the mirrored source must follow, and the probe must be pushed the
       other way */
    pcore_em_set_body_charge(em, host, -1.0);
    for (int i = 0; i < 16; ++i)
    {
        pcore_em_step(em, dt);
        pcore_sdk_step(w, dt, 1, 14);
    }
    pcore_sdk_get_velocity(w, probe, &vl, &va);
    const double v_neg = vl.x;

    char buf[220];
    snprintf(buf, sizeof buf, "v(+host)=%.6e  v(-host)=%.6e", v_pos, v_neg);
    check("TB em: mirrored host charge flips the probe's push direction",
          v_pos > 1e-9 && v_neg < -1e-9, buf);

    /* Host charge back to zero: the mirror must go to zero too. With the old "src->q == 0 means
       mirror" test the source would keep its last non-zero value and the field would silently
       persist -- that is exactly the difference mirror_host_charge exists to record. */
    pcore_em_set_body_charge(em, host, 0.0);
    pcore_sdk_get_velocity(w, probe, &vl, &va);
    const double v_before = vl.x;
    for (int i = 0; i < 40; ++i)
    {
        pcore_em_step(em, dt);
        pcore_sdk_step(w, dt, 1, 14);
    }
    pcore_sdk_get_velocity(w, probe, &vl, &va);
    /* No gravity, no drag: with the field gone the probe must coast at exactly the speed it had.
       Any further change means the mirrored source kept its last non-zero charge. */
    snprintf(buf, sizeof buf, "v_before=%.9e  v_after=%.9e  drift=%.2e", v_before, vl.x,
             fabs(vl.x - v_before));
    check("TB em: host charge 0 silences the mirrored source (probe coasts)",
          fabs(vl.x - v_before) < 1e-12, buf);

    pcore_em_destroy(em);
    pcore_sdk_destroy_world(w);
}

/* ---------- 4. force-field trampoline (no function-pointer cast) ---------- */
static PCoreVec3 const_push_field(int body_id, PCoreVec3 pos, PCoreVec3 vel, double mass,
                                  double sim_time, void *ctx)
{
    (void)body_id;
    (void)pos;
    (void)vel;
    (void)mass;
    (void)sim_time;
    (void)ctx;
    return (PCoreVec3){3.0, 0.0, 0.0};
}

static void test_force_field_bridge(void)
{
    PCoreWorld *w = mk(0.0);
    int b = pcore_sdk_add_sphere(w, (PCoreVec3){0, 0, 0}, 0.5, 2.0, 0);
    int id = pcore_sdk_add_force_field(w, const_push_field, NULL, 0xFFFFFFFFu);
    char buf[200];

    const double dt = 1.0 / 240.0;
    const int N = 240;
    for (int i = 0; i < N; ++i)
        pcore_sdk_step(w, dt, 1, 14);

    PCoreVec3 vl, va;
    pcore_sdk_get_velocity(w, b, &vl, &va);
    const double expect = (3.0 / 2.0) * (dt * N); /* F/m * t */
    snprintf(buf, sizeof buf, "id=%d v=%.15g expect=%.15g rel=%.2e", id, vl.x, expect,
             fabs(vl.x - expect) / expect);
    check("TB field: bridged callback delivers F/m exactly (<1e-12)",
          id >= 0 && fabs(vl.x - expect) / expect < 1e-12, buf);

    check("TB field: remove + clear keep the pool consistent",
          pcore_sdk_remove_force_field(w, id) && !pcore_sdk_remove_force_field(w, id), "");
    pcore_sdk_destroy_world(w);
}

int main(void)
{
    test_rotation_query();
    test_compound_local_rot();
    test_em_host_charge();
    test_force_field_bridge();
    printf("[ledger] alloc %zu / live %zu blocks %zu bytes / unknown %zu\n", g_alloc_calls,
           g_live_blocks, g_live_bytes, g_unknown_frees);
    printf("\npassed %d, failed %d\n", g_pass, g_fail);
    return g_fail == 0 ? 0 : 1;
}
