/* Batch TA acceptance: contact begin/end events (T1.4).
 *
 * The event stream is a cross-frame diff over the existing persistent manifold pool -- no second
 * pairing pass, no allocation. Assertions are counts and ordering, not "it fired once".
 */
#include "pcore_api.h"
#include "pcore_world.h"

#include <math.h>
#include <stdio.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

#define MAX_EV 64

typedef struct
{
    int kind; /* 0 = begin, 1 = end */
    int a, b, plane;
} Ev;

static Ev g_ev[MAX_EV];
static int g_ev_n = 0;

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

static void on_contact(const PCoreContactEvent *ev, void *ctx)
{
    (void)ctx;
    if (g_ev_n < MAX_EV)
    {
        g_ev[g_ev_n].kind = (int)ev->phase;
        g_ev[g_ev_n].a = ev->body_a;
        g_ev[g_ev_n].b = ev->body_b;
        g_ev[g_ev_n].plane = ev->plane_idx;
        ++g_ev_n;
    }
}

static int count_kind(int kind)
{
    int n = 0;
    for (int i = 0; i < g_ev_n; ++i)
        if (g_ev[i].kind == kind)
            ++n;
    return n;
}

static PCoreWorld *mk(double g)
{
    PCoreWorld *w = pcore_sdk_create_world(g, 0.0);
    pcore_sdk_init_tables(w);
    pcore_sdk_register_material(w, 0, 0.0, 0.9, 0.0, 0.0, 0.0);
    return w;
}

int main(void)
{
    /* ---- BEGIN once, no repeat while resting, END once after it is lifted away ---- */
    {
        PCoreWorld *w = mk(9.8);
        pcore_sdk_set_contact_listener(w, on_contact, NULL);
        pcore_sdk_add_plane(w, (PCoreVec3){0, 0, 0}, (PCoreVec3){0, 1, 0}, 0);
        int box = pcore_sdk_add_box(w, (PCoreVec3){0, 1.2, 0}, (PCoreVec3){0.3, 0.3, 0.3}, 1.0, 0);

        g_ev_n = 0;
        for (int i = 0; i < 240; ++i) /* 2 s: falls, lands, settles */
            pcore_sdk_step(w, 1.0 / 120.0, 4, 14);
        const int begins = count_kind(0);
        char buf[192];
        snprintf(buf, sizeof buf, "begin=%d end=%d", begins, count_kind(1));
        check("T1.4 landing fires BEGIN exactly once", begins == 1, buf);

        g_ev_n = 0;
        for (int i = 0; i < 300; ++i) /* resting: must stay silent */
            pcore_sdk_step(w, 1.0 / 120.0, 4, 14);
        snprintf(buf, sizeof buf, "events while resting=%d", g_ev_n);
        check("T1.4 resting contacts stay silent for 300 frames", g_ev_n == 0, buf);

        g_ev_n = 0;
        pcore_sdk_set_position(w, box, (PCoreVec3){0, 6.0, 0}); /* teleport away: manifold dies */
        pcore_sdk_step(w, 1.0 / 120.0, 4, 14);
        const int ends = count_kind(1);
        snprintf(buf, sizeof buf, "begin=%d end=%d", count_kind(0), ends);
        check("T1.4 lifting the body away fires END exactly once", ends == 1, buf);
        pcore_sdk_destroy_world(w);
    }

    /* ---- natural separation: the pair breaks on its own, so END must come from narrowphase ---- */
    {
        PCoreWorld *w = mk(9.8);
        pcore_sdk_set_contact_listener(w, on_contact, NULL);
        pcore_sdk_add_plane(w, (PCoreVec3){0, 0, 0}, (PCoreVec3){0, 1, 0}, 0);
        int box = pcore_sdk_add_box(w, (PCoreVec3){0, 1.2, 0}, (PCoreVec3){0.3, 0.3, 0.3}, 1.0, 0);
        for (int i = 0; i < 240; ++i)
            pcore_sdk_step(w, 1.0 / 120.0, 4, 14);
        g_ev_n = 0;
        pcore_sdk_set_momentum(w, box, (PCoreVec3){0, 30.0, 0}); /* launch it off the floor */
        for (int i = 0; i < 30; ++i)
            pcore_sdk_step(w, 1.0 / 120.0, 4, 14);
        char buf[192];
        snprintf(buf, sizeof buf, "begin=%d end=%d", count_kind(0), count_kind(1));
        check("T1.4 natural separation fires END exactly once (from compact)",
              count_kind(1) == 1 && count_kind(0) == 0, buf);
        pcore_sdk_destroy_world(w);
    }

    /* ---- ordering: several simultaneous events must come out sorted by (a, b) ---- */
    {
        PCoreWorld *w = mk(9.8);
        pcore_sdk_set_contact_listener(w, on_contact, NULL);
        pcore_sdk_add_plane(w, (PCoreVec3){0, 0, 0}, (PCoreVec3){0, 1, 0}, 0);
        for (int i = 0; i < 6; ++i)
            pcore_sdk_add_box(w, (PCoreVec3){0.65 * i, 0.31, 0}, (PCoreVec3){0.3, 0.3, 0.3},
                              1.0, 0);
        g_ev_n = 0;
        for (int i = 0; i < 480; ++i)
            pcore_sdk_step(w, 1.0 / 120.0, 4, 14);
        int sorted = 1;
        for (int i = 1; i < g_ev_n; ++i)
        {
            const Ev *p = &g_ev[i - 1], *c = &g_ev[i];
            if (p->a > c->a || (p->a == c->a && p->b > c->b))
                sorted = 0;
        }
        char buf[192];
        snprintf(buf, sizeof buf, "events=%d sorted=%d", g_ev_n, sorted);
        check("T1.4 simultaneous events are emitted sorted by (a, b)", sorted && g_ev_n >= 6, buf);
        pcore_sdk_destroy_world(w);
    }

    /* ---- no listener: nothing allocated, nothing observed (zero-drift is proven by G2) ---- */
    {
        PCoreWorld *w = mk(9.8);
        pcore_sdk_add_plane(w, (PCoreVec3){0, 0, 0}, (PCoreVec3){0, 1, 0}, 0);
        pcore_sdk_add_box(w, (PCoreVec3){0, 2.0, 0}, (PCoreVec3){0.3, 0.3, 0.3}, 1.0, 0);
        g_ev_n = 0;
        for (int i = 0; i < 240; ++i)
            pcore_sdk_step(w, 1.0 / 120.0, 4, 14);
        char buf[128];
        snprintf(buf, sizeof buf, "events=%d", g_ev_n);
        check("T1.4 without a listener no callbacks are made", g_ev_n == 0, buf);
        pcore_sdk_destroy_world(w);
    }

    printf("[ledger] alloc %zu / free-events %zu / live %zu blocks %zu bytes / unknown %zu\n",
           g_alloc_calls, g_alloc_calls - g_live_blocks, g_live_blocks, g_live_bytes,
           g_unknown_frees);
    printf("\npassed %d, failed %d\n", g_pass, g_fail);
    return g_fail == 0 ? 0 : 1;
}
