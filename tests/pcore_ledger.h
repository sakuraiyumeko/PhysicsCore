/* Shared --wrap allocation ledger for the end-to-end acceptance tests.
   Copied verbatim out of pcore_body_controls.c so TB's ragdoll test can assert net bytes 0 without
   duplicating 100 lines of bookkeeping. Include it in exactly one translation unit that is linked
   with -Wl,--wrap=malloc -Wl,--wrap=calloc -Wl,--wrap=realloc -Wl,--wrap=free.
   Provide ledger_report() at the end of main. */
#ifndef PCORE_LEDGER_H
#define PCORE_LEDGER_H

#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>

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


#endif
