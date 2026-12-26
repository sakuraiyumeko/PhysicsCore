#include "pcore_platform.h"

#include <stdlib.h>
#include <time.h>

#if defined(_WIN32)
#include <windows.h>

static double platform_now_us(void)
{
    static LARGE_INTEGER freq;
    LARGE_INTEGER now;
    if (freq.QuadPart == 0)
        QueryPerformanceFrequency(&freq);
    QueryPerformanceCounter(&now);
    return (double)now.QuadPart * 1e6 / (double)freq.QuadPart;
}

#else /* POSIX / 裸 C11 */

static double platform_now_us(void)
{
    struct timespec ts;
#if defined(CLOCK_MONOTONIC)
    /* 需要 -D_POSIX_C_SOURCE=199309L 才会被声明（CMakeLists 已按平台补上） */
    if (clock_gettime(CLOCK_MONOTONIC, &ts) == 0)
        return (double)ts.tv_sec * 1e6 + (double)ts.tv_nsec / 1e3;
#endif
    /* 回退：C11 timespec_get。不是严格单调（会跟着墙上时钟跳），
       但只在没有 CLOCK_MONOTONIC 的平台上才走到这里。 */
    if (timespec_get(&ts, TIME_UTC) == TIME_UTC)
        return (double)ts.tv_sec * 1e6 + (double)ts.tv_nsec / 1e3;
    return (double)clock() * 1e6 / (double)CLOCKS_PER_SEC;
}

#endif

double pcore_platform_clock_us(PCoreClockHook hook, void *ctx)
{
    return hook ? hook(ctx) : platform_now_us();
}

/* ---------- 分配器 ---------- */

static void *default_alloc(void *ctx, size_t size)
{
    (void)ctx;
    return malloc(size);
}

static void default_free(void *ctx, void *ptr)
{
    (void)ctx;
    free(ptr);
}

void pcore_allocator_set_default(PCoreAllocator *a)
{
    if (!a)
        return;
    a->ctx = NULL;
    a->alloc = default_alloc;
    a->free = default_free;
}

void *pcore_allocator_alloc(const PCoreAllocator *a, size_t size)
{
    if (!a || !a->alloc)
        return malloc(size);
    return a->alloc(a->ctx, size);
}

void pcore_allocator_free(const PCoreAllocator *a, void *ptr)
{
    if (!ptr)
        return;
    if (!a || !a->free)
    {
        free(ptr);
        return;
    }
    a->free(a->ctx, ptr);
}
