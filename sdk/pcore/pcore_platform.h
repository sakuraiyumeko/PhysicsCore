#ifndef PCORE_PLATFORM_H
#define PCORE_PLATFORM_H

/* Platform services layer: funnels the two "talk to the OS" concerns into this single place.
   1) Monotonic microsecond clock -- Windows QPC / POSIX CLOCK_MONOTONIC / C11 timespec_get by
      default, and the caller may inject its own clock (PCORE_API pcore_sdk_set_clock).
   2) Pluggable memory allocator -- all heap allocation inside PCoreWorld goes through here; the
      custom allocator (PCoreAllocatorSpec) is converted into the internal structure in pcore_sdk.c.

   No other engine module may #include <windows.h> or call clock_gettime directly. */

#include <stddef.h>

/* Clock hook: returns a monotonically increasing microsecond count. ctx is the pointer the caller
   handed back at registration time.
   The internal name deliberately avoids PCoreClockFn from the public headers (red line 3: public
   and internal types must not share a name). */
typedef double (*PCoreClockHook)(void *ctx);

/* Get the current microsecond count: a non-null hook uses the injected clock, otherwise the
   platform default.
   ctx only means anything when hook is non-null. */
double pcore_platform_clock_us(PCoreClockHook hook, void *ctx);

/* Memory allocator. [Why there is no realloc hook]
   The engine's heap allocation has exactly one shape -- "allocate once when building a shape,
   release the whole block on destroy" (convex vertices / half-space planes, mesh triangles and BVH
   nodes, debug edge table) -- and no path ever needs in-place growth.
   Adding a realloc that would never be called only creates a dead API, so only alloc/free survive here. */
typedef struct PCoreAllocator
{
    void *ctx;
    void *(*alloc)(void *ctx, size_t size);
    void (*free)(void *ctx, void *ptr);
} PCoreAllocator;

/* Default allocator = malloc / free */
void pcore_allocator_set_default(PCoreAllocator *a);
void *pcore_allocator_alloc(const PCoreAllocator *a, size_t size);
void pcore_allocator_free(const PCoreAllocator *a, void *ptr);

#endif
