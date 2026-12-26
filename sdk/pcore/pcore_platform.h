#ifndef PCORE_PLATFORM_H
#define PCORE_PLATFORM_H

/* 平台服务层：把"跟操作系统打交道"的两件事收口到这一处。
   1) 单调微秒时钟 —— 默认用 Windows QPC / POSIX CLOCK_MONOTONIC / C11 timespec_get，
      也可以由调用方注入自己的时钟（PCORE_API 的 pcore_sdk_set_clock）。
   2) 可插拔内存分配器 —— PCoreWorld 内部全部堆分配走这里，
      自定义分配器（PCoreAllocatorSpec）在 pcore_sdk.c 里转换成内部结构。

   引擎其余模块不允许再直接 #include <windows.h> 或调 clock_gettime。 */

#include <stddef.h>

/* 时钟钩子：返回单调递增的微秒数。ctx 是调用方注册时给回来的指针。
   内部名字有意避开公开头文件里的 PCoreClockFn（红线 3：公开/内部类型不可同名）。 */
typedef double (*PCoreClockHook)(void *ctx);

/* 取当前微秒数：hook 非空就走注入的时钟，否则用平台默认时钟。
   ctx 只在 hook 非空时有意义。 */
double pcore_platform_clock_us(PCoreClockHook hook, void *ctx);

/* 内存分配器。【为什么没有 realloc 钩子】
   引擎的堆分配只有"建形状时一次分配、销毁时整块释放"一种形态（凸包顶点/半空间平面、
   网格三角形与 BVH 节点、调试棱表），没有任何一条路径需要原地扩容。
   加一个永远不被调用的 realloc 只会变成死 API，所以这里只保留 alloc/free。 */
typedef struct PCoreAllocator
{
    void *ctx;
    void *(*alloc)(void *ctx, size_t size);
    void (*free)(void *ctx, void *ptr);
} PCoreAllocator;

/* 默认分配器 = malloc / free */
void pcore_allocator_set_default(PCoreAllocator *a);
void *pcore_allocator_alloc(const PCoreAllocator *a, size_t size);
void pcore_allocator_free(const PCoreAllocator *a, void *ptr);

#endif
