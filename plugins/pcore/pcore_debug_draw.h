#ifndef PCORE_DEBUG_DRAW_H
#define PCORE_DEBUG_DRAW_H

/* 凸包线框棱表生成器 —— **插件内部的几何辅助，不属于物理内核**。

   它原本挂在 sdk/pcore 下当"外置辅助"，但唯一的调用方就是本插件（渲染桥）。
   收官提交把它彻底移出内核目录：
   - 不再有 PCORE_API 导出标记，不编进 pcore 核心库（不污染公开 ABI）；
   - 不 include 任何 pcore 内核头，只用标准 math.h；
   - 纯函数：顶点流进、索引对出，不 malloc / 不 free / 不读不写任何全局状态，
     可以随便多线程并发调。

   内核那边：PCoreWorld 里没有任何视图数据，`PCoreRenderPart.edges` 恒为 NULL / 0，
   想画线框的调用方自己带缓冲区来调本函数。 */

#ifdef __cplusplus
extern "C" {
#endif

/* 生成凸包的线框棱表（已剔除共面三角剖分留下的对角线）。
   返回写入的棱数；0 表示几何退化 / 顶点数越界 / 缓冲区不够。
   points_xyz 必须是 3 * point_count 个连续 double（PCoreRenderPart.points 就是这个布局）。
   out_edge_indices 每条棱写两个顶点下标（2 * 棱数 个 int）。 */
int pcore_debug_build_convex_edges(const double *points_xyz, int point_count, int *out_edge_indices, int max_edges);

#ifdef __cplusplus
}
#endif

#endif
