#ifndef PCORE_DEBUG_DRAW_H
#define PCORE_DEBUG_DRAW_H

/* 视图渲染拓扑（凸包棱表）——**不属于内核，也不持有任何世界状态**。
   凸包碰撞只用顶点 + 半空间平面，棱表纯粹是给渲染/调试画线框用的。

   提交 3 把它彻底剥离：
   - 内核（pcore_world / pcore_shape / pcore_sdk）不再 include 本头、不再调用、不再分配；
   - PCoreWorld 里没有 debug_edges[]，`PCoreRenderPart.edges` 恒为 NULL / 0（向后兼容）；
   - 想画线框的调用方（渲染桥插件 / 测试）自己拿缓冲区来装：
     传顶点流（3 * point_count 个 double），本函数只往 out_edge_indices 里写
     2 * 棱数 个 int，最多写 max_edges 条棱。
     不 malloc、不 free、不读不写任何全局/世界状态，可以随便多线程并发调。 */

#include "pcore_api.h"
#include "pcore_types.h"

#ifdef __cplusplus
extern "C" {
#endif

/* 生成凸包的线框棱表（已剔除共面三角剖分留下的对角线）。
   返回写入的棱数；0 表示几何退化 / 顶点数越界 / 缓冲区不够。
   points_xyz 必须是 3 * point_count 个连续 double（PCoreRenderPart.points 就是这个布局）。
   out_edge_indices 每条棱写两个顶点下标（2 * 棱数 个 int）。 */
PCORE_API int pcore_debug_build_convex_edges(const double *points_xyz, int point_count, int *out_edge_indices,
                                             int max_edges);

#ifdef __cplusplus
}
#endif

#endif
