#ifndef PCORE_DEBUG_DRAW_H
#define PCORE_DEBUG_DRAW_H

/* 视图渲染拓扑（凸包棱表）——不属于内核。
   凸包碰撞只用顶点 + 半空间平面，棱表纯粹是给渲染/调试画线框用的；
   所以它被从 PCoreShapeAsset 里搬出来，改成按 shape_id 惰性缓存：
   - 第一次被问到才枚举面、剔除共面对角线；
   - 缓存在 PCoreWorld 的 debug_edges[] 里，内存由世界分配器托管，
     形状销毁 / 清空形状 / 世界重置时统一回收；
   - 查询返回的指针属于世界，调用方不得 free（也绝不会拿到裸 malloc 指针）。 */

#include "pcore_types.h"

struct PCoreWorld;

/* 取凸包的棱表。成功返回 true 并写 out_edges / out_edge_count；
   形状不是凸包、顶点数越界或退化时返回 false（out 不动）。 */
bool pcore_debug_draw_convex_edges(struct PCoreWorld *w, int shape_id, const int **out_edges, int *out_edge_count);

/* 丢掉单个形状的缓存（destroy_shape / clear_shapes 逐个槽位调用） */
void pcore_debug_draw_drop_shape(struct PCoreWorld *w, int shape_id);

#endif
