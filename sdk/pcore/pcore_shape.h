#ifndef PCORE_SHAPE_H
#define PCORE_SHAPE_H

/* 形状子系统：
   - 形状资源工厂与生命周期（create_*_shape / destroy_shape / clear_shapes）
   - 凸包拓扑（棱表 + 半空间平面表）
   - 每种形状的静态策略表 PCoreShapeOps（包围盒 / 惯量 / 迎风面积 / 射线 / 球重叠）

   调用方（world / single / query）只通过 pcore_shape_* 的分派入口和
   pcore_shape_get_ops 访问，不再自己写 if-else 形状链。 */

#include "pcore_types.h"

/* 一种形状的静态行为集合。表本身是 const，进程内只读、无状态。 */
typedef struct PCoreShapeOps
{
    /* 用该形状重算刚体的世界包围盒 */
    void (*compute_aabb)(PCoreBody *b);
    /* 用该形状重算刚体的体坐标逆惯量 */
    void (*compute_inertia)(PCoreBody *b);
    /* 沿运动方向投影的迎风面积（axes 为步初体轴系） */
    double (*projected_area)(const PCoreBody *b, const Vec3 axes[3]);
    /* 射线求交；命中时 out_t 为世界空间距离 */
    bool (*raycast)(const PCoreBody *b, Vec3 orig, Vec3 dir, double max_dist, double *out_t, Vec3 *out_n);
    /* 球体重叠查询 */
    bool (*overlap_sphere)(const PCoreBody *b, Vec3 center, double radius);
} PCoreShapeOps;

/* 非法枚举返回一张安全的空表（函数指针全为 NULL），绝不越界访问 */
const PCoreShapeOps *pcore_shape_get_ops(PCoreShape type);

/* ---------- 分派入口（内部会查表） ---------- */
void pcore_shape_update_aabb(PCoreBody *b);
void pcore_shape_update_inertia(PCoreBody *b);
double pcore_shape_projected_area(const PCoreBody *b, const Vec3 axes[3]);
bool pcore_shape_raycast(const PCoreBody *b, Vec3 orig, Vec3 dir, double max_dist, double *out_t, Vec3 *out_n);
bool pcore_shape_overlap_sphere(const PCoreBody *b, Vec3 center, double radius);

/* 形状资源工厂/销毁仍以 pcore_world_* 的公开签名实现在本模块里，
   声明见 pcore_world.h（对外 API 不变），此处不再重复导出。 */

#endif
