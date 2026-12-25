#ifndef PCORE_QUERY_H
#define PCORE_QUERY_H

#include "pcore_world.h"
#include <stdbool.h>
#include <stdint.h>

typedef struct
{
    bool hit;
    int body_id;   // 命中刚体索引，未命中刚体（如命中平面）时为 -1
    int plane_id;  // 命中平面索引，命中刚体时为 -1
    Vec3 point;    // 世界坐标系交点
    Vec3 normal;   // 表面外法线（单位向量）
    double distance; // 沿归一化射线方向的距离
} PCoreRayHit;

// 纯解析射线求交（支持 Plane / Sphere / OBB Box，支持位掩码过滤）
bool pcore_world_raycast(const PCoreWorld *w, Vec3 origin, Vec3 dir, double max_dist,
                         uint32_t layer_mask, PCoreRayHit *out_hit);

// 纯空间球体重叠查询（返回相交刚体数量，并将刚体 ID 写入 out_body_ids）
int pcore_world_overlap_sphere(const PCoreWorld *w, Vec3 center, double radius,
                               uint32_t layer_mask, int *out_body_ids, int max_results);

#endif
