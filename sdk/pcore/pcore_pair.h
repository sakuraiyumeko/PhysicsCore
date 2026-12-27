#ifndef PCORE_PAIR_H
#define PCORE_PAIR_H
#include "pcore_math.h"
#include "pcore_types.h"
/* 对称世界逆惯量张量乘向量 / 沿 dir 的角向有效质量倒数。
   求解器与预计算（world 侧）共用同一份实现，避免两处数学口径漂移。 */
static inline Vec3 pcore_inertia_mul(const PCoreSolverInertia *si, Vec3 L)
{
    return (Vec3){si->ixx * L.x + si->ixy * L.y + si->ixz * L.z,
                  si->ixy * L.x + si->iyy * L.y + si->iyz * L.z,
                  si->ixz * L.x + si->iyz * L.y + si->izz * L.z};
}

static inline double pcore_inertia_rot_term(const PCoreSolverInertia *si, Vec3 r, Vec3 dir)
{
    Vec3 rc = v3_cross(r, dir);
    return v3_dot(rc, pcore_inertia_mul(si, rc));
}

bool pcore_pair_detect_plane(const PCoreBody *a, int idx_a, const PCorePlane *pl, int idx_pl,
                             PCorePairProp prop, PCoreManifold *out_m);
bool pcore_pair_detect_bodies(const PCoreBody *a, int idx_a, const PCoreBody *b, int idx_b,
                              PCorePairProp prop, PCoreManifold *out_m);
/* 跨帧热启动：acc_jn/jt 乘 PCORE_WARM_START_FACTOR 后施加，并同步写回累计值 */
void pcore_pair_warm_start(PCoreBody *bodies, PCoreManifold *m);
/* 4 点剪枝：保留支撑面积最大的 4 个点，返回保留数量（原地压缩）。窄相检测与
   持久流形合并共用同一套选择逻辑，避免"检测截前 4 个点导致支撑面退化"。
   select 版本只算下标，供需要同步搬移平行数组（冷/热分离后的锚点数组）的调用方使用。 */
int pcore_pair_select_points(const PCoreContactPoint *pts, int count, int *out_keep);
int pcore_pair_prune_points(PCoreContactPoint *pts, int count);
/* iner 是 1:1 对应 bodies 的世界逆惯量缓存（见 PCoreSolverInertia）。
   动量空间求解只读它，不再每轮重算体轴系投影。 */
/* cc 指向该流形自己的 4 个预计算块（PCoreContactCache[PCORE_MAX_MANIFOLD_POINTS]）。 */
/* 返回本次调用产生的最大冲量修正绝对值（按岛残差早退用）。 */
double pcore_pair_solve_velocity(PCoreBody *bodies, const PCoreSolverInertia *iner, const PCoreContactCache *cc,
                                 PCoreManifold *m, double restitution_slop);
void pcore_pair_solve_position(PCoreBody *bodies, PCoreManifold *m, double dt);
double pcore_pair_solve_velocity_shock(PCoreBody *bodies, const PCoreSolverInertia *iner,
                                       const PCoreContactCache *cc, PCoreManifold *m, double restitution_slop,
                                       bool lock_a, bool lock_b);
void pcore_pair_solve_position_shock(PCoreBody *bodies, PCoreManifold *m, double dt, bool lock_a, bool lock_b);
/* 把伪速度积分成位姿（位置 + 指数映射姿态）并把伪速度清零 */
void pcore_pair_apply_pseudo(PCoreBody *b, double dt);
#endif
