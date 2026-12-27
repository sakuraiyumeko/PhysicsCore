#ifndef PCORE_PAIR_H
#define PCORE_PAIR_H
#include "pcore_types.h"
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
void pcore_pair_solve_velocity(PCoreBody *bodies, const PCoreSolverInertia *iner, PCoreManifold *m,
                               double restitution_slop);
void pcore_pair_solve_position(PCoreBody *bodies, PCoreManifold *m, double dt);
void pcore_pair_solve_velocity_shock(PCoreBody *bodies, const PCoreSolverInertia *iner, PCoreManifold *m,
                                     double restitution_slop, bool lock_a, bool lock_b);
void pcore_pair_solve_position_shock(PCoreBody *bodies, PCoreManifold *m, double dt, bool lock_a, bool lock_b);
/* 把伪速度积分成位姿（位置 + 指数映射姿态）并把伪速度清零 */
void pcore_pair_apply_pseudo(PCoreBody *b, double dt);
#endif
