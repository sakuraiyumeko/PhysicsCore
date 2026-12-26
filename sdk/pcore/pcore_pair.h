#ifndef PCORE_PAIR_H
#define PCORE_PAIR_H
#include "pcore_types.h"
bool pcore_pair_detect_plane(const PCoreBody *a, int idx_a, const PCorePlane *pl, int idx_pl,
                             PCorePairProp prop, PCoreManifold *out_m);
bool pcore_pair_detect_bodies(const PCoreBody *a, int idx_a, const PCoreBody *b, int idx_b,
                              PCorePairProp prop, PCoreManifold *out_m);
void pcore_pair_warm_start(PCoreBody *bodies, const PCoreManifold *m);
void pcore_pair_solve_velocity(PCoreBody *bodies, PCoreManifold *m, double restitution_slop);
void pcore_pair_solve_position(PCoreBody *bodies, PCoreManifold *m, double dt);
void pcore_pair_solve_velocity_shock(PCoreBody *bodies, PCoreManifold *m, double restitution_slop,
                                     bool lock_a, bool lock_b);
void pcore_pair_solve_position_shock(PCoreBody *bodies, PCoreManifold *m, double dt, bool lock_a, bool lock_b);
/* 把伪速度积分成位姿（位置 + 指数映射姿态）并把伪速度清零 */
void pcore_pair_apply_pseudo(PCoreBody *b, double dt);
#endif
