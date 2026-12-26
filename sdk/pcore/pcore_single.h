#ifndef PCORE_SINGLE_H
#define PCORE_SINGLE_H
#include "pcore_types.h"

void pcore_single_quat_axes(Quat q, Vec3 axes[3]);
Vec3 pcore_single_ang_vel(const PCoreBody *b, const Vec3 axes[3]);
double pcore_single_rot_inv_inertia(const PCoreBody *b, const Vec3 axes[3], Vec3 r, Vec3 dir);
void pcore_single_apply_impulse(PCoreBody *b, Vec3 impulse, Vec3 r);
void pcore_single_apply_force(PCoreBody *b, Vec3 force, Vec3 r);
// advance_position: 是否由本次调用推进位置。有平方反比引力源时，自由飞行已经被
// Yoshida 阶段做过了，这里必须传 false，否则每步会走 2*dt 的位移。
void pcore_single_step(PCoreBody *b, const PCoreMaterial *mat, double dt, double g, double density,
                       bool advance_position);

#endif
