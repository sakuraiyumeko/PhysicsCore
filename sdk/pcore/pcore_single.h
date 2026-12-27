#ifndef PCORE_SINGLE_H
#define PCORE_SINGLE_H
#include "pcore_types.h"

/* quat_axes / ang_vel / rot_inv_inertia 都是纯数学，已上提到 pcore_math.h。
   本头只保留"刚体步进"与"外力施加"两件真正属于积分器的活。 */
void pcore_single_apply_impulse(PCoreBody *b, Vec3 impulse, Vec3 r);
void pcore_single_apply_force(PCoreBody *b, Vec3 force, Vec3 r);
// advance_position: 是否由本次调用推进位置。有平方反比引力源时，自由飞行已经被
// Yoshida 阶段做过了，这里必须传 false，否则每步会走 2*dt 的位移。
// s_proj：沿运动方向的迎风投影面积，由调用方（world）按形状策略算好传进来。
// 以前这里自己 include pcore_shape.h 现算，等于把"形状"反向依赖进了积分器。
void pcore_single_step(PCoreBody *b, const PCoreMaterial *mat, double dt, double g, double density, double s_proj,
                       bool advance_position);

#endif
