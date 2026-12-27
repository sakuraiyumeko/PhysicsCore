#ifndef PCORE_JOINT_H
#define PCORE_JOINT_H
#include "pcore_types.h"

/* 跨帧热启动：把上一帧累计冲量乘 PCORE_WARM_START_FACTOR 施加到刚体上（并同步缩放累加器） */
void pcore_joint_warm_start(PCoreBody *bodies, PCoreJoint *j, double dt);
void pcore_joint_solve_velocity(PCoreBody *bodies, PCoreJoint *j, double dt);
void pcore_joint_solve_position(PCoreBody *bodies, const PCoreJoint *j);

#endif
