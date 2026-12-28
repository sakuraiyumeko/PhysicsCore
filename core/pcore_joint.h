#ifndef PCORE_JOINT_H
#define PCORE_JOINT_H
#include "pcore_types.h"

/* Cross-frame warm start: apply last frame's accumulated impulses scaled by PCORE_WARM_START_FACTOR
   to the bodies (accumulators scaled in place) */
void pcore_joint_warm_start(PCoreBody *bodies, PCoreJoint *j, double dt);
/* Return the largest absolute impulse correction produced by any constraint this pass (motors/limits
   included), for per-island residual early-out. */
double pcore_joint_solve_velocity(PCoreBody *bodies, PCoreJoint *j, double dt);
void pcore_joint_solve_position(PCoreBody *bodies, const PCoreJoint *j);

#endif
