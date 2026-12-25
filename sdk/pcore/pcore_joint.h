#ifndef PCORE_JOINT_H
#define PCORE_JOINT_H
#include "pcore_types.h"

void pcore_joint_solve_velocity(PCoreBody *bodies, PCoreJoint *j, double dt);
void pcore_joint_solve_position(PCoreBody *bodies, const PCoreJoint *j);

#endif
