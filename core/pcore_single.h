#ifndef PCORE_SINGLE_H
#define PCORE_SINGLE_H
#include "pcore_types.h"

/* quat_axes / ang_vel / rot_inv_inertia are all pure math and have been hoisted to pcore_math.h.
   This header keeps only the two jobs that really belong to the integrator: "body stepping" and
   "external force application". */
void pcore_single_apply_impulse(PCoreBody *b, Vec3 impulse, Vec3 r);
void pcore_single_apply_force(PCoreBody *b, Vec3 force, Vec3 r);
// advance_position: whether this call advances the position. With inverse-square gravity sources
// free flight has already been done by the Yoshida stage, so it must be false here or every step
// moves 2*dt. s_proj: upwind projected area along the direction of motion, computed by the caller
// (world) from the shape policy. This used to include pcore_shape.h and compute it locally, which
// pulled "shape" back into the integrator as a reverse dependency.
void pcore_single_step(PCoreBody *b, const PCoreMaterial *mat, double dt, double g, double density, double s_proj,
                       bool advance_position);

#endif
