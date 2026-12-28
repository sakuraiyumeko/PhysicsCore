#ifndef PCORE_GRAVITY_H
#define PCORE_GRAVITY_H

/* Inverse-square gravity subsystem.
   The public gravity-source config API stays declared as pcore_world_* in pcore_world.h
   (existing public signatures unchanged); here only the step/reset entry points are exposed. */

#include "pcore_types.h"

struct PCoreWorld;

/* Phase A: advance the smooth gravity field by dt with the Yoshida 4th-order symplectic scheme
   (returns immediately when there are no sources) */
void pcore_gravity_yoshida_step(struct PCoreWorld *w, double dt);

/* World reset: clear gravity sources and softening */
void pcore_gravity_reset(struct PCoreWorld *w);

#endif
