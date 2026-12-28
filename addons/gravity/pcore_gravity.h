#ifndef PCORE_GRAVITY_H
#define PCORE_GRAVITY_H

/* Inverse-square gravity wing: internal interface.

   Layering (see HANDOFF §1.6): the microkernel keeps the value-embedded PCoreGravitySource array
   inside PCoreWorld and the PCoreIntegratorOps policy slot in the stepping pipeline; everything
   that *acts* on it -- the Yoshida 4th-order symplectic field step and the source-management
   mutators -- lives here. core/ reaches this header only through the compiler include path
   (-Iaddons/gravity), never through a relative ../addons/ path.

   The public (host-facing) face of this wing is pcore_gravity_api.h. */

#include "pcore_types.h"

struct PCoreWorld;

/* Source management (the pcore_world_* names are kept: the SDK adapters forward to them) */
int  pcore_world_add_gravity_source(struct PCoreWorld *w, Vec3 pos, double mu);
int  pcore_world_add_gravity_source_for_body(struct PCoreWorld *w, int body_id, double mu);
void pcore_world_clear_gravity_sources(struct PCoreWorld *w);
void pcore_world_set_gravity_source_pos(struct PCoreWorld *w, int idx, Vec3 pos);
void pcore_world_set_gravity_source_mu(struct PCoreWorld *w, int idx, double mu);
void pcore_world_set_gravity_softening(struct PCoreWorld *w, double softening);
void pcore_world_set_circular_orbit(struct PCoreWorld *w, int body_id, int source_idx);

/* A body was removed: disable (and zero) every source that was following it.
   Slot reuse would otherwise turn it into "ghost gravity" pulling an unrelated body. */
void pcore_gravity_on_remove_body(struct PCoreWorld *w, int body_id);

/* Phase A: advance the smooth gravity field by dt with the Yoshida 4th-order symplectic scheme
   (returns immediately when there are no sources) */
void pcore_gravity_yoshida_step(struct PCoreWorld *w, double dt);

/* World reset: clear gravity sources and softening */
void pcore_gravity_reset(struct PCoreWorld *w);

#endif
