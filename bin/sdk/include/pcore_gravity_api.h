#ifndef PCORE_GRAVITY_API_H
#define PCORE_GRAVITY_API_H

/* ============================================================================
   Public face of the inverse-square gravity wing (addons/gravity).

   The core microkernel knows nothing about gravity sources beyond the
   PCoreIntegratorOps policy slot it always had: this header is the *only*
   place a host may reach the seven source-management entry points. The
   implementation shares the core's internal headers (peel the skin, keep the
   bones: the value-embedded source array and the Yoshida 4th-order symplectic
   table stay exactly as they were).
   ============================================================================ */

#include "pcore_api.h" /* PCORE_API, PCoreWorld, PCoreVec3 */

#ifdef __cplusplus
extern "C" {
#endif

/* a = mu * (src - pos) / |src - pos|^3, mu = G*M. Returns the source index or -1. */
PCORE_API int  pcore_sdk_add_gravity_source(PCoreWorld *w, PCoreVec3 pos, double mu);
/* Source that follows a body (mutually attracting N-body mode) */
PCORE_API int  pcore_sdk_add_gravity_source_for_body(PCoreWorld *w, int body_id, double mu);
PCORE_API void pcore_sdk_clear_gravity_sources(PCoreWorld *w);
PCORE_API void pcore_sdk_set_gravity_source_pos(PCoreWorld *w, int source_idx, PCoreVec3 pos);
PCORE_API void pcore_sdk_set_gravity_source_mu(PCoreWorld *w, int source_idx, double mu);
/* Softening radius: keeps a head-on dive from producing a singularity */
PCORE_API void pcore_sdk_set_gravity_softening(PCoreWorld *w, double softening);
/* Put a body on a circular orbit around source_idx (writes its momentum directly) */
PCORE_API void pcore_sdk_set_circular_orbit(PCoreWorld *w, int body_id, int source_idx);

#ifdef __cplusplus
}
#endif

#endif
