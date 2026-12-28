#ifndef PCORE_EM_API_H
#define PCORE_EM_API_H

/* ============================================================================
   pcore · em wing: quasi-static electromagnetics with first-order induction.

   Layering rule for this file and pcore_em.c: the *only* header they are allowed to
   include is "pcore_api.h" (plus this one). No PCoreWorld internals, no PCoreBody, no
   pcore_world.h. Everything below is expressed through the public SDK surface:

     pcore_sdk_add_force_field   -> Lorentz force / Ampere force (per body, per step)
     pcore_sdk_get_transform     -> world orientation for local L0 / m0
     pcore_sdk_get_velocity      -> source velocities for the Biot-Savart term
     pcore_sdk_apply_torque      -> magnetic torque m x B
     pcore_sdk_apply_force       -> dipole-dipole force (grad m.B)
     pcore_sdk_get_body_count    -> how many slots to sweep

   The two halves never double-apply: translational force is produced *only* by the field
   callback (which returns an equivalent constant force), rotational torque *only* by
   pcore_em_step(). pcore_em_step() must be called once per physics substep, immediately
   before pcore_sdk_step(w, dt, 1, iters).

   All runtime state lives in the opaque PCoreEMContext, allocated once by
   pcore_em_create(). The hot path (pcore_em_step + the field callback) performs zero heap
   allocation and keeps no large array on the thread stack.
   ============================================================================ */

#include "pcore_api.h"

#ifdef __cplusplus
extern "C" {
#endif

/* Capacity of the per-body property map and of the point-charge pool.
   PCORE_EM_MAX_BODIES mirrors the kernel's default body capacity; it is *this* wing's own
   constant (the public API does not leak PCORE_MAX_BODIES), and it only has to be at least as
   large as the world's body count. Bodies above it are simply ignored. Both can be overridden
   at compile time. */
#ifndef PCORE_EM_MAX_BODIES
#define PCORE_EM_MAX_BODIES 1024
#endif
#ifndef PCORE_EM_MAX_SOURCES
#define PCORE_EM_MAX_SOURCES 64
#endif

typedef struct PCoreEMContext PCoreEMContext;

/* ---- lifecycle ---------------------------------------------------------- */
/* alloc == NULL uses malloc/free. Returns NULL on allocation failure.
   The context is created unbound; pcore_em_bind_world() attaches it to a world (that is also
   when the force-field hook is registered). */
PCORE_API PCoreEMContext *pcore_em_create(void *(*alloc)(void *user, size_t size), void (*free_fn)(void *user, void *ptr), void *user);
PCORE_API void pcore_em_destroy(PCoreEMContext *em);
/* Attach to (or detach from, with w == NULL) a world. Detaching unregisters the force-field
   hook, so a destroyed world can never be called back into. Returns false when the world has
   no free force-field slot. */
PCORE_API bool pcore_em_bind_world(PCoreEMContext *em, PCoreWorld *w);

/* ---- field parameters --------------------------------------------------- */
/* ke: Coulomb constant (default 1.0)          mu0_4pi: mu_0/(4*pi) (default 1.0)
   eps: softening radius [m] (default 1e-3)    keeps r^-2 from exploding at contact */
PCORE_API void pcore_em_set_constants(PCoreEMContext *em, double ke, double mu0_4pi, double eps);
/* Uniform external field E0 / B0, and the magnetic axis centre r0 used by the Faraday term */
PCORE_API void pcore_em_set_uniform_field(PCoreEMContext *em, PCoreVec3 e0, PCoreVec3 b0, PCoreVec3 r0);
/* dB/dt. mode: 0 = use the explicit vector given here, 1 = estimate it from frame-to-frame B0
   changes (auto difference, uses the accumulated sim time of the calls) */
PCORE_API void pcore_em_set_b_dot(PCoreEMContext *em, PCoreVec3 b_dot, bool automatic);

/* ---- sources ------------------------------------------------------------ */
/* Fixed point charge at a world position (velocity zero, so it produces no induced B). */
PCORE_API int  pcore_em_add_charge_source(PCoreEMContext *em, PCoreVec3 pos, double q);
/* Point charge bound to a body: follows the body's transform and contributes its velocity to
   the Biot-Savart term. q == 0 uses the body's own charge. */
PCORE_API int  pcore_em_add_charge_source_for_body(PCoreEMContext *em, int body_id, double q);
PCORE_API void pcore_em_clear_sources(PCoreEMContext *em);

/* ---- per-body properties ------------------------------------------------ */
/* All three take local-frame vectors for the directional quantities:
   current: I*L in the body frame, magnitude I*|L| [A*m]
   moment : m0 in the body frame [A*m^2] */
PCORE_API void pcore_em_set_body_charge(PCoreEMContext *em, int body_id, double q);
PCORE_API void pcore_em_set_body_current(PCoreEMContext *em, int body_id, PCoreVec3 local_iL);
PCORE_API void pcore_em_set_body_magnetic_moment(PCoreEMContext *em, int body_id, PCoreVec3 local_m0);

/* ---- energy ------------------------------------------------------------- */
/* Total magnetic potential energy of all dipole pairs  U = -sum_{i<j} m_j . B_i(x_j), using the
   same regularised dipole field the force is the gradient of. Exposed so a caller can prove the
   subsystem is conservative: KE + U must stay flat (it is, to machine precision) instead of
   quietly heating up. Charges / the uniform field are not included. */
PCORE_API double pcore_em_dipole_energy(const PCoreEMContext *em);

/* ---- the per-substep push ---------------------------------------------- */
/* Call once per physics substep, immediately before pcore_sdk_step(w, sub_dt, 1, iters).
   - snapshots positions/velocities used by the field callback,
   - updates body-bound source positions,
   - applies dipole-dipole forces and magnetic torques for this substep,
   - remembers sub_dt so the Boris step inside the callback matches the integrator. */
PCORE_API void pcore_em_step(PCoreEMContext *em, double dt);

#ifdef __cplusplus
}
#endif

#endif
