#ifndef PCORE_INTEGRATOR_H
#define PCORE_INTEGRATOR_H

/* Integrator policy: pulls the "conservative force field + single-body closed form" combination out
   of the main stepping pipeline.

   Background: the main loop used to hard-code three `w->gravity_source_count > 0` special cases
   (whether uniform gravity must be set to 0, whether the closed form advances position, whether bodies may sleep).
   Now there are two static policy tables + an allow_sleep flag; when the gravity subsystem adds or
   removes a source it calls pcore_integrator_select() to switch, and the main loop just looks up a table. */

#include <stdbool.h>

struct PCoreWorld;

typedef struct PCoreIntegratorOps
{
    const char *name; /* human-readable only (identifies the table in a debugger); engine logic never reads it */
    /* Stage A: advance the smooth conservative force field by dt first (a no-op in the uniform-gravity table) */
    void (*field_step)(struct PCoreWorld *w, double dt);
    /* Uniform gravity still to be added inside the single-body closed form (tables that already
       handled it in field_step return 0) */
    double (*uniform_g)(const struct PCoreWorld *w);
    /* Whether the closed form is responsible for advancing position */
    bool (*advance_position)(const struct PCoreWorld *w);
    /* May bodies sleep under this integrator (not for orbital motion: sleeping at apoapsis freezes the orbit) */
    bool allow_sleep;
} PCoreIntegratorOps;

/* Uniform gravity (default policy): gravity goes into the single-body closed form, no stage A, sleeping allowed */
extern const PCoreIntegratorOps pcore_integrator_uniform_ops;
/* Smooth conservative field (inverse-square gravity sources): a Yoshida fourth-order symplectic
   integrator advances it on its own dt, sleeping forbidden */
extern const PCoreIntegratorOps pcore_integrator_smooth_ops;

/* Pick the table from the gravity subsystem's current state (sources -> smooth, none -> uniform) */
void pcore_integrator_select(struct PCoreWorld *w);

#endif
