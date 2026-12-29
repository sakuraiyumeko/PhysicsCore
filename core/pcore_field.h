#ifndef PCORE_FIELD_H
#define PCORE_FIELD_H

/* ============================================================================
   Custom 3D spatial force fields: F(x, y, z, v, t) registered by the caller.

   The whole subsystem is one value-embedded slot array inside PCoreWorld plus a single pass per
   step. When nothing is registered, pcore_field_apply_all() is a single compare-and-return, which
   is what keeps the stepping pipeline bit-identical for scenes that do not use fields.

   Time: the field callback receives w->sim_time, accumulated from dt once per (sub)step. It is
   simulation time, never wall-clock, so a field is exactly reproducible from the step schedule.
   ============================================================================ */

#include "pcore_types.h"

#if PCORE_ENABLE_FIELD

struct PCoreWorld;

/* --- callback, internal (Vec3) flavour ---
   The public header's PCoreForceFieldFn uses PCoreVec3; the two typedefs are deliberately
   distinct names so the boundary layers can never be mixed up by accident. */
typedef Vec3 (*PCoreForceFieldHook)(int body_id, Vec3 pos, Vec3 vel, double mass, double sim_time, void *ctx);

/* One value-embedded force field slot. layer_mask is matched against the body's category_bits
   (the same bits the collision filter uses): a field only affects bodies that opted in. */
/* The SDK bridge keeps the user's PCoreForceFieldFn here with its own real type, so the trampoline
   never has to launder a function pointer through void(*)(void). Fields are plain data; the hook
   receives a pointer to this block as its ctx. */
typedef struct
{
    PCoreForceFieldFn user_fn; /* NULL when the slot was registered with a native hook directly */
    void *user_ctx;
} PCoreForceFieldUser;

typedef struct
{
    bool active;
    uint32_t layer_mask;
    PCoreForceFieldHook fn;
    void *ctx;                 /* opaque ctx for native hooks */
    PCoreForceFieldUser user;  /* only meaningful for the SDK bridge */
} PCoreForceFieldSlot;

/* Field pool: value-embedded in PCoreWorld, never allocates, active_count doubles as the
   "is there anything to do at all" fast gate in the hot path. */
typedef struct
{
    PCoreForceFieldSlot slots[PCORE_MAX_CUSTOM_FIELDS];
    int active_count;
} PCoreForceFieldPool;

/* world_init / world clear: drop every registration and reset the slot table */
void pcore_field_reset(struct PCoreWorld *w);

/* Register a field; returns the slot id (0..PCORE_MAX_CUSTOM_FIELDS-1) or -1 when full / invalid.
   layer_mask is ANDed with the body's category_bits: the field only touches bodies that opted in. */
int pcore_field_add(struct PCoreWorld *w, PCoreForceFieldHook fn, void *ctx, uint32_t layer_mask);

/* Same, but remembers the public callback + its ctx so the SDK trampoline stays type-safe. */
int pcore_field_add_bridged(struct PCoreWorld *w, PCoreForceFieldHook fn,
                            PCoreForceFieldFn user_fn, void *user_ctx, uint32_t layer_mask);

/* Remove one field by id. Returns false when the id is out of range or already empty. */
bool pcore_field_remove(struct PCoreWorld *w, int field_id);

/* Remove every field (active_count returns to 0 -> the hot path goes back to the one-line skip) */
void pcore_field_clear(struct PCoreWorld *w);

/* Hot path, called from step_integrate before the single-body closed form.
   Adds every active field's force to b->force and wakes a body whose field force is significant
   (so the closed-form exponential integrator actually advances it this step). */
void pcore_field_apply_all(struct PCoreWorld *w);

#endif /* PCORE_ENABLE_FIELD */

#endif
