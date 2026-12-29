#include "pcore_field.h"

#if PCORE_ENABLE_FIELD

#include <string.h>

#include "pcore_math.h"
#include "pcore_world.h"

/* ============================================================================
   Custom force fields. No allocation, no state outside PCoreWorld.
   ============================================================================ */

void pcore_field_reset(PCoreWorld *w)
{
    if (!w)
        return;
    memset(&w->fields, 0, sizeof(w->fields));
}

int pcore_field_add(PCoreWorld *w, PCoreForceFieldHook fn, void *ctx, uint32_t layer_mask)
{
    if (!w || !fn)
        return -1;
    for (int i = 0; i < PCORE_MAX_CUSTOM_FIELDS; ++i)
    {
        PCoreForceFieldSlot *s = &w->fields.slots[i];
        if (s->active)
            continue;
        s->active = true;
        s->fn = fn;
        s->ctx = ctx;
        s->user.user_fn = NULL;
        s->user.user_ctx = NULL;
        s->layer_mask = layer_mask;
        w->fields.active_count++;
        return i;
    }
    return -1;
}

int pcore_field_add_bridged(PCoreWorld *w, PCoreForceFieldHook fn, PCoreForceFieldFn user_fn,
                            void *user_ctx, uint32_t layer_mask)
{
    int id = pcore_field_add(w, fn, NULL, layer_mask);
    if (id < 0)
        return -1;
    w->fields.slots[id].user.user_fn = user_fn;
    w->fields.slots[id].user.user_ctx = user_ctx;
    return id;
}

bool pcore_field_remove(PCoreWorld *w, int field_id)
{
    if (!w || field_id < 0 || field_id >= PCORE_MAX_CUSTOM_FIELDS)
        return false;
    PCoreForceFieldSlot *s = &w->fields.slots[field_id];
    if (!s->active)
        return false;
    s->active = false;
    s->fn = NULL;
    s->ctx = NULL;
    s->layer_mask = 0;
    w->fields.active_count--;
    if (w->fields.active_count < 0)
        w->fields.active_count = 0; /* never let the fast gate go negative and skip by accident */
    return true;
}

void pcore_field_clear(PCoreWorld *w)
{
    if (!w)
        return;
    pcore_field_reset(w);
}

void pcore_field_apply_all(PCoreWorld *w)
{
    if (!w)
        return;
    /* Zero-cost lazy skip: the common case, one compare and one return. */
    if (w->fields.active_count == 0)
        return;

    for (int f = 0; f < PCORE_MAX_CUSTOM_FIELDS; ++f)
    {
        const PCoreForceFieldSlot *slot = &w->fields.slots[f];
        if (!slot->active)
            continue;
        for (int i = 0; i < w->body_count; ++i)
        {
            PCoreBody *b = &w->bodies[i];
            if (!b->active || b->mass <= 0.0)
                continue; /* static anchors never take a force */
            if ((b->category_bits & slot->layer_mask) == 0)
                continue;
            /* A sleeping body is evaluated at rest: its momentum has already been zeroed, and
               reading it back would make the field depend on the order bodies fell asleep in. */
            Vec3 vel = b->sleeping ? (Vec3){0.0, 0.0, 0.0} : v3_scale(b->mom, 1.0 / b->mass);
            /* The trampoline receives the slot's own user block; native hooks receive their ctx.
               Either way the call goes through the exact function type it was registered with. */
            void *hook_ctx = slot->user.user_fn ? (void *)&slot->user : slot->ctx;
            Vec3 force = slot->fn(i, b->pos, vel, b->mass, w->sim_time, hook_ctx);
            b->force = v3_add(b->force, force);
            /* Significant force must wake the body, otherwise the field pushes a sleeping island
               for ever while the closed-form integrator never runs (force applied, nothing moves). */
            if (v3_len_sq(force) > PCORE_FORCE_WAKE_EPS_SQ)
            {
                b->sleeping = false;
                b->sleep_timer = 0.0;
            }
        }
    }
}

#endif /* PCORE_ENABLE_FIELD */

/* ISO C forbids an empty translation unit: with the switch at 0 everything above is
   compiled out, and -Wpedantic then reports "ISO C forbids an empty translation unit". This
   typedef is always compiled and costs nothing. */
typedef int pcore_field_empty_unit_guard;

