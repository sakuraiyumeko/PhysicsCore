#include "pcore_gravity_api.h"

#include "pcore_gravity.h"
#include "pcore_world.h"

/* The seven public gravity entry points used to live in core/pcore_sdk.c. They moved here with the
   rest of the wing, so the microkernel header no longer declares any gravity source API at all.
   Bodies are byte-for-byte the same: thin adapters from PCoreVec3 to the internal Vec3. */

static inline Vec3 to_v3(PCoreVec3 v)
{
    return (Vec3){v.x, v.y, v.z};
}

PCORE_API int pcore_sdk_add_gravity_source(PCoreWorld *w, PCoreVec3 pos, double mu)
{
    return pcore_world_add_gravity_source(w, to_v3(pos), mu);
}

PCORE_API int pcore_sdk_add_gravity_source_for_body(PCoreWorld *w, int body_id, double mu)
{
    return pcore_world_add_gravity_source_for_body(w, body_id, mu);
}

PCORE_API void pcore_sdk_clear_gravity_sources(PCoreWorld *w)
{
    pcore_world_clear_gravity_sources(w);
}

PCORE_API void pcore_sdk_set_gravity_source_pos(PCoreWorld *w, int source_idx, PCoreVec3 pos)
{
    pcore_world_set_gravity_source_pos(w, source_idx, to_v3(pos));
}

PCORE_API void pcore_sdk_set_gravity_source_mu(PCoreWorld *w, int source_idx, double mu)
{
    pcore_world_set_gravity_source_mu(w, source_idx, mu);
}

PCORE_API void pcore_sdk_set_gravity_softening(PCoreWorld *w, double softening)
{
    pcore_world_set_gravity_softening(w, softening);
}

PCORE_API void pcore_sdk_set_circular_orbit(PCoreWorld *w, int body_id, int source_idx)
{
    pcore_world_set_circular_orbit(w, body_id, source_idx);
}
