#ifndef PCORE_OPTICS_API_H
#define PCORE_OPTICS_API_H

/* ============================================================================
   pcore · optics wing: 3D geometric / wave optics on top of the public query API.

   Layering rule: this header and pcore_optics.c may only include "pcore_api.h". The wing never
   sees PCoreBody or any world internals; it works through

     pcore_sdk_raycast              -> exact surface hit + analytic normal (DBVT accelerated)
     pcore_sdk_get_body_material    -> which of *your* optical materials the hit body carries
     pcore_sdk_get_plane_material   -> same for an infinite plane
     pcore_sdk_get_body_aabb        -> bounding box, used only to probe the far face of a hull
     pcore_sdk_apply_impulse        -> optional radiation pressure

   The context is allocated once by pcore_optics_create(); tracing never allocates and keeps no
   large array on the thread stack (the segment buffer is supplied by the caller).
   ============================================================================ */

#include "pcore_api.h"

#ifdef __cplusplus
extern "C" {
#endif

/* The optical table is indexed by the world's material id, so its capacity mirrors the core's
   material slot count. This is the wing's own constant: the public API does not leak the core's. */
#ifndef PCORE_OPTICS_MAX_MATERIALS
#define PCORE_OPTICS_MAX_MATERIALS 32
#endif
/* Hard cap on the recursion depth of one trace (the caller may ask for less) */
#ifndef PCORE_OPTICS_MAX_BOUNCES
#define PCORE_OPTICS_MAX_BOUNCES 32
#endif

typedef struct PCoreOpticsContext PCoreOpticsContext;

typedef enum
{
    OPTICS_MAT_OPAQUE = 0,     /* absorbs everything (and pushes if radiation pressure is on) */
    OPTICS_MAT_MIRROR = 1,     /* specular, reflectance R */
    OPTICS_MAT_DIELECTRIC = 2, /* transparent: Cauchy dispersion n(lambda) = A + B/lambda_um^2 */
    OPTICS_MAT_POLARIZER = 3   /* transmits (e_pol . p_axis)^2 of the intensity (Malus) */
} PCoreOpticsMaterialKind;

/* One emitted light segment. Filled by the tracer into a caller-owned buffer. */
typedef struct
{
    PCoreVec3 p0;
    PCoreVec3 p1;
    double wavelength_nm;
    double intensity;
    PCoreVec3 pol_dir;   /* polarisation direction of this segment (unit) */
    int hit_body_id;     /* body hit at p1, -1 when the segment ends on a plane or in free space */
    int hit_plane_id;    /* plane hit at p1, -1 otherwise */
} PCoreOpticsRaySeg;

/* ---- lifecycle ---------------------------------------------------------- */
/* alloc == NULL uses malloc/free. */
PCORE_API PCoreOpticsContext *pcore_optics_create(void *(*alloc)(void *user, size_t size),
                                        void (*free_fn)(void *user, void *ptr), void *user);
PCORE_API void pcore_optics_destroy(PCoreOpticsContext *o);

/* Refractive index of the ambient medium (default 1.0 = air/vacuum) */
PCORE_API void pcore_optics_set_environment(PCoreOpticsContext *o, double env_ior);

/* Describe how world material `mat_id` behaves optically. Any mat_id that was never described is
   treated as OPTICS_MAT_OPAQUE with reflectance 0.
   pol_axis_local is the transmission axis in the *body* frame (ignored for other kinds). */
PCORE_API bool pcore_optics_set_material(PCoreOpticsContext *o, int mat_id, PCoreOpticsMaterialKind kind,
                               double reflectance, double cauchy_a, double cauchy_b, PCoreVec3 pol_axis_local);

/* Optional photon momentum coupling. dt_seconds is the time the traced beam is assumed to shine on
   the surface; the impulse per hit is  (I * dt / c) * (d_in - R * d_out). */
PCORE_API void pcore_optics_set_radiation_pressure(PCoreOpticsContext *o, bool enable, double dt_seconds);

/* ---- tracing ------------------------------------------------------------ */
/* Trace one monochromatic beam. Returns the number of segments written (0..max_segs).
   origin/dir are in world space; dir need not be normalised. intensity is whatever unit the caller
   uses consistently (W/m^2 is the natural choice). pol_dir may be a zero vector = unpolarised.
   max_bounces caps the recursion depth; up to PCORE_OPTICS_MAX_BOUNCES is honoured.
   Branches whose intensity drops below PCORE_OPTICS_INTENSITY_FLOOR are dropped. */
PCORE_API int pcore_optics_trace_beam(PCoreOpticsContext *o, PCoreWorld *w, PCoreVec3 origin, PCoreVec3 dir,
                            double wavelength_nm, double intensity, PCoreVec3 pol_dir, int max_bounces,
                            PCoreOpticsRaySeg *out_segs, int max_segs);

/* Trace the same geometric beam at several wavelengths (white light). Each wavelength disperses
   independently, so the segments carry their own wavelength_nm. Returns the total segment count. */
PCORE_API int pcore_optics_trace_polychromatic(PCoreOpticsContext *o, PCoreWorld *w, PCoreVec3 origin, PCoreVec3 dir,
                                     const double *wavelengths_nm, int wavelength_count, double intensity,
                                     PCoreVec3 pol_dir, int max_bounces, PCoreOpticsRaySeg *out_segs,
                                     int max_segs);

#ifdef __cplusplus
}
#endif

#endif
