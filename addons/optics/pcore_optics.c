#include "pcore_optics_api.h"

#include <math.h>
#include <stddef.h>
#include <stdlib.h>
#include <string.h>

/* ============================================================================
   pcore · optics wing implementation. Includes: the wing header (which pulls "pcore_api.h") and
   libc. Nothing else -- no core internals, no relative ../core path.
   ============================================================================ */

#define PCORE_OPTICS_C_OPT 299792458.0         /* speed of light in vacuum [m/s] */
#define PCORE_OPTICS_SELF_HIT_EPS 1e-6         /* anti self-intersection offset [m] */
#define PCORE_OPTICS_ESCAPE_DIST 1000.0        /* length reported for a ray that leaves the scene [m] */
#define PCORE_OPTICS_INTENSITY_FLOOR 1e-9      /* branches below this are not followed */
#define PCORE_OPTICS_TIR_MARGIN 1e-12          /* sin(theta2) > 1 - margin is not treated as TIR */

typedef struct
{
    PCoreOpticsMaterialKind kind;
    double reflectance;
    double cauchy_a;
    double cauchy_b;
    PCoreVec3 pol_axis_local;
} OpticsMaterial;

struct PCoreOpticsContext
{
    void *(*alloc)(void *user, size_t size);
    void (*free_fn)(void *user, void *ptr);
    void *user;
    double env_ior;
    bool radiation_pressure;
    double rp_dt;
    OpticsMaterial mats[PCORE_OPTICS_MAX_MATERIALS];
};

/* ---------- tiny vector helpers ---------- */
static inline PCoreVec3 o_v3(double x, double y, double z)
{
    PCoreVec3 v = {x, y, z};
    return v;
}
static inline PCoreVec3 o_add(PCoreVec3 a, PCoreVec3 b) { return o_v3(a.x + b.x, a.y + b.y, a.z + b.z); }
static inline PCoreVec3 o_sub(PCoreVec3 a, PCoreVec3 b) { return o_v3(a.x - b.x, a.y - b.y, a.z - b.z); }
static inline PCoreVec3 o_scale(PCoreVec3 a, double s) { return o_v3(a.x * s, a.y * s, a.z * s); }
static inline double o_dot(PCoreVec3 a, PCoreVec3 b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
static inline double o_len(PCoreVec3 a) { return sqrt(o_dot(a, a)); }
static inline PCoreVec3 o_norm(PCoreVec3 a)
{
    double l = o_len(a);
    return (l > 1e-15) ? o_scale(a, 1.0 / l) : o_v3(0.0, 0.0, 0.0);
}
static inline PCoreVec3 o_cross(PCoreVec3 a, PCoreVec3 b)
{
    return o_v3(a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x);
}

static PCoreVec3 o_quat_rotate(PCoreQuat q, PCoreVec3 v)
{
    PCoreVec3 u = o_v3(q.x, q.y, q.z);
    PCoreVec3 t = o_add(o_cross(u, v), o_scale(v, q.w));
    return o_add(v, o_scale(o_cross(u, t), 2.0));
}

/* ---------- trace state (heap-free, caller-owned output) ---------- */
typedef struct
{
    PCoreOpticsContext *o;
    PCoreWorld *w;
    PCoreOpticsRaySeg *segs;
    int max_segs;
    int max_depth;
    int count;
} OpticsTrace;

static OpticsMaterial *optics_mat(PCoreOpticsContext *o, int mat_id)
{
    if (mat_id < 0 || mat_id >= PCORE_OPTICS_MAX_MATERIALS)
        return NULL;
    return &o->mats[mat_id];
}

static void optics_emit(OpticsTrace *st, PCoreVec3 p0, PCoreVec3 p1, double wl, double intensity, PCoreVec3 pol,
                        int body_id, int plane_id)
{
    if (st->count >= st->max_segs)
        return;
    PCoreOpticsRaySeg *s = &st->segs[st->count++];
    s->p0 = p0;
    s->p1 = p1;
    s->wavelength_nm = wl;
    s->intensity = intensity;
    s->pol_dir = pol;
    s->hit_body_id = body_id;
    s->hit_plane_id = plane_id;
}

/* Cauchy dispersion: n(lambda) = A + B / lambda_um^2 */
static double optics_ior(const OpticsMaterial *m, double wavelength_nm)
{
    double um = wavelength_nm * 1e-3;
    if (um <= 0.0)
        return m->cauchy_a;
    return m->cauchy_a + m->cauchy_b / (um * um);
}

/* Schlick Fresnel reflectance for the given relative index and incidence cosine */
static double optics_fresnel(double n1, double n2, double cos_i)
{
    double r0 = (n1 - n2) / (n1 + n2);
    r0 = r0 * r0;
    double c = 1.0 - cos_i;
    double c2 = c * c;
    return r0 + (1.0 - r0) * c2 * c2 * c;
}

/* Photon momentum kick on the body that was hit. d_in is the incoming direction, d_out the
   outgoing one, R the reflected fraction (0 for pure absorption). */
static void optics_push(PCoreOpticsContext *o, PCoreWorld *w, int body_id, PCoreVec3 d_in, PCoreVec3 d_out, double R,
                        double intensity)
{
    if (!o->radiation_pressure || body_id < 0 || o->rp_dt <= 0.0)
        return;
    double scale = intensity * o->rp_dt / PCORE_OPTICS_C_OPT;
    /* dp = (I dt / c) * (d_in - R d_out) */
    PCoreVec3 dp = o_scale(o_sub(d_in, o_scale(d_out, R)), scale);
    pcore_sdk_apply_impulse(w, body_id, dp, o_v3(0.0, 0.0, 0.0));
}

/* Far-side probe.

   The kernel's closed-shape raycast (convex hull, box) reports t = 0 with a centroid-ish normal when
   the ray *starts inside* the solid. That behaviour is pinned by an existing acceptance test, so it
   has to stay. A refracted ray travelling inside a prism therefore cannot ask "where do I leave this
   solid?" with a plain forward cast. This helper answers it with the public API only:

     1. cast forward: if t > eps this is already a real exit face;
     2. otherwise the origin is inside a closed shape: use the hit body's AABB to compute where the
        ray leaves the *box* (analytic slab exit), start just past that point and cast back. The
        reverse hit is the far face and its normal is the outward normal we need.

   Step 2 deliberately starts just outside the body's own AABB instead of "2 diagonals away": with a
   long probe the reverse ray can hit a different body first (two stacked polarisers are enough to
   trigger that), and then the far face is unreachable. Returns false when the far face cannot be
   found unambiguously (another solid truly overlaps the same box). */
static double optics_aabb_exit(const PCoreAABBInfo *b, PCoreVec3 p, PCoreVec3 d)
{
    double tmax = 1e300;
    const double o[3] = {p.x, p.y, p.z};
    const double dir[3] = {d.x, d.y, d.z};
    const double lo[3] = {b->min.x, b->min.y, b->min.z};
    const double hi[3] = {b->max.x, b->max.y, b->max.z};
    for (int k = 0; k < 3; ++k)
    {
        if (fabs(dir[k]) < 1e-12)
            continue;
        double t = ((dir[k] > 0.0) ? hi[k] : lo[k]);
        t = (t - o[k]) / dir[k];
        if (t < tmax)
            tmax = t;
    }
    return tmax;
}

static bool optics_probe_exit(PCoreWorld *w, int body_id, PCoreVec3 p, PCoreVec3 d, double *out_t, PCoreVec3 *out_n)
{
    PCoreRayHitInfo hit;
    if (pcore_sdk_raycast(w, p, d, PCORE_OPTICS_ESCAPE_DIST, 0xFFFFFFFFu, &hit) &&
        hit.distance > PCORE_OPTICS_SELF_HIT_EPS)
    {
        *out_t = hit.distance;
        *out_n = hit.normal;
        return true;
    }
    if (body_id < 0)
        return false;

    PCoreAABBInfo box;
    if (!pcore_sdk_get_body_aabb(w, body_id, &box))
        return false;
    double t_box = optics_aabb_exit(&box, p, d);
    if (!(t_box > 0.0) || !(t_box < 1e299))
        return false;

    double margin = 1e-3;
    PCoreVec3 start = o_add(p, o_scale(d, t_box + margin));
    PCoreVec3 rev = o_scale(d, -1.0);
    PCoreRayHitInfo back_hit;
    if (!pcore_sdk_raycast(w, start, rev, 2.0 * t_box + 2.0 * margin + 1.0, 0xFFFFFFFFu, &back_hit))
        return false;
    if (back_hit.body_id != body_id)
        return false; /* something else is in the way: refuse to guess */
    double t_exit = t_box + margin - back_hit.distance;
    if (t_exit <= PCORE_OPTICS_SELF_HIT_EPS)
        return false;
    *out_t = t_exit;
    *out_n = back_hit.normal;
    return true;
}

static void optics_trace_ray(OpticsTrace *st, PCoreVec3 p, PCoreVec3 d, double wl, double intensity, PCoreVec3 pol,
                             double n_cur, int depth);

/* Handle a dielectric interface: Snell + Fresnel split (both branches are followed) */
static void optics_dielectric(OpticsTrace *st, PCoreVec3 p, PCoreVec3 d, PCoreVec3 n_eff, double wl, double intensity,
                              PCoreVec3 pol, double n_cur, const OpticsMaterial *m, int body_id, int plane_id,
                              bool entering, int depth)
{
    PCoreOpticsContext *o = st->o;
    double n_glass = optics_ior(m, wl);
    double n1 = entering ? n_cur : n_glass;
    double n2 = entering ? n_glass : o->env_ior;
    double cos_i = o_dot(d, n_eff);
    if (cos_i < 0.0)
        cos_i = -cos_i; /* n_eff always points back at the incoming side */
    double eta = (n2 != 0.0) ? n1 / n2 : 1.0;
    double sin2_t = 1.0 - cos_i * cos_i;
    /* Grazing band: eta^2 sin^2 approaches 1 from below with cos_t ~ 1e-7, where the Fresnel
       numbers and the sqrt are pure noise. Treat that band as total internal reflection so the
       transmitted branch cannot be chosen by rounding. */
    bool tir = (eta * eta * sin2_t) > (1.0 - PCORE_OPTICS_TIR_MARGIN);

    PCoreVec3 d_refl = o_sub(d, o_scale(n_eff, 2.0 * o_dot(d, n_eff)));

    if (tir)
    {
        /* total internal reflection: everything is reflected, nothing is transmitted */
        optics_push(o, st->w, body_id, d, d_refl, 1.0, intensity);
        PCoreVec3 p_next = o_add(p, o_scale(d_refl, PCORE_OPTICS_SELF_HIT_EPS));
        optics_trace_ray(st, p_next, d_refl, wl, intensity, pol, n_cur, depth + 1);
        return;
    }

    double r = optics_fresnel(n1, n2, cos_i);
    if (r < 0.0)
        r = 0.0;
    if (r > 1.0)
        r = 1.0;

    double cos_t = sqrt(1.0 - eta * eta * sin2_t);
    PCoreVec3 d_refr = o_add(o_scale(d, eta), o_scale(n_eff, eta * cos_i - cos_t));
    d_refr = o_norm(d_refr);

    optics_push(o, st->w, body_id, d, d_refl, r, intensity);

    double i_refl = intensity * r;
    double i_trans = intensity * (1.0 - r);
    double n_after = entering ? n_glass : o->env_ior;

    /* depth-first: follow the transmitted branch first (it is the one the caller usually wants to
       read first), then the reflected one */
    if (i_trans > PCORE_OPTICS_INTENSITY_FLOOR)
    {
        PCoreVec3 p_next = o_add(p, o_scale(d_refr, PCORE_OPTICS_SELF_HIT_EPS));
        optics_trace_ray(st, p_next, d_refr, wl, i_trans, pol, n_after, depth + 1);
    }
    if (i_refl > PCORE_OPTICS_INTENSITY_FLOOR)
    {
        PCoreVec3 p_next = o_add(p, o_scale(d_refl, PCORE_OPTICS_SELF_HIT_EPS));
        optics_trace_ray(st, p_next, d_refl, wl, i_refl, pol, n_cur, depth + 1);
    }
    (void)plane_id;
}

static void optics_trace_ray(OpticsTrace *st, PCoreVec3 p, PCoreVec3 d, double wl, double intensity, PCoreVec3 pol,
                             double n_cur, int depth)
{
    PCoreOpticsContext *o = st->o;
    if (st->count >= st->max_segs || intensity < PCORE_OPTICS_INTENSITY_FLOOR || depth > st->max_depth)
        return;

    PCoreRayHitInfo hit;
    if (!pcore_sdk_raycast(st->w, p, d, PCORE_OPTICS_ESCAPE_DIST, 0xFFFFFFFFu, &hit))
    {
        optics_emit(st, p, o_add(p, o_scale(d, PCORE_OPTICS_ESCAPE_DIST)), wl, intensity, pol, -1, -1);
        return;
    }

    /* A hull hit at t == 0 means the origin is *inside* that body: probe the far face instead, so a
       refracted ray leaving a prism reports the exit surface rather than a zero-length self hit. */
    if (hit.body_id >= 0 && hit.distance <= PCORE_OPTICS_SELF_HIT_EPS)
    {
        double t_exit = 0.0;
        PCoreVec3 n_exit = o_v3(0.0, 1.0, 0.0);
        if (optics_probe_exit(st->w, hit.body_id, p, d, &t_exit, &n_exit))
        {
            hit.distance = t_exit;
            hit.normal = n_exit;
            hit.point = o_add(p, o_scale(d, t_exit));
        }
    }

    optics_emit(st, p, hit.point, wl, intensity, pol, hit.body_id, hit.plane_id);

    int mat_id = -1;
    if (hit.body_id >= 0)
        mat_id = pcore_sdk_get_body_material(st->w, hit.body_id);
    else if (hit.plane_id >= 0)
        mat_id = pcore_sdk_get_plane_material(st->w, hit.plane_id);

    const OpticsMaterial *m = optics_mat(o, mat_id);
    if (!m || m->kind == OPTICS_MAT_OPAQUE)
    {
        optics_push(o, st->w, hit.body_id, d, o_v3(0.0, 0.0, 0.0), 0.0, intensity);
        return;
    }

    PCoreVec3 n = o_norm(hit.normal);
    /* inside / outside decided purely from the incidence direction: dot(d, n) < 0 means the ray is
       entering the medium (n_eff = n), > 0 means it is leaving (n_eff = -n) */
    bool entering = o_dot(d, n) < 0.0;
    PCoreVec3 n_eff = entering ? n : o_scale(n, -1.0);

    if (m->kind == OPTICS_MAT_MIRROR)
    {
        PCoreVec3 d_refl = o_sub(d, o_scale(n_eff, 2.0 * o_dot(d, n_eff)));
        double r = m->reflectance;
        if (r < 0.0)
            r = 0.0;
        if (r > 1.0)
            r = 1.0;
        optics_push(o, st->w, hit.body_id, d, d_refl, r, intensity);
        PCoreVec3 p_next = o_add(hit.point, o_scale(d_refl, PCORE_OPTICS_SELF_HIT_EPS));
        optics_trace_ray(st, p_next, d_refl, wl, intensity * r, pol, n_cur, depth + 1);
        return;
    }

    if (m->kind == OPTICS_MAT_DIELECTRIC)
    {
        optics_dielectric(st, hit.point, d, n_eff, wl, intensity, pol, n_cur, m, hit.body_id, hit.plane_id, entering,
                          depth);
        return;
    }

    /* polariser: Malus's law. The transmission axis is stored in the body frame, so it has to be
       rotated into world space with the hit body's orientation. */
    {
        PCoreVec3 axis = m->pol_axis_local;
        if (hit.body_id >= 0)
        {
            PCoreVec3 bpos;
            PCoreQuat brot;
            if (pcore_sdk_get_transform(st->w, hit.body_id, &bpos, &brot))
                axis = o_quat_rotate(brot, m->pol_axis_local);
        }
        /* A transmission axis only has meaning inside the wavefront plane: strip the component
           along the propagation direction first. Using the raw axis made the Malus factor depend on
           how the filter happened to be tilted (a 45-degree-tilted filter with in-plane light
           transmitted 0.5 instead of 1.0) and left the outgoing polarisation non-transverse. */
        double along = o_dot(axis, d);
        axis = o_sub(axis, o_scale(d, along));
        double axis_len = o_len(axis);
        axis = (axis_len > 1e-12) ? o_scale(axis, 1.0 / axis_len) : o_v3(0.0, 0.0, 0.0);
        double proj = 0.0;
        if (axis_len > 1e-12)
            proj = (o_len(pol) > 0.5) ? o_dot(o_norm(pol), axis) : 1.0;
        else
            axis = o_norm(d); /* axis parallel to the ray: nothing gets through, keep pol sane */
        double i_out = intensity * proj * proj;
        /* A filter is passed *through*: when it is a volumetric body, continue from its far face so
           the beam is attenuated exactly once instead of ping-ponging inside the slab. Planes have no
           far face, so the plain 1e-6 offset is used there. The transmitted light is linearly
           polarised along the axis. */
        PCoreVec3 exit_p = hit.point;
        double t_far = 0.0;
        PCoreVec3 n_far = o_v3(0.0, 1.0, 0.0);
        if (hit.body_id >= 0 && optics_probe_exit(st->w, hit.body_id, hit.point, d, &t_far, &n_far))
            exit_p = o_add(hit.point, o_scale(d, t_far));
        PCoreVec3 p_next = o_add(exit_p, o_scale(d, PCORE_OPTICS_SELF_HIT_EPS));
        optics_trace_ray(st, p_next, d, wl, i_out, axis, n_cur, depth + 1);
    }
}

/* ---------- lifecycle ---------- */
PCoreOpticsContext *pcore_optics_create(void *(*alloc)(void *user, size_t size),
                                        void (*free_fn)(void *user, void *ptr), void *user)
{
    PCoreOpticsContext *o;
    if (alloc && free_fn)
        o = (PCoreOpticsContext *)alloc(user, sizeof(PCoreOpticsContext));
    else
        o = (PCoreOpticsContext *)malloc(sizeof(PCoreOpticsContext));
    if (!o)
        return NULL;
    memset(o, 0, sizeof(*o));
    o->alloc = (alloc && free_fn) ? alloc : NULL;
    o->free_fn = (alloc && free_fn) ? free_fn : NULL;
    o->user = user;
    o->env_ior = 1.0;
    o->radiation_pressure = false;
    o->rp_dt = 0.0;
    for (int i = 0; i < PCORE_OPTICS_MAX_MATERIALS; ++i)
    {
        o->mats[i].kind = OPTICS_MAT_OPAQUE;
        o->mats[i].reflectance = 0.0;
        o->mats[i].cauchy_a = 1.0;
        o->mats[i].cauchy_b = 0.0;
        o->mats[i].pol_axis_local = o_v3(0.0, 0.0, 0.0);
    }
    return o;
}

void pcore_optics_destroy(PCoreOpticsContext *o)
{
    if (!o)
        return;
    if (o->free_fn)
        o->free_fn(o->user, o);
    else
        free(o);
}

void pcore_optics_set_environment(PCoreOpticsContext *o, double env_ior)
{
    if (!o || !(env_ior > 0.0))
        return;
    o->env_ior = env_ior;
}

bool pcore_optics_set_material(PCoreOpticsContext *o, int mat_id, PCoreOpticsMaterialKind kind, double reflectance,
                               double cauchy_a, double cauchy_b, PCoreVec3 pol_axis_local)
{
    if (!o || mat_id < 0 || mat_id >= PCORE_OPTICS_MAX_MATERIALS)
        return false;
    OpticsMaterial *m = &o->mats[mat_id];
    m->kind = kind;
    m->reflectance = (reflectance < 0.0) ? 0.0 : ((reflectance > 1.0) ? 1.0 : reflectance);
    m->cauchy_a = (cauchy_a > 0.0) ? cauchy_a : 1.0;
    m->cauchy_b = cauchy_b;
    m->pol_axis_local = pol_axis_local;
    return true;
}

void pcore_optics_set_radiation_pressure(PCoreOpticsContext *o, bool enable, double dt_seconds)
{
    if (!o)
        return;
    o->radiation_pressure = enable;
    o->rp_dt = (dt_seconds > 0.0) ? dt_seconds : 0.0;
}

/* ---------- entry points ---------- */
int pcore_optics_trace_beam(PCoreOpticsContext *o, PCoreWorld *w, PCoreVec3 origin, PCoreVec3 dir, double wavelength_nm,
                            double intensity, PCoreVec3 pol_dir, int max_bounces, PCoreOpticsRaySeg *out_segs,
                            int max_segs)
{
    if (!o || !w || !out_segs || max_segs <= 0)
        return 0;
    PCoreVec3 d = o_norm(dir);
    if (o_len(d) < 0.5)
        return 0;
    int bounces = (max_bounces > PCORE_OPTICS_MAX_BOUNCES) ? PCORE_OPTICS_MAX_BOUNCES : max_bounces;
    if (bounces < 0)
        bounces = 0;

    OpticsTrace st;
    st.o = o;
    st.w = w;
    st.segs = out_segs;
    st.max_segs = max_segs;
    st.max_depth = bounces;
    st.count = 0;
    /* depth budget: max_bounces is the recursion cap, max_segs the segment cap. Both are checked at
       the top of every recursive call, so a Fresnel split can never overrun either one. */
    optics_trace_ray(&st, origin, d, wavelength_nm, intensity, o_norm(pol_dir), o->env_ior, 0);
    return st.count;
}

int pcore_optics_trace_polychromatic(PCoreOpticsContext *o, PCoreWorld *w, PCoreVec3 origin, PCoreVec3 dir,
                                     const double *wavelengths_nm, int wavelength_count, double intensity,
                                     PCoreVec3 pol_dir, int max_bounces, PCoreOpticsRaySeg *out_segs, int max_segs)
{
    if (!o || !w || !out_segs || max_segs <= 0 || !wavelengths_nm || wavelength_count <= 0)
        return 0;
    int total = 0;
    for (int i = 0; i < wavelength_count && total < max_segs; ++i)
    {
        int n = pcore_optics_trace_beam(o, w, origin, dir, wavelengths_nm[i], intensity, pol_dir, max_bounces,
                                        out_segs + total, max_segs - total);
        total += n;
    }
    return total;
}
