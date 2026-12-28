#include "pcore_em_api.h"

#include <math.h>
#include <stddef.h>
#include <stdlib.h>
#include <string.h>

/* ============================================================================
   pcore · em wing implementation.

   Includes: "pcore_em_api.h" (which pulls in "pcore_api.h") and libc. Nothing from core/.
   Every world interaction goes through the seven public entry points listed in the header.

   Physics model (all first order, all documented in the header):
     E(x) = E0 + ke * sum_s q_s (x - r_s) / (|r|^2 + eps^2)^{3/2}  - (1/2) Bdot x (x - r0)
     B(x) = B0 + (mu0/4pi) * sum_s [ q_s (v_s x r) + I L_s x r ] / (|r|^2+eps^2)^{3/2}
                + (mu0/4pi) * sum_s [ 3 (m_s.r) r / |r|^2 - m_s ] / (|r|^2+eps^2)^{3/2}
   Charge: Lorentz force integrated with the volume-preserving Boris map, returned to the core
   as an equivalent constant force over the substep. Current: Ampere force. Dipole: m x B
   torque (applied in pcore_em_step) and grad(m.B) force between dipoles (also in em_step).
   ============================================================================ */

/* ---------- tiny vector helpers (public API only gives PCoreVec3) ---------- */
static inline PCoreVec3 em_v3(double x, double y, double z)
{
    PCoreVec3 v = {x, y, z};
    return v;
}
static inline PCoreVec3 em_add(PCoreVec3 a, PCoreVec3 b) { return em_v3(a.x + b.x, a.y + b.y, a.z + b.z); }
static inline PCoreVec3 em_sub(PCoreVec3 a, PCoreVec3 b) { return em_v3(a.x - b.x, a.y - b.y, a.z - b.z); }
static inline PCoreVec3 em_scale(PCoreVec3 a, double s) { return em_v3(a.x * s, a.y * s, a.z * s); }
static inline double em_dot(PCoreVec3 a, PCoreVec3 b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
static inline double em_len_sq(PCoreVec3 a) { return em_dot(a, a); }
static inline double em_len(PCoreVec3 a) { return sqrt(em_len_sq(a)); }
static inline PCoreVec3 em_cross(PCoreVec3 a, PCoreVec3 b)
{
    return em_v3(a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x);
}
static inline bool em_is_zero(PCoreVec3 a) { return a.x == 0.0 && a.y == 0.0 && a.z == 0.0; }

/* Rotate a local vector into world space with the body quaternion (w, x, y, z) */
static PCoreVec3 em_quat_rotate(PCoreQuat q, PCoreVec3 v)
{
    /* v' = v + 2 q_v x (q_v x v + w v) */
    PCoreVec3 u = em_v3(q.x, q.y, q.z);
    PCoreVec3 t = em_add(em_cross(u, v), em_scale(v, q.w));
    return em_add(v, em_scale(em_cross(u, t), 2.0));
}

/* ---------- state ---------- */
typedef struct
{
    bool active;       /* any of q / I L / m0 is non-zero: participates in the field sums */
    bool tracked;      /* needs a position/velocity snapshot (property or hosted source) */
    double q;          /* charge [C] */
    PCoreVec3 local_iL; /* current element I*L in the body frame [A*m] */
    PCoreVec3 local_m0; /* magnetic dipole moment in the body frame [A*m^2] */
    /* snapshot refreshed once per substep by pcore_em_step */
    PCoreVec3 world_iL;
    PCoreVec3 world_m;
    PCoreVec3 pos;
    PCoreVec3 vel;
} EMBody;

typedef struct
{
    bool active;
    /* true when the source was created with q == 0, i.e. "mirror the host body's charge".
       Recorded once at creation: testing `src->q == 0.0` later would keep re-anchoring a source
       whose host charge legitimately returned to zero, and would also hijack a fixed world-point
       source that happens to sit at q == 0. */
    bool mirror_host_charge;
    int body_id; /* -1 = fixed world point */
    double q;
    PCoreVec3 pos; /* snapshot for body-bound sources */
    PCoreVec3 vel;
} EMSource;

struct PCoreEMContext
{
    PCoreWorld *world;
    int field_id;
    void *(*alloc)(void *user, size_t size);
    void (*free_fn)(void *user, void *ptr);
    void *user;

    /* constants and uniform background */
    double ke;
    double mu0_4pi;
    double eps;
    PCoreVec3 e0;
    PCoreVec3 b0;
    PCoreVec3 r0;
    PCoreVec3 b_dot;
    bool b_dot_auto;
    PCoreVec3 b0_prev;
    bool b0_prev_valid;
    double last_b_dot_time;
    double sub_dt;

    EMBody bodies[PCORE_EM_MAX_BODIES];
    EMSource sources[PCORE_EM_MAX_SOURCES];
    int source_count;
    int em_body_count;      /* bodies that carry any property (fast field-loop bound) */
    int tracked_body_count; /* bodies that need a snapshot (property OR hosted charge source) */
};

/* ---------- field evaluation ---------- */

/* Softened kernel: 1 / (r^2 + eps^2)^{3/2} */
static inline double em_kernel(double r2, double eps2)
{
    double d = r2 + eps2;
    return 1.0 / (d * sqrt(d));
}

/* Total electric field at x, skipping `skip` body (its own charge must not act on itself) */
static void em_e_field(const PCoreEMContext *em, int skip, PCoreVec3 x, PCoreVec3 *out)
{
    PCoreVec3 e = em->e0;
    const double eps2 = em->eps * em->eps;

    for (int s = 0; s < PCORE_EM_MAX_SOURCES; ++s)
    {
        const EMSource *src = &em->sources[s];
        if (!src->active || src->q == 0.0)
            continue;
        if (skip >= 0 && src->body_id == skip)
            continue; /* self-interaction guard */
        PCoreVec3 r = em_sub(x, src->pos);
        e = em_add(e, em_scale(r, em->ke * src->q * em_kernel(em_len_sq(r), eps2)));
    }
    for (int i = 0; i < em->em_body_count; ++i)
    {
        const EMBody *b = &em->bodies[i];
        if (!b->active || b->q == 0.0 || i == skip)
            continue;
        PCoreVec3 r = em_sub(x, b->pos);
        e = em_add(e, em_scale(r, em->ke * b->q * em_kernel(em_len_sq(r), eps2)));
    }

    /* Faraday / betatron term: E = -(1/2) Bdot x (x - r0) */
    if (!em_is_zero(em->b_dot))
    {
        PCoreVec3 d = em_sub(x, em->r0);
        e = em_sub(e, em_scale(em_cross(em->b_dot, d), 0.5));
    }
    *out = e;
}

/* Magnetic field of a single dipole source at position src_pos, evaluated at x:
       B = (mu0/4pi) * (3 (m.r) r / |r|^2 - m) / (|r|^2 + eps^2)^{3/2}
   Kept as one function because the *force* between two dipoles has to be the exact gradient of
   -m.B from this very expression (see em_dipole_grad_force). */
static PCoreVec3 em_dipole_field_at(const PCoreEMContext *em, PCoreVec3 m, PCoreVec3 src_pos, PCoreVec3 x)
{
    PCoreVec3 r = em_sub(x, src_pos);
    double r2 = em_len_sq(r);
    double d = r2 + em->eps * em->eps;
    double k = em_kernel(r2, em->eps * em->eps);
    PCoreVec3 t = em_sub(em_scale(r, 3.0 * em_dot(m, r) / d), m);
    return em_scale(t, em->mu0_4pi * k);
}

/* Force on dipole m_j at x_j from dipole m_i at x_i: the exact analytic gradient of -m_j . B_i,
   with B_i the regularised field above (D = r^2 + eps^2):

     U = -mu * N * D^{-3/2},   N = 3 (m_i.rhat)(m_j.rhat) - m_i.m_j
     F = mu * { D^{-3/2} * (3/r) [ (m_j.rhat)(m_i - (m_i.rhat) rhat)
                                 + (m_i.rhat)(m_j - (m_j.rhat) rhat) ] - 3 N r D^{-5/2} }

   For eps -> 0 this collapses to the textbook 3 mu r^-4 [(m_i.m_j) rhat + (m_i.rhat) m_j
   + (m_j.rhat) m_i - 5 (m_i.rhat)(m_j.rhat) rhat], so the far field is unchanged; the softening
   only tames the radial 1/r^4 peak.

   Why not the textbook form directly: it is the gradient of the *unsoftened* potential, so pairing
   it with the softened field makes the subsystem non-conservative. Why not a numerical gradient:
   the step has to shrink with r, and near a coincident pair the 1/r term in dN/dr diverges anyway
   (two point dipoles at the same point are undefined) -- measured: 0.78 J of energy turned into
   2.27 J in six seconds when a pair passed through itself. */
static PCoreVec3 em_dipole_grad_force(const PCoreEMContext *em, const EMBody *bi, const EMBody *bj)
{
    PCoreVec3 r = em_sub(bj->pos, bi->pos);
    double r2 = em_len_sq(r);
    if (r2 < 1e-12)
        return em_v3(0.0, 0.0, 0.0); /* coincident point dipoles are undefined; do not emit NaN */
    double rl = sqrt(r2);
    PCoreVec3 rh = em_scale(r, 1.0 / rl);
    double eps2 = em->eps * em->eps;
    double d = r2 + eps2;
    double k3 = 1.0 / (d * sqrt(d));           /* D^{-3/2} */
    double k5 = k3 / d;                        /* D^{-5/2} */

    double mi_r = em_dot(bi->world_m, rh);
    double mj_r = em_dot(bj->world_m, rh);
    double mi_mj = em_dot(bi->world_m, bj->world_m);
    double n = 3.0 * mi_r * mj_r - mi_mj;

    /* (3/r) [ (mj.r)(mi - (mi.r) rh) + (mi.r)(mj - (mj.r) rh) ] */
    PCoreVec3 t1 = em_sub(bi->world_m, em_scale(rh, mi_r));
    PCoreVec3 t2 = em_sub(bj->world_m, em_scale(rh, mj_r));
    PCoreVec3 tang = em_add(em_scale(t1, mj_r), em_scale(t2, mi_r));
    tang = em_scale(tang, 3.0 * k3 / rl);

    PCoreVec3 radial = em_scale(r, 3.0 * n * k5);
    return em_scale(em_sub(tang, radial), em->mu0_4pi);
}

/* Potential energy of one dipole pair (used by pcore_em_get_energy and by the demo HUD) */
/* Pair energy from an explicit world-frame moment pair, so the read-only query path (which computes
   the moments into a local snapshot) and the stepping path (which uses the snapshot refreshed by
   em_step) share exactly one formula. */
static double em_dipole_pair_energy_wm(const PCoreEMContext *em, const PCoreVec3 *mi, const PCoreVec3 *pi,
                                       const PCoreVec3 *mj, const PCoreVec3 *pj)
{
    /* Position matters as much as the moment: pairing a freshly read moment with a stale snapshot
       position is what made the conservation check go from 4e-6 to 2e-4 of E0. */
    return -em_dot(*mj, em_dipole_field_at(em, *mi, *pi, *pj));
}


/* Total magnetic field at x, skipping `skip` body */
static void em_b_field(const PCoreEMContext *em, int skip, PCoreVec3 x, PCoreVec3 *out)
{
    PCoreVec3 b = em->b0;
    const double eps2 = em->eps * em->eps;

    for (int s = 0; s < PCORE_EM_MAX_SOURCES; ++s)
    {
        const EMSource *src = &em->sources[s];
        if (!src->active)
            continue;
        if (skip >= 0 && src->body_id == skip)
            continue;
        PCoreVec3 r = em_sub(x, src->pos);
        PCoreVec3 mom = em_v3(0.0, 0.0, 0.0); /* moving point charge: q (v x r) */
        if (src->q != 0.0 && !em_is_zero(src->vel))
            mom = em_add(mom, em_scale(em_cross(src->vel, r), src->q));
        if (!em_is_zero(mom))
            b = em_add(b, em_scale(mom, em->mu0_4pi * em_kernel(em_len_sq(r), eps2)));
    }

    for (int i = 0; i < em->em_body_count; ++i)
    {
        const EMBody *o = &em->bodies[i];
        if (!o->active || i == skip)
            continue;
        PCoreVec3 r = em_sub(x, o->pos);
        double r2 = em_len_sq(r);
        double k = em_kernel(r2, eps2);
        if (o->q != 0.0 && !em_is_zero(o->vel))
            b = em_add(b, em_scale(em_cross(o->vel, r), em->mu0_4pi * o->q * k));
        if (!em_is_zero(o->world_iL))
            b = em_add(b, em_scale(em_cross(o->world_iL, r), em->mu0_4pi * k));
        if (!em_is_zero(o->world_m))
            b = em_add(b, em_dipole_field_at(em, o->world_m, o->pos, x));
    }
    *out = b;
}

/* Volume-preserving Boris push, expressed as the equivalent constant force over dt so that the
   core closed-form integrator reproduces exactly this momentum change without any extra kick. */
static PCoreVec3 em_boris_force(PCoreVec3 vel, double q_over_m, PCoreVec3 e, PCoreVec3 b, double dt,
                                double mass)
{
    PCoreVec3 half_e = em_scale(e, q_over_m * dt * 0.5);
    PCoreVec3 v_minus = em_add(vel, half_e);
    PCoreVec3 t = em_scale(b, q_over_m * dt * 0.5);
    double t2 = em_len_sq(t);
    PCoreVec3 s = em_scale(t, 2.0 / (1.0 + t2));
    PCoreVec3 v_rot = em_add(v_minus, em_cross(v_minus, t));
    PCoreVec3 v_plus = em_add(v_minus, em_cross(v_rot, s));
    PCoreVec3 v_new = em_add(v_plus, half_e);
    /* F_eff = (m v_new - m v_old) / dt */
    return em_scale(em_sub(v_new, vel), mass / dt);
}

/* ---------- the force-field callback ---------- */
static PCoreVec3 em_field_cb(int body_id, PCoreVec3 pos, PCoreVec3 vel, double mass, double sim_time,
                             void *ctx)
{
    PCoreEMContext *em = (PCoreEMContext *)ctx;
    PCoreVec3 zero = {0.0, 0.0, 0.0};
    (void)sim_time;
    if (!em || body_id < 0 || body_id >= PCORE_EM_MAX_BODIES)
        return zero;
    const EMBody *b = &em->bodies[body_id];
    if (!b->active)
        return zero; /* every non-EM body costs one table lookup and returns */

    PCoreVec3 e, bb;
    em_e_field(em, body_id, pos, &e);
    em_b_field(em, body_id, pos, &bb);

    PCoreVec3 f = zero;
    if (b->q != 0.0 && mass > 0.0 && em->sub_dt > 0.0)
        f = em_add(f, em_boris_force(vel, b->q / mass, e, bb, em->sub_dt, mass));
    if (!em_is_zero(b->world_iL))
        f = em_add(f, em_cross(b->world_iL, bb)); /* Ampere force I L x B */
    return f;
}

/* ---------- lifecycle ---------- */
PCoreEMContext *pcore_em_create(void *(*alloc)(void *user, size_t size), void (*free_fn)(void *user, void *ptr),
                               void *user)
{
    void *(*a)(void *, size_t) = alloc ? alloc : NULL;
    void (*f)(void *, void *) = free_fn ? free_fn : NULL;
    if (!a || !f)
    {
        a = NULL;
        f = NULL;
    }
    PCoreEMContext *em;
    if (a)
        em = (PCoreEMContext *)a(user, sizeof(PCoreEMContext));
    else
        em = (PCoreEMContext *)malloc(sizeof(PCoreEMContext));
    if (!em)
        return NULL;
    memset(em, 0, sizeof(*em));
    em->alloc = a;
    em->free_fn = f;
    em->user = user;
    em->world = NULL;
    em->field_id = -1;
    em->ke = 1.0;
    em->mu0_4pi = 1.0;
    em->eps = 1e-3;
    em->b_dot_auto = false;
    em->sub_dt = 0.0;
    return em;
}

void pcore_em_destroy(PCoreEMContext *em)
{
    if (!em)
        return;
    /* Detach first: a registered callback must never outlive the context it points at. */
    if (em->world && em->field_id >= 0)
        pcore_sdk_remove_force_field(em->world, em->field_id);
    if (em->free_fn)
        em->free_fn(em->user, em);
    else
        free(em);
}

bool pcore_em_bind_world(PCoreEMContext *em, PCoreWorld *w)
{
    if (!em)
        return false;
    if (em->world && em->field_id >= 0)
    {
        pcore_sdk_remove_force_field(em->world, em->field_id);
        em->field_id = -1;
    }
    em->world = NULL;
    if (!w)
        return true;
    int id = pcore_sdk_add_force_field(w, em_field_cb, em, 0xFFFFFFFFu);
    if (id < 0)
        return false;
    em->world = w;
    em->field_id = id;
    em->em_body_count = 0;
    em->b0_prev_valid = false;
    return true;
}

/* ---------- parameters ---------- */
void pcore_em_set_constants(PCoreEMContext *em, double ke, double mu0_4pi, double eps)
{
    if (!em)
        return;
    em->ke = ke;
    em->mu0_4pi = mu0_4pi;
    em->eps = (eps > 0.0) ? eps : 0.0;
}

void pcore_em_set_uniform_field(PCoreEMContext *em, PCoreVec3 e0, PCoreVec3 b0, PCoreVec3 r0)
{
    if (!em)
        return;
    em->e0 = e0;
    em->r0 = r0;
    if (em->b_dot_auto && em->b0_prev_valid && em->sub_dt > 0.0)
    {
        /* auto difference: remember the previous B0 so the next em_step can differentiate it */
        em->b0 = b0;
        return;
    }
    em->b0 = b0;
    em->b0_prev = b0;
    em->b0_prev_valid = true;
}

void pcore_em_set_b_dot(PCoreEMContext *em, PCoreVec3 b_dot, bool automatic)
{
    if (!em)
        return;
    em->b_dot = b_dot;
    em->b_dot_auto = automatic;
    em->last_b_dot_time = 0.0;
}

/* ---------- sources ---------- */
static void em_refresh_body_count(PCoreEMContext *em);

static EMSource *em_free_source(PCoreEMContext *em)
{
    for (int i = 0; i < PCORE_EM_MAX_SOURCES; ++i)
        if (!em->sources[i].active)
            return &em->sources[i];
    return NULL;
}

int pcore_em_add_charge_source(PCoreEMContext *em, PCoreVec3 pos, double q)
{
    if (!em)
        return -1;
    EMSource *s = em_free_source(em);
    if (!s)
        return -1;
    s->active = true;
    s->mirror_host_charge = false; /* fixed world points never mirror a host */
    s->body_id = -1;
    s->q = q;
    s->pos = pos;
    s->vel = em_v3(0.0, 0.0, 0.0);
    em->source_count++;
    return (int)(s - em->sources);
}

int pcore_em_add_charge_source_for_body(PCoreEMContext *em, int body_id, double q)
{
    if (!em || body_id < 0 || body_id >= PCORE_EM_MAX_BODIES)
        return -1;
    EMSource *s = em_free_source(em);
    if (!s)
        return -1;
    s->active = true;
    s->mirror_host_charge = (q == 0.0);
    s->body_id = body_id;
    s->q = q;
    s->pos = em_v3(0.0, 0.0, 0.0);
    s->vel = em_v3(0.0, 0.0, 0.0);
    em->source_count++;
    /* the host must be snapshotted even if it carries no charge of its own: its velocity is what
       feeds the Biot-Savart term */
    em->bodies[body_id].tracked = true;
    em_refresh_body_count(em);
    return (int)(s - em->sources);
}

void pcore_em_clear_sources(PCoreEMContext *em)
{
    if (!em)
        return;
    memset(em->sources, 0, sizeof(em->sources));
    em->source_count = 0;
}

/* ---------- per-body properties ---------- */
static void em_refresh_body_count(PCoreEMContext *em)
{
    int n = 0;
    for (int i = 0; i < PCORE_EM_MAX_BODIES; ++i)
        if (em->bodies[i].active)
            n = i + 1; /* compact bound: the table is swept contiguously in the hot loops */
    em->em_body_count = n;
    em->tracked_body_count = 0;
    for (int i = 0; i < PCORE_EM_MAX_BODIES; ++i)
        if (em->bodies[i].tracked)
            em->tracked_body_count = i + 1;
}


/* Does any live EMSource hang off this body? A hosted charge source keeps the body's snapshot
   alive even when the body itself carries no property any more. */
static bool em_body_referenced_by_source(const PCoreEMContext *em, int body_id)
{
    for (int s = 0; s < PCORE_EM_MAX_SOURCES; ++s)
    {
        const EMSource *src = &em->sources[s];
        if (src->active && src->body_id == body_id)
            return true;
    }
    return false;
}

void pcore_em_set_body_charge(PCoreEMContext *em, int body_id, double q)
{
    if (!em || body_id < 0 || body_id >= PCORE_EM_MAX_BODIES)
        return;
    EMBody *b = &em->bodies[body_id];
    b->q = q;
    b->active = (q != 0.0) || !em_is_zero(b->local_iL) || !em_is_zero(b->local_m0);
    /* Keep the snapshot only while the body still has a job: an inactive body that no hosted source
       points at must stop being tracked, otherwise tracked_body_count (and the per-substep snapshot
       loop) grows forever and never shrinks. */
    b->tracked = b->active || em_body_referenced_by_source(em, body_id);
    em_refresh_body_count(em);
}

void pcore_em_set_body_current(PCoreEMContext *em, int body_id, PCoreVec3 local_iL)
{
    if (!em || body_id < 0 || body_id >= PCORE_EM_MAX_BODIES)
        return;
    EMBody *b = &em->bodies[body_id];
    b->local_iL = local_iL;
    b->world_iL = local_iL;
    b->active = (b->q != 0.0) || !em_is_zero(local_iL) || !em_is_zero(b->local_m0);
    b->tracked = b->active || em_body_referenced_by_source(em, body_id);
    em_refresh_body_count(em);
}

void pcore_em_set_body_magnetic_moment(PCoreEMContext *em, int body_id, PCoreVec3 local_m0)
{
    if (!em || body_id < 0 || body_id >= PCORE_EM_MAX_BODIES)
        return;
    EMBody *b = &em->bodies[body_id];
    b->local_m0 = local_m0;
    b->world_m = local_m0;
    b->active = (b->q != 0.0) || !em_is_zero(b->local_iL) || !em_is_zero(local_m0);
    b->tracked = b->active || em_body_referenced_by_source(em, body_id);
    em_refresh_body_count(em);
}

/* ---------- energy ---------- */
double pcore_em_dipole_energy(const PCoreEMContext *em)
{
    if (!em)
        return 0.0;
    /* Read-only query: the world-frame moment of every body is recomputed into a local snapshot so
       the number is valid even outside pcore_em_step, WITHOUT writing back through a cast-away
       const. That cast was a data race the moment two threads touched the same context, and it
       also silently mutated the "cold" state of a context the caller believed was read-only.
       The snapshot is PCORE_EM_MAX_BODIES * sizeof(PCoreVec3) = 24 KiB of stack: this is a
       diagnostic called by tests / HUD, not a hot path. */
    typedef struct
    {
        PCoreVec3 m;
        PCoreVec3 p;
    } Snapshot;
    Snapshot snap[PCORE_EM_MAX_BODIES];
    for (int i = 0; i < PCORE_EM_MAX_BODIES; ++i)
    {
        snap[i].m = em_v3(0.0, 0.0, 0.0);
        snap[i].p = em_v3(0.0, 0.0, 0.0);
    }
    if (em->world)
    {
        int n = pcore_sdk_get_body_count(em->world);
        for (int i = 0; i < n && i < PCORE_EM_MAX_BODIES; ++i)
        {
            const EMBody *b = &em->bodies[i];
            if (!b->active || em_is_zero(b->local_m0))
                continue;
            PCoreVec3 pos;
            PCoreQuat rot;
            if (pcore_sdk_get_transform(em->world, i, &pos, &rot))
            {
                snap[i].m = em_quat_rotate(rot, b->local_m0);
                snap[i].p = pos;
            }
        }
    }
    else
    {
        /* no world bound: fall back to the last snapshot taken by em_step */
        for (int i = 0; i < PCORE_EM_MAX_BODIES; ++i)
        {
            snap[i].m = em->bodies[i].world_m;
            snap[i].p = em->bodies[i].pos;
        }
    }
    double u = 0.0;
    for (int i = 0; i < em->em_body_count; ++i)
    {
        if (!em->bodies[i].active || em_is_zero(snap[i].m))
            continue;
        for (int j = i + 1; j < em->em_body_count; ++j)
        {
            if (!em->bodies[j].active || em_is_zero(snap[j].m))
                continue;
            u += em_dipole_pair_energy_wm(em, &snap[i].m, &snap[i].p, &snap[j].m, &snap[j].p);
        }
    }
    return u;
}

/* ---------- per-substep push ---------- */
void pcore_em_step(PCoreEMContext *em, double dt)
{
    if (!em || !em->world || dt <= 0.0)
        return;
    PCoreWorld *w = em->world;
    em->sub_dt = dt;

    /* --- one snapshot of the whole EM table: transforms, world-frame vectors, velocities --- */
    int body_count = pcore_sdk_get_body_count(w);
    if (body_count > PCORE_EM_MAX_BODIES)
        body_count = PCORE_EM_MAX_BODIES;
    for (int i = 0; i < body_count; ++i)
    {
        EMBody *b = &em->bodies[i];
        if (!b->tracked)
            continue;
        PCoreVec3 pos, lin, ang;
        PCoreQuat rot;
        if (!pcore_sdk_get_transform(w, i, &pos, &rot))
        {
            b->pos = em_v3(0.0, 0.0, 0.0);
            b->vel = em_v3(0.0, 0.0, 0.0);
            continue;
        }
        b->pos = pos;
        if (!pcore_sdk_get_velocity(w, i, &lin, &ang))
            lin = em_v3(0.0, 0.0, 0.0);
        b->vel = lin;
        b->world_iL = em_quat_rotate(rot, b->local_iL);
        b->world_m = em_quat_rotate(rot, b->local_m0);
    }

    /* --- body-bound point charges follow their body (and inherit its velocity) --- */
    for (int s = 0; s < PCORE_EM_MAX_SOURCES; ++s)
    {
        EMSource *src = &em->sources[s];
        if (!src->active || src->body_id < 0)
            continue;
        if (src->body_id >= PCORE_EM_MAX_BODIES)
        {
            src->vel = em_v3(0.0, 0.0, 0.0);
            continue;
        }
        const EMBody *host = &em->bodies[src->body_id];
        PCoreVec3 pos;
        PCoreQuat rot;
        if (pcore_sdk_get_transform(w, src->body_id, &pos, &rot))
            src->pos = pos;
        src->vel = host->vel;
        if (src->mirror_host_charge)
            /* Unconditional on purpose: gating this on host->active left the last non-zero charge
               in place when the host's own charge dropped to zero (a body with q == 0 and no
               current element is "inactive"), so the field never went away. */
            src->q = host->q;
    }

    /* --- auto dB/dt from the frame-to-frame change of B0 --- */
    if (em->b_dot_auto)
    {
        if (em->b0_prev_valid)
        {
            PCoreVec3 d = em_sub(em->b0, em->b0_prev);
            em->b_dot = em_scale(d, 1.0 / dt);
        }
        em->b0_prev = em->b0;
        em->b0_prev_valid = true;
    }

    /* --- magnetic torque m x B for every dipole --- */
    for (int i = 0; i < em->em_body_count; ++i)
    {
        EMBody *b = &em->bodies[i];
        if (!b->active || em_is_zero(b->world_m))
            continue;
        PCoreVec3 bb;
        em_b_field(em, i, b->pos, &bb);
        PCoreVec3 torque = em_cross(b->world_m, bb);
        if (!em_is_zero(torque))
            pcore_sdk_apply_torque(w, i, torque);
    }

    /* --- dipole-dipole force: exact gradient of the same regularised potential the field uses ---
       Equal and opposite, so a dipole pair can never inject net linear momentum. */
    for (int i = 0; i < em->em_body_count; ++i)
    {
        const EMBody *bi = &em->bodies[i];
        if (!bi->active || em_is_zero(bi->world_m))
            continue;
        for (int j = i + 1; j < em->em_body_count; ++j)
        {
            const EMBody *bj = &em->bodies[j];
            if (!bj->active || em_is_zero(bj->world_m))
                continue;
            PCoreVec3 f = em_dipole_grad_force(em, bi, bj);
            if (em_is_zero(f))
                continue;
            pcore_sdk_apply_force(w, j, f, em_v3(0.0, 0.0, 0.0));
            pcore_sdk_apply_force(w, i, em_scale(f, -1.0), em_v3(0.0, 0.0, 0.0));
        }
    }
}
