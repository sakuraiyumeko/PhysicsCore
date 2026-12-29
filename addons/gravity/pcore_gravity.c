#include "pcore_gravity.h"

#include <math.h>
#include <string.h>

#include "pcore_integrator.h"
#include "pcore_math.h"
#include "pcore_world.h"

/* ---- Inverse-square gravity subsystem: source management + Yoshida 4th-order symplectic -----
   The 1st-order version added gravity as an external force into b->force and advanced with
   semi-implicit Euler, so the integrator was only 1st order and long orbits visibly drifted away.
   Split the operators instead: advance the smooth gravity field alone by dt with the 4th-order
   symplectic scheme, then hand off to pcore_single_step for uniform gravity / persistent external
   forces / damping / contact constraints.

   Symmetric composition (Forest-Ruth / Yoshida):
       D(c1) K(d1) D(c2) K(d2) D(c3) K(d3) D(c4)
   c = { w1/2, (w1+w0)/2, (w1+w0)/2, w1/2 }
   d = { w1, w0, w1 }
   w1 = 1/(2 - 2^(1/3)),  w0 = -2^(1/3) / (2 - 2^(1/3))
   Both constant sets sum to 1, so the overall time step is preserved; the negative coefficients
   in d are the inherent price of a 4th-order scheme. */

/* Re-evaluate the inverse-square acceleration of all active sources at the current position (no self-term) */
static void gravity_accel(const PCoreWorld *w, int body_idx, const PCoreBody *b, Vec3 *out_acc)
{
    out_acc->x = 0.0;
    out_acc->y = 0.0;
    out_acc->z = 0.0;
    if (w->gravity_source_count <= 0)
        return;
    /* Uniform gravity joins the 4th-order symplectic scheme too: in a mixed field (central body +
       ground gravity) free fall then carries no O(g*dt^2) position truncation per step.
       gravity_scale (Batch TA) applies to the uniform component **only** -- scaling a source's
       mu would change the orbit, which is not what a per-body "gravity factor" means. */
    /* Softening floor: with softening == 0 the old code skipped every body closer than 1e-6 m
       (`if (r2 < 1e-12) continue`), which turned a continuous 1/r^2 field into a cliff
       (measured: 0 -> 1.35e12 m/s^2 between r = 9e-7 and 1e-6) and destroyed the symplectic
       scheme's energy behaviour exactly where a close passage happens. A floor of 1e-12 m^2
       keeps the field finite and smooth, and r -> 0 now gives a -> 0 as it must. */
    double eps2 = fmax(w->gravity_softening * w->gravity_softening, 1e-12);
    out_acc->y -= w->gravity * b->gravity_scale;
    for (int s = 0; s < w->gravity_source_count; ++s)
    {
        const PCoreGravitySource *g = &w->gravity_sources[s];
        if (!g->active || g->mu == 0.0)
            continue;
        if (g->body_id == body_idx)
            continue; /* never attract itself */
        Vec3 src = g->pos;
        if (g->body_id >= 0 && g->body_id < w->body_count && w->bodies[g->body_id].active)
            src = w->bodies[g->body_id].pos; /* source rides on its body */
        Vec3 d = v3_sub(src, b->pos);
        double r2 = v3_dot(d, d) + eps2; /* eps2 carries the floor, so no discontinuity test here */
        double k = g->mu / (r2 * sqrt(r2)); /* mu / r^3 */
        out_acc->x += d.x * k;
        out_acc->y += d.y * k;
        out_acc->z += d.z * k;
    }
}

/* Position drift: x += p/m * h */
static void gravity_drift(PCoreWorld *w, double h)
{
    for (int i = 0; i < w->body_count; ++i)
    {
        PCoreBody *b = &w->bodies[i];
        if (!b->active || b->sleeping || b->mass <= 0.0)
            continue;
        double h_over_m = h / b->mass;
        b->pos.x += b->mom.x * h_over_m;
        b->pos.y += b->mom.y * h_over_m;
        b->pos.z += b->mom.z * h_over_m;
    }
}

/* Velocity kick: p += F(x) * h. Evaluate every acceleration first, then update them together,
   so in N-body mode each body sees its neighbours at the same instant (not a Gauss-Seidel order) */
static void gravity_kick(PCoreWorld *w, double h)
{
    Vec3 acc[PCORE_MAX_BODIES];
    for (int i = 0; i < w->body_count; ++i)
    {
        PCoreBody *b = &w->bodies[i];
        if (!b->active || b->sleeping || b->mass <= 0.0)
            continue;
        gravity_accel(w, i, b, &acc[i]);
    }
    for (int i = 0; i < w->body_count; ++i)
    {
        PCoreBody *b = &w->bodies[i];
        if (!b->active || b->sleeping || b->mass <= 0.0)
            continue;
        double hm = b->mass * h;
        b->mom.x += acc[i].x * hm;
        b->mom.y += acc[i].y * hm;
        b->mom.z += acc[i].z * hm;
    }
}

/* Apply one 4th-order symplectic gravity advance over sub-step dt (returns at once with no sources) */
void pcore_gravity_yoshida_step(PCoreWorld *w, double dt)
{
    if (!w || w->gravity_source_count <= 0 || dt <= 0.0)
        return;
    static const double c[4] = {0.6756035959798288, -0.1756035959798288,
                                -0.1756035959798288, 0.6756035959798288};
    static const double d[3] = {1.3512071919596578, -1.7024143839193154,
                                1.3512071919596578};
    for (int stage = 0; stage < 3; ++stage)
    {
        gravity_drift(w, c[stage] * dt);
        gravity_kick(w, d[stage] * dt);
    }
    gravity_drift(w, c[3] * dt);
}

int pcore_world_add_gravity_source(PCoreWorld *w, Vec3 pos, double mu)
{
    if (!w || w->gravity_source_count >= PCORE_MAX_GRAVITY_SOURCES)
        return PCORE_INVALID_INDEX;
    int id = w->gravity_source_count++;
    w->gravity_sources[id].active = true;
    w->gravity_sources[id].pos = pos;
    w->gravity_sources[id].mu = mu;
    w->gravity_sources[id].body_id = -1;
    /* With gravity sources bodies must not "fall asleep", otherwise orbits freeze abruptly */
    for (int i = 0; i < w->body_count; ++i)
    {
        w->bodies[i].sleeping = false;
        w->bodies[i].sleep_timer = 0.0;
    }
    /* Gravity owns the integrator policy switch: the main loop no longer special-cases gravity_source_count */
    pcore_integrator_select(w);
    return id;
}

int pcore_world_add_gravity_source_for_body(PCoreWorld *w, int body_id, double mu)
{
    if (!w || body_id < 0 || body_id >= w->body_count || !w->bodies[body_id].active)
        return PCORE_INVALID_INDEX;
    if (w->gravity_source_count >= PCORE_MAX_GRAVITY_SOURCES)
        return PCORE_INVALID_INDEX;
    int id = w->gravity_source_count++;
    w->gravity_sources[id].active = true;
    w->gravity_sources[id].pos = w->bodies[body_id].pos;
    w->gravity_sources[id].mu = mu;
    w->gravity_sources[id].body_id = body_id;
    for (int i = 0; i < w->body_count; ++i)
    {
        w->bodies[i].sleeping = false;
        w->bodies[i].sleep_timer = 0.0;
    }
    pcore_integrator_select(w);
    return id;
}

void pcore_world_clear_gravity_sources(PCoreWorld *w)
{
    if (!w)
        return;
    memset(w->gravity_sources, 0, sizeof(w->gravity_sources));
    w->gravity_source_count = 0;
    pcore_integrator_select(w);
}

void pcore_world_set_gravity_source_pos(PCoreWorld *w, int idx, Vec3 pos)
{
    if (!w || idx < 0 || idx >= w->gravity_source_count)
        return;
    w->gravity_sources[idx].pos = pos;
}

void pcore_world_set_gravity_source_mu(PCoreWorld *w, int idx, double mu)
{
    if (!w || idx < 0 || idx >= w->gravity_source_count)
        return;
    w->gravity_sources[idx].mu = mu;
}

void pcore_world_set_gravity_softening(PCoreWorld *w, double softening)
{
    if (!w)
        return;
    w->gravity_softening = (softening > 0.0) ? softening : 0.0;
}

/* Put a body on a circular orbit around a source: v = sqrt(mu / r), along the tangent */
void pcore_world_set_circular_orbit(PCoreWorld *w, int body_id, int source_idx)
{
    if (!w || body_id < 0 || body_id >= w->body_count || !w->bodies[body_id].active)
        return;
    if (source_idx < 0 || source_idx >= w->gravity_source_count)
        return;
    const PCoreGravitySource *g = &w->gravity_sources[source_idx];
    Vec3 src = g->pos;
    if (g->body_id >= 0 && g->body_id < w->body_count && w->bodies[g->body_id].active)
        src = w->bodies[g->body_id].pos;
    PCoreBody *b = &w->bodies[body_id];
    Vec3 r = v3_sub(b->pos, src);
    double dist = v3_len(r);
    if (dist < 1e-9 || g->mu <= 0.0)
        return;
    Vec3 up = {0.0, 1.0, 0.0};
    Vec3 tangent = v3_cross(r, up);
    if (v3_len_sq(tangent) < 1e-12)
    {
        /* Radius collinear with the Y axis: use another reference axis */
        Vec3 fallback = {1.0, 0.0, 0.0};
        tangent = v3_cross(r, fallback);
    }
    double tl = v3_len(tangent);
    if (tl < 1e-12)
        return;
    tangent = v3_scale(tangent, 1.0 / tl);
    double speed = sqrt(g->mu / dist);
    b->mom = v3_scale(tangent, speed * b->mass);
    b->sleeping = false;
    b->sleep_timer = 0.0;
}

/* Clear the gravity subsystem on world reset (called by world_init) */
/* Body removed: disable and zero every source that was following it, then re-select the integrator
   policy. Moved verbatim out of pcore_world_remove_body (the statement order is preserved) so the
   microkernel no longer touches gravity sources at all. */
void pcore_gravity_on_remove_body(PCoreWorld *w, int body_id)
{
    for (int gs = 0; gs < w->gravity_source_count; ++gs)
    {
        if (w->gravity_sources[gs].active && w->gravity_sources[gs].body_id == body_id)
        {
            w->gravity_sources[gs].active = false;
            w->gravity_sources[gs].mu = 0.0;
            w->gravity_sources[gs].body_id = -1;
        }
    }
    pcore_integrator_select(w);
}

void pcore_gravity_reset(PCoreWorld *w)
{
    if (!w)
        return;
    memset(w->gravity_sources, 0, sizeof(w->gravity_sources));
    w->gravity_source_count = 0;
    w->gravity_softening = 0.0;
    pcore_integrator_select(w);
}
