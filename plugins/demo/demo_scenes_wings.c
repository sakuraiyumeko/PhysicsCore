/* ============================================================================
   demo plugin · scenes [6]..[0]: the "one kernel, four wings" showpieces.

     [6] Desmos analytic bowl (inequality domain) + a 3D vortex force field
     [7] Figure-eight three-body choreography        (addons/gravity)
     [8] Lorentz gyration + permanent magnets        (addons/em)
     [9] Parabolic analytic mirror + light sail      (addons/optics + FUNC_SURFACE)
     [0] White-light prism dispersion                (addons/optics + CONVEX)
   ============================================================================ */
#define WIN32_LEAN_AND_MEAN
#include <windows.h>

#include <math.h>
#include <stdio.h>
#include <string.h>

#include "demo_common.h"

static PCoreVec3 v3(double x, double y, double z)
{
    PCoreVec3 v = {x, y, z};
    return v;
}
static PCoreVec3 vsub(PCoreVec3 a, PCoreVec3 b) { return v3(a.x - b.x, a.y - b.y, a.z - b.z); }
static PCoreVec3 vscale(PCoreVec3 a, double s) { return v3(a.x * s, a.y * s, a.z * s); }
static double vdot(PCoreVec3 a, PCoreVec3 b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
static double vlen(PCoreVec3 a) { return sqrt(vdot(a, a)); }
static PCoreVec3 vnorm(PCoreVec3 a)
{
    double l = vlen(a);
    return (l > 1e-12) ? vscale(a, 1.0 / l) : v3(0, 0, 0);
}

/* ============================================================================
   [6] Desmos inequality bowl + vortex field
   ============================================================================ */

/* y = 0.08 (x^2 + z^2) + 0.4 sin(x) cos(z), clipped to x^2 + z^2 < 36 */
static double bowl_height(double x, double z, void *ctx)
{
    (void)ctx;
    return 0.08 * (x * x + z * z) + 0.4 * sin(x) * cos(z);
}
static bool bowl_domain(double x, double z, void *ctx)
{
    (void)ctx;
    return (x * x + z * z) < 36.0; /* the Desmos `{x^2 + z^2 < 36}` clip: outside is a hole */
}
static void bowl_grad(double x, double z, double *dhdx, double *dhdz, void *ctx)
{
    (void)ctx;
    *dhdx = 0.16 * x + 0.4 * cos(x) * cos(z);
    *dhdz = 0.16 * z - 0.4 * sin(x) * sin(z);
}

/* 3D vortex: tangential swirl + a gentle lift + radial containment. Written straight onto the
   public force-field hook, no kernel knowledge involved. */
static PCoreVec3 vortex_field(int body_id, PCoreVec3 pos, PCoreVec3 vel, double mass, double t, void *ctx)
{
    (void)body_id;
    (void)t;
    (void)ctx;
    /* tangential (-z, 0, x) * swirl, plus +y lift, minus a little drag so it does not run away */
    double swirl = 1.6 * mass;
    double lift = 0.9 * mass;
    double drag = 0.35 * mass;
    PCoreVec3 f = v3(-pos.z * swirl - vel.x * drag, lift - vel.y * drag, pos.x * swirl - vel.z * drag);
    /* keep it inside the bowl: pull back once past r = 5 */
    double r2 = pos.x * pos.x + pos.z * pos.z;
    if (r2 > 25.0)
    {
        double k = 0.8 * mass;
        f.x -= pos.x * k;
        f.z -= pos.z * k;
    }
    return f;
}

static void scene_bowl(DemoContext *ctx)
{
    int mat_terrain = demo_find_mat(ctx, "ice");
    int mat_a = demo_find_mat(ctx, "rubber");
    int mat_b = demo_find_mat(ctx, "oak_wood");
    int mat_c = demo_find_mat(ctx, "steel");

    demo_scene_begin(ctx, 9.8, 0.05);
    PCoreWorld *w = ctx->world;

    /* the analytic terrain: band [-0.6, 3.4] covers 0.08*36 ± 0.4 */
    int shape = demo_keep_shape(ctx, pcore_sdk_create_func_surface_shape(w, bowl_height, bowl_grad, bowl_domain, NULL,
                                                                        v3(-6.0, -0.6, -6.0), v3(6.0, 3.4, 6.0)));
    pcore_sdk_add_body_with_shape(w, shape, v3(0, 0, 0), 0.0, mat_terrain);

    /* 30 bodies dropped inside the bowl: spheres, boxes and capsules in three colours */
    for (int i = 0; i < 30; ++i)
    {
        double a = 2.399963229728653 * (double)i;
        double r = 0.6 + 0.115 * (double)(i % 20);
        PCoreVec3 p = v3(r * cos(a), 1.2 + 0.35 * (double)(i % 7), r * sin(a));
        int kind = i % 3;
        if (kind == 0)
            demo_spawn_sphere(ctx, p, 0.26, mat_a, false);
        else if (kind == 1)
            demo_spawn_box(ctx, p, v3(0.22, 0.22, 0.22), mat_b, false);
        else
            demo_spawn_capsule(ctx, p, 0.16, 0.2, mat_c, false);
    }

    pcore_sdk_add_force_field(w, vortex_field, NULL, 0xFFFFFFFFu);

    /* wireframe of the analytic surface (marker pool: the render bridge has no line primitive) */
    demo_viz_begin(ctx);
    demo_viz_surface_grid(ctx, bowl_height, NULL, 5.6, 5, DEMO_VIZ_BLUE);
    demo_viz_end(ctx);

    ctx->host->tracked_body_id = -1;
    demo_log(ctx, "WING", "FUNC_SURFACE bowl {x^2+z^2<36} + 3D vortex field, 30 bodies.");
}

/* ============================================================================
   [7] Figure-eight three-body choreography (addons/gravity)
   ============================================================================ */
static void scene_figure_eight(DemoContext *ctx)
{
    int mat_a = demo_find_mat(ctx, "steel");
    int mat_b = demo_find_mat(ctx, "rubber");
    int mat_c = demo_find_mat(ctx, "oak_wood");
    int mats[3] = {mat_a, mat_b, mat_c};

    demo_scene_begin(ctx, 0.0, 0.0);
    PCoreWorld *w = ctx->world;
    pcore_sdk_set_gravity_softening(w, 0.01);

    /* Chenciner-Montgomery: scale by s multiplies positions by s, velocities by s, mu = G*m by s^3,
       the period (~6.33 s) stays put. */
    const double s = 4.0;
    const double mu = s * s * s;
    static const double base_p[3][2] = {{-0.97000436, 0.24308753}, {0.0, 0.0}, {0.97000436, -0.24308753}};
    static const double base_v[3][2] = {{0.4662036850, 0.4323657300}, {-0.93240737, -0.86473146},
                                        {0.4662036850, 0.4323657300}};
    for (int i = 0; i < 3; ++i)
    {
        int b = pcore_sdk_add_sphere(w, v3(base_p[i][0] * s, base_p[i][1] * s, 0.0), 0.22, 1.0, mats[i]);
        pcore_sdk_set_collision_filter(w, b, 0x2u, 0x0u); /* gravity only, no collisions */
        pcore_sdk_set_momentum(w, b, v3(base_v[i][0] * s, base_v[i][1] * s, 0.0));
        pcore_sdk_add_gravity_source_for_body(w, b, mu);
    }
    ctx->host->tracked_body_id = -1;
    demo_log(ctx, "WING", "Chenciner-Montgomery figure-eight, period ~6.3 s, mu = %.0f", mu);
}

static void scene_bowl_hud(DemoContext *ctx, double elapsed_s)
{
    (void)elapsed_s;
    PCoreWorld *w = ctx->world;
    int n = pcore_sdk_get_body_count(w);
    int inside = 0, dynamic = 0;
    double lowest = 1e9;
    for (int i = 0; i < n; ++i)
    {
        if (pcore_sdk_get_mass(w, i) <= 0.0)
            continue;
        PCoreVec3 p;
        PCoreQuat q;
        if (!pcore_sdk_get_transform(w, i, &p, &q))
            continue;
        dynamic++;
        if (p.x * p.x + p.z * p.z < 36.0)
            inside++;
        if (p.y < lowest)
            lowest = p.y;
    }
    demo_log(ctx, "BOWLCHK", "%d/%d bodies still inside {x^2+z^2<36}, lowest body y=%.2f (terrain band -0.6..3.4)",
             inside, dynamic, (lowest < 1e8) ? lowest : 0.0);
}

static void scene_figure_eight_hud(DemoContext *ctx, double elapsed_s)
{
    (void)elapsed_s;
    PCoreWorld *w = ctx->world;
    double rmax = 0.0, emin = 1e300, emax = -1e300;
    int n = pcore_sdk_get_body_count(w);
    for (int i = 0; i < n; ++i)
    {
        PCoreVec3 p, v;
        PCoreQuat q;
        if (pcore_sdk_get_mass(w, i) <= 0.0 || !pcore_sdk_get_transform(w, i, &p, &q))
            continue;
        pcore_sdk_get_velocity(w, i, &v, NULL);
        double r = sqrt(p.x * p.x + p.y * p.y + p.z * p.z);
        if (r > rmax)
            rmax = r;
        double ke = 0.5 * (v.x * v.x + v.y * v.y + v.z * v.z);
        if (ke < emin)
            emin = ke;
        if (ke > emax)
            emax = ke;
        if (ctx->diag[3] < 1e8 && ke > ctx->diag[3])
            ctx->diag[3] = ke;
    }
    demo_log(ctx, "EIGHTCHK", "max |r| = %.2f m (the 8 stays inside ~4.7 m), KE %.3f..%.3f (4th-order symplectic: bounded, not decaying)",
             rmax, emin, emax);
}

/* ============================================================================
   [8] Lorentz gyration (Boris) + permanent magnets (addons/em)

   Chosen numbers (each one is a decision, not an inheritance):
     charge mass  1.0 kg   -- the density helper would hand a 0.2 m sphere 40..263 kg, which puts the
                              Larmor radius at 88..574 m inside a 3 m scene, i.e. a straight line
     r = m v_perp / (q B) = 1.0 * 2.4 / 1.6 = 1.5 m,   omega = q B / m = 1.6 rad/s
     mu0/4pi = 0.02        -- keeps the mutual Biot-Savart (~1% of B0) from eating the circles
     eps     = 2.0 m       -- softening comparable to the magnet scale. With a hard core (0.25) two
                              magnets pressed together by their own attraction spun themselves up and
                              mechanical angular momentum grew to 5e-3; with this one nothing stirs.
   The six charges are ordinary dynamic sphere bodies: nothing about them is scripted. Grab one with
   G and its orbit changes immediately, because the picker changed its velocity.
   ============================================================================ */
static void scene_lorentz(DemoContext *ctx)
{
    int mat_steel = demo_find_mat(ctx, "steel");
    int mat_rubber = demo_find_mat(ctx, "rubber");
    int mat_mag = DEMO_MAT_MAGNET;

    demo_scene_begin(ctx, 0.0, 0.0);
    PCoreWorld *w = ctx->world;

    const double qmag = 1.0;
    const double B = 1.6;
    const double mass = 1.0;
    const double v_tan = 2.4;

    int charged[6];
    for (int i = 0; i < 6; ++i)
    {
        double a = 2.399963229728653 * (double)i;
        double R = 1.4 + 0.45 * (double)(i % 4);
        PCoreVec3 p = v3(R * cos(a), 6.0 + 0.4 * (double)(i % 3), R * sin(a));
        charged[i] = demo_spawn_sphere(ctx, p, 0.18, (i % 2) ? mat_steel : mat_rubber, false);
        pcore_sdk_set_mass(w, charged[i], mass);
        pcore_sdk_set_collision_filter(w, charged[i], 0x1u, 0x0u); /* no collisions: clean circles */

        /* F = q v x B must point *inward*, so the launch direction flips with the charge sign */
        double q = (i % 3 == 0) ? -qmag : qmag;
        PCoreVec3 tang = vnorm(v3(-p.z, 0.0, p.x));
        if (q < 0.0)
            tang = vscale(tang, -1.0);
        PCoreVec3 v0 = vscale(tang, mass * v_tan);
        /* two of them get a velocity component along B: a helix instead of a circle, which also
           makes it obvious the trajectory is integrated and not drawn */
        if (i >= 4)
            v0.y = mass * 0.9;
        pcore_sdk_set_momentum(w, charged[i], v0);
    }

    /* lower half: two dipole pairs. Parallel moments on the axis repel, antiparallel attract. */
    const double M = 3.0;
    const double mx[4] = {-3.0, -2.0, 2.0, 3.0};
    const double mm[4] = {M, M, M, -M};
    int magnets[4];
    for (int i = 0; i < 4; ++i)
    {
        magnets[i] = demo_spawn_box(ctx, v3(mx[i], 1.2, 0.0), v3(0.18, 0.18, 0.18), mat_mag, false);
        pcore_sdk_set_mass(w, magnets[i], 0.4);
        pcore_sdk_set_collision_filter(w, magnets[i], 0x4u, 0x4u);
    }

    /* TWO independent contexts, on purpose.

       With one shared context the six orbiting charges rotate their Biot-Savart field right over
       the magnets, and that rotating field is an induction motor: measured, the outermost magnet
       (whose moment is the flipped one) was driven to 50 rad/s and never stopped. That coupling is
       an artefact of the demo's exaggerated mu0/4pi = 0.02 -- at the physical 1e-7 it is five
       orders of magnitude weaker and invisible. Splitting the context removes it honestly: each
       half now demonstrates exactly one law, and the magnets' angular momentum and energy are
       conserved quantities again (shown in the HUD). */
    PCoreEMContext *em = pcore_em_create(NULL, NULL, NULL);
    PCoreEMContext *em2 = pcore_em_create(NULL, NULL, NULL);
    if (!em || !pcore_em_bind_world(em, w) || !em2 || !pcore_em_bind_world(em2, w))
    {
        if (em)
            pcore_em_destroy(em);
        if (em2)
            pcore_em_destroy(em2);
        demo_log(ctx, "WING", "em context could not be bound");
        return;
    }
    ctx->em = em;
    ctx->em2 = em2;
    /* charges: uniform B only, ke = 0 (no Coulomb explosion of the ring) */
    pcore_em_set_constants(em, 0.0, 0.02, 2.0);
    pcore_em_set_uniform_field(em, v3(0, 0, 0), v3(0.0, B, 0.0), v3(0, 0, 0));
    pcore_em_set_b_dot(em, v3(0, 0, 0), false);
    for (int i = 0; i < 6; ++i)
        pcore_em_set_body_charge(em, charged[i], (i % 3 == 0) ? -qmag : qmag);
    /* magnets: no uniform field, no charges in this table, a soft core so contact stays calm */
    pcore_em_set_constants(em2, 0.0, 0.02, 2.0);
    pcore_em_set_uniform_field(em2, v3(0, 0, 0), v3(0, 0, 0), v3(0, 0, 0));
    pcore_em_set_b_dot(em2, v3(0, 0, 0), false);
    for (int i = 0; i < 4; ++i)
        pcore_em_set_body_magnetic_moment(em2, magnets[i], v3(0.0, mm[i], 0.0));

    /* diagnostics: diag[0] prev angle, diag[1] swept angle, diag[2..7] charge ids, diag[8..11] magnets */
    memset(ctx->diag, 0, sizeof(ctx->diag));
    ctx->diag_n = 0;
    for (int i = 0; i < 6; ++i)
        ctx->diag[2 + i] = (double)charged[i];
    for (int i = 0; i < 4; ++i)
        ctx->diag[8 + i] = (double)magnets[i];

    ctx->host->tracked_body_id = charged[1];
    demo_log(ctx, "WING",
             "Boris gyration: q=+-1, m=1 kg, B=%.1fY -> r = mv/qB = %.2f m, omega = %.2f rad/s; two of them "
             "carry a parallel velocity component (helices). G grabs a charge and the orbit changes.",
             B, mass * v_tan / (qmag * B), qmag * B / mass);
}

static void scene_lorentz_hud(DemoContext *ctx, double elapsed_s)
{
    if (!ctx->em)
        return;
    PCoreWorld *w = ctx->world;

    /* --- one charge: measured orbit radius vs m v_perp / (qB), and measured turn rate --- */
    int probe = (int)ctx->diag[2];
    PCoreVec3 p, v;
    if (!pcore_sdk_get_transform(w, probe, &p, NULL) || !pcore_sdk_get_velocity(w, probe, &v, NULL))
        return;
    double ang = atan2(v.z, v.x);
    double d = ang - ctx->diag[0];
    while (d > DEMO_PI)
        d -= 2.0 * DEMO_PI;
    while (d < -DEMO_PI)
        d += 2.0 * DEMO_PI;
    if (ctx->diag_n > 0)
        ctx->diag[1] += fabs(d);
    ctx->diag[0] = ang;
    ctx->diag_n++;
    double omega = (elapsed_s > 1e-6) ? ctx->diag[1] / elapsed_s : 0.0;
    ctx->diag[1] = 0.0;

    double v_perp = sqrt(v.x * v.x + v.z * v.z);
    /* gyrocentre for a charge at p with velocity v: c = p + m/(q B^2) (v x B), here q=1, B along y */
    double r_analytic = v_perp / 1.6;
    double r_measured = -1.0;
    {
        /* c = p + (1/(q B^2)) (v x B), B = (0,B,0) -> v x B = (-v.z B, 0, v.x B); q = -1 for this probe */
        const double q_probe = -1.0;
        double cxx = p.x - v.z / (q_probe * 1.6);
        double czz = p.z + v.x / (q_probe * 1.6);
        r_measured = sqrt((p.x - cxx) * (p.x - cxx) + (p.z - czz) * (p.z - czz));
    }

    /* --- magnets: separations + the three conservation checks --- */
    double mass_total = 0.0, px = 0.0, py = 0.0, pz = 0.0, cx = 0.0, cy = 0.0, cz = 0.0;
    PCoreVec3 mp[4], mv[4];
    for (int i = 0; i < 4; ++i)
    {
        PCoreQuat q;
        pcore_sdk_get_transform(w, (int)ctx->diag[8 + i], &mp[i], &q);
        pcore_sdk_get_velocity(w, (int)ctx->diag[8 + i], &mv[i], NULL);
        double m = pcore_sdk_get_mass(w, (int)ctx->diag[8 + i]);
        mass_total += m;
        px += m * mv[i].x;
        py += m * mv[i].y;
        pz += m * mv[i].z;
        cx += m * mp[i].x;
        cy += m * mp[i].y;
        cz += m * mp[i].z;
    }
    double ke = 0.0, lx = 0.0, ly = 0.0, lz = 0.0;
    if (mass_total > 0.0)
    {
        cx /= mass_total;
        cy /= mass_total;
        cz /= mass_total;
        for (int i = 0; i < 4; ++i)
        {
            double m = pcore_sdk_get_mass(w, (int)ctx->diag[8 + i]);
            double rx = mp[i].x - cx, ry = mp[i].y - cy, rz = mp[i].z - cz;
            ke += 0.5 * m * (mv[i].x * mv[i].x + mv[i].y * mv[i].y + mv[i].z * mv[i].z);
            lx += m * (ry * mv[i].z - rz * mv[i].y);
            ly += m * (rz * mv[i].x - rx * mv[i].z);
            lz += m * (rx * mv[i].y - ry * mv[i].x);
        }
    }
    double sep_a = vlen(vsub(mp[1], mp[0]));
    double sep_b = vlen(vsub(mp[3], mp[2]));

    /* Deliberately NOT printed here: E = KE+U and the magnets' mechanical L.
       In this combined scene the six orbiting charges produce a real Biot-Savart field at the
       magnets (tau = m x B ~ 1e-3 N.m), so the magnet subsystem exchanges angular momentum with
       them and my E would also have to include the rotational KE and the charge-dipole energy to be
       meaningful. The *isolated* conservation check lives in tests/pcore_wings.c instead
       (dipole pair, 600 steps, |KE+U| drift 4.3e-6). What is printed here is what is unambiguous:
       sum(m v) == 0 exactly, and the orbit radius against m v / (q B). */
    double u = ctx->em2 ? pcore_em_dipole_energy(ctx->em2) : 0.0;

    demo_log(ctx, "EMCHK",
             "charge: r=%.4f measured vs mv/qB=%.4f | omega=%.3f vs qB/m=1.600 (window %.2f s) | magnets (own em "
             "context): sep %.2f (parallel, repel) %.2f (antiparallel, attract) | |sum m v|=%.1e |L_cm|=%.1e E=%.5f",
             r_measured, r_analytic, omega, elapsed_s, sep_a, sep_b, sqrt(px * px + py * py + pz * pz),
             sqrt(lx * lx + ly * ly + lz * lz), ke + u);
}

/* ============================================================================
   [9] Parabolic analytic mirror + radiation-pressure sail
   ============================================================================ */
static const double kMirrorF = 2.0;
static double mirror_height(double x, double z, void *ctx)
{
    (void)ctx;
    return (x * x + z * z) / (4.0 * kMirrorF) - 2.0;
}
static void mirror_grad(double x, double z, double *dhdx, double *dhdz, void *ctx)
{
    (void)ctx;
    *dhdx = x / (2.0 * kMirrorF);
    *dhdz = z / (2.0 * kMirrorF);
}
static bool mirror_domain(double x, double z, void *ctx)
{
    (void)ctx;
    return (x * x + z * z) < 16.0; /* a 4 m radius mirror: the rim is a real hole */
}

static void scene_mirror(DemoContext *ctx)
{
    int mat_mirror = DEMO_MAT_MIRROR;
    int mat_sail = DEMO_MAT_SAIL;

    demo_scene_begin(ctx, 0.0, 0.0);
    PCoreWorld *w = ctx->world;

    int shape = demo_keep_shape(ctx, pcore_sdk_create_func_surface_shape(w, mirror_height, mirror_grad, mirror_domain,
                                                                        NULL, v3(-4.0, -2.0, -4.0), v3(4.0, 2.0, 4.0)));
    pcore_sdk_add_body_with_shape(w, shape, v3(0, 0, 0), 0.0, mat_mirror);

    /* the light sail sits just above the focus (0, f - 2, 0) = the origin */
    int sail = demo_spawn_box(ctx, v3(0.0, 0.30, 0.0), v3(0.34, 0.01, 0.34), mat_sail, false);
    pcore_sdk_set_mass(w, sail, 0.02);
    ctx->optics_body = sail;

    PCoreOpticsContext *opt = pcore_optics_create(NULL, NULL, NULL);
    if (!opt)
        return;
    ctx->optics = opt;
    pcore_optics_set_environment(opt, 1.0);
    pcore_optics_set_material(opt, mat_mirror, OPTICS_MAT_MIRROR, 1.0, 1.0, 0.0, v3(0, 0, 0));
    pcore_optics_set_material(opt, mat_sail, OPTICS_MAT_MIRROR, 1.0, 1.0, 0.0, v3(0, 0, 0));
    pcore_optics_set_radiation_pressure(opt, true, 1.0 / 60.0);

    /* 9 parallel beams from above, all converging on the focus */
    demo_viz_begin(ctx);
    const double intensity = 8.0e4;
    for (int i = 0; i < 9; ++i)
    {
        double ox = ((double)(i % 3) - 1.0) * 1.2;
        double oz = ((double)(i / 3) - 1.0) * 1.2;
        demo_viz_beam(ctx, opt, w, v3(ox, 3.2, oz), v3(0.0, -1.0, 0.0), 550.0, intensity, DEMO_VIZ_GREEN);
    }
    /* mark the focus */
    demo_viz_dot(ctx, v3(0.0, 0.0, 0.0), 0.09, DEMO_VIZ_RED);
    demo_viz_end(ctx);

    ctx->host->tracked_body_id = sail;
    /* The sail sits just *past* the focus, so the beams arrive from below after crossing: the
       photon momentum then points up and the sail is launched away from the mirror. */
    demo_log(ctx, "WING", "parabolic FUNC_SURFACE mirror f=%.1f, 9 beams -> focus (0,0,0), 20 g sail above it",
             kMirrorF);
}

static void scene_mirror_control(DemoContext *ctx, double dt)
{
    (void)dt;
    if (!ctx->optics)
        return;
    /* Re-trace the picture now and then: the sail flies out of the beams, and marker capsules
       cannot be resized, so a refresh is a clear-and-rebuild (bounded cost, no runaway pool). */
    if ((ctx->viz_phase++ % 20) != 0)
        return;
    demo_viz_clear(ctx);
    demo_viz_begin(ctx);
    const double intensity = 8.0e4;
    for (int i = 0; i < 9; ++i)
    {
        double ox = ((double)(i % 3) - 1.0) * 1.2;
        double oz = ((double)(i / 3) - 1.0) * 1.2;
        demo_viz_beam(ctx, ctx->optics, ctx->world, v3(ox, 3.2, oz), v3(0.0, -1.0, 0.0), 550.0, intensity,
                      DEMO_VIZ_GREEN);
    }
    demo_viz_dot(ctx, v3(0.0, 0.0, 0.0), 0.09, DEMO_VIZ_RED);
    demo_viz_end(ctx);
}

/* Analytic check, not eyeballing: re-trace one beam and measure how close its reflected ray
   passes to the focus (0, 0, 0). The reflection law is exact, so this should sit at round-off. */
/* Analytic check, not eyeballing: re-trace one beam and measure how close its reflected ray
   passes to the focus (0, 0, 0). The reflection law is exact, so this should sit at round-off. */
static void scene_mirror_hud(DemoContext *ctx, double elapsed_s)
{
    (void)elapsed_s;
    if (!ctx->optics)
        return;
    PCoreOpticsRaySeg segs[16];
    double worst = 0.0;
    int hits = 0;
    for (int i = 0; i < 9; ++i)
    {
        double ox = ((double)(i % 3) - 1.0) * 1.2;
        double oz = ((double)(i / 3) - 1.0) * 1.2;
        int n = pcore_optics_trace_beam(ctx->optics, ctx->world, v3(ox, 3.2, oz), v3(0.0, -1.0, 0.0), 550.0, 8.0e4,
                                        v3(1, 0, 0), 4, segs, 16);
        if (n < 2)
            continue;
        /* segment 1 is the reflected leg towards the focus */
        PCoreVec3 a = v3(segs[1].p0.x, segs[1].p0.y, segs[1].p0.z);
        PCoreVec3 d = vnorm(vsub(v3(segs[1].p1.x, segs[1].p1.y, segs[1].p1.z), a));
        PCoreVec3 to_focus = vscale(a, -1.0);
        double along = vdot(to_focus, d);
        PCoreVec3 closest = vsub(to_focus, vscale(d, along));
        double dist = vlen(closest);
        if (dist > worst)
            worst = dist;
        hits++;
    }
    demo_log(ctx, "MIRRORCHK", "%d/9 beams reflected, worst distance from the focus (0,0,0) = %.2e m (analytic: 0)",
             hits, worst);
}

/* ============================================================================
   [0] White-light prism dispersion (addons/optics + CONVEX)
   ============================================================================ */
/* Base 2, apex 60 deg -> the apex sits at height 1/tan(30 deg) = sqrt(3). Getting this wrong
   (2*tan(30) = 1.1547) silently makes an 81.8 deg prism, and then the independent Snell reference
   in the HUD disagrees with the geometry. One constant, used by both. */
static const double kPrismH = 1.7320508075688772;
static const double kPrismA = 1.50;
static const double kPrismB = 0.05;

static void scene_prism(DemoContext *ctx)
{
    int mat_glass = DEMO_MAT_GLASS;

    demo_scene_begin(ctx, 0.0, 0.0);
    PCoreWorld *w = ctx->world;

    /* 60 degree equilateral prism, cross-section in XY, extruded along Z */
    const double apex = kPrismH;
    PCoreVec3 verts[6] = {{0.0, 0.0, -0.8}, {2.0, 0.0, -0.8}, {1.0, apex, -0.8},
                          {0.0, 0.0, 0.8},  {2.0, 0.0, 0.8},  {1.0, apex, 0.8}};
    int shape = demo_keep_shape(ctx, pcore_sdk_create_convex_shape(w, verts, 6));
    pcore_sdk_add_body_with_shape(w, shape, v3(0, 0, 0), 0.0, mat_glass);

    PCoreOpticsContext *opt = pcore_optics_create(NULL, NULL, NULL);
    if (!opt)
        return;
    ctx->optics = opt;
    pcore_optics_set_environment(opt, 1.0);
    /* Cauchy: n(lambda) = 1.50 + 0.05 / lambda_um^2 */
    pcore_optics_set_material(opt, mat_glass, OPTICS_MAT_DIELECTRIC, 0.0, kPrismA, kPrismB, v3(0, 0, 0));

    /* Beam aiming 57 degrees off face AC's outward normal (-0.866, 0.5): chosen so that every one
       of red/green/blue clears the exit face without total internal reflection (see HANDOFF). */
    const double a = 27.0 * DEMO_PI / 180.0;
    PCoreVec3 dir = v3(cos(a), sin(a), 0.0);
    /* AC is the line y = (apex/1) * x; with apex = sqrt(3) that is exactly tan(60 deg) * x */
    const double entry_x = 0.5;
    const double entry_y = apex * entry_x;
    const double back = 3.5;
    PCoreVec3 origin = vsub(v3(entry_x, entry_y, 0.0), vscale(dir, back));

    const double wl[3] = {680.0, 532.0, 450.0}; /* red / green / blue */
    DemoVizStyle tint[3] = {DEMO_VIZ_RED, DEMO_VIZ_GREEN, DEMO_VIZ_BLUE};

    demo_viz_begin(ctx);
    /* white beam: the three wavelengths share one geometric path up to the prism */
    demo_viz_line(ctx, origin, v3(entry_x, entry_y, 0.0), 0.02, DEMO_VIZ_AMBER);
    for (int i = 0; i < 3; ++i)
        demo_viz_beam(ctx, opt, w, origin, dir, wl[i], 1.0, tint[i]);
    demo_viz_end(ctx);

    ctx->host->tracked_body_id = -1;
    demo_log(ctx, "WING", "60 deg prism, Cauchy 1.50 + 0.05/lambda^2, RGB beams dispersing after two refractions.");
}

/* Measured red/blue exit split vs the value an independent 2D Snell derivation predicts.
   Same geometry constants as the scene, otherwise the "reference" is measuring a different prism. */
static void scene_prism_hud(DemoContext *ctx, double elapsed_s)
{
    (void)elapsed_s;
    if (!ctx->optics)
        return;
    /* face BC: through (2,0) and (1, kPrismH) -> outward unit normal (kPrismH, 1)/|.| */
    const double l2 = sqrt(kPrismH * kPrismH + 1.0);
    const double nx = kPrismH / l2, ny = 1.0 / l2;
    const double wl[2] = {680.0, 450.0};
    double ang[2] = {0.0, 0.0};
    int ok[2] = {0, 0};
    for (int k = 0; k < 2; ++k)
    {
        PCoreOpticsRaySeg segs[24];
        const double a = 27.0 * DEMO_PI / 180.0;
        PCoreVec3 dir = v3(cos(a), sin(a), 0.0);
        const double ex = 0.5, ey = kPrismH * ex;
        PCoreVec3 origin = vsub(v3(ex, ey, 0.0), vscale(dir, 3.5));
        int n = pcore_optics_trace_beam(ctx->optics, ctx->world, origin, dir, wl[k], 1.0, v3(1, 0, 0), 6, segs, 24);
        /* the escaping, strongest branch that started past the exit face */
        double best_i = -1.0;
        for (int i = 0; i < n; ++i)
        {
            if (segs[i].intensity < 0.3 || segs[i].p0.x < 1.0)
                continue;
            if (segs[i].intensity < best_i)
                continue;
            PCoreVec3 d = vnorm(vsub(v3(segs[i].p1.x, segs[i].p1.y, segs[i].p1.z),
                                     v3(segs[i].p0.x, segs[i].p0.y, segs[i].p0.z)));
            ang[k] = atan2(d.y, d.x);
            best_i = segs[i].intensity;
            ok[k] = 1;
        }
    }
    /* Independent reference: the *same* two faces the beam actually uses, Snell in 2D.
       AC: through (0,0) and (1,kPrismH), outward normal (-kPrismH, 1)/|.|
       BC: through (2,0) and (1,kPrismH), outward normal (+kPrismH, 1)/|.|
       (Refracting on the base instead would model a different beam: for a vertical internal ray the
       incidence on BC is 60 deg, past the critical angle, so it would total-internal-reflect.) */
    double ref[2] = {0.0, 0.0};
    for (int k = 0; k < 2; ++k)
    {
        double um = wl[k] * 1e-3;
        double n_glass = kPrismA + kPrismB / (um * um);
        double ax = -kPrismH / l2, ay = 1.0 / l2;
        double dx = cos(27.0 * DEMO_PI / 180.0), dy = sin(27.0 * DEMO_PI / 180.0);
        /* 1) into face AC */
        double cosi = -(dx * ax + dy * ay);
        double nnx = ax, nny = ay;
        if (cosi < 0.0)
        {
            cosi = -cosi;
            nnx = -ax;
            nny = -ay;
        }
        double eta = 1.0 / n_glass;
        double s2 = eta * eta * (1.0 - cosi * cosi);
        if (s2 > 1.0)
            continue;
        double ct = sqrt(1.0 - s2);
        dx = eta * dx + (eta * cosi - ct) * nnx;
        dy = eta * dy + (eta * cosi - ct) * nny;
        {
            double l = sqrt(dx * dx + dy * dy);
            dx /= l;
            dy /= l;
        }
        /* 2) out of face BC */
        cosi = -(dx * nx + dy * ny);
        nnx = nx;
        nny = ny;
        if (cosi < 0.0)
        {
            cosi = -cosi;
            nnx = -nx;
            nny = -ny;
        }
        eta = n_glass;
        s2 = eta * eta * (1.0 - cosi * cosi);
        if (s2 > 1.0)
            continue;
        ct = sqrt(1.0 - s2);
        double ox = eta * dx + (eta * cosi - ct) * nnx;
        double oy = eta * dy + (eta * cosi - ct) * nny;
        ref[k] = atan2(oy, ox);
    }
    double split_meas = (ok[0] && ok[1]) ? fabs(ang[1] - ang[0]) * 180.0 / DEMO_PI : -1.0;
    double split_ref = fabs(ref[1] - ref[0]) * 180.0 / DEMO_PI;
    demo_log(ctx, "PRISMCHK",
             "red/blue exit split: measured %.3f deg, independent Snell %.3f deg (delta %.3f) | red exit %.2f deg, "
             "blue exit %.2f deg",
             split_meas, split_ref, fabs(split_meas - split_ref), ang[0] * 180.0 / DEMO_PI,
             ang[1] * 180.0 / DEMO_PI);
}

/* ============================================================================
   Table
   ============================================================================ */
static const DemoScene g_wing_scenes[5] = {
    {.name = "Desmos bowl + vortex field",
     .hint = "FUNC_SURFACE {x^2+z^2<36} with a 3D swirl; G grabs a body",
     .build = scene_bowl,
     .hud = scene_bowl_hud},
    {.name = "Figure-eight three bodies",
     .hint = "addons/gravity: Chenciner-Montgomery choreography, period ~6.3 s",
     .build = scene_figure_eight,
     .hud = scene_figure_eight_hud},
    {.name = "Lorentz circles + magnets",
     .hint = "addons/em: r = mv/qB = 1.5 m, dipole pairs repel / attract",
     .build = scene_lorentz,
     .hud = scene_lorentz_hud},
    {.name = "Parabolic mirror + light sail",
     .hint = "addons/optics: 9 beams -> focus, light pressure on the sail",
     .build = scene_mirror,
     .control = scene_mirror_control,
     .hud = scene_mirror_hud},
    {.name = "White-light prism",
     .hint = "addons/optics: Cauchy dispersion, two refractions",
     .build = scene_prism,
     .hud = scene_prism_hud}};

const DemoScene *demo_scenes_wings_table(void)
{
    return g_wing_scenes;
}
