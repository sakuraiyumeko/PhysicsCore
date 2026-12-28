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

static void scene_bowl_hud(DemoContext *ctx)
{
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

static void scene_figure_eight_hud(DemoContext *ctx)
{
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

   Numbers matter here, so they are chosen, not inherited:
     charge mass  1.0 kg  (the density helper would hand a 0.2 m sphere 40..263 kg, which puts the
                           Larmor radius at 88..574 m in a 3 m scene -- i.e. a straight line)
     Larmor radius r = m v / (q B) = 1.0 * 2.4 / 1.6 = 1.5 m
     angular rate  omega = q B / m = 1.6 rad/s
     mu0/4pi = 0.02 so the mutual Biot-Savart field (~1% of B0) does not eat the circles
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
    const double speed = 2.4;

    int charged[6];
    for (int i = 0; i < 6; ++i)
    {
        double a = 2.399963229728653 * (double)i;
        double R = 1.4 + 0.45 * (double)(i % 4);
        PCoreVec3 p = v3(R * cos(a), 6.0 + 0.4 * (double)(i % 3), R * sin(a));
        charged[i] = demo_spawn_sphere(ctx, p, 0.18, (i % 2) ? mat_steel : mat_rubber, false);
        pcore_sdk_set_mass(w, charged[i], mass);
        pcore_sdk_set_collision_filter(w, charged[i], 0x1u, 0x0u); /* no collisions: clean circles */

        /* F = q v x B must point *inward*. For q < 0 the same tangential launch would fling it out,
           so the launch direction flips with the sign of the charge. */
        double q = (i % 3 == 0) ? -qmag : qmag;
        PCoreVec3 tang = vnorm(v3(-p.z, 0.0, p.x));
        if (q < 0.0)
            tang = vscale(tang, -1.0);
        pcore_sdk_set_momentum(w, charged[i], vscale(tang, mass * speed));
    }

    /* lower half: two dipole pairs. Parallel moments on the axis repel, antiparallel attract.
       F = 3 (mu0/4pi) M^2 / r^4  = 3*0.02*9/1 = 0.54 N on a 0.4 kg magnet -> 1.35 m/s^2 */
    const double M = 3.0;
    const double mx[4] = {-3.0, -2.0, 2.0, 3.0};
    const double mm[4] = {M, M, M, -M};
    int magnets[4];
    for (int i = 0; i < 4; ++i)
    {
        magnets[i] = demo_spawn_box(ctx, v3(mx[i], 1.2, 0.0), v3(0.18, 0.18, 0.18), mat_mag, false);
        pcore_sdk_set_mass(w, magnets[i], 0.4);
        pcore_sdk_set_collision_filter(w, magnets[i], 0x4u, 0x4u);
        pcore_sdk_set_rotation(w, magnets[i], (PCoreQuat){1, 0, 0, 0});
    }

    PCoreEMContext *em = pcore_em_create(NULL, NULL, NULL);
    if (!em || !pcore_em_bind_world(em, w))
    {
        if (em)
            pcore_em_destroy(em);
        demo_log(ctx, "WING", "em context could not be bound");
        return;
    }
    ctx->em = em;
    pcore_em_set_constants(em, 0.0, 0.02, 0.25);
    pcore_em_set_uniform_field(em, v3(0, 0, 0), v3(0.0, B, 0.0), v3(0, 0, 0));
    pcore_em_set_b_dot(em, v3(0, 0, 0), false);
    for (int i = 0; i < 6; ++i)
        pcore_em_set_body_charge(em, charged[i], (i % 3 == 0) ? -qmag : qmag);
    for (int i = 0; i < 4; ++i)
        pcore_em_set_body_magnetic_moment(em, magnets[i], v3(0.0, mm[i], 0.0));

    /* diagnostics: diag[0] = previous velocity angle, diag[1] = swept angle,
       diag[2..7] = the six charge ids, diag[8..11] = the four magnet ids */
    memset(ctx->diag, 0, sizeof(ctx->diag));
    ctx->diag_n = 0;
    for (int i = 0; i < 6; ++i)
        ctx->diag[2 + i] = (double)charged[i];
    for (int i = 0; i < 4; ++i)
        ctx->diag[8 + i] = (double)magnets[i];

    ctx->host->tracked_body_id = charged[1];
    demo_log(ctx, "WING", "Boris gyration: q=+-1, m=1 kg, B=%.1fY -> r=mv/qB=%.2f m, omega=qB/m=%.1f rad/s", B,
             mass * speed / (qmag * B), qmag * B / mass);
}

/* One line per second: analytic expectation next to the measurement. */
static void scene_lorentz_hud(DemoContext *ctx)
{
    if (!ctx->em)
        return;
    PCoreWorld *w = ctx->world;
    PCoreVec3 v1;
    if (!pcore_sdk_get_velocity(w, (int)ctx->diag[2], &v1, NULL))
        return;

    double ang = atan2(v1.z, v1.x);
    double d = ang - ctx->diag[0];
    while (d > DEMO_PI)
        d -= 2.0 * DEMO_PI;
    while (d < -DEMO_PI)
        d += 2.0 * DEMO_PI;
    if (ctx->diag_n > 0)
        ctx->diag[1] += fabs(d);
    ctx->diag[0] = ang;
    ctx->diag_n++;

    double speed = sqrt(v1.x * v1.x + v1.y * v1.y + v1.z * v1.z);
    double omega_meas = ctx->diag[1] / 1.0; /* the hud runs once per second */
    ctx->diag[1] = 0.0;

    PCoreVec3 pa, pb, pc, pd;
    PCoreQuat q;
    double pair_a = 0.0, pair_b = 0.0;
    if (pcore_sdk_get_transform(w, (int)ctx->diag[8], &pa, &q) &&
        pcore_sdk_get_transform(w, (int)ctx->diag[9], &pb, &q))
        pair_a = vlen(vsub(pb, pa));
    if (pcore_sdk_get_transform(w, (int)ctx->diag[10], &pc, &q) &&
        pcore_sdk_get_transform(w, (int)ctx->diag[11], &pd, &q))
        pair_b = vlen(vsub(pd, pc));
    demo_log(ctx, "EMCHK",
             "|v|=%.4f (Boris keeps it constant) omega=%.3f measured vs qB/m=1.600 | magnet pair A %.2f m (parallel, "
             "repel) pair B %.2f m (antiparallel, attract)",
             speed, omega_meas, pair_a, pair_b);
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
static void scene_mirror_hud(DemoContext *ctx)
{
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
static void scene_prism(DemoContext *ctx)
{
    int mat_glass = DEMO_MAT_GLASS;

    demo_scene_begin(ctx, 0.0, 0.0);
    PCoreWorld *w = ctx->world;

    /* 60 degree equilateral prism, cross-section in XY, extruded along Z */
    const double apex = 2.0 * tan(30.0 * DEMO_PI / 180.0);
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
    pcore_optics_set_material(opt, mat_glass, OPTICS_MAT_DIELECTRIC, 0.0, 1.50, 0.05, v3(0, 0, 0));

    /* Beam aiming 57 degrees off face AC's outward normal (-0.866, 0.5): chosen so that every one
       of red/green/blue clears the exit face without total internal reflection (see HANDOFF). */
    const double a = 27.0 * DEMO_PI / 180.0;
    PCoreVec3 dir = v3(cos(a), sin(a), 0.0);
    /* entry point on AC (y = tan(60 deg) * x): pick x = 0.5 and solve for the origin */
    const double entry_x = 0.5;
    const double entry_y = tan(60.0 * DEMO_PI / 180.0) * entry_x;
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

/* Measured red/blue exit split vs the value an independent 2D Snell derivation predicts. */
static void scene_prism_hud(DemoContext *ctx)
{
    if (!ctx->optics)
        return;
    const double A = 1.50, B = 0.05;
    const double apex = 2.0 * tan(30.0 * DEMO_PI / 180.0);
    const double l2 = sqrt(apex * apex + 1.0);
    const double nx = apex / l2, ny = 1.0 / l2; /* outward normal of face BC */
    const double wl[2] = {680.0, 450.0};
    double ang[2] = {0.0, 0.0};
    int ok[2] = {0, 0};
    for (int k = 0; k < 2; ++k)
    {
        PCoreOpticsRaySeg segs[24];
        const double a = 27.0 * DEMO_PI / 180.0;
        PCoreVec3 dir = v3(cos(a), sin(a), 0.0);
        const double ex = 0.5, ey = tan(60.0 * DEMO_PI / 180.0) * ex;
        PCoreVec3 origin = vsub(v3(ex, ey, 0.0), vscale(dir, 3.5));
        int n = pcore_optics_trace_beam(ctx->optics, ctx->world, origin, dir, wl[k], 1.0, v3(1, 0, 0), 6, segs, 24);
        for (int i = 0; i < n; ++i)
        {
            /* the escaping, strongest branch that started past the exit face */
            if (segs[i].intensity < 0.4 || segs[i].p0.x < 1.0)
                continue;
            PCoreVec3 d = vnorm(vsub(v3(segs[i].p1.x, segs[i].p1.y, segs[i].p1.z),
                                     v3(segs[i].p0.x, segs[i].p0.y, segs[i].p0.z)));
            ang[k] = atan2(d.y, d.x);
            ok[k] = 1;
            break;
        }
    }
    /* independent reference: normal incidence on the base, one Snell step on BC */
    double ref[2] = {0.0, 0.0};
    for (int k = 0; k < 2; ++k)
    {
        double n_glass = A + B / ((wl[k] * 1e-3) * (wl[k] * 1e-3));
        double dx = 0.0, dy = 1.0, cosi = -(dx * 0.0 + dy * -1.0);
        (void)cosi;
        /* refract (0,1) on the base (normal (0,-1), n1=1 -> n2=n_glass): no bending happens */
        /* exit on BC: normal (nx,ny), n1=n_glass -> n2=1 */
        double c = -(dx * nx + dy * ny);
        double nnx = nx, nny = ny;
        if (c < 0.0)
        {
            c = -c;
            nnx = -nx;
            nny = -ny;
        }
        double eta = n_glass / 1.0;
        double s2 = eta * eta * (1.0 - c * c);
        if (s2 > 1.0)
            continue;
        double ct = sqrt(1.0 - s2);
        double ox = eta * dx + (eta * c - ct) * nnx;
        double oy = eta * dy + (eta * c - ct) * nny;
        ref[k] = atan2(oy, ox);
    }
    double split_meas = (ok[0] && ok[1]) ? fabs(ang[1] - ang[0]) * 180.0 / DEMO_PI : -1.0;
    double split_ref = fabs(ref[1] - ref[0]) * 180.0 / DEMO_PI;
    demo_log(ctx, "PRISMCHK", "red/blue exit split: measured %.3f deg, independent Snell %.3f deg (delta %.3f)",
             split_meas, split_ref, fabs(split_meas - split_ref));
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
