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

/* ============================================================================
   [8] Lorentz gyration (Boris) + permanent magnets (addons/em)
   ============================================================================ */
static void scene_lorentz(DemoContext *ctx)
{
    int mat_steel = demo_find_mat(ctx, "steel");
    int mat_rubber = demo_find_mat(ctx, "rubber");
    int mat_oak = demo_find_mat(ctx, "oak_wood");
    int mat_mag = DEMO_MAT_MAGNET;

    demo_scene_begin(ctx, 0.0, 0.0);
    PCoreWorld *w = ctx->world;

    /* upper half: charged spheres in a uniform B along +Y -> circles in the XZ plane */
    int charged[6];
    for (int i = 0; i < 6; ++i)
    {
        double a = 2.399963229728653 * (double)i;
        double r = 1.2 + 0.5 * (double)(i % 4);
        PCoreVec3 p = v3(r * cos(a), 6.0 + 0.4 * (double)(i % 3), r * sin(a));
        charged[i] = demo_spawn_sphere(ctx, p, 0.2, (i % 2) ? mat_steel : mat_rubber, false);
        /* tangential launch: the magnitude sets the Larmor radius r = m v / (q B) */
        PCoreVec3 tang = vnorm(v3(-p.z, 0.0, p.x));
        double m = pcore_sdk_get_mass(w, charged[i]);
        pcore_sdk_set_momentum(w, charged[i], vscale(tang, m * 2.4));
        pcore_sdk_set_collision_filter(w, charged[i], 0x1u, 0x0u); /* no collisions: clean circles */
    }

    /* lower half: two magnet pairs. Same direction on the axis -> repel; opposite -> attract. */
    const double M = 0.9;
    const double mx[4] = {-3.2, -1.4, 1.4, 3.2};
    const double mm[4] = {M, M, M, -M};
    int magnets[4];
    for (int i = 0; i < 4; ++i)
    {
        magnets[i] = demo_spawn_box(ctx, v3(mx[i], 1.2, 0.0), v3(0.22, 0.22, 0.22), mat_mag, false);
        pcore_sdk_set_collision_filter(w, magnets[i], 0x4u, 0x4u); /* magnets collide with magnets only */
    }
    (void)mat_oak;

    PCoreEMContext *em = pcore_em_create(NULL, NULL, NULL);
    if (!em || !pcore_em_bind_world(em, w))
    {
        if (em)
            pcore_em_destroy(em);
        demo_log(ctx, "WING", "em context could not be bound");
        return;
    }
    ctx->em = em;
    /* ke = 0: pure magnetostatics on screen (no Coulomb explosion of the ring) */
    pcore_em_set_constants(em, 0.0, 1.0, 0.25);
    pcore_em_set_uniform_field(em, v3(0, 0, 0), v3(0.0, 1.1, 0.0), v3(0, 0, 0));
    pcore_em_set_b_dot(em, v3(0, 0, 0), false);
    for (int i = 0; i < 6; ++i)
        pcore_em_set_body_charge(em, charged[i], (i % 2) ? +1.0 : -1.0);
    for (int i = 0; i < 4; ++i)
        pcore_em_set_body_magnetic_moment(em, magnets[i], v3(0.0, mm[i], 0.0));

    ctx->host->tracked_body_id = -1;
    demo_log(ctx, "WING", "Boris gyration in B=+1.1Y (6 charges) + 2 dipole pairs (repel / attract).");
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

/* ============================================================================
   Table
   ============================================================================ */
static const DemoScene g_wing_scenes[5] = {
    {"Desmos bowl + vortex field", "FUNC_SURFACE {x^2+z^2<36} with a 3D swirl; G grabs a body", scene_bowl, NULL},
    {"Figure-eight three bodies", "addons/gravity: Chenciner-Montgomery choreography", scene_figure_eight, NULL},
    {"Lorentz circles + magnets", "addons/em: Boris gyration and dipole repel/attract", scene_lorentz, NULL},
    {"Parabolic mirror + light sail", "addons/optics: 9 beams -> focus, light pressure on the sail", scene_mirror,
     scene_mirror_control},
    {"White-light prism", "addons/optics: Cauchy dispersion, two refractions", scene_prism, NULL}};

const DemoScene *demo_scenes_wings_table(void)
{
    return g_wing_scenes;
}
