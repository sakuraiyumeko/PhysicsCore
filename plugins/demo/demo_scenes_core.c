/* ============================================================================
   demo plugin · scenes [1]..[5]: the classic rigid-body demos, carried over from
   the old single-file plugin and re-homed on DemoContext (no more file-scope globals).
   ============================================================================ */
#define WIN32_LEAN_AND_MEAN
#include <windows.h>

#include <math.h>
#include <stdio.h>

#include "demo_common.h"

static PCoreVec3 v3(double x, double y, double z)
{
    PCoreVec3 v = {x, y, z};
    return v;
}
static double vlen(PCoreVec3 a) { return sqrt(a.x * a.x + a.y * a.y + a.z * a.z); }
static double vdot(PCoreVec3 a, PCoreVec3 b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
static PCoreVec3 vsub(PCoreVec3 a, PCoreVec3 b) { return v3(a.x - b.x, a.y - b.y, a.z - b.z); }

/* ---------------------------------------------------------------------------
   [1] CCD: an un-clamped bullet tunnels straight through a thin plate, a clamped
   one is stopped on the surface.
   --------------------------------------------------------------------------- */
static void scene_ccd(DemoContext *ctx)
{
    int mat_steel = demo_find_mat(ctx, "steel");
    int mat_rubber = demo_find_mat(ctx, "rubber");

    demo_scene_begin(ctx, 0.0, 0.0);
    demo_spawn_box(ctx, v3(2.0, 2.5, 0.0), v3(0.02, 3.0, 4.5), mat_steel, true);

    const double speed = 600.0;
    int plain = demo_spawn_sphere(ctx, v3(-8.0, 2.5, -1.8), 0.22, mat_rubber, false);
    pcore_sdk_set_momentum(ctx->world, plain, v3(speed * 5.0, 0.0, 0.0));

    int clamped = demo_spawn_sphere(ctx, v3(-8.0, 2.5, 1.8), 0.22, mat_rubber, false);
    pcore_sdk_set_ccd(ctx->world, clamped, 0.05);
    pcore_sdk_set_momentum(ctx->world, clamped, v3(speed * 5.0, 0.0, 0.0));

    ctx->tracked_id = clamped;
    ctx->host->tracked_body_id = clamped;
}

/* ---------------------------------------------------------------------------
   [2] Motorised 4-wheel rover with a slider lift and a sprung gate.
   I / K drive the wheels, U / O lift the fork.
   --------------------------------------------------------------------------- */
static void scene_rover(DemoContext *ctx)
{
    int mat_oak = demo_find_mat(ctx, "oak_wood");
    int mat_pine = demo_find_mat(ctx, "pine_wood");
    int mat_steel = demo_find_mat(ctx, "steel");
    int mat_rubber = demo_find_mat(ctx, "rubber");
    int mat_concrete = demo_find_mat(ctx, "concrete");

    demo_scene_begin(ctx, 9.8, 0.15);
    PCoreWorld *w = ctx->world;
    pcore_sdk_add_plane(w, v3(0.0, 0.0, 0.0), v3(0.0, 1.0, 0.0), mat_concrete);

    PCoreVec3 car = v3(-6.0, 1.15, 0.0);
    int chassis = pcore_sdk_add_box(w, car, v3(1.4, 0.20, 0.65), 35.0, mat_steel);
    ctx->tracked_id = chassis;
    ctx->host->tracked_body_id = chassis;

    PCoreVec3 z_axis = v3(0.0, 0.0, 1.0);
    PCoreVec3 y_axis = v3(0.0, 1.0, 0.0);
    const double wx[4] = {-1.05, 1.05, -1.05, 1.05};
    const double wz[4] = {-1.15, -1.15, 1.15, 1.15};
    for (int i = 0; i < 4; ++i)
    {
        int wheel = pcore_sdk_add_sphere(w, v3(car.x + wx[i], car.y - 0.35, car.z + wz[i]), 0.45, 6.0, mat_rubber);
        int hj = pcore_sdk_add_hinge_joint(w, chassis, wheel, v3(wx[i], -0.35, wz[i]), v3(0.0, 0.0, 0.0), z_axis, z_axis);
        pcore_sdk_set_joint_motor(w, hj, true, -8.0, 3500.0);
        ctx->wheel_motors[i] = hj;
    }

    int lifter = pcore_sdk_add_box(w, v3(car.x + 0.6, car.y + 0.56, car.z), v3(0.25, 0.35, 0.55), 5.0, mat_oak);
    ctx->lift_slider = pcore_sdk_add_slider_joint(w, lifter, chassis, v3(0.0, 0.0, 0.0), v3(0.6, 0.56, 0.0), y_axis,
                                                  y_axis, 0.0);
    pcore_sdk_set_joint_limit(w, ctx->lift_slider, true, -1.6, 0.0);
    pcore_sdk_set_joint_motor(w, ctx->lift_slider, true, 0.0, 2500.0);

    /* a small pyramid of barrels and a hinged gate to knock over */
    for (int row = 0; row < 3; ++row)
    {
        for (int col = -row; col <= row; ++col)
        {
            demo_spawn_capsule(ctx, v3(3.0 + row * 1.1, 1.15, col * 0.95), 0.28, 0.55, mat_oak, false);
        }
    }
    demo_spawn_capsule(ctx, v3(0.5, 2.8, -1.8), 0.32, 0.65, mat_rubber, false);
    demo_spawn_capsule(ctx, v3(0.5, 4.2, -1.6), 0.32, 0.65, mat_pine, false);

    int gate = pcore_sdk_add_box(w, v3(7.5, 1.4, 0.0), v3(0.12, 1.1, 1.2), 15.0, mat_steel);
    int gate_hinge = pcore_sdk_add_hinge_joint(w, gate, -1, v3(0.0, 0.0, -1.2), v3(7.5, 1.4, -1.2), y_axis, y_axis);
    pcore_sdk_set_joint_limit(w, gate_hinge, true, -0.05, 1.45);
    (void)vlen;
    (void)vdot;
}

static void scene_rover_control(DemoContext *ctx, double dt)
{
    (void)dt;
    if (!ctx->host || !ctx->host->renderer)
        return;
    RendererService *r = ctx->host->renderer;
    if (ctx->wheel_motors[0] >= 0)
    {
        double target = -6.0;
        if (r->is_key_pressed('I'))
            target = -18.0;
        else if (r->is_key_pressed('K'))
            target = 12.0;
        for (int i = 0; i < 4; ++i)
        {
            if (ctx->wheel_motors[i] >= 0)
                pcore_sdk_set_joint_motor(ctx->world, ctx->wheel_motors[i], true, target, 3500.0);
        }
    }
    if (ctx->lift_slider >= 0)
    {
        double lift = 0.0;
        if (r->is_key_pressed('U'))
            lift = 2.5;
        else if (r->is_key_pressed('O'))
            lift = -2.5;
        pcore_sdk_set_joint_motor(ctx->world, ctx->lift_slider, true, lift, 3500.0);
    }
}

/* ---------------------------------------------------------------------------
   [3] Three 14-layer pyramids + 500 loose bodies: SAP stress test.
   Space fires a radial blast from the camera.
   --------------------------------------------------------------------------- */
static void scene_pyramids(DemoContext *ctx)
{
    int mat_oak = demo_find_mat(ctx, "oak_wood");
    int mat_pine = demo_find_mat(ctx, "pine_wood");
    int mat_steel = demo_find_mat(ctx, "steel");
    int mat_rubber = demo_find_mat(ctx, "rubber");
    int mat_concrete = demo_find_mat(ctx, "concrete");

    demo_scene_begin(ctx, 9.8, 0.15);
    PCoreWorld *w = ctx->world;
    pcore_sdk_add_plane(w, v3(0.0, 0.0, 0.0), v3(0.0, 1.0, 0.0), mat_concrete);

    const double hx = 0.40, hy = 0.24, hz = 0.40;
    const double px[3] = {1.5, 5.5, 9.5};
    for (int p = 0; p < 3; ++p)
    {
        for (int row = 0; row < 14; ++row)
        {
            int cols = 14 - row;
            double y = hy + row * (hy * 2.0 + 0.005);
            double z0 = -(cols - 1) * (hz + 0.02);
            for (int c = 0; c < cols; ++c)
            {
                double z = z0 + c * (hz * 2.0 + 0.04);
                demo_spawn_box(ctx, v3(px[p], y, z), v3(hx, hy, hz), (row % 2 == 0) ? mat_oak : mat_pine, false);
            }
        }
    }
    for (int sx = -1; sx <= 1; sx += 2)
    {
        for (int sz = -1; sz <= 1; sz += 2)
        {
            for (int ix = 0; ix < 6; ++ix)
            {
                for (int iz = 0; iz < 5; ++iz)
                {
                    demo_spawn_capsule(ctx, v3(sx * 4.5 + ix * 0.85, 0.85, sz * (7.5 + iz * 0.85)), 0.22, 0.42,
                                       mat_rubber, false);
                }
            }
        }
    }
    for (int i = 0; i < 120; ++i)
    {
        demo_spawn_sphere(ctx, v3(-4.0 + (i % 12) * 1.4, 9.0 + (i % 6) * 1.3, -7.0 + (i / 12) * 1.5), 0.26, mat_rubber,
                          false);
    }
    int main_cannon = -1;
    for (int k = -2; k <= 2; ++k)
    {
        int cb = demo_spawn_sphere(ctx, v3(-14.0, 2.2 + fabs((double)k) * 0.6, (double)k * 2.2), 0.85, mat_steel, false);
        double m = pcore_sdk_get_mass(w, cb);
        pcore_sdk_set_momentum(w, cb, v3(28.0 * m, 2.0 * m, 0.0));
        if (k == 0)
            main_cannon = cb;
    }
    ctx->tracked_id = main_cannon;
    ctx->host->tracked_body_id = main_cannon;
}

static void radial_blast(DemoContext *ctx)
{
    PCoreWorld *w = ctx->world;
    PCoreVec3 centre = v3(0.0, 1.0, 0.0);
    CameraView cam;
    if (demo_camera(ctx, &cam))
        centre = v3(cam.eye.x, cam.eye.y, cam.eye.z);

    const double radius_max = 28.0;
    const double base_impulse = 22000.0;
    int count = pcore_sdk_get_body_count(w);
    for (int i = 0; i < count; ++i)
    {
        double m = pcore_sdk_get_mass(w, i);
        if (m <= 0.0)
            continue;
        PCoreVec3 pos;
        PCoreQuat rot;
        if (!pcore_sdk_get_transform(w, i, &pos, &rot))
            continue;
        PCoreVec3 rel = vsub(pos, centre);
        double dist = vlen(rel);
        if (dist >= radius_max)
            continue;
        double falloff = 1.0 - dist / radius_max;
        falloff *= falloff;
        PCoreVec3 radial = (dist > 1e-4) ? v3(rel.x / dist, rel.y / dist, rel.z / dist) : v3(0.0, 1.0, 0.0);
        double mag = base_impulse * falloff;
        pcore_sdk_apply_impulse(w, i, v3(radial.x * mag, (radial.y + 0.35) * mag, radial.z * mag),
                                v3(radial.z * 0.12, 0.05, -radial.x * 0.12));
    }
    demo_log(ctx, "BLAST", "radial impulse from (%.1f, %.1f, %.1f)", centre.x, centre.y, centre.z);
}

static void scene_pyramids_control(DemoContext *ctx, double dt)
{
    (void)dt;
    if (demo_key_pressed_once(ctx, VK_SPACE))
        radial_blast(ctx);
}

/* ---------------------------------------------------------------------------
   [4] Zero gravity: the Dzhanibekov tennis-racket effect (intermediate axis flips).
   --------------------------------------------------------------------------- */
static void scene_dzhanibekov(DemoContext *ctx)
{
    int mat_pine = demo_find_mat(ctx, "pine_wood");
    demo_scene_begin(ctx, 0.0, 0.0);
    PCoreWorld *w = ctx->world;
    int plate = demo_spawn_box(ctx, v3(0.0, 3.0, 0.0), v3(0.9, 0.6, 0.15), mat_pine, false);
    ctx->tracked_id = plate;
    ctx->host->tracked_body_id = plate;
    double m = pcore_sdk_get_mass(w, plate);
    /* spin about the intermediate axis (x) plus a tiny perturbation about the others */
    pcore_sdk_apply_impulse(w, plate, v3(0.0, 0.0, 2.25 * m), v3(0.85, 0.0, 0.0));
    pcore_sdk_apply_impulse(w, plate, v3(0.0, 0.0, -2.25 * m), v3(-0.85, 0.0, 0.0));
    pcore_sdk_apply_impulse(w, plate, v3(0.0, 0.025 * m, 0.0), v3(0.0, 0.0, 0.15));
    pcore_sdk_apply_impulse(w, plate, v3(0.0, -0.025 * m, 0.0), v3(0.0, 0.0, -0.15));
}

/* ---------------------------------------------------------------------------
   [5] Continuous-thrust rocket with variable mass (fuel burns, the mass drops,
   the acceleration therefore climbs).
   --------------------------------------------------------------------------- */
static void scene_rocket(DemoContext *ctx)
{
    int mat_steel = demo_find_mat(ctx, "steel");
    int mat_concrete = demo_find_mat(ctx, "concrete");
    demo_scene_begin(ctx, 9.8, 0.2);
    pcore_sdk_add_plane(ctx->world, v3(0.0, 0.0, 0.0), v3(0.0, 1.0, 0.0), mat_concrete);
    ctx->rocket_fuel = 8.0;
    ctx->rocket_id = demo_spawn_box(ctx, v3(0.0, 1.2, 0.0), v3(0.25, 1.2, 0.25), mat_steel, false);
    /* Explicit dry mass. The density helper would give this hull 0.6 m^3 of steel = 4710 kg, and a
       400 N motor then has a thrust/weight of 0.0087 -- it just sits there. 10 kg is the number the
       old demo used and it makes T/W = 4.1. */
    pcore_sdk_set_mass(ctx->world, ctx->rocket_id, 10.0);
    ctx->tracked_id = ctx->rocket_id;
    ctx->host->tracked_body_id = ctx->rocket_id;
}

/* Continuous thrust, applied once per physics substep (the kernel clears forces at the end of
   every substep, so a per-frame push would only feed 1 of the 4 substeps). */
static void scene_rocket_substep(DemoContext *ctx, double h)
{
    if (ctx->rocket_id < 0 || ctx->rocket_fuel <= 0.0)
        return;
    PCoreWorld *w = ctx->world;
    const double mdot = 2.5;       /* kg/s */
    const double v_exhaust = 160.0; /* m/s -> thrust = mdot * v_exhaust = 400 N */
    double dm = mdot * h;
    if (dm > ctx->rocket_fuel)
        dm = ctx->rocket_fuel;
    ctx->rocket_fuel -= dm;
    double cur = pcore_sdk_get_mass(w, ctx->rocket_id);
    if (cur - dm > 0.5) /* keep the body dynamic */
        pcore_sdk_set_mass(w, ctx->rocket_id, cur - dm);
    pcore_sdk_apply_force(w, ctx->rocket_id, v3(0.0, mdot * v_exhaust, 0.0), v3(0.0, 0.0, 0.0));
}

static void scene_rocket_hud(DemoContext *ctx, double elapsed_s)
{
    (void)elapsed_s;
    if (ctx->rocket_id < 0)
        return;
    PCoreVec3 pos;
    PCoreQuat rot;
    PCoreVec3 vel = {0, 0, 0};
    if (!pcore_sdk_get_transform(ctx->world, ctx->rocket_id, &pos, &rot))
        return;
    pcore_sdk_get_velocity(ctx->world, ctx->rocket_id, &vel, NULL);
    double m = pcore_sdk_get_mass(ctx->world, ctx->rocket_id);
    double thrust = 2.5 * 160.0;
    double tw = (m > 1e-9) ? thrust / (m * 9.8) : 0.0;
    demo_log(ctx, "ROCKET", "alt %.2f m | v %.2f m/s | mass %.2f kg | fuel %.2f | T/W %.2f (analytic %.2f) | on ground %s",
             pos.y, vel.y, m, ctx->rocket_fuel, tw, thrust / (m * 9.8), (pos.y < 1.25 && fabs(vel.y) < 1e-3) ? "yes" : "no");
}

/* ---------------------------------------------------------------------------
   Table
   --------------------------------------------------------------------------- */
static const DemoScene g_core_scenes[5] = {
    {.name = "CCD armour penetration",
     .hint = "1: thin plate, left bullet has no CCD, right one is clamped",
     .build = scene_ccd},
    {.name = "Motor rover + lift + gate",
     .hint = "I/K drive the wheels, U/O lift the fork",
     .build = scene_rover,
     .control = scene_rover_control},
    {.name = "Three pyramids + 500 bodies",
     .hint = "Space fires a radial blast from the camera",
     .build = scene_pyramids,
     .control = scene_pyramids_control},
    {.name = "Dzhanibekov flip (zero-g)", .hint = "intermediate axis instability, watch it flip", .build = scene_dzhanibekov},
    {.name = "Variable-mass rocket",
     .hint = "400 N motor, 10 kg dry: T/W 4.1, fuel burns and the mass drops",
     .build = scene_rocket,
     .substep = scene_rocket_substep,
     .hud = scene_rocket_hud}};

const DemoScene *demo_scenes_core_table(void)
{
    return g_core_scenes;
}
