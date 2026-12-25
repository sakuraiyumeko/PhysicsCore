#define WIN32_LEAN_AND_MEAN
#include <windows.h>
#include <stdio.h>
#include <string.h>
#include <math.h>
#include "base_api.h"

static BaseHost *g_host = NULL;
static void *g_world = NULL;
static int g_scene_mode = 1;

static bool k_was_down[10] = {false};

static int g_rocket_id = -1;
static double g_rocket_fuel = 0.0;

static void load_or_fallback_materials(PCoreService *pc)
{
    char exe_dir[MAX_PATH];
    GetModuleFileNameA(NULL, exe_dir, MAX_PATH);
    char *last_slash = strrchr(exe_dir, '\\');
    if (last_slash)
        *last_slash = '\0';

    char mat_path[MAX_PATH];
    char pair_path[MAX_PATH];

    snprintf(mat_path, sizeof(mat_path), "%s\\assets\\materials.mat", exe_dir);
    snprintf(pair_path, sizeof(pair_path), "%s\\assets\\interactions.matpair", exe_dir);
    if (pc->load_materials(mat_path, pair_path))
    {
        if (g_host && g_host->log_info)
            g_host->log_info("DEMO", "Loaded config from bin/assets/");
        return;
    }

    snprintf(mat_path, sizeof(mat_path), "%s\\materials.mat", exe_dir);
    snprintf(pair_path, sizeof(pair_path), "%s\\interactions.matpair", exe_dir);
    if (pc->load_materials(mat_path, pair_path))
    {
        if (g_host && g_host->log_info)
            g_host->log_info("DEMO", "Loaded config from bin/");
        return;
    }

    if (g_host && g_host->log_info)
    {
        g_host->log_info("DEMO", "WARNING: materials.mat not found, using fallback tables.");
    }
    pc->init_tables();
    pc->register_material(0, 0.35, 0.45, 0.02, 0.002, 0.02);
}

static void build_scene(void)
{
    if (!g_host || !g_host->pcore || !g_world)
        return;
    PCoreService *pc = g_host->pcore;

    g_rocket_id = -1;
    g_rocket_fuel = 0.0;

    load_or_fallback_materials(pc);

    int mat_oak = pc->find_material_id("oak_wood");
    int mat_pine = pc->find_material_id("pine_wood");
    int mat_steel = pc->find_material_id("steel");
    int mat_rubber = pc->find_material_id("rubber");
    int mat_ice = pc->find_material_id("ice");
    int mat_concrete = pc->find_material_id("concrete");
    int mat_foam = pc->find_material_id("feather_foam");

    if (g_scene_mode == 1)
    {
        pc->world_init(g_world, 9.8, 1.0);
        pc->world_add_plane(g_world, (BaseVec3){0.0, 0.0, 0.0}, (BaseVec3){0.0, 1.0, 0.0}, mat_concrete);

        int tracked = pc->world_add_box_auto(g_world, (BaseVec3){-4.0, 4.5, 0.0}, (BaseVec3){0.9, 0.15, 0.6}, mat_oak, false);
        g_host->tracked_body_id = tracked;
        double plank_m = pc->world_get_mass(g_world, tracked);
        pc->world_apply_impulse(g_world, tracked, (BaseVec3){5.0 * plank_m, 1.5 * plank_m, 0.5 * plank_m}, (BaseVec3){0.25, 0.0, 0.15});

        int s1 = pc->world_add_sphere_auto(g_world, (BaseVec3){-3.5, 3.5, -2.7}, 0.40, mat_steel, false);
        int s2 = pc->world_add_sphere_auto(g_world, (BaseVec3){3.5, 3.5, -2.25}, 0.40, mat_steel, false);
        double m1 = pc->world_get_mass(g_world, s1);
        double m2 = pc->world_get_mass(g_world, s2);
        pc->world_set_momentum(g_world, s1, (BaseVec3){6.0 * m1, 0.8 * m1, 0.0});
        pc->world_set_momentum(g_world, s2, (BaseVec3){-5.0 * m2, 0.8 * m2, 0.0});

        if (g_host->log_info)
            g_host->log_info("DEMO", "[1] Data-Driven Oak Plank + Steel Spheres (Auto-Mass)");
    }
    else if (g_scene_mode == 2)
    {
        pc->world_init(g_world, 0.0, 0.0);
        int plate = pc->world_add_box_auto(g_world, (BaseVec3){0.0, 3.0, 0.0}, (BaseVec3){0.9, 0.6, 0.15}, mat_pine, false);
        g_host->tracked_body_id = plate;
        double m = pc->world_get_mass(g_world, plate);

        pc->world_apply_impulse(g_world, plate, (BaseVec3){0.0, 0.0, 2.25 * m}, (BaseVec3){0.85, 0.0, 0.0});
        pc->world_apply_impulse(g_world, plate, (BaseVec3){0.0, 0.0, -2.25 * m}, (BaseVec3){-0.85, 0.0, 0.0});
        pc->world_apply_impulse(g_world, plate, (BaseVec3){0.0, 0.025 * m, 0.0}, (BaseVec3){0.0, 0.0, 0.15});
        pc->world_apply_impulse(g_world, plate, (BaseVec3){0.0, -0.025 * m, 0.0}, (BaseVec3){0.0, 0.0, -0.15});

        if (g_host->log_info)
            g_host->log_info("DEMO", "[2] Zero-G Dzhanibekov Flip (Pine Wood Auto-Mass)");
    }
    else if (g_scene_mode == 3)
    {
        pc->world_init(g_world, 9.8, 0.2);
        pc->world_add_plane(g_world, (BaseVec3){0.0, 0.0, 0.0}, (BaseVec3){0.0, 1.0, 0.0}, mat_concrete);

        g_rocket_fuel = 8.0;
        g_rocket_id = pc->world_add_box(g_world, (BaseVec3){0.0, 1.2, 0.0}, (BaseVec3){0.25, 1.2, 0.25}, 10.0, mat_steel);
        g_host->tracked_body_id = g_rocket_id;

        if (g_host->log_info)
            g_host->log_info("DEMO", "[3] Variable-Mass Rocket Ascent");
    }
    else if (g_scene_mode == 4)
    {
        pc->world_init(g_world, 9.8, 1.2);
        pc->world_add_plane(g_world, (BaseVec3){0.0, 0.0, 0.0}, (BaseVec3){0.0, 1.0, 0.0}, mat_concrete);

        int feather_ball = pc->world_add_sphere_auto(g_world, (BaseVec3){-2.0, 12.0, 0.0}, 0.55, mat_foam, false);
        int steel_ball = pc->world_add_sphere_auto(g_world, (BaseVec3){2.0, 12.0, 0.0}, 0.55, mat_steel, false);
        double mf = pc->world_get_mass(g_world, feather_ball);
        double ms = pc->world_get_mass(g_world, steel_ball);
        pc->world_set_momentum(g_world, feather_ball, (BaseVec3){35.0 * mf, 0.0, 0.0});
        pc->world_set_momentum(g_world, steel_ball, (BaseVec3){5.0 * ms, 0.0, 0.0});
        g_host->tracked_body_id = feather_ball;

        if (g_host->log_info)
            g_host->log_info("DEMO", "[4] Extreme Air Drag: Feather Foam vs Solid Steel Sphere");
    }
    else if (g_scene_mode == 5)
    {
        pc->world_init(g_world, 9.8, 0.05);
        int prev_id = -1;
        for (int i = 0; i < 6; ++i)
        {
            double x = -3.75 + i * 1.5;
            int link = pc->world_add_box_auto(g_world, (BaseVec3){x, 5.0, 0.0}, (BaseVec3){0.7, 0.12, 0.4}, mat_oak, false);
            if (i == 0)
            {
                pc->world_add_ball_joint(g_world, link, -1, (BaseVec3){-0.75, 0.0, 0.0}, (BaseVec3){-4.5, 5.0, 0.0});
            }
            else
            {
                pc->world_add_ball_joint(g_world, prev_id, link, (BaseVec3){0.75, 0.0, 0.0}, (BaseVec3){-0.75, 0.0, 0.0});
            }
            if (i == 5)
            {
                pc->world_add_ball_joint(g_world, link, -1, (BaseVec3){0.75, 0.0, 0.0}, (BaseVec3){4.5, 5.0, 0.0});
            }
            prev_id = link;
        }
        g_host->tracked_body_id = 2;

        if (g_host->log_info)
            g_host->log_info("DEMO", "[5] 3D Ball-Socket Oak Plank Bridge (Auto-Mass)");
    }
    else if (g_scene_mode == 6)
    {
        pc->world_init(g_world, 9.8, 0.1);
        double angle = 0.42;
        BaseVec3 slope_n = {sin(angle), cos(angle), 0.0};
        pc->world_add_plane(g_world, (BaseVec3){0.0, 0.0, 0.0}, slope_n, mat_concrete);

        double start_x = -3.0;
        double start_y = (-slope_n.x * start_x) / slope_n.y + 0.36;
        int ice_box = pc->world_add_box_auto(g_world, (BaseVec3){start_x, start_y, -1.5}, (BaseVec3){0.6, 0.2, 0.6}, mat_ice, false);
        int rubber_box = pc->world_add_box_auto(g_world, (BaseVec3){start_x, start_y, 1.5}, (BaseVec3){0.6, 0.2, 0.6}, mat_rubber, false);
        g_host->tracked_body_id = ice_box;
        (void)rubber_box;

        if (g_host->log_info)
            g_host->log_info("DEMO", "[6] Data-Driven Slope Test: Ice (Slides) vs Rubber (Grips)");
    }
    else if (g_scene_mode == 7)
    {
        pc->world_init(g_world, 9.8, 0.0);
        int b1 = pc->world_add_box_auto(g_world, (BaseVec3){1.0, 6.0, 0.0}, (BaseVec3){1.0, 0.12, 0.12}, mat_steel, false);
        int b2 = pc->world_add_box_auto(g_world, (BaseVec3){2.0, 6.9, 0.0}, (BaseVec3){0.10, 0.9, 0.10}, mat_oak, false);
        double m2 = pc->world_get_mass(g_world, b2);
        BaseVec3 z_axis = {0.0, 0.0, 1.0};
        pc->world_add_hinge_joint(g_world, b1, -1, (BaseVec3){-1.0, 0.0, 0.0}, (BaseVec3){0.0, 6.0, 0.0}, z_axis, z_axis);
        pc->world_add_hinge_joint(g_world, b1, b2, (BaseVec3){1.0, 0.0, 0.0}, (BaseVec3){0.0, -0.9, 0.0}, z_axis, z_axis);
        pc->world_apply_impulse(g_world, b2, (BaseVec3){2.5 * m2, 0.0, 1.5 * m2}, (BaseVec3){0.0, 0.8, 0.0});
        g_host->tracked_body_id = b2;

        if (g_host->log_info)
            g_host->log_info("DEMO", "[7] Single-Axis Hinge Chaotic Double Pendulum (Steel + Oak)");
    }
    else if (g_scene_mode == 8)
    {
        pc->world_init(g_world, 9.8, 0.2);
        pc->world_add_plane(g_world, (BaseVec3){0.0, 0.0, 0.0}, (BaseVec3){0.0, 1.0, 0.0}, mat_concrete);

        for (int i = 0; i < 10; ++i)
        {
            double y = 0.41 + i * 0.81;
            int box = pc->world_add_box_auto(g_world, (BaseVec3){0.0, y, 0.0}, (BaseVec3){0.6, 0.4, 0.6}, mat_oak, false);
            if (i == 9)
                g_host->tracked_body_id = box;
        }
        if (g_host->log_info)
            g_host->log_info("DEMO", "[8] Warm-Started 10-Story Oak Tower Stack (Press [Space] to Blast!)");
    }
    else if (g_scene_mode == 9)
    {
        pc->world_init(g_world, 9.8, 0.2);
        pc->world_add_plane(g_world, (BaseVec3){0.0, 0.0, 0.0}, (BaseVec3){0.0, 1.0, 0.0}, mat_concrete);

        // Left: High-Drop McPherson Slider Suspension Vehicle (drops from y=6.5m to test shock absorption!)
        int chassis = pc->world_add_box_auto(g_world, (BaseVec3){-2.5, 4.2, 0.0}, (BaseVec3){1.3, 0.2, 0.8}, mat_oak, false);
        g_host->tracked_body_id = chassis;
        double wx[4] = {-1.1,  1.1, -1.1,  1.1};
        double wz[4] = {-0.85, -0.85, 0.85, 0.85};
        BaseVec3 y_axis = {0.0, 1.0, 0.0};
        for (int i = 0; i < 4; ++i) {
            int wheel = pc->world_add_sphere_auto(g_world, (BaseVec3){-2.5 + wx[i], 2.2, wz[i]}, 0.42, mat_rubber, false);
            int j_strut = pc->world_add_slider_joint(g_world, wheel, chassis, (BaseVec3){0, 0, 0}, (BaseVec3){wx[i], 0.0, wz[i]}, y_axis, y_axis, 2.0);
            pc->world_set_joint_softness(g_world, j_strut, 2.5, 80.0, false);
        }

        int bungee_ball = pc->world_add_sphere_auto(g_world, (BaseVec3){3.5, 8.5, 0.0}, 0.45, mat_steel, false);
        int j_bungee = pc->world_add_distance_joint(g_world, bungee_ball, -1, (BaseVec3){0, 0, 0}, (BaseVec3){3.5, 9.0, 0.0}, 2.5);
        pc->world_set_joint_softness(g_world, j_bungee, 1.4, 300.0, true);

        if (g_host->log_info)
            g_host->log_info("DEMO", "[9] High-Drop McPherson Slider Suspension + Tension-Only Bungee!");
    }
}
static bool on_load(BaseHost *host)
{
    g_host = host;
    if (!host->pcore)
        return false;
    g_world = host->pcore->create_world();
    host->world_ctx = g_world;
    host->on_reset_scene = build_scene;
    build_scene();
    if (host->log_info)
        host->log_info("DEMO", "Press [1]~[9] to switch physics experiments, [R] to hot-reload!");
    return true;
}
static void on_update(BaseHost *host, double dt)
{
    if (!host || !host->pcore || !g_world)
        return;
    if (g_scene_mode == 3 && g_rocket_id >= 0 && g_rocket_fuel > 0.0)
    {
        double burn_rate = 2.5;
        double exhaust_vel = 48.0;
        double dm = burn_rate * dt;
        if (dm > g_rocket_fuel)
            dm = g_rocket_fuel;
        g_rocket_fuel -= dm;
        double cur_m = host->pcore->world_get_mass(g_world, g_rocket_id);
        if (cur_m - dm > 0.5)
        {
            host->pcore->world_set_mass(g_world, g_rocket_id, cur_m - dm);
        }
        host->pcore->world_apply_impulse(g_world, g_rocket_id, (BaseVec3){0.0, dm * exhaust_vel, 0.0}, (BaseVec3){0.0, 0.0, 0.0});
    }
    if (!host->renderer)
        return;
    for (int num = 1; num <= 9; ++num)
    {
        bool down = host->renderer->is_key_pressed('0' + num);
        if (down && !k_was_down[num])
        {
            g_scene_mode = num;
            build_scene();
        }
        k_was_down[num] = down;
    }
}
static void on_unload(BaseHost *host)
{
    if (host && host->pcore && g_world)
    {
        host->pcore->destroy_world(g_world);
        g_world = NULL;
        host->world_ctx = NULL;
    }
    g_host = NULL;
}
static PluginDescriptor g_desc = {"demo", "pcore", on_load, on_update, on_unload};
PLUGIN_EXPORT PluginDescriptor *get_plugin_descriptor(void) { return &g_desc; }