#define WIN32_LEAN_AND_MEAN
#include <windows.h>
#include <stdio.h>
#include <string.h>
#include <ctype.h>
#include <math.h>
#include "base_api.h"

#define DEMO_MAX_MATS 32
#define DEMO_NAME_LEN 32
#define PI_VAL 3.14159265358979323846

typedef struct
{
    char name[DEMO_NAME_LEN];
    char surface_key[DEMO_NAME_LEN];
    double density;
} DemoMatMeta;

static BaseHost *g_host = NULL;
static void *g_world = NULL;
static int g_scene_mode = 8;

static bool k_was_down[10] = {false};
static bool g_space_was_down = false;
static bool g_r_was_down = false;
static bool g_t_was_down = false;
static bool g_p_was_down = false;

static DemoMatMeta g_mat_meta[DEMO_MAX_MATS];
static int g_mat_meta_count = 0;

static int g_rocket_id = -1;
static double g_rocket_fuel = 0.0;

static int g_wheel_motors[4] = {-1, -1, -1, -1};
static int g_lift_slider = -1;

static LARGE_INTEGER g_perf_freq;
static double g_perf_accum_ms = 0.0;
static int g_perf_frames = 0;

static char *trim_line(char *s)
{
    while (*s && isspace((unsigned char)*s))
        s++;
    char *hash = strchr(s, '#');
    if (hash)
        *hash = '\0';
    size_t len = strlen(s);
    while (len > 0 && isspace((unsigned char)s[len - 1]))
        s[--len] = '\0';
    return s;
}

static int find_mat_id(const char *name)
{
    for (int i = 0; i < g_mat_meta_count; ++i)
    {
        if (strcmp(g_mat_meta[i].name, name) == 0)
            return i;
    }
    return 0;
}

static bool demo_load_materials(PCoreService *pc, const char *mat_path, const char *pair_path)
{
    FILE *fm = fopen(mat_path, "r");
    if (!fm)
        return false;

    pc->init_tables();
    g_mat_meta_count = 0;

    char line[512];
    while (fgets(line, sizeof(line), fm))
    {
        char *p = trim_line(line);
        if (*p == '\0' || g_mat_meta_count >= DEMO_MAX_MATS)
            continue;

        char name[DEMO_NAME_LEN], surf[DEMO_NAME_LEN];
        double dens, e, mu, cd1, cd2, rdrag;
        if (sscanf(p, "%31s %lf %31s %lf %lf %lf %lf %lf",
                   name, &dens, surf, &e, &mu, &cd1, &cd2, &rdrag) == 8)
        {
            int id = g_mat_meta_count++;
            strncpy(g_mat_meta[id].name, name, DEMO_NAME_LEN - 1);
            g_mat_meta[id].name[DEMO_NAME_LEN - 1] = '\0';
            strncpy(g_mat_meta[id].surface_key, surf, DEMO_NAME_LEN - 1);
            g_mat_meta[id].surface_key[DEMO_NAME_LEN - 1] = '\0';
            g_mat_meta[id].density = dens;
            pc->register_material(id, e, mu, cd1, cd2, rdrag);
        }
    }
    fclose(fm);
    if (g_mat_meta_count == 0)
        return false;

    FILE *fp = fopen(pair_path, "r");
    if (!fp)
        return true;

    while (fgets(line, sizeof(line), fp))
    {
        char *p = trim_line(line);
        if (*p == '\0')
            continue;

        char sa[DEMO_NAME_LEN], sb[DEMO_NAME_LEN];
        double e, mu;
        if (sscanf(p, "%31s %31s %lf %lf", sa, sb, &e, &mu) == 4)
        {
            for (int i = 0; i < g_mat_meta_count; ++i)
            {
                if (strcmp(g_mat_meta[i].surface_key, sa) != 0)
                    continue;
                for (int j = 0; j < g_mat_meta_count; ++j)
                {
                    if (strcmp(g_mat_meta[j].surface_key, sb) == 0)
                    {
                        pc->set_pair(i, j, e, mu);
                    }
                }
            }
        }
    }
    fclose(fp);
    return true;
}

static void load_config(PCoreService *pc)
{
    char exe_dir[MAX_PATH];
    GetModuleFileNameA(NULL, exe_dir, MAX_PATH);
    char *last_slash = strrchr(exe_dir, '\\');
    if (last_slash)
        *last_slash = '\0';

    char mat_path[MAX_PATH], pair_path[MAX_PATH];
    snprintf(mat_path, sizeof(mat_path), "%s\\assets\\materials.mat", exe_dir);
    snprintf(pair_path, sizeof(pair_path), "%s\\assets\\interactions.matpair", exe_dir);
    if (demo_load_materials(pc, mat_path, pair_path))
        return;

    snprintf(mat_path, sizeof(mat_path), "%s\\materials.mat", exe_dir);
    snprintf(pair_path, sizeof(pair_path), "%s\\interactions.matpair", exe_dir);
    if (demo_load_materials(pc, mat_path, pair_path))
        return;

    pc->init_tables();
    g_mat_meta_count = 1;
    strcpy(g_mat_meta[0].name, "default");
    strcpy(g_mat_meta[0].surface_key, "default");
    g_mat_meta[0].density = 1.0;
    pc->register_material(0, 0.35, 0.65, 0.02, 0.002, 0.02);
}

static int spawn_sphere_by_mat(PCoreService *pc, BaseVec3 pos, double radius, int mat_id, bool is_static)
{
    double mass = 0.0;
    if (!is_static && mat_id >= 0 && mat_id < g_mat_meta_count)
    {
        double vol = (4.0 / 3.0) * PI_VAL * radius * radius * radius;
        mass = vol * (g_mat_meta[mat_id].density * 1000.0);
    }
    return pc->world_add_sphere(g_world, pos, radius, mass, mat_id);
}

static int spawn_box_by_mat(PCoreService *pc, BaseVec3 pos, BaseVec3 h, int mat_id, bool is_static)
{
    double mass = 0.0;
    if (!is_static && mat_id >= 0 && mat_id < g_mat_meta_count)
    {
        double vol = 8.0 * h.x * h.y * h.z;
        mass = vol * (g_mat_meta[mat_id].density * 1000.0);
    }
    return pc->world_add_box(g_world, pos, h, mass, mat_id);
}

static int spawn_capsule_by_mat(PCoreService *pc, BaseVec3 pos, double radius, double half_height, int mat_id, bool is_static)
{
    double mass = 0.0;
    if (!is_static && mat_id >= 0 && mat_id < g_mat_meta_count)
    {
        double cyl_v = PI_VAL * radius * radius * (2.0 * half_height);
        double sph_v = (4.0 / 3.0) * PI_VAL * radius * radius * radius;
        mass = (cyl_v + sph_v) * (g_mat_meta[mat_id].density * 1000.0);
    }
    return pc->world_add_capsule(g_world, pos, radius, half_height, mass, mat_id);
}

static void trigger_radial_blast(PCoreService *pc)
{
    BaseVec3 blast_pos = {0.0, 1.0, 0.0};
    if (g_host && g_host->player && g_host->player->update_player)
    {
        CameraView cam = {0};
        g_host->player->update_player(0.0, &cam);
        if (cam.valid)
        {
            blast_pos = cam.eye;
        }
    }

    double max_radius = 28.0;
    double base_impulse = 22000.0;
    int count = pc->world_get_body_count(g_world);

    for (int i = 0; i < count; ++i)
    {
        double m = pc->world_get_mass(g_world, i);
        if (m <= 0.0)
            continue;

        BaseVec3 pos;
        BaseQuat rot;
        if (!pc->get_body_transform(i, &pos, &rot))
            continue;

        double dx = pos.x - blast_pos.x;
        double dy = pos.y - blast_pos.y;
        double dz = pos.z - blast_pos.z;
        double dist = sqrt(dx * dx + dy * dy + dz * dz);
        if (dist >= max_radius)
            continue;

        double falloff = 1.0 - (dist / max_radius);
        falloff = falloff * falloff;

        BaseVec3 radial = (dist > 1e-4)
                              ? (BaseVec3){dx / dist, dy / dist, dz / dist}
                              : (BaseVec3){0.0, 1.0, 0.0};

        double mag = base_impulse * falloff;
        BaseVec3 imp = {radial.x * mag, (radial.y + 0.35) * mag, radial.z * mag};
        BaseVec3 r_offset = {radial.z * 0.12, 0.05, -radial.x * 0.12};
        pc->world_apply_impulse(g_world, i, imp, r_offset);
    }
}

static void build_scene(void)
{
    if (!g_host || !g_host->pcore || !g_world)
        return;
    PCoreService *pc = g_host->pcore;

    g_rocket_id = -1;
    g_rocket_fuel = 0.0;
    g_lift_slider = -1;
    for (int i = 0; i < 4; ++i)
        g_wheel_motors[i] = -1;

    g_perf_accum_ms = 0.0;
    g_perf_frames = 0;

    load_config(pc);

    int mat_oak = find_mat_id("oak_wood");
    int mat_pine = find_mat_id("pine_wood");
    int mat_steel = find_mat_id("steel");
    int mat_rubber = find_mat_id("rubber");
    int mat_ice = find_mat_id("ice");
    int mat_concrete = find_mat_id("concrete");
    int mat_foam = find_mat_id("feather_foam");

    if (g_scene_mode == 0)
    {
        pc->world_init(g_world, 9.8, 0.15);
        pc->world_add_plane(g_world, (BaseVec3){0.0, 0.0, 0.0}, (BaseVec3){0.0, 1.0, 0.0}, mat_concrete);

        BaseVec3 car_pos = {-6.0, 1.15, 0.0};
        int chassis = pc->world_add_box(g_world, car_pos, (BaseVec3){1.4, 0.20, 0.65}, 35.0, mat_steel);
        g_host->tracked_body_id = chassis;

        double wx[4] = {-1.05, 1.05, -1.05, 1.05};
        double wz[4] = {-1.15, -1.15, 1.15, 1.15};
        BaseVec3 z_axis = {0.0, 0.0, 1.0};
        for (int i = 0; i < 4; ++i)
        {
            BaseVec3 w_pos = {car_pos.x + wx[i], car_pos.y - 0.35, car_pos.z + wz[i]};
            int wheel = pc->world_add_sphere(g_world, w_pos, 0.45, 6.0, mat_rubber);
            int hj = pc->world_add_hinge_joint(g_world, chassis, wheel,
                                               (BaseVec3){wx[i], -0.35, wz[i]},
                                               (BaseVec3){0.0, 0.0, 0.0},
                                               z_axis, z_axis);
            pc->world_set_joint_motor(g_world, hj, true, -8.0, 3500.0);
            g_wheel_motors[i] = hj;
        }

        BaseVec3 mast_pos = {car_pos.x + 0.6, car_pos.y + 0.56, car_pos.z};
        int lifter = pc->world_add_box(g_world, mast_pos, (BaseVec3){0.25, 0.35, 0.55}, 5.0, mat_oak);
        BaseVec3 y_axis = {0.0, 1.0, 0.0};
        g_lift_slider = pc->world_add_slider_joint(g_world, lifter, chassis,
                                                   (BaseVec3){0.0, 0.0, 0.0},
                                                   (BaseVec3){0.6, 0.56, 0.0},
                                                   y_axis, y_axis, 0.0);
        pc->world_set_joint_limit(g_world, g_lift_slider, true, -1.6, 0.0);
        pc->world_set_joint_motor(g_world, g_lift_slider, true, 0.0, 2500.0);

        for (int row = 0; row < 3; ++row)
        {
            for (int col = -row; col <= row; ++col)
            {
                double cx = 3.0 + row * 1.1;
                double cz = col * 0.95;

                spawn_capsule_by_mat(pc, (BaseVec3){cx, 1.15, cz}, 0.28, 0.55, mat_oak, false);
            }
        }
        spawn_capsule_by_mat(pc, (BaseVec3){0.5, 2.8, -1.8}, 0.32, 0.65, mat_rubber, false);
        spawn_capsule_by_mat(pc, (BaseVec3){0.5, 4.2, -1.6}, 0.32, 0.65, mat_pine, false);
        int gate = pc->world_add_box(g_world, (BaseVec3){7.5, 1.4, 0.0}, (BaseVec3){0.12, 1.1, 1.2}, 15.0, mat_steel);
        int gate_hinge = pc->world_add_hinge_joint(g_world, gate, -1,
                                                   (BaseVec3){0.0, 0.0, -1.2},
                                                   (BaseVec3){7.5, 1.4, -1.2},
                                                   y_axis, y_axis);
        pc->world_set_joint_limit(g_world, gate_hinge, true, -0.05, 1.45);
    }
    else if (g_scene_mode == 1)
    {
        pc->world_init(g_world, 9.8, 1.0);
        pc->world_add_plane(g_world, (BaseVec3){0.0, 0.0, 0.0}, (BaseVec3){0.0, 1.0, 0.0}, mat_concrete);
        int tracked = spawn_box_by_mat(pc, (BaseVec3){-4.0, 4.5, 0.0}, (BaseVec3){0.9, 0.15, 0.6}, mat_oak, false);
        g_host->tracked_body_id = tracked;
        double plank_m = pc->world_get_mass(g_world, tracked);
        pc->world_apply_impulse(g_world, tracked, (BaseVec3){5.0 * plank_m, 1.5 * plank_m, 0.5 * plank_m}, (BaseVec3){0.25, 0.0, 0.15});
        int s1 = spawn_sphere_by_mat(pc, (BaseVec3){-3.5, 3.5, -2.7}, 0.40, mat_steel, false);
        int s2 = spawn_sphere_by_mat(pc, (BaseVec3){3.5, 3.5, -2.25}, 0.40, mat_steel, false);
        double m1 = pc->world_get_mass(g_world, s1);
        double m2 = pc->world_get_mass(g_world, s2);
        pc->world_set_momentum(g_world, s1, (BaseVec3){6.0 * m1, 0.8 * m1, 0.0});
        pc->world_set_momentum(g_world, s2, (BaseVec3){-5.0 * m2, 0.8 * m2, 0.0});
    }
    else if (g_scene_mode == 2)
    {
        pc->world_init(g_world, 0.0, 0.0);
        int plate = spawn_box_by_mat(pc, (BaseVec3){0.0, 3.0, 0.0}, (BaseVec3){0.9, 0.6, 0.15}, mat_pine, false);
        g_host->tracked_body_id = plate;
        double m = pc->world_get_mass(g_world, plate);
        pc->world_apply_impulse(g_world, plate, (BaseVec3){0.0, 0.0, 2.25 * m}, (BaseVec3){0.85, 0.0, 0.0});
        pc->world_apply_impulse(g_world, plate, (BaseVec3){0.0, 0.0, -2.25 * m}, (BaseVec3){-0.85, 0.0, 0.0});
        pc->world_apply_impulse(g_world, plate, (BaseVec3){0.0, 0.025 * m, 0.0}, (BaseVec3){0.0, 0.0, 0.15});
        pc->world_apply_impulse(g_world, plate, (BaseVec3){0.0, -0.025 * m, 0.0}, (BaseVec3){0.0, 0.0, -0.15});
    }
    else if (g_scene_mode == 3)
    {
        pc->world_init(g_world, 9.8, 0.2);
        pc->world_add_plane(g_world, (BaseVec3){0.0, 0.0, 0.0}, (BaseVec3){0.0, 1.0, 0.0}, mat_concrete);
        g_rocket_fuel = 8.0;
        g_rocket_id = pc->world_add_box(g_world, (BaseVec3){0.0, 1.2, 0.0}, (BaseVec3){0.25, 1.2, 0.25}, 10.0, mat_steel);
        g_host->tracked_body_id = g_rocket_id;
    }
    else if (g_scene_mode == 4)
    {
        pc->world_init(g_world, 9.8, 1.2);
        pc->world_add_plane(g_world, (BaseVec3){0.0, 0.0, 0.0}, (BaseVec3){0.0, 1.0, 0.0}, mat_concrete);
        int feather_ball = spawn_sphere_by_mat(pc, (BaseVec3){-2.0, 12.0, 0.0}, 0.55, mat_foam, false);
        int steel_ball = spawn_sphere_by_mat(pc, (BaseVec3){2.0, 12.0, 0.0}, 0.55, mat_steel, false);
        double mf = pc->world_get_mass(g_world, feather_ball);
        double ms = pc->world_get_mass(g_world, steel_ball);
        pc->world_set_momentum(g_world, feather_ball, (BaseVec3){35.0 * mf, 0.0, 0.0});
        pc->world_set_momentum(g_world, steel_ball, (BaseVec3){5.0 * ms, 0.0, 0.0});
        g_host->tracked_body_id = feather_ball;
    }
    else if (g_scene_mode == 5)
    {
        pc->world_init(g_world, 9.8, 0.05);
        int prev_id = -1;
        for (int i = 0; i < 6; ++i)
        {
            double x = -3.75 + i * 1.5;
            int link = spawn_box_by_mat(pc, (BaseVec3){x, 5.0, 0.0}, (BaseVec3){0.7, 0.12, 0.4}, mat_oak, false);
            if (i == 0)
                pc->world_add_ball_joint(g_world, link, -1, (BaseVec3){-0.75, 0.0, 0.0}, (BaseVec3){-4.5, 5.0, 0.0});
            else
                pc->world_add_ball_joint(g_world, prev_id, link, (BaseVec3){0.75, 0.0, 0.0}, (BaseVec3){-0.75, 0.0, 0.0});
            if (i == 5)
                pc->world_add_ball_joint(g_world, link, -1, (BaseVec3){0.75, 0.0, 0.0}, (BaseVec3){4.5, 5.0, 0.0});
            prev_id = link;
        }
        g_host->tracked_body_id = 2;
    }
    else if (g_scene_mode == 6)
    {
        pc->world_init(g_world, 9.8, 0.1);
        double angle = 0.42;
        BaseVec3 slope_n = {sin(angle), cos(angle), 0.0};
        pc->world_add_plane(g_world, (BaseVec3){0.0, 0.0, 0.0}, slope_n, mat_concrete);
        double start_x = -3.0;
        double start_y = (-slope_n.x * start_x) / slope_n.y + 0.36;
        int ice_box = spawn_box_by_mat(pc, (BaseVec3){start_x, start_y, -1.5}, (BaseVec3){0.6, 0.2, 0.6}, mat_ice, false);
        spawn_box_by_mat(pc, (BaseVec3){start_x, start_y, 1.5}, (BaseVec3){0.6, 0.2, 0.6}, mat_rubber, false);
        g_host->tracked_body_id = ice_box;
    }
    else if (g_scene_mode == 7)
    {
        pc->world_init(g_world, 9.8, 0.0);
        int b1 = spawn_box_by_mat(pc, (BaseVec3){1.0, 6.0, 0.0}, (BaseVec3){1.0, 0.12, 0.12}, mat_steel, false);
        int b2 = spawn_box_by_mat(pc, (BaseVec3){2.0, 6.9, 0.0}, (BaseVec3){0.10, 0.9, 0.10}, mat_oak, false);
        double m2 = pc->world_get_mass(g_world, b2);
        BaseVec3 z_axis = {0.0, 0.0, 1.0};
        pc->world_add_hinge_joint(g_world, b1, -1, (BaseVec3){-1.0, 0.0, 0.0}, (BaseVec3){0.0, 6.0, 0.0}, z_axis, z_axis);
        pc->world_add_hinge_joint(g_world, b1, b2, (BaseVec3){1.0, 0.0, 0.0}, (BaseVec3){0.0, -0.9, 0.0}, z_axis, z_axis);
        pc->world_apply_impulse(g_world, b2, (BaseVec3){2.5 * m2, 0.0, 1.5 * m2}, (BaseVec3){0.0, 0.8, 0.0});
        g_host->tracked_body_id = b2;
    }
    else if (g_scene_mode == 8)
    {
        // [8] 560+ 刚体极限烤机测试场：三座巨型金字塔 + 胶囊体兵团 + 密集球雨 + 5 门齐射攻城重炮！
        pc->world_init(g_world, 9.8, 0.15);
        pc->world_add_plane(g_world, (BaseVec3){0.0, 0.0, 0.0}, (BaseVec3){0.0, 1.0, 0.0}, mat_concrete);
        // 1. 三座 14 层巨型木箱金字塔（3 × 105 = 315 个木箱）
        double hx = 0.40, hy = 0.24, hz = 0.40;
        double py_x[3] = {1.5, 5.5, 9.5};
        for (int p_idx = 0; p_idx < 3; ++p_idx)
        {
            for (int row = 0; row < 14; ++row)
            {
                int cols = 14 - row;
                double y = hy + row * (hy * 2.0 + 0.005);
                double start_z = -(cols - 1) * (hz + 0.02);
                for (int c = 0; c < cols; ++c)
                {
                    double z = start_z + c * (hz * 2.0 + 0.04);
                    spawn_box_by_mat(pc, (BaseVec3){py_x[p_idx], y, z}, (BaseVec3){hx, hy, hz}, (row % 2 == 0) ? mat_oak : mat_pine, false);
                }
            }
        }
        // 2. 四角重装胶囊体军团（4 组 × 30 个 = 120 个胶囊体）
        for (int sx = -1; sx <= 1; sx += 2)
        {
            for (int sz = -1; sz <= 1; sz += 2)
            {
                for (int ix = 0; ix < 6; ++ix)
                {
                    for (int iz = 0; iz < 5; ++iz)
                    {
                        double x = sx * 4.5 + ix * 0.85;
                        double z = sz * (7.5 + iz * 0.85);
                        spawn_capsule_by_mat(pc, (BaseVec3){x, 0.85, z}, 0.22, 0.42, mat_rubber, false);
                    }
                }
            }
        }
        // 3. 高空倾泻的 120 个高弹力球雨
        for (int i = 0; i < 120; ++i)
        {
            double rx = -4.0 + (i % 12) * 1.4;
            double rz = -7.0 + (i / 12) * 1.5;
            double ry = 9.0 + (i % 6) * 1.3;
            spawn_sphere_by_mat(pc, (BaseVec3){rx, ry, rz}, 0.26, mat_rubber, false);
        }
        // 4. 5 门齐射的巨型钢制攻城炮弹
        int main_cannon = -1;
        for (int k = -2; k <= 2; ++k)
        {
            int cb = spawn_sphere_by_mat(pc, (BaseVec3){-14.0, 2.2 + abs(k) * 0.6, k * 2.2}, 0.85, mat_steel, false);
            double cm = pc->world_get_mass(g_world, cb);
            pc->world_set_momentum(g_world, cb, (BaseVec3){28.0 * cm, 2.0 * cm, 0.0});
            if (k == 0)
                main_cannon = cb;
        }
        g_host->tracked_body_id = main_cannon;
        if (g_host->log_info)
        {
            char buf[160];
            snprintf(buf, sizeof(buf), "[8] EXTREME STRESS TEST: %d / 1024 active rigid bodies spawned!", pc->world_get_body_count(g_world));
            g_host->log_info("PERF", buf);
        }
    }
    else if (g_scene_mode == 9)
    {
        pc->world_init(g_world, 9.8, 0.2);
        pc->world_add_plane(g_world, (BaseVec3){0.0, 0.0, 0.0}, (BaseVec3){0.0, 1.0, 0.0}, mat_concrete);
        int chassis = spawn_box_by_mat(pc, (BaseVec3){-2.5, 4.2, 0.0}, (BaseVec3){1.3, 0.2, 0.8}, mat_oak, false);
        g_host->tracked_body_id = chassis;
        double wx[4] = {-1.1, 1.1, -1.1, 1.1};
        double wz[4] = {-0.85, -0.85, 0.85, 0.85};
        BaseVec3 y_axis = {0.0, 1.0, 0.0};
        for (int i = 0; i < 4; ++i)
        {
            int wheel = spawn_sphere_by_mat(pc, (BaseVec3){-2.5 + wx[i], 2.2, wz[i]}, 0.42, mat_rubber, false);
            int j_strut = pc->world_add_slider_joint(g_world, wheel, chassis, (BaseVec3){0, 0, 0}, (BaseVec3){wx[i], 0.0, wz[i]}, y_axis, y_axis, 2.0);
            pc->world_set_joint_softness(g_world, j_strut, 2.5, 80.0, false);
        }
        int bungee_ball = spawn_sphere_by_mat(pc, (BaseVec3){3.5, 8.5, 0.0}, 0.45, mat_steel, false);
        int j_bungee = pc->world_add_distance_joint(g_world, bungee_ball, -1, (BaseVec3){0, 0, 0}, (BaseVec3){3.5, 9.0, 0.0}, 2.5);
        pc->world_set_joint_softness(g_world, j_bungee, 1.4, 300.0, true);
    }
}
static bool on_load(BaseHost *host)
{
    g_host = host;
    QueryPerformanceFrequency(&g_perf_freq);
    if (!host->pcore)
        return false;
    g_world = host->pcore->create_world();
    host->world_ctx = g_world;
    host->on_reset_scene = build_scene;
    build_scene();
    if (host->log_info)
    {
        host->log_info("DEMO", "[8] 560+ Extreme SAP Test | [0] Rover | [P] Print Perf | [T] Raycast | [Space] Camera Blast");
    }
    return true;
}
static void on_update(BaseHost *host, double dt)
{
    if (!host || !host->pcore || !g_world)
        return;
    g_perf_accum_ms += dt * 1000.0;
    g_perf_frames++;
    if (g_perf_frames >= 60)
    {
        double avg_ms = g_perf_accum_ms / (double)g_perf_frames;
        int b_cnt = host->pcore->world_get_body_count(g_world);
        char pmsg[160];
        snprintf(pmsg, sizeof(pmsg), "Bodies: %d | Avg Frame Time: %.2f ms (%.1f FPS)",
                 b_cnt, avg_ms, (avg_ms > 0.01) ? (1000.0 / avg_ms) : 999.0);
        if (host->log_info)
            host->log_info("PERF", pmsg);
        g_perf_accum_ms = 0.0;
        g_perf_frames = 0;
    }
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
    if (g_scene_mode == 0)
    {
        double target_w = -6.0;
        if (host->renderer->is_key_pressed('I'))
            target_w = -18.0;
        else if (host->renderer->is_key_pressed('K'))
            target_w = 12.0;
        else if (host->renderer->is_key_pressed('B'))
            target_w = 0.0;
        for (int i = 0; i < 4; ++i)
        {
            if (g_wheel_motors[i] >= 0)
            {
                host->pcore->world_set_joint_motor(g_world, g_wheel_motors[i], true, target_w, 3500.0);
            }
        }
        if (g_lift_slider >= 0)
        {
            double lift_v = 0.0;
            if (host->renderer->is_key_pressed('U'))
                lift_v = 2.5;
            else if (host->renderer->is_key_pressed('O'))
                lift_v = -2.5;
            host->pcore->world_set_joint_motor(g_world, g_lift_slider, true, lift_v, 3500.0);
        }
    }
    bool p_down = host->renderer->is_key_pressed('P');
    if (p_down && !g_p_was_down && host->log_info)
    {
        char pmsg[160];
        snprintf(pmsg, sizeof(pmsg), "Manual Snapshot -> Active Bodies: %d / 1024", host->pcore->world_get_body_count(g_world));
        host->log_info("PERF", pmsg);
    }
    g_p_was_down = p_down;
    bool t_down = host->renderer->is_key_pressed('T');
    if (t_down && !g_t_was_down && host->pcore->world_raycast)
    {
        BaseVec3 origin = {0.0, 1.2, 0.0};
        BaseQuat rot = {1, 0, 0, 0};
        if (host->tracked_body_id >= 0)
        {
            host->pcore->get_body_transform(host->tracked_body_id, &origin, &rot);
            origin.x += 1.6;
        }
        BaseRayHit hit = {0};
        if (host->pcore->world_raycast(g_world, origin, (BaseVec3){1.0, -0.05, 0.0}, 30.0, 0xFFFFFFFFu, &hit))
        {
            char msg[256];
            snprintf(msg, sizeof(msg), "RAYCAST HIT -> body:%d plane:%d dist:%.3fm pt:(%.2f,%.2f,%.2f) n:(%.2f,%.2f,%.2f)",
                     hit.body_id, hit.plane_id, hit.distance,
                     hit.point.x, hit.point.y, hit.point.z,
                     hit.normal.x, hit.normal.y, hit.normal.z);
            if (host->log_info)
                host->log_info("RAY", msg);
        }
        else if (host->log_info)
        {
            host->log_info("RAY", "RAYCAST MISS (within 30m)");
        }
    }
    g_t_was_down = t_down;
    for (int num = 0; num <= 9; ++num)
    {
        bool down = host->renderer->is_key_pressed('0' + num);
        if (down && !k_was_down[num])
        {
            g_scene_mode = num;
            build_scene();
        }
        k_was_down[num] = down;
    }
    bool r_down = host->renderer->is_key_pressed('R');
    if (r_down && !g_r_was_down)
    {
        build_scene();
    }
    g_r_was_down = r_down;
    bool space_down = host->renderer->is_key_pressed(0x20);
    if (space_down && !g_space_was_down)
    {
        trigger_radial_blast(host->pcore);
    }
    g_space_was_down = space_down;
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