#define WIN32_LEAN_AND_MEAN
#include <windows.h>
#include <stdio.h>
#include <string.h>
#include <ctype.h>
#include <math.h>
#include "base_api.h"
#include "pcore_api.h"
#include "pcore_gravity_api.h" /* gravity wing: the seven source entry points moved out of the microkernel */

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
static PCoreWorld *g_world = NULL;

static bool g_space_was_down = false;
static bool g_t_was_down = false;
static bool g_p_was_down = false;
static bool g_v_was_down = false;
static bool g_b_was_down = false;

static DemoMatMeta g_mat_meta[DEMO_MAX_MATS];
static int g_mat_meta_count = 0;

static int g_rocket_id = -1;
static double g_rocket_fuel = 0.0;
static double g_rocket_log_timer = 0.0;
static double g_rocket_elapsed = 0.0;

static int g_wheel_motors[4] = {-1, -1, -1, -1};
static int g_lift_slider = -1;
static int g_mesh_shape_id = -1;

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

static bool demo_load_materials(PCoreWorld *w, const char *mat_path, const char *pair_path)
{
    FILE *fm = fopen(mat_path, "r");
    if (!fm)
        return false;

    pcore_sdk_init_tables(w);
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
            /* Use snprintf, not strncpy: the latter trips -Wstringop-truncation ("may not append \0"),
               and truncation is exactly what is wanted here anyway. */
            snprintf(g_mat_meta[id].name, DEMO_NAME_LEN, "%s", name);
            snprintf(g_mat_meta[id].surface_key, DEMO_NAME_LEN, "%s", surf);
            g_mat_meta[id].density = dens;
            pcore_sdk_register_material(w, id, e, mu, cd1, cd2, rdrag);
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
                        pcore_sdk_set_pair(w, i, j, e, mu);
                    }
                }
            }
        }
    }
    fclose(fp);
    return true;
}

static void load_config(PCoreWorld *w)
{
    char exe_dir[MAX_PATH];
    GetModuleFileNameA(NULL, exe_dir, MAX_PATH);
    char *last_slash = strrchr(exe_dir, '\\');
    if (last_slash)
        *last_slash = '\0';

    /* Buffers are 2*MAX_PATH+32: exe_dir alone can already be MAX_PATH long, appending a subpath is bound to exceed it.
       GCC's -Wformat-truncation only infers statically from the declared capacity, so enough capacity proves no truncation. */
    char mat_path[2 * MAX_PATH + 32], pair_path[2 * MAX_PATH + 32];
    snprintf(mat_path, sizeof(mat_path), "%s\\assets\\materials.mat", exe_dir);
    snprintf(pair_path, sizeof(pair_path), "%s\\assets\\interactions.matpair", exe_dir);
    if (demo_load_materials(w, mat_path, pair_path))
        return;

    snprintf(mat_path, sizeof(mat_path), "%s\\materials.mat", exe_dir);
    snprintf(pair_path, sizeof(pair_path), "%s\\interactions.matpair", exe_dir);
    if (demo_load_materials(w, mat_path, pair_path))
        return;

    pcore_sdk_init_tables(w);
    g_mat_meta_count = 1;
    strcpy(g_mat_meta[0].name, "default");
    strcpy(g_mat_meta[0].surface_key, "default");
    g_mat_meta[0].density = 1.0;
    pcore_sdk_register_material(w, 0, 0.35, 0.65, 0.02, 0.002, 0.02);
}

static PCoreWorld *prepare_scene(void)
{
    if (!g_host || !g_world)
        return NULL;
    g_rocket_id = -1;
    g_rocket_fuel = 0.0;
    g_rocket_log_timer = 0.0;
    g_rocket_elapsed = 0.0;

    g_lift_slider = -1;
    for (int i = 0; i < 4; ++i)
        g_wheel_motors[i] = -1;
    g_perf_accum_ms = 0.0;
    g_perf_frames = 0;
    load_config(g_world);
    return g_world;
}

static int spawn_sphere_by_mat(PCoreWorld *w, PCoreVec3 pos, double radius, int mat_id, bool is_static)
{
    double mass = 0.0;
    if (!is_static && mat_id >= 0 && mat_id < g_mat_meta_count)
    {
        double vol = (4.0 / 3.0) * PI_VAL * radius * radius * radius;
        mass = vol * (g_mat_meta[mat_id].density * 1000.0);
    }
    return pcore_sdk_add_sphere(w, pos, radius, mass, mat_id);
}

static int spawn_box_by_mat(PCoreWorld *w, PCoreVec3 pos, PCoreVec3 h, int mat_id, bool is_static)
{
    double mass = 0.0;
    if (!is_static && mat_id >= 0 && mat_id < g_mat_meta_count)
    {
        double vol = 8.0 * h.x * h.y * h.z;
        mass = vol * (g_mat_meta[mat_id].density * 1000.0);
    }
    return pcore_sdk_add_box(w, pos, h, mass, mat_id);
}

static int spawn_capsule_by_mat(PCoreWorld *w, PCoreVec3 pos, double radius, double half_height, int mat_id, bool is_static)
{
    double mass = 0.0;
    if (!is_static && mat_id >= 0 && mat_id < g_mat_meta_count)
    {
        double cyl_v = PI_VAL * radius * radius * (2.0 * half_height);
        double sph_v = (4.0 / 3.0) * PI_VAL * radius * radius * radius;
        mass = (cyl_v + sph_v) * (g_mat_meta[mat_id].density * 1000.0);
    }
    return pcore_sdk_add_capsule(w, pos, radius, half_height, mass, mat_id);
}

static void scene_ccd_bullets(void)
{
    PCoreWorld *w = prepare_scene();
    if (!w)
        return;
    int mat_steel = find_mat_id("steel");
    int mat_rubber = find_mat_id("rubber");

    pcore_sdk_world_init(w, 0.0, 0.0);
    pcore_sdk_add_box(w, (PCoreVec3){2.0, 2.5, 0.0}, (PCoreVec3){0.02, 3.0, 4.5}, 0.0, mat_steel);

    double bullet_speed = 600.0;
    int no_ccd_ball = pcore_sdk_add_sphere(w, (PCoreVec3){-8.0, 2.5, -1.8}, 0.22, 5.0, mat_rubber);
    pcore_sdk_set_momentum(w, no_ccd_ball, (PCoreVec3){bullet_speed * 5.0, 0.0, 0.0});

    int ccd_ball = pcore_sdk_add_sphere(w, (PCoreVec3){-8.0, 2.5, 1.8}, 0.22, 5.0, mat_rubber);
    pcore_sdk_set_ccd(w, ccd_ball, 0.05);
    pcore_sdk_set_momentum(w, ccd_ball, (PCoreVec3){bullet_speed * 5.0, 0.0, 0.0});
    g_host->tracked_body_id = ccd_ball;
}

static void scene_motor_rover(void)
{
    PCoreWorld *w = prepare_scene();
    if (!w)
        return;
    int mat_oak = find_mat_id("oak_wood");
    int mat_pine = find_mat_id("pine_wood");
    int mat_steel = find_mat_id("steel");
    int mat_rubber = find_mat_id("rubber");
    int mat_concrete = find_mat_id("concrete");

    pcore_sdk_world_init(w, 9.8, 0.15);
    pcore_sdk_add_plane(w, (PCoreVec3){0.0, 0.0, 0.0}, (PCoreVec3){0.0, 1.0, 0.0}, mat_concrete);

    PCoreVec3 car_pos = {-6.0, 1.15, 0.0};
    int chassis = pcore_sdk_add_box(w, car_pos, (PCoreVec3){1.4, 0.20, 0.65}, 35.0, mat_steel);
    g_host->tracked_body_id = chassis;

    double wx[4] = {-1.05, 1.05, -1.05, 1.05};
    double wz[4] = {-1.15, -1.15, 1.15, 1.15};
    PCoreVec3 z_axis = {0.0, 0.0, 1.0};
    for (int i = 0; i < 4; ++i)
    {
        PCoreVec3 w_pos = {car_pos.x + wx[i], car_pos.y - 0.35, car_pos.z + wz[i]};
        int wheel = pcore_sdk_add_sphere(w, w_pos, 0.45, 6.0, mat_rubber);
        int hj = pcore_sdk_add_hinge_joint(w, chassis, wheel,
                                           (PCoreVec3){wx[i], -0.35, wz[i]},
                                           (PCoreVec3){0.0, 0.0, 0.0},
                                           z_axis, z_axis);
        pcore_sdk_set_joint_motor(w, hj, true, -8.0, 3500.0);
        g_wheel_motors[i] = hj;
    }

    PCoreVec3 mast_pos = {car_pos.x + 0.6, car_pos.y + 0.56, car_pos.z};
    int lifter = pcore_sdk_add_box(w, mast_pos, (PCoreVec3){0.25, 0.35, 0.55}, 5.0, mat_oak);
    PCoreVec3 y_axis = {0.0, 1.0, 0.0};
    g_lift_slider = pcore_sdk_add_slider_joint(w, lifter, chassis,
                                               (PCoreVec3){0.0, 0.0, 0.0},
                                               (PCoreVec3){0.6, 0.56, 0.0},
                                               y_axis, y_axis, 0.0);
    pcore_sdk_set_joint_limit(w, g_lift_slider, true, -1.6, 0.0);
    pcore_sdk_set_joint_motor(w, g_lift_slider, true, 0.0, 2500.0);

    for (int row = 0; row < 3; ++row)
    {
        for (int col = -row; col <= row; ++col)
        {
            spawn_capsule_by_mat(w, (PCoreVec3){3.0 + row * 1.1, 1.15, col * 0.95}, 0.28, 0.55, mat_oak, false);
        }
    }
    spawn_capsule_by_mat(w, (PCoreVec3){0.5, 2.8, -1.8}, 0.32, 0.65, mat_rubber, false);
    spawn_capsule_by_mat(w, (PCoreVec3){0.5, 4.2, -1.6}, 0.32, 0.65, mat_pine, false);

    int gate = pcore_sdk_add_box(w, (PCoreVec3){7.5, 1.4, 0.0}, (PCoreVec3){0.12, 1.1, 1.2}, 15.0, mat_steel);
    int gate_hinge = pcore_sdk_add_hinge_joint(w, gate, -1,
                                               (PCoreVec3){0.0, 0.0, -1.2},
                                               (PCoreVec3){7.5, 1.4, -1.2},
                                               y_axis, y_axis);
    pcore_sdk_set_joint_limit(w, gate_hinge, true, -0.05, 1.45);
}

static void scene_sap_stress(void)
{
    PCoreWorld *w = prepare_scene();
    if (!w)
        return;
    int mat_oak = find_mat_id("oak_wood");
    int mat_pine = find_mat_id("pine_wood");
    int mat_steel = find_mat_id("steel");
    int mat_rubber = find_mat_id("rubber");
    int mat_concrete = find_mat_id("concrete");
    pcore_sdk_world_init(w, 9.8, 0.15);
    pcore_sdk_add_plane(w, (PCoreVec3){0.0, 0.0, 0.0}, (PCoreVec3){0.0, 1.0, 0.0}, mat_concrete);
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
                spawn_box_by_mat(w, (PCoreVec3){py_x[p_idx], y, z}, (PCoreVec3){hx, hy, hz}, (row % 2 == 0) ? mat_oak : mat_pine, false);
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
                    spawn_capsule_by_mat(w, (PCoreVec3){sx * 4.5 + ix * 0.85, 0.85, sz * (7.5 + iz * 0.85)}, 0.22, 0.42, mat_rubber, false);
                }
            }
        }
    }
    for (int i = 0; i < 120; ++i)
    {
        spawn_sphere_by_mat(w, (PCoreVec3){-4.0 + (i % 12) * 1.4, 9.0 + (i % 6) * 1.3, -7.0 + (i / 12) * 1.5}, 0.26, mat_rubber, false);
    }
    int main_cannon = -1;
    for (int k = -2; k <= 2; ++k)
    {
        int cb = spawn_sphere_by_mat(w, (PCoreVec3){-14.0, 2.2 + abs(k) * 0.6, k * 2.2}, 0.85, mat_steel, false);
        double cm = pcore_sdk_get_mass(w, cb);
        pcore_sdk_set_momentum(w, cb, (PCoreVec3){28.0 * cm, 2.0 * cm, 0.0});
        if (k == 0)
            main_cannon = cb;
    }
    g_host->tracked_body_id = main_cannon;
}
static void scene_dzhanibekov(void)
{
    PCoreWorld *w = prepare_scene();
    if (!w)
        return;
    int mat_pine = find_mat_id("pine_wood");
    pcore_sdk_world_init(w, 0.0, 0.0);
    int plate = spawn_box_by_mat(w, (PCoreVec3){0.0, 3.0, 0.0}, (PCoreVec3){0.9, 0.6, 0.15}, mat_pine, false);
    g_host->tracked_body_id = plate;
    double m = pcore_sdk_get_mass(w, plate);
    pcore_sdk_apply_impulse(w, plate, (PCoreVec3){0.0, 0.0, 2.25 * m}, (PCoreVec3){0.85, 0.0, 0.0});
    pcore_sdk_apply_impulse(w, plate, (PCoreVec3){0.0, 0.0, -2.25 * m}, (PCoreVec3){-0.85, 0.0, 0.0});
    pcore_sdk_apply_impulse(w, plate, (PCoreVec3){0.0, 0.025 * m, 0.0}, (PCoreVec3){0.0, 0.0, 0.15});
    pcore_sdk_apply_impulse(w, plate, (PCoreVec3){0.0, -0.025 * m, 0.0}, (PCoreVec3){0.0, 0.0, -0.15});
}
static void scene_rocket(void)
{
    PCoreWorld *w = prepare_scene();
    if (!w)
        return;
    int mat_steel = find_mat_id("steel");
    int mat_concrete = find_mat_id("concrete");
    pcore_sdk_world_init(w, 9.8, 0.2);
    pcore_sdk_add_plane(w, (PCoreVec3){0.0, 0.0, 0.0}, (PCoreVec3){0.0, 1.0, 0.0}, mat_concrete);
    g_rocket_fuel = 8.0;
    g_rocket_id = pcore_sdk_add_box(w, (PCoreVec3){0.0, 1.2, 0.0}, (PCoreVec3){0.25, 1.2, 0.25}, 10.0, mat_steel);
    g_host->tracked_body_id = g_rocket_id;
}
static void scene_mesh_terrain(void)
{
    PCoreWorld *w = prepare_scene();
    if (!w)
        return;
    int mat_concrete = find_mat_id("concrete");
    int mat_rubber = find_mat_id("rubber");
    int mat_oak = find_mat_id("oak_wood");
    pcore_sdk_world_init(w, 9.8, 0.1);
    if (g_mesh_shape_id >= 0)
    {
        pcore_sdk_destroy_shape(w, g_mesh_shape_id);
        g_mesh_shape_id = -1;
    }
    const int grid = 17;
    const double spacing = 1.0;
    PCoreVec3 verts[17 * 17];
    int indices[16 * 16 * 6];
    for (int gz = 0; gz < grid; ++gz)
    {
        for (int gx = 0; gx < grid; ++gx)
        {
            double x = (gx - grid / 2) * spacing;
            double z = (gz - grid / 2) * spacing;
            double bowl = 0.06 * (x * x + z * z);
            double wave = 0.45 * sin(x * 0.8) * cos(z * 0.8);
            verts[gz * grid + gx] = (PCoreVec3){x, bowl + wave, z};
        }
    }
    int idx = 0;
    for (int gz = 0; gz < grid - 1; ++gz)
    {
        for (int gx = 0; gx < grid - 1; ++gx)
        {
            int i0 = gz * grid + gx;
            int i1 = i0 + 1;
            int i2 = i0 + grid;
            int i3 = i2 + 1;
            indices[idx++] = i0;
            indices[idx++] = i2;
            indices[idx++] = i1;
            indices[idx++] = i1;
            indices[idx++] = i2;
            indices[idx++] = i3;
        }
    }
    g_mesh_shape_id = pcore_sdk_create_mesh_shape(w, verts, grid * grid, indices, idx);
    int terrain_body = pcore_sdk_add_body_with_shape(w, g_mesh_shape_id, (PCoreVec3){0.0, 0.0, 0.0}, 0.0, mat_concrete);
    int first_ball = -1;
    for (int i = 0; i < 8; ++i)
    {
        double angle = i * (2.0 * PI_VAL / 8.0);
        double rx = cos(angle) * 5.2;
        double rz = sin(angle) * 5.2;
        int b = spawn_sphere_by_mat(w, (PCoreVec3){rx, 5.5, rz}, 0.35, mat_rubber, false);
        if (i == 0)
            first_ball = b;
        spawn_box_by_mat(w, (PCoreVec3){rx * 0.7, 7.0, rz * 0.7}, (PCoreVec3){0.3, 0.3, 0.3}, mat_oak, false);
        spawn_capsule_by_mat(w, (PCoreVec3){rx * 0.4, 8.5, rz * 0.4}, 0.22, 0.4, mat_rubber, false);
    }
    for (int gx = -6; gx <= 6; gx += 3)
    {
        for (int gz = -6; gz <= 6; gz += 3)
        {
            double y = 0.06 * (gx * gx + gz * gz) + 0.45 * sin(gx * 0.8) * cos(gz * 0.8);
            pcore_sdk_add_box(w, (PCoreVec3){(double)gx, y - 0.05, (double)gz}, (PCoreVec3){0.08, 0.08, 0.08}, 0.0, mat_concrete);
        }
    }
    g_host->tracked_body_id = (first_ball >= 0) ? first_ball : terrain_body;
    if (g_host->log_info)
    {
        g_host->log_info("MESH", "[5] 512-Tri Wave Valley Mesh! Press [V] to remove body, [B] to spawn & recycle slot!");
    }
}
/* ---- [6] Convex hull ramp  /  [7] Compound bodies ---- */

/* Triangular prism ramp: 2.4 high at x=-3.2, lands on the ground at x=3.2, ±2.2 along z */
static const PCoreVec3 RAMP_VERTS[6] = {
    {-3.2, 0.0, -2.2}, {3.2, 0.0, -2.2}, {-3.2, 2.4, -2.2}, {-3.2, 0.0, 2.2}, {3.2, 0.0, 2.2}, {-3.2, 2.4, 2.2}};

/* Five-faced pyramid (5 vertices, sitting exactly on the convex hull minimum) */
static const PCoreVec3 PYRAMID_VERTS[5] = {
    {-0.34, -0.34, -0.34}, {0.34, -0.34, -0.34}, {0.34, -0.34, 0.34}, {-0.34, -0.34, 0.34}, {0.0, 0.42, 0.0}};

/* Asymmetric wedge, it drops and drags itself crooked */
static const PCoreVec3 TUMBLER_VERTS[6] = {
    {-0.45, -0.30, -0.25}, {0.45, -0.30, -0.25}, {0.45, -0.30, 0.25}, {-0.45, -0.30, 0.25}, {0.10, 0.45, 0.0}, {-0.35, 0.40, 0.05}};

static double mat_density(int mat_id)
{
    if (mat_id >= 0 && mat_id < g_mat_meta_count)
        return g_mat_meta[mat_id].density * 1000.0;
    return 1000.0;
}

static int spawn_convex_by_mat(PCoreWorld *w, const PCoreVec3 *verts, int n, PCoreVec3 pos, double volume,
                               int mat_id, bool is_static)
{
    int shape_id = pcore_sdk_create_convex_shape(w, verts, n);
    if (shape_id < 0)
        return -1;
    double mass = is_static ? 0.0 : volume * mat_density(mat_id);
    return pcore_sdk_add_body_with_shape(w, shape_id, pos, mass, mat_id);
}

static void scene_convex_ramp(void)
{
    PCoreWorld *w = prepare_scene();
    if (!w)
        return;
    int mat_steel = find_mat_id("steel");
    int mat_oak = find_mat_id("oak_wood");
    int mat_rubber = find_mat_id("rubber");
    int mat_concrete = find_mat_id("concrete");

    pcore_sdk_world_init(w, 9.8, 0.0);
    pcore_sdk_add_plane(w, (PCoreVec3){0.0, 0.0, 0.0}, (PCoreVec3){0.0, 1.0, 0.0}, mat_concrete);

    /* Static ramp. A convex hull is oriented only by its baked vertices, so the slope goes straight into the vertex data */
    spawn_convex_by_mat(w, RAMP_VERTS, 6, (PCoreVec3){0.0, 0.0, 0.0}, 0.0, mat_steel, true);

    /* A row of irregular wedges on the slope, dragging themselves down with some initial speed */
    for (int i = 0; i < 4; ++i)
    {
        int body = spawn_convex_by_mat(w, TUMBLER_VERTS, 6,
                                       (PCoreVec3){-2.4 + i * 0.55, 2.5 + i * 0.9, -0.8 + i * 0.55},
                                       0.10, (i % 2) ? mat_oak : mat_rubber, false);
        pcore_sdk_set_rotation(w, body, (PCoreQuat){0.9239, 0.0, 0.0, 0.3827}); /* 45° about z */
        pcore_sdk_set_momentum(w, body, (PCoreVec3){60.0, 0.0, 20.0});
    }

    /* Static pyramid obstacle + a handful of balls */
    spawn_convex_by_mat(w, PYRAMID_VERTS, 5, (PCoreVec3){0.6, 0.36, 0.0}, 0.0, mat_steel, true);
    for (int i = 0; i < 6; ++i)
        spawn_sphere_by_mat(w, (PCoreVec3){-2.0 + i * 0.4, 3.4 + i * 0.5, 1.2 - i * 0.42}, 0.22, mat_rubber, false);

    g_host->tracked_body_id = -1;
    if (g_host->log_info)
        g_host->log_info("CONVEX", "[6] Convex hull ramp: wedges tumble down, pyramid is static. [Q] to blast.");
}

static void scene_compound_shapes(void)
{
    PCoreWorld *w = prepare_scene();
    if (!w)
        return;
    int mat_steel = find_mat_id("steel");
    int mat_oak = find_mat_id("oak_wood");
    int mat_rubber = find_mat_id("rubber");
    int mat_concrete = find_mat_id("concrete");

    pcore_sdk_world_init(w, 9.8, 0.0);
    pcore_sdk_add_plane(w, (PCoreVec3){0.0, 0.0, 0.0}, (PCoreVec3){0.0, 1.0, 0.0}, mat_concrete);
    spawn_convex_by_mat(w, RAMP_VERTS, 6, (PCoreVec3){0.0, 0.0, 0.0}, 0.0, mat_steel, true);

    int ball_shape = pcore_sdk_create_sphere_shape(w, 0.24);
    int rod_shape = pcore_sdk_create_box_shape(w, (PCoreVec3){0.30, 0.07, 0.07});
    int plate_shape = pcore_sdk_create_box_shape(w, (PCoreVec3){0.42, 0.08, 0.14});
    int stem_shape = pcore_sdk_create_box_shape(w, (PCoreVec3){0.08, 0.32, 0.14});
    int bar_shape = pcore_sdk_create_box_shape(w, (PCoreVec3){0.36, 0.05, 0.05});
    int head_shape = pcore_sdk_create_box_shape(w, (PCoreVec3){0.10, 0.16, 0.16});

    /* Dumbbell: ball + rod + ball */
    int dumbell_kids[3] = {ball_shape, rod_shape, ball_shape};
    PCoreVec3 dumbell_local[3] = {{-0.52, 0.0, 0.0}, {0.0, 0.0, 0.0}, {0.52, 0.0, 0.0}};
    double dumbell_w[3] = {1.0, 0.35, 1.0};
    int dumbell_shape = pcore_sdk_create_compound_shape(w, dumbell_kids, dumbell_local, dumbell_w, 3);
    double dumbell_vol = 2.0 * (4.0 / 3.0) * PI_VAL * 0.24 * 0.24 * 0.24 + 8.0 * 0.30 * 0.07 * 0.07;

    /* T-block */
    int t_kids[2] = {plate_shape, stem_shape};
    PCoreVec3 t_local[2] = {{0.0, 0.0, 0.0}, {0.0, 0.40, 0.0}};
    double t_w[2] = {1.6, 1.0};
    int t_shape = pcore_sdk_create_compound_shape(w, t_kids, t_local, t_w, 2);
    double t_vol = 8.0 * (0.42 * 0.08 * 0.14 + 0.08 * 0.32 * 0.14);

    /* Hammer: the handle sits off to one side, so the centre of mass is not the geometric centre */
    int hammer_kids[2] = {bar_shape, head_shape};
    PCoreVec3 hammer_local[2] = {{0.0, 0.0, 0.0}, {0.40, 0.0, 0.0}};
    double hammer_w[2] = {0.6, 1.4};
    int hammer_shape = pcore_sdk_create_compound_shape(w, hammer_kids, hammer_local, hammer_w, 2);
    double hammer_vol = 8.0 * (0.36 * 0.05 * 0.05 + 0.10 * 0.16 * 0.16);

    for (int i = 0; i < 3; ++i)
    {
        PCoreVec3 p = {-2.2 + i * 0.35, 3.0 + i * 0.9, -0.9 + i * 0.9};
        int body = pcore_sdk_add_body_with_shape(w, dumbell_shape, p, dumbell_vol * mat_density(mat_rubber), mat_rubber);
        pcore_sdk_set_rotation(w, body, (PCoreQuat){0.9239, 0.3827, 0.0, 0.0});
        pcore_sdk_set_momentum(w, body, (PCoreVec3){25.0, 0.0, 45.0});
    }
    for (int i = 0; i < 3; ++i)
    {
        PCoreVec3 p = {-1.4 + i * 0.4, 4.4 + i * 1.0, 0.6 - i * 0.7};
        int body = pcore_sdk_add_body_with_shape(w, t_shape, p, t_vol * mat_density(mat_oak), mat_oak);
        pcore_sdk_set_rotation(w, body, (PCoreQuat){0.8192, 0.0, 0.5736, 0.0});
    }
    for (int i = 0; i < 3; ++i)
    {
        PCoreVec3 p = {-0.6 + i * 0.5, 5.6 + i * 0.8, -1.2 + i * 0.8};
        int body = pcore_sdk_add_body_with_shape(w, hammer_shape, p, hammer_vol * mat_density(mat_steel), mat_steel);
        pcore_sdk_set_momentum(w, body, (PCoreVec3){30.0, 0.0, -30.0});
    }

    g_host->tracked_body_id = -1;
    if (g_host->log_info)
        g_host->log_info("COMPOUND", "[7] Compound bodies: dumbbell / T-block / hammer, each part gets its own colour.");
}

/* ---- [8] Inverse-square gravity orbits  /  [9] Figure-eight three-body ---- */

static int spawn_orbiter(PCoreWorld *w, double mu, double radius, double theta, double speed_ratio,
                         int kind, int mat_id, int source_idx)
{
    PCoreVec3 pos = {radius * cos(theta), 0.0, radius * sin(theta)};
    int b;
    if (kind == 1)
        b = pcore_sdk_add_box(w, pos, (PCoreVec3){0.14, 0.14, 0.14}, 1.0, mat_id);
    else if (kind == 2)
        b = pcore_sdk_add_capsule(w, pos, 0.10, 0.16, 1.0, mat_id);
    else
        b = pcore_sdk_add_sphere(w, pos, 0.13, 1.0, mat_id);
    if (b < 0)
        return -1;
    /* Keep orbiting bodies from colliding, otherwise a single grazing pass wrecks the orbit */
    pcore_sdk_set_collision_filter(w, b, 0x2u, 0x0u);
    if (speed_ratio == 1.0)
    {
        pcore_sdk_set_circular_orbit(w, b, source_idx);
    }
    else
    {
        double v = speed_ratio * sqrt(mu / radius);
        pcore_sdk_set_momentum(w, b, (PCoreVec3){-sin(theta) * v, 0.0, cos(theta) * v});
    }
    return b;
}

static void scene_gravity_orbits(void)
{
    PCoreWorld *w = prepare_scene();
    if (!w)
        return;
    int mat_steel = find_mat_id("steel");
    int mat_rubber = find_mat_id("rubber");
    int mat_oak = find_mat_id("oak_wood");

    /* Inverse-square gravity only, no uniform gravity and no drag */
    pcore_sdk_world_init(w, 0.0, 0.0);
    const double mu = 40.0;
    int src = pcore_sdk_add_gravity_source(w, (PCoreVec3){0.0, 0.0, 0.0}, mu);
    pcore_sdk_set_gravity_softening(w, 0.02);
    /* Central body: a static sphere, purely for looks (mass 0 keeps it out of the dynamics) */
    pcore_sdk_add_sphere(w, (PCoreVec3){0.0, 0.0, 0.0}, 0.45, 0.0, mat_steel);

    /* Circular orbits: the larger the radius the slower the body, T = 2π√(r³/μ) */
    const double radii[5] = {2.0, 2.8, 3.7, 4.8, 6.2};
    for (int i = 0; i < 5; ++i)
        spawn_orbiter(w, mu, radii[i], 0.7 * (double)i, 1.0, 0, (i % 2) ? mat_oak : mat_rubber, src);

    /* Ellipse: speed is 0.58x circular, so the start point becomes apoapsis; it falls to r≈1 and swings back */
    spawn_orbiter(w, mu, 6.6, 2.1, 0.58, 1, mat_steel, src); /* box: ellipse */

    /* Hyperbolic fly-by: speed above escape velocity, it only comes through once */
    spawn_orbiter(w, mu, 9.0, 3.6, 1.35, 2, mat_oak, src); /* capsule: fly-by */

    g_host->tracked_body_id = -1;
    if (g_host->log_info)
        g_host->log_info("GRAVITY", "[8] Inverse-square gravity: circular / elliptical / escape orbits around mu=40.");
}

static void scene_figure_eight(void)
{
    PCoreWorld *w = prepare_scene();
    if (!w)
        return;
    int mat_steel = find_mat_id("steel");
    int mat_rubber = find_mat_id("rubber");
    int mat_oak = find_mat_id("oak_wood");
    int mats[3] = {mat_steel, mat_rubber, mat_oak};

    pcore_sdk_world_init(w, 0.0, 0.0);
    pcore_sdk_set_gravity_softening(w, 0.01);

    /* Chenciner-Montgomery figure-eight solution: three equal-mass bodies attract each other along one 8-shaped orbit.
       Scaling by s multiplies positions by s, velocities by s and mu = G*m by s³, the period stays put (~6.33 s). */
    const double s = 4.0;
    const double mu = s * s * s;
    static const double base_p[3][2] = {{-0.97000436, 0.24308753}, {0.0, 0.0}, {0.97000436, -0.24308753}};
    static const double base_v[3][2] = {{0.4662036850, 0.4323657300}, {-0.93240737, -0.86473146}, {0.4662036850, 0.4323657300}};

    for (int i = 0; i < 3; ++i)
    {
        int b = pcore_sdk_add_sphere(w, (PCoreVec3){base_p[i][0] * s, base_p[i][1] * s, 0.0}, 0.16, 1.0, mats[i]);
        pcore_sdk_set_collision_filter(w, b, 0x2u, 0x0u); /* gravity only, no collisions */
        pcore_sdk_set_momentum(w, b, (PCoreVec3){base_v[i][0] * s, base_v[i][1] * s, 0.0});
        pcore_sdk_add_gravity_source_for_body(w, b, mu);
    }

    g_host->tracked_body_id = -1;
    if (g_host->log_info)
        g_host->log_info("THREEBODY", "[9] Figure-eight three-body choreography (Chenciner-Montgomery), period ~6.3 s.");
}

static void trigger_radial_blast(PCoreWorld *w)
{
    PCoreVec3 blast_pos = {0.0, 1.0, 0.0};
    if (g_host && g_host->player && g_host->player->update_player)
    {
        CameraView cam = {0};
        g_host->player->update_player(0.0, &cam);
        if (cam.valid)
            blast_pos = (PCoreVec3){cam.eye.x, cam.eye.y, cam.eye.z};
    }
    double max_radius = 28.0;
    double base_impulse = 22000.0;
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
        double dx = pos.x - blast_pos.x, dy = pos.y - blast_pos.y, dz = pos.z - blast_pos.z;
        double dist = sqrt(dx * dx + dy * dy + dz * dz);
        if (dist >= max_radius)
            continue;
        double falloff = 1.0 - (dist / max_radius);
        falloff = falloff * falloff;
        PCoreVec3 radial = (dist > 1e-4) ? (PCoreVec3){dx / dist, dy / dist, dz / dist} : (PCoreVec3){0.0, 1.0, 0.0};
        double mag = base_impulse * falloff;
        pcore_sdk_apply_impulse(w, i,
                                (PCoreVec3){radial.x * mag, (radial.y + 0.35) * mag, radial.z * mag},
                                (PCoreVec3){radial.z * 0.12, 0.05, -radial.x * 0.12});
    }
}
static bool on_load(BaseHost *host)
{
    g_host = host;
    g_world = pcore_sdk_create_world(9.8, 0.0);
    if (!g_world)
        return false;
    host->world_ctx = g_world;
    host->on_reset_scene = scene_mesh_terrain;
    scene_mesh_terrain();
    return true;
}
static void on_update(BaseHost *host, double dt)
{
    if (!host || !g_world)
        return;
    g_perf_accum_ms += dt * 1000.0;
    g_perf_frames++;
    if (g_perf_frames >= 60)
    {
        double avg_ms = g_perf_accum_ms / (double)g_perf_frames;
        char pmsg[160];
        snprintf(pmsg, sizeof(pmsg), "Bodies: %d | Avg Frame Time: %.2f ms (%.1f FPS)",
                 pcore_sdk_get_body_count(g_world), avg_ms, (avg_ms > 0.01) ? (1000.0 / avg_ms) : 999.0);
        if (host->log_info)
            host->log_info("PERF", pmsg);
        g_perf_accum_ms = 0.0;
        g_perf_frames = 0;
    }
    if (g_rocket_id >= 0)
    {
        if (g_rocket_fuel > 0.0 && dt > 0.0)
        {
            double dm = 2.5 * dt;
            if (dm > g_rocket_fuel)
                dm = g_rocket_fuel;
            g_rocket_fuel -= dm;
            double cur_m = pcore_sdk_get_mass(g_world, g_rocket_id);
            if (cur_m - dm > 0.5)
                pcore_sdk_set_mass(g_world, g_rocket_id, cur_m - dm);
            double thrust_force = (dm / dt) * 160.0;
            pcore_sdk_apply_force(g_world, g_rocket_id, (PCoreVec3){0.0, thrust_force, 0.0}, (PCoreVec3){0.0, 0.0, 0.0});
        }
        g_rocket_elapsed += dt;
        g_rocket_log_timer += dt;
        if (g_rocket_log_timer >= 0.5)
        {
            g_rocket_log_timer -= 0.5;
            PCoreVec3 pos = {0};
            PCoreQuat rot = {1, 0, 0, 0};
            pcore_sdk_get_transform(g_world, g_rocket_id, &pos, &rot);
            char rmsg[256];
            snprintf(rmsg, sizeof(rmsg),
                     "t=%.2fs | fuel=%.2f mass=%.2f | pos=(%.2f, %.2f, %.2f) | rot=(%.2f, %.2f, %.2f, %.2f) | contacts=%d",
                     g_rocket_elapsed, g_rocket_fuel, pcore_sdk_get_mass(g_world, g_rocket_id),
                     pos.x, pos.y, pos.z, rot.w, rot.x, rot.y, rot.z,
                     pcore_sdk_get_contact_count(g_world));
            if (host->log_info)
                host->log_info("ROCKET", rmsg);
        }
    }

    if (!host->renderer)
        return;
    if (g_wheel_motors[0] >= 0)
    {
        double target_w = -6.0;
        if (host->renderer->is_key_pressed('I'))
            target_w = -18.0;
        else if (host->renderer->is_key_pressed('K'))
            target_w = 12.0;
        for (int i = 0; i < 4; ++i)
        {
            if (g_wheel_motors[i] >= 0)
                pcore_sdk_set_joint_motor(g_world, g_wheel_motors[i], true, target_w, 3500.0);
        }
    }
    if (g_lift_slider >= 0)
    {
        double lift_v = 0.0;
        if (host->renderer->is_key_pressed('U'))
            lift_v = 2.5;
        else if (host->renderer->is_key_pressed('O'))
            lift_v = -2.5;
        pcore_sdk_set_joint_motor(g_world, g_lift_slider, true, lift_v, 3500.0);
    }
    bool p_down = host->renderer->is_key_pressed('P');
    if (p_down && !g_p_was_down && host->log_info)
    {
        char pmsg[160];
        snprintf(pmsg, sizeof(pmsg), "Manual Snapshot -> Active Slots: %d / 1024", pcore_sdk_get_body_count(g_world));
        host->log_info("PERF", pmsg);
    }
    g_p_was_down = p_down;
    bool t_down = host->renderer->is_key_pressed('T');
    if (t_down && !g_t_was_down)
    {
        PCoreVec3 origin = {0.0, 1.2, 0.0};
        PCoreQuat rot = {1, 0, 0, 0};
        if (host->tracked_body_id >= 0)
        {
            pcore_sdk_get_transform(g_world, host->tracked_body_id, &origin, &rot);
            origin.y += 1.5;
        }
        PCoreRayHitInfo hit = {0};
        if (pcore_sdk_raycast(g_world, origin, (PCoreVec3){0.0, -1.0, 0.0}, 30.0, 0xFFFFFFFFu, &hit))
        {
            char msg[256];
            snprintf(msg, sizeof(msg), "RAYCAST HIT -> body:%d plane:%d dist:%.3fm pt:(%.2f,%.2f,%.2f) n:(%.2f,%.2f,%.2f)",
                     hit.body_id, hit.plane_id, hit.distance,
                     hit.point.x, hit.point.y, hit.point.z,
                     hit.normal.x, hit.normal.y, hit.normal.z);
            if (host->log_info)
                host->log_info("RAY", msg);
        }
    }
    g_t_was_down = t_down;
    bool space_down = host->renderer->is_key_pressed(0x20);
    if (space_down && !g_space_was_down)
        trigger_radial_blast(g_world);
    g_space_was_down = space_down;
    bool v_down = host->renderer->is_key_pressed('V');
    if (v_down && !g_v_was_down)
    {
        int total = pcore_sdk_get_body_count(g_world);
        for (int id = total - 1; id >= 1; --id)
        {
            if (pcore_sdk_get_mass(g_world, id) > 0.0 && pcore_sdk_remove_body(g_world, id))
            {
                if (host->log_info)
                    host->log_info("POOL", "Removed body -> slot recycled to free-list!");
                break;
            }
        }
    }
    g_v_was_down = v_down;
    bool b_down = host->renderer->is_key_pressed('B');
    if (b_down && !g_b_was_down)
    {
        int new_id = spawn_sphere_by_mat(g_world, (PCoreVec3){0.0, 8.0, 0.0}, 0.38, find_mat_id("rubber"), false);
        if (host->log_info)
        {
            char msg[128];
            snprintf(msg, sizeof(msg), "Spawned sphere -> assigned body_id: %d (total slots: %d)",
                     new_id, pcore_sdk_get_body_count(g_world));
            host->log_info("POOL", msg);
        }
    }
    g_b_was_down = b_down;
    static bool num_was_down[10] = {false};
    static bool r_was_down = false;
    typedef void (*DemoSceneFn)(void);
    DemoSceneFn scenes[10] = {
        scene_ccd_bullets,
        scene_motor_rover,
        scene_sap_stress,
        scene_dzhanibekov,
        scene_rocket,
        scene_mesh_terrain,
        scene_convex_ramp,
        scene_compound_shapes,
        scene_gravity_orbits,
        scene_figure_eight};
    for (int i = 0; i < 10; ++i)
    {
        bool down = host->renderer->is_key_pressed('0' + i);
        if (down && !num_was_down[i])
        {
            host->on_reset_scene = scenes[i];
            scenes[i](); /* without these parentheses it is an empty statement: the digit key would swap the callback but build nothing */
        }
        num_was_down[i] = down;
    }
    bool r_down = host->renderer->is_key_pressed('R');
    if (r_down && !r_was_down && host->on_reset_scene)
        host->on_reset_scene();
    r_was_down = r_down;
}
static void on_unload(BaseHost *host)
{
    if (g_world)
    {
        pcore_sdk_destroy_world(g_world);
        g_world = NULL;
        if (host)
            host->world_ctx = NULL;
    }
    g_host = NULL;
}
static PluginDescriptor g_desc = {"demo", "pcore", on_load, on_update, on_unload};
PLUGIN_EXPORT PluginDescriptor *get_plugin_descriptor(void) { return &g_desc; }