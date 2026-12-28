#define WIN32_LEAN_AND_MEAN
#include <windows.h>

#include <ctype.h>
#include <math.h>
#include <stdarg.h>
#include <stdio.h>
#include <string.h>

#include "demo_common.h"

/* ============================================================================
   demo plugin · shared implementation
   ============================================================================ */

static DemoContext g_ctx;

DemoContext *demo_ctx(void) { return &g_ctx; }

/* ---------- small vector helpers ---------- */
static PCoreVec3 v3(double x, double y, double z)
{
    PCoreVec3 v = {x, y, z};
    return v;
}
static PCoreVec3 v_add(PCoreVec3 a, PCoreVec3 b) { return v3(a.x + b.x, a.y + b.y, a.z + b.z); }
static PCoreVec3 v_sub(PCoreVec3 a, PCoreVec3 b) { return v3(a.x - b.x, a.y - b.y, a.z - b.z); }
static PCoreVec3 v_scale(PCoreVec3 a, double s) { return v3(a.x * s, a.y * s, a.z * s); }
static double v_dot(PCoreVec3 a, PCoreVec3 b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
static double v_len(PCoreVec3 a) { return sqrt(v_dot(a, a)); }
static PCoreVec3 v_norm(PCoreVec3 a)
{
    double l = v_len(a);
    return (l > 1e-12) ? v_scale(a, 1.0 / l) : v3(0.0, 0.0, 0.0);
}
static PCoreVec3 v_cross(PCoreVec3 a, PCoreVec3 b)
{
    return v3(a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x);
}

/* Quaternion that maps the local +Y axis onto dir (used for capsule "lines"). */
static PCoreQuat quat_from_up(PCoreVec3 dir)
{
    PCoreVec3 u = v_norm(dir);
    if (v_len(u) < 0.5)
        u = v3(0.0, 1.0, 0.0);
    PCoreVec3 axis = v_cross(v3(0.0, 1.0, 0.0), u);
    double s = v_len(axis);
    double c = v_dot(v3(0.0, 1.0, 0.0), u);
    PCoreQuat q;
    if (s < 1e-9)
    {
        /* parallel or antiparallel */
        if (c > 0.0)
        {
            q.w = 1.0;
            q.x = q.y = q.z = 0.0;
        }
        else
        {
            q.w = 0.0;
            q.x = 1.0; /* 180 deg about x */
            q.y = q.z = 0.0;
        }
        return q;
    }
    double inv = 1.0 / s;
    axis = v_scale(axis, inv);
    double angle = atan2(s, c);
    double half = 0.5 * angle;
    double sh = sin(half);
    q.w = cos(half);
    q.x = axis.x * sh;
    q.y = axis.y * sh;
    q.z = axis.z * sh;
    return q;
}

void demo_log(DemoContext *ctx, const char *tag, const char *fmt, ...)
{
    if (!ctx || !ctx->host || !ctx->host->log_info)
        return;
    char buf[512];
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(buf, sizeof(buf), fmt, ap);
    va_end(ap);
    ctx->host->log_info(tag, buf);
}

/* Liveness probe.

   pcore_sdk_get_transform returns true for a *recycled slot* as well (it only range-checks the id),
   so it must never be used as "is this body still there". get_body_render_data does check the
   active flag, and accepts NULL outputs, so it is the public liveness test. */
static bool body_alive(PCoreWorld *w, int id)
{
    return pcore_sdk_get_body_render_data(w, id, NULL, NULL, NULL, NULL);
}

/* ---------- materials ---------- */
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

int demo_find_mat(DemoContext *ctx, const char *name)
{
    if (!ctx || !name)
        return 0;
    for (int i = 0; i < ctx->mat_count; ++i)
    {
        if (strcmp(ctx->mat_meta[i].name, name) == 0)
            return i;
    }
    return 0;
}

static bool demo_load_materials(DemoContext *ctx, PCoreWorld *w, const char *mat_path, const char *pair_path)
{
    FILE *fm = fopen(mat_path, "r");
    if (!fm)
        return false;

    pcore_sdk_init_tables(w);
    ctx->mat_count = 0;

    char line[512];
    while (fgets(line, sizeof(line), fm))
    {
        char *p = trim_line(line);
        if (*p == '\0' || ctx->mat_count >= DEMO_MAX_MATS)
            continue;
        char name[DEMO_NAME_LEN], surf[DEMO_NAME_LEN];
        double dens, e, mu, cd1, cd2, rdrag;
        if (sscanf(p, "%31s %lf %31s %lf %lf %lf %lf %lf", name, &dens, surf, &e, &mu, &cd1, &cd2, &rdrag) == 8)
        {
            int id = ctx->mat_count++;
            /* snprintf, not strncpy: truncation is intended and strncpy trips -Wstringop-truncation */
            snprintf(ctx->mat_meta[id].name, DEMO_NAME_LEN, "%s", name);
            snprintf(ctx->mat_meta[id].surface_key, DEMO_NAME_LEN, "%s", surf);
            ctx->mat_meta[id].density = dens;
            pcore_sdk_register_material(w, id, e, mu, cd1, cd2, rdrag);
        }
    }
    fclose(fm);
    if (ctx->mat_count == 0)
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
            for (int i = 0; i < ctx->mat_count; ++i)
            {
                if (strcmp(ctx->mat_meta[i].surface_key, sa) != 0)
                    continue;
                for (int j = 0; j < ctx->mat_count; ++j)
                {
                    if (strcmp(ctx->mat_meta[j].surface_key, sb) == 0)
                        pcore_sdk_set_pair(w, i, j, e, mu);
                }
            }
        }
    }
    fclose(fp);
    return true;
}

static void demo_load_config(DemoContext *ctx, PCoreWorld *w)
{
    char exe_dir[MAX_PATH];
    GetModuleFileNameA(NULL, exe_dir, MAX_PATH);
    char *last_slash = strrchr(exe_dir, '\\');
    if (last_slash)
        *last_slash = '\0';

    /* 2*MAX_PATH+32: exe_dir alone can be MAX_PATH long, appending a subpath is bound to overflow.
       -Wformat-truncation only infers from the declared capacity, so extra room proves no truncation. */
    char mat_path[2 * MAX_PATH + 32], pair_path[2 * MAX_PATH + 32];
    snprintf(mat_path, sizeof(mat_path), "%s\\assets\\materials.mat", exe_dir);
    snprintf(pair_path, sizeof(pair_path), "%s\\assets\\interactions.matpair", exe_dir);
    if (demo_load_materials(ctx, w, mat_path, pair_path))
        return;

    snprintf(mat_path, sizeof(mat_path), "%s\\materials.mat", exe_dir);
    snprintf(pair_path, sizeof(pair_path), "%s\\interactions.matpair", exe_dir);
    if (demo_load_materials(ctx, w, mat_path, pair_path))
        return;

    pcore_sdk_init_tables(w);
    ctx->mat_count = 1;
    snprintf(ctx->mat_meta[0].name, DEMO_NAME_LEN, "default");
    snprintf(ctx->mat_meta[0].surface_key, DEMO_NAME_LEN, "default");
    ctx->mat_meta[0].density = 1.0;
    pcore_sdk_register_material(w, 0, 0.35, 0.65, 0.02, 0.002, 0.02);
}

/* The three demo-only materials live above the file's ids (0..9). They exist so the optics
   and em scenes can talk about "glass", "mirror" and "magnet" without inventing ids. */
static void demo_register_extra_materials(PCoreWorld *w)
{
    pcore_sdk_register_material(w, DEMO_MAT_GLASS, 0.10, 0.10, 0.00, 0.000, 0.00);  /* clear, frictionless */
    pcore_sdk_register_material(w, DEMO_MAT_MIRROR, 0.05, 0.15, 0.00, 0.000, 0.00);
    pcore_sdk_register_material(w, DEMO_MAT_SAIL, 0.01, 0.10, 0.00, 0.000, 0.00);   /* light sail */
    pcore_sdk_register_material(w, DEMO_MAT_MAGNET, 0.20, 0.40, 0.01, 0.001, 0.02);
}

/* ---------- spawning ---------- */
static double mat_mass_kg(const DemoContext *ctx, int mat_id, double volume)
{
    if (mat_id < 0 || mat_id >= ctx->mat_count)
        return 0.0;
    return volume * ctx->mat_meta[mat_id].density * 1000.0;
}

int demo_spawn_sphere(DemoContext *ctx, PCoreVec3 pos, double radius, int mat_id, bool is_static)
{
    double vol = (4.0 / 3.0) * DEMO_PI * radius * radius * radius;
    double m = is_static ? 0.0 : mat_mass_kg(ctx, mat_id, vol);
    return pcore_sdk_add_sphere(ctx->world, pos, radius, m, mat_id);
}

int demo_spawn_box(DemoContext *ctx, PCoreVec3 pos, PCoreVec3 half, int mat_id, bool is_static)
{
    double vol = 8.0 * half.x * half.y * half.z;
    double m = is_static ? 0.0 : mat_mass_kg(ctx, mat_id, vol);
    return pcore_sdk_add_box(ctx->world, pos, half, m, mat_id);
}

int demo_spawn_capsule(DemoContext *ctx, PCoreVec3 pos, double radius, double half_height, int mat_id, bool is_static)
{
    double cyl = DEMO_PI * radius * radius * (2.0 * half_height);
    double sph = (4.0 / 3.0) * DEMO_PI * radius * radius * radius;
    double m = is_static ? 0.0 : mat_mass_kg(ctx, mat_id, cyl + sph);
    return pcore_sdk_add_capsule(ctx->world, pos, radius, half_height, m, mat_id);
}

int demo_keep_shape(DemoContext *ctx, int shape_id)
{
    if (shape_id >= 0 && ctx->shape_count < (int)(sizeof(ctx->shape_ids) / sizeof(ctx->shape_ids[0])))
        ctx->shape_ids[ctx->shape_count++] = shape_id;
    return shape_id;
}

/* ---------- lifecycle ---------- */
bool demo_init(BaseHost *host)
{
    memset(&g_ctx, 0, sizeof(g_ctx));
    g_ctx.host = host;
    g_ctx.scene_index = -1;
    g_ctx.tracked_id = -1;
    g_ctx.rocket_id = -1;
    g_ctx.lift_slider = -1;
    g_ctx.anchor_shape = -1;
    g_ctx.viz_octa = -1;
    /* -1, never 0: body id 0 is perfectly valid (the terrain of a scene), and a zero-filled table
       made demo_viz_clear() delete it the first time a scene refreshed its beams. */
    for (int i = 0; i < DEMO_VIZ_MAX; ++i)
        g_ctx.viz_ids[i] = -1;
    g_ctx.optics_body = -1;
    for (int i = 0; i < 4; ++i)
        g_ctx.wheel_motors[i] = -1;
    g_ctx.world = pcore_sdk_create_world(9.8, 0.0);
    if (!g_ctx.world)
        return false;
    host->world_ctx = g_ctx.world;
    g_ctx.anchor_shape = -1; /* created lazily per scene, since world_init drops shapes */
    return true;
}

static void demo_drop_addons(DemoContext *ctx)
{
    if (ctx->em)
    {
        pcore_em_destroy(ctx->em);
        ctx->em = NULL;
    }
    if (ctx->em2)
    {
        pcore_em_destroy(ctx->em2);
        ctx->em2 = NULL;
    }
    if (ctx->optics)
    {
        pcore_optics_destroy(ctx->optics);
        ctx->optics = NULL;
    }
}

void demo_picker_release(DemoContext *ctx)
{
    if (!ctx)
        return;
    if (ctx->pick.joint_id >= 0)
        pcore_sdk_remove_joint(ctx->world, ctx->pick.joint_id);
    if (ctx->pick.anchor_id >= 0)
        pcore_sdk_remove_body(ctx->world, ctx->pick.anchor_id);
    ctx->pick.joint_id = -1;
    ctx->pick.anchor_id = -1;
    ctx->pick.body_id = -1;
    ctx->pick.active = false;
}

void demo_shutdown(BaseHost *host)
{
    demo_picker_release(&g_ctx);
    demo_drop_addons(&g_ctx);
    if (g_ctx.world)
    {
        pcore_sdk_destroy_world(g_ctx.world);
        g_ctx.world = NULL;
    }
    if (host)
        host->world_ctx = NULL;
    memset(&g_ctx, 0, sizeof(g_ctx));
}

void demo_scene_begin(DemoContext *ctx, double gravity, double medium_density)
{
    PCoreWorld *w = ctx->world;
    demo_picker_release(ctx);
    demo_drop_addons(ctx);

    /* Shape handles are world state: world_init drops every asset, so the pool must be forgotten
       *before* the reset or the next scene would try to destroy ids that no longer exist. */
    ctx->shape_count = 0;
    ctx->anchor_shape = -1;
    ctx->viz_used = 0;
    ctx->viz_prev = 0;
    ctx->viz_octa = -1;
    for (int i = 0; i < DEMO_VIZ_MAX; ++i)
        ctx->viz_ids[i] = -1; /* world_init just voided every id; keeping them would delete strangers */

    ctx->tracked_id = -1;
    ctx->rocket_id = -1;
    ctx->rocket_fuel = 0.0;
    ctx->rocket_elapsed = 0.0;
    ctx->rocket_log_timer = 0.0;
    ctx->lift_slider = -1;
    ctx->optics_body = -1;
    for (int i = 0; i < 4; ++i)
        ctx->wheel_motors[i] = -1;
    ctx->perf_accum_ms = 0.0;
    ctx->perf_frames = 0;
    memset(ctx->diag, 0, sizeof(ctx->diag));
    ctx->diag_n = 0;

    pcore_sdk_world_init(w, gravity, medium_density);
    demo_load_config(ctx, w);
    demo_register_extra_materials(w);
}

/* host->on_reset_scene has the shape void(*)(void); never cast a DemoSceneFn into it */
static void demo_reset_current(void)
{
    DemoContext *ctx = &g_ctx;
    if (ctx->scene)
        ctx->scene->build(ctx);
}

const DemoScene *demo_scene_at(int index)
{
    if (index < 0 || index >= 10)
        return NULL;
    return (index < 5) ? &demo_scenes_core_table()[index] : &demo_scenes_wings_table()[index - 5];
}

void demo_scene_activate(DemoContext *ctx, int index)
{
    const DemoScene *sc = demo_scene_at(index);
    if (!sc || !sc->build)
        return;
    ctx->scene_index = index;
    ctx->scene = sc;
    ctx->scene->build(ctx);
    ctx->host->on_reset_scene = demo_reset_current;
    demo_log(ctx, "SCENE", "[%d] %s -- %s", (index + 1) % 10, ctx->scene->name,
             ctx->scene->hint ? ctx->scene->hint : "");
}

/* ---------- camera ---------- */
bool demo_camera(DemoContext *ctx, CameraView *out_cam)
{
    if (!ctx || !ctx->host || !ctx->host->player || !ctx->host->player->update_player)
        return false;
    CameraView cam;
    memset(&cam, 0, sizeof(cam));
    ctx->host->player->update_player(0.0, &cam); /* dt = 0: peek, do not advance the camera */
    if (!cam.valid)
        return false;
    *out_cam = cam;
    return true;
}

/* ---------- 3D picker ---------- */
void demo_picker_toggle(DemoContext *ctx)
{
    if (ctx->pick.active)
    {
        demo_picker_release(ctx);
        demo_log(ctx, "PICK", "released");
        return;
    }
    CameraView cam;
    if (!demo_camera(ctx, &cam))
    {
        demo_log(ctx, "PICK", "no camera view available");
        return;
    }
    PCoreVec3 eye = v3(cam.eye.x, cam.eye.y, cam.eye.z);
    PCoreVec3 dir = v_norm(v_sub(v3(cam.target.x, cam.target.y, cam.target.z), eye));
    if (v_len(dir) < 0.5)
        return;

    PCoreRayHitInfo hit;
    int body = -1;
    PCoreVec3 point = v_add(eye, v_scale(dir, 5.0));
    if (pcore_sdk_raycast(ctx->world, eye, dir, 200.0, 0xFFFFFFFFu, &hit) && hit.body_id >= 0 &&
        pcore_sdk_get_mass(ctx->world, hit.body_id) > 0.0)
    {
        body = hit.body_id;
        point = v3(hit.point.x, hit.point.y, hit.point.z);
    }
    else if (ctx->tracked_id >= 0 && pcore_sdk_get_mass(ctx->world, ctx->tracked_id) > 0.0)
    {
        /* the centre ray hit nothing dynamic: fall back to the scene's tracked body so the
           interaction is still usable without a mouse pointer */
        body = ctx->tracked_id;
        PCoreVec3 bp;
        PCoreQuat bq;
        if (pcore_sdk_get_transform(ctx->world, body, &bp, &bq))
            point = v3(bp.x, bp.y, bp.z);
    }
    if (body < 0)
    {
        demo_log(ctx, "PICK", "nothing to grab under the camera ray");
        return;
    }

    /* Invisible anchor: a MESH body (mass forced 0, and the render bridge skips shape 3 entirely),
       with category 0 / mask 0 so it never collides with anything. */
    if (ctx->anchor_shape < 0)
    {
        PCoreVec3 tri[3] = {{0.0, 0.0, 0.0}, {0.01, 0.0, 0.0}, {0.0, 0.01, 0.0}};
        int idx[3] = {0, 1, 2};
        ctx->anchor_shape = demo_keep_shape(ctx, pcore_sdk_create_mesh_shape(ctx->world, tri, 3, idx, 3));
    }
    int anchor = pcore_sdk_add_body_with_shape(ctx->world, ctx->anchor_shape, point, 0.0, 0);
    if (anchor < 0)
        return;
    pcore_sdk_set_collision_filter(ctx->world, anchor, 0u, 0u);

    PCoreVec3 body_pos;
    PCoreQuat body_rot;
    pcore_sdk_get_transform(ctx->world, body, &body_pos, &body_rot);
    PCoreVec3 local_hit = v_sub(point, body_pos); /* the joint anchor is body-local */
    int joint = pcore_sdk_add_distance_joint(ctx->world, anchor, body, v3(0.0, 0.0, 0.0), local_hit, 0.0);
    if (joint < 0)
    {
        pcore_sdk_remove_body(ctx->world, anchor);
        return;
    }
    pcore_sdk_set_joint_softness(ctx->world, joint, 4.0, 1.5, false);
    pcore_sdk_set_joint_collide_connected(ctx->world, joint, true);

    ctx->pick.active = true;
    ctx->pick.body_id = body;
    ctx->pick.anchor_id = anchor;
    ctx->pick.joint_id = joint;
    ctx->pick.local_hit = local_hit;
    ctx->pick.hold_distance = v_len(v_sub(point, eye));
    if (ctx->pick.hold_distance < 1.0)
        ctx->pick.hold_distance = 1.0;
    ctx->tracked_id = body;
    demo_log(ctx, "PICK", "grabbed body %d at (%.2f, %.2f, %.2f), hold %.2f m", body, point.x, point.y, point.z,
             ctx->pick.hold_distance);
}

void demo_picker_update(DemoContext *ctx)
{
    if (!ctx->pick.active)
        return;
    CameraView cam;
    if (!demo_camera(ctx, &cam))
        return;
    PCoreVec3 eye = v3(cam.eye.x, cam.eye.y, cam.eye.z);
    PCoreVec3 dir = v_norm(v_sub(v3(cam.target.x, cam.target.y, cam.target.z), eye));
    if (v_len(dir) < 0.5)
        return;

    /* Z / X walk the anchor along the camera axis: the body is dragged by the spring, never
       teleported, so it still collides with everything on the way. */
    if (ctx->host->renderer)
    {
        if (ctx->host->renderer->is_key_pressed('Z'))
            ctx->pick.hold_distance = fmax(1.0, ctx->pick.hold_distance - 6.0 * 0.016);
        if (ctx->host->renderer->is_key_pressed('X'))
            ctx->pick.hold_distance = fmin(60.0, ctx->pick.hold_distance + 6.0 * 0.016);
    }
    pcore_sdk_set_position(ctx->world, ctx->pick.anchor_id, v_add(eye, v_scale(dir, ctx->pick.hold_distance)));

    /* the grabbed body died (removed by the V key): drop the rig, otherwise the solver keeps a
       joint pointing at a recycled slot */
    if (!body_alive(ctx->world, ctx->pick.body_id))
        demo_picker_release(ctx);
}

/* ---------- marker pool ---------- */
/* One marker = one static body. The render bridge colours by shape, so the style *is* the shape:
   sphere = red, capsule = green, convex = blue, box = amber. */
static int viz_add(DemoContext *ctx, PCoreVec3 pos, double radius, double half_len, DemoVizStyle style, PCoreVec3 axis)
{
    if (ctx->viz_used >= DEMO_VIZ_MAX)
        return -1;
    PCoreWorld *w = ctx->world;
    int id = -1;
    if (style == DEMO_VIZ_RED)
    {
        id = pcore_sdk_add_sphere(w, pos, (radius > 0.0) ? radius : 0.02, 0.0, 0);
    }
    else if (style == DEMO_VIZ_GREEN)
    {
        id = pcore_sdk_add_capsule(w, pos, (radius > 0.0) ? radius : 0.012, (half_len > 0.0) ? half_len : 0.05, 0.0, 0);
        if (id >= 0)
            pcore_sdk_set_rotation(w, id, quat_from_up(axis));
    }
    else if (style == DEMO_VIZ_BLUE)
    {
        /* one shared octahedron: creating a hull per marker would eat the 128 shape slots */
        if (ctx->viz_octa < 0)
        {
            const double s = (radius > 0.0) ? radius : 0.03;
            PCoreVec3 oct[6] = {{s, 0, 0}, {-s, 0, 0}, {0, s, 0}, {0, -s, 0}, {0, 0, s}, {0, 0, -s}};
            ctx->viz_octa = demo_keep_shape(ctx, pcore_sdk_create_convex_shape(w, oct, 6));
        }
        id = pcore_sdk_add_body_with_shape(w, ctx->viz_octa, pos, 0.0, 0);
    }
    else
    {
        double s = (radius > 0.0) ? radius : 0.02;
        PCoreVec3 hv = v3(s, s, s);
        id = pcore_sdk_add_box(w, pos, hv, 0.0, 0);
    }
    if (id >= 0)
    {
        pcore_sdk_set_collision_filter(w, id, 0u, 0u); /* pure decoration: never collides */
        ctx->viz_ids[ctx->viz_used++] = id;
    }
    return id;
}

void demo_viz_clear(DemoContext *ctx)
{
    /* Remove every marker body. Needed when a scene re-traces its beams with a *different* segment
       count: capsule markers cannot be resized, so a live refresh has to rebuild them. */
    for (int i = 0; i < DEMO_VIZ_MAX; ++i)
    {
        int id = ctx->viz_ids[i];
        if (id >= 0 && body_alive(ctx->world, id))
            pcore_sdk_remove_body(ctx->world, id);
        ctx->viz_ids[i] = -1;
    }
    ctx->viz_used = 0;
    ctx->viz_prev = 0;
}

void demo_viz_begin(DemoContext *ctx)
{
    ctx->viz_used = 0;
}

void demo_viz_end(DemoContext *ctx)
{
    /* Park only the tail that was live last frame and is not needed now. Parking is not free:
       pcore_sdk_set_position resyncs the query tree, so this must never walk the whole pool. */
    for (int i = ctx->viz_used; i < ctx->viz_prev; ++i)
    {
        int id = ctx->viz_ids[i];
        if (id < 0)
            continue;
        if (!body_alive(ctx->world, id))
        {
            ctx->viz_ids[i] = -1;
            continue;
        }
        pcore_sdk_set_position(ctx->world, id, v3(0.0, -4000.0 - (double)i, 0.0));
    }
    ctx->viz_prev = ctx->viz_used;
}

void demo_viz_dot(DemoContext *ctx, PCoreVec3 p, double radius, DemoVizStyle style)
{
    viz_add(ctx, p, radius, 0.0, style, v3(0.0, 1.0, 0.0));
}

void demo_viz_line(DemoContext *ctx, PCoreVec3 a, PCoreVec3 b, double radius, DemoVizStyle style)
{
    PCoreVec3 d = v_sub(b, a);
    double len = v_len(d);
    if (len < 1e-6)
        return;
    PCoreVec3 mid = v_scale(v_add(a, b), 0.5);
    if (style == DEMO_VIZ_GREEN)
    {
        /* capsule: its axis is local +Y, so half height = half the segment length */
        viz_add(ctx, mid, radius, 0.5 * len, style, d);
        return;
    }
    /* other styles have no stretchable primitive: lay point markers along the segment */
    int steps = (int)(len / 0.3);
    if (steps < 1)
        steps = 1;
    if (steps > 10)
        steps = 10;
    for (int i = 0; i <= steps; ++i)
    {
        double t = (double)i / (double)steps;
        demo_viz_dot(ctx, v_add(a, v_scale(d, t)), radius, style);
    }
}

void demo_viz_surface_grid(DemoContext *ctx, DemoHeightFn f, void *fctx, double half_extent, int n, DemoVizStyle style)
{
    if (n < 2)
        return;
    for (int i = 0; i < n; ++i)
    {
        double u = -half_extent + 2.0 * half_extent * (double)i / (double)(n - 1);
        PCoreVec3 prev_z = {0, 0, 0}, prev_x = {0, 0, 0};
        int have_prev = 0;
        for (int j = 0; j < n; ++j)
        {
            double w = -half_extent + 2.0 * half_extent * (double)j / (double)(n - 1);
            PCoreVec3 pz = v3(u, f(u, w, fctx), w);   /* line of constant x */
            PCoreVec3 px = v3(w, f(w, u, fctx), u);   /* line of constant z */
            if (have_prev)
            {
                demo_viz_line(ctx, prev_z, pz, 0.008, style);
                demo_viz_line(ctx, prev_x, px, 0.008, style);
            }
            prev_z = pz;
            prev_x = px;
            have_prev = 1;
        }
    }
}

int demo_viz_beam(DemoContext *ctx, PCoreOpticsContext *opt, PCoreWorld *w, PCoreVec3 origin, PCoreVec3 dir,
                  double wavelength_nm, double intensity, DemoVizStyle style)
{
    PCoreOpticsRaySeg segs[16];
    /* 3 bounces is plenty for a mirror picture; more just multiplies markers between the mirror
       and the sail without teaching the viewer anything new */
    int n = pcore_optics_trace_beam(opt, w, origin, dir, wavelength_nm, intensity, v3(1.0, 0.0, 0.0), 3, segs, 16);
    for (int i = 0; i < n; ++i)
    {
        if (segs[i].intensity < 1e-6)
            continue;
        PCoreVec3 a = v3(segs[i].p0.x, segs[i].p0.y, segs[i].p0.z);
        PCoreVec3 b = v3(segs[i].p1.x, segs[i].p1.y, segs[i].p1.z);
        demo_viz_line(ctx, a, b, 0.014, style);
    }
    return n;
}

/* ---------- key edges ---------- */
bool demo_key_pressed_once(DemoContext *ctx, int vk)
{
    if (!ctx->host || !ctx->host->renderer || vk < 0 || vk > 255)
        return false;
    bool down = ctx->host->renderer->is_key_pressed(vk);
    bool edge = down && !ctx->key_was_down[vk];
    ctx->key_was_down[vk] = down;
    return edge;
}

/* ---------- the step wrapper ----------
   pcore_plugin publishes its stepping through host->pcore->step (it used to call it through a
   static, which made substep-accurate work impossible from a sibling plugin). The demo replaces
   that pointer with this function so every physics substep can be preceded by the addon hooks:

       for each substep:  [control once per frame]  em_step(h)  pcore_sdk_step(h, 1, 14)

   Same substep count (4) and same solver iterations (14) the pcore plugin always used, so nothing
   about the demo's feel changes; what changes is that pcore_em_step sees exactly the substep it is
   about to integrate. */
void demo_step(double dt)
{
    DemoContext *ctx = &g_ctx;
    if (!ctx->world || dt <= 0.0)
        return;

    if (ctx->scene && ctx->scene->control)
        ctx->scene->control(ctx, dt);

    demo_picker_update(ctx);

    const int sub_steps = 4;
    const double h = dt / (double)sub_steps;
    for (int i = 0; i < sub_steps; ++i)
    {
        /* continuous forces (rocket thrust) must be re-applied per substep: the kernel clears the
           force accumulators at the end of *every* substep */
        if (ctx->scene && ctx->scene->substep)
            ctx->scene->substep(ctx, h);
        if (ctx->em)
            pcore_em_step(ctx->em, h); /* one em push per physics substep: no timing drift */
        if (ctx->em2)
            pcore_em_step(ctx->em2, h);
        pcore_sdk_step(ctx->world, h, 1, 14);
    }
}
