/* ============================================================================
   demo plugin · entry point.

   Responsibilities kept here on purpose: plugin lifecycle, the stepping seam, digit
   scene switching and the generic keys. Anything scene-specific lives in
   demo_scenes_core.c / demo_scenes_wings.c; anything shared lives in demo_common.c.
   ============================================================================ */
#define WIN32_LEAN_AND_MEAN
#include <windows.h>

#include <math.h>
#include <stdio.h>
#include <stdlib.h>

#include "demo_common.h"

/* pcore_plugin's original step function, restored on unload */
static void (*g_orig_step)(double dt) = NULL;

static void install_step_hook(DemoContext *ctx)
{
    if (!ctx->host->pcore)
        return;
    if (!g_orig_step)
        g_orig_step = ctx->host->pcore->step;
    ctx->host->pcore->step = demo_step;
}

static void restore_step_hook(DemoContext *ctx)
{
    if (ctx->host && ctx->host->pcore && g_orig_step)
    {
        ctx->host->pcore->step = g_orig_step;
        g_orig_step = NULL;
    }
}

static void hud_tick(DemoContext *ctx, double dt)
{
    ctx->perf_accum_ms += dt * 1000.0;
    ctx->perf_frames++;
    if (ctx->perf_frames < 60)
        return;
    double avg = ctx->perf_accum_ms / (double)ctx->perf_frames;
    char msg[192];
    snprintf(msg, sizeof(msg), "scene [%d] %s | bodies %d | %.2f ms/frame (%.1f FPS) | contacts %d",
             (ctx->scene_index + 1) % 10, ctx->scene ? ctx->scene->name : "-", pcore_sdk_get_body_count(ctx->world),
             avg, (avg > 0.01) ? (1000.0 / avg) : 999.0, pcore_sdk_get_contact_count(ctx->world));
    demo_log(ctx, "PERF", msg);
    if (ctx->scene && ctx->scene->hud)
    {
        /* hand over the *measured* window, not "60 frames = 1 s": at 64 FPS a 60-frame window is
           0.93 s, and a rate divided by the wrong window reads 7% low (exactly what it did). */
        ctx->scene->hud(ctx, ctx->perf_accum_ms / 1000.0);
    }
    ctx->perf_accum_ms = 0.0;
    ctx->perf_frames = 0;
}

static void handle_generic_keys(DemoContext *ctx)
{
    /* digits 1..9 then 0 -> scene 0..9 */
    for (int i = 0; i < 10; ++i)
    {
        int vk = (i == 9) ? '0' : ('1' + i);
        if (demo_key_pressed_once(ctx, vk))
            demo_scene_activate(ctx, i);
    }
    if (demo_key_pressed_once(ctx, 'R') && ctx->host->on_reset_scene)
        ctx->host->on_reset_scene();

    if (demo_key_pressed_once(ctx, 'G'))
        demo_picker_toggle(ctx);

    /* T: ray down from the camera through the tracked body (kept from the old demo) */
    if (demo_key_pressed_once(ctx, 'T'))
    {
        PCoreVec3 origin = {0.0, 1.2, 0.0};
        CameraView cam;
        if (demo_camera(ctx, &cam))
            origin = (PCoreVec3){cam.eye.x, cam.eye.y, cam.eye.z};
        PCoreRayHitInfo hit;
        if (pcore_sdk_raycast(ctx->world, origin, (PCoreVec3){0.0, -1.0, 0.0}, 60.0, 0xFFFFFFFFu, &hit))
        {
            demo_log(ctx, "RAY", "hit body %d / plane %d at %.3f m, point (%.2f, %.2f, %.2f), normal (%.2f, %.2f, %.2f)",
                     hit.body_id, hit.plane_id, hit.distance, hit.point.x, hit.point.y, hit.point.z, hit.normal.x,
                     hit.normal.y, hit.normal.z);
        }
        else
        {
            demo_log(ctx, "RAY", "no hit from (%.2f, %.2f, %.2f)", origin.x, origin.y, origin.z);
        }
    }

    /* V / B: slot recycling probes */
    if (demo_key_pressed_once(ctx, 'V'))
    {
        int total = pcore_sdk_get_body_count(ctx->world);
        for (int id = total - 1; id >= 1; --id)
        {
            if (pcore_sdk_get_mass(ctx->world, id) > 0.0 && pcore_sdk_remove_body(ctx->world, id))
            {
                demo_log(ctx, "POOL", "removed body %d -> slot recycled", id);
                break;
            }
        }
    }
    if (demo_key_pressed_once(ctx, 'B'))
    {
        int id = demo_spawn_sphere(ctx, (PCoreVec3){0.0, 12.0, 0.0}, 0.3, demo_find_mat(ctx, "rubber"), false);
        demo_log(ctx, "POOL", "spawned sphere at body_id %d (slots %d)", id, pcore_sdk_get_body_count(ctx->world));
    }
}

static bool on_load(BaseHost *host)
{
    DemoContext *ctx = demo_ctx();
    if (!demo_init(host))
        return false;
    host->on_reset_scene = NULL;
    install_step_hook(ctx);
    /* Dev aid: PCORE_DEMO_SCENE=<0..9> boots straight into a scene (handy when the window has no
       focus and the keys cannot be sent to it). */
    {
        const char *env = getenv("PCORE_DEMO_SCENE");
        int start = env ? atoi(env) : 0;
        if (start < 0 || start > 9)
            start = 0;
        demo_scene_activate(ctx, start);
    }
    demo_log(ctx, "DEMO", "1..9 / 0 select a scene, R resets, G grabs (Z/X pulls), T raycasts, V/B cycle slots");
    return true;
}

static void on_update(BaseHost *host, double dt)
{
    DemoContext *ctx = demo_ctx();
    (void)host;
    if (!ctx->world)
        return;
    hud_tick(ctx, dt);
    handle_generic_keys(ctx);
}

static void on_unload(BaseHost *host)
{
    DemoContext *ctx = demo_ctx();
    restore_step_hook(ctx);
    demo_shutdown(host);
}

static PluginDescriptor g_desc = {"demo", "pcore", on_load, on_update, on_unload};
PLUGIN_EXPORT PluginDescriptor *get_plugin_descriptor(void) { return &g_desc; }
