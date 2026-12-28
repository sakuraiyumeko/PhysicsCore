/* ============================================================================
   demo plugin smoke test (headless).

   The demo is a graphics plugin, but nothing in it needs a window: it talks to the host
   through base_api.h only. This harness supplies a fake host (a step pointer, a scripted
   keyboard, a fixed camera, printf logging), then drives every scene for a few hundred
   physics steps and checks that

     - every scene builds a non-empty world and never produces NaN / inf positions,
     - the em / optics wing contexts exist exactly where the scene needs them,
     - switching scenes destroys the previous wing contexts and shape handles (heap ledger),
     - the 3D picker really casts a ray, builds a soft joint and drags a body,
     - V / B / T / R do not corrupt anything.

   Build: see tests/README.md (needs the demo sources + the whole pcore library).
   ============================================================================ */
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "base_api.h"
#include "demo_common.h"
#include "pcore_api.h"
#include "pcore_em_api.h"
#include "pcore_optics_api.h"

/* the plugin export entry point (declared in base_api.h as a typedef only) */
PluginDescriptor *get_plugin_descriptor(void);

/* ---------- heap ledger ---------- */
extern void *__real_malloc(size_t);
extern void *__real_calloc(size_t, size_t);
extern void *__real_realloc(void *, size_t);
extern void __real_free(void *);

#define LEDGER_SLOTS (1u << 14)
typedef struct
{
    void *p;
    size_t n;
} LedgerEntry;
static LedgerEntry g_ledger[LEDGER_SLOTS];
static size_t g_live_blocks = 0;
static size_t g_live_bytes = 0;

static size_t ledger_hash(void *p) { return (size_t)(((uintptr_t)p >> 4) * 2654435761u) & (LEDGER_SLOTS - 1); }

static void ledger_add(void *p, size_t n)
{
    if (!p)
        return;
    size_t i = ledger_hash(p);
    for (size_t k = 0; k < LEDGER_SLOTS; ++k)
    {
        size_t idx = (i + k) & (LEDGER_SLOTS - 1);
        if (g_ledger[idx].p == NULL)
        {
            g_ledger[idx].p = p;
            g_ledger[idx].n = n;
            g_live_blocks++;
            g_live_bytes += n;
            return;
        }
        if (g_ledger[idx].p == p)
        {
            g_live_bytes -= g_ledger[idx].n;
            g_ledger[idx].n = n;
            g_live_bytes += n;
            return;
        }
    }
    fprintf(stderr, "[ledger] overflow\n");
    abort();
}

static int ledger_remove(void *p)
{
    if (!p)
        return 1;
    size_t i = ledger_hash(p);
    for (size_t k = 0; k < LEDGER_SLOTS; ++k)
    {
        size_t idx = (i + k) & (LEDGER_SLOTS - 1);
        if (g_ledger[idx].p == p)
        {
            g_live_bytes -= g_ledger[idx].n;
            g_ledger[idx].p = NULL;
            g_ledger[idx].n = 0;
            g_live_blocks--;
            return 1;
        }
        if (g_ledger[idx].p == NULL)
            return 0;
    }
    return 0;
}

void *__wrap_malloc(size_t n)
{
    void *p = __real_malloc(n);
    if (p)
        ledger_add(p, n);
    return p;
}
void *__wrap_calloc(size_t a, size_t b)
{
    void *p = __real_calloc(a, b);
    if (p)
        ledger_add(p, a * b);
    return p;
}
void *__wrap_realloc(void *old, size_t n)
{
    void *p = __real_realloc(old, n);
    if (p)
    {
        ledger_remove(old);
        ledger_add(p, n);
    }
    return p;
}
void __wrap_free(void *p)
{
    if (p && !ledger_remove(p))
    {
        fprintf(stderr, "[ledger] unknown free %p\n", p);
        abort();
    }
    __real_free(p);
}

/* ---------- harness ---------- */
static int g_fail = 0;
static int g_pass = 0;
static void check(const char *name, int ok, const char *detail)
{
    printf("%-58s %s  %s\n", name, ok ? "PASS" : "FAIL", detail ? detail : "");
    if (ok)
        g_pass++;
    else
        g_fail++;
}

static bool g_keys[256];
static int g_step_calls = 0;
static CameraView g_cam;

static int g_verbose = 0;
static void host_log(const char *tag, const char *msg)
{
    /* quiet by default; DEMO_VERBOSE=1 prints everything (CHK/PERF/WING), 2 prints only the checks */
    if (g_verbose >= 2 && strstr(msg, "CHK") == NULL && strstr(tag, "CHK") == NULL)
        return;
    if (g_verbose)
        printf("  [%s] %s\n", tag, msg);
    (void)msg;
}

static void fake_step(double dt) { (void)dt; g_step_calls++; }

static int fake_render_bodies(RenderBodyDesc *out, int max) { (void)out; (void)max; return 0; }
static bool fake_body_transform(int id, BaseVec3 *p, BaseQuat *q) { (void)id; (void)p; (void)q; return false; }
static bool fake_is_open(void) { return true; }
static void fake_begin(const CameraView *c) { (void)c; }
static void fake_grid(void) {}
static void fake_body(const RenderBodyDesc *b) { (void)b; }
static void fake_end(void) {}
static bool fake_key(int vk) { return (vk >= 0 && vk < 256) ? g_keys[vk] : false; }
static void fake_update_player(double dt, CameraView *out)
{
    (void)dt;
    *out = g_cam;
}

static PCoreService g_pcore_srv = {fake_step, fake_render_bodies, fake_body_transform};
static RendererService g_render_srv = {fake_is_open, fake_begin, fake_grid, fake_body, fake_end, fake_key};
static PlayerService g_player_srv = {fake_update_player};
static BaseHost g_host;

static PluginDescriptor *g_desc = NULL;

/* one frame exactly like base_main: step first (pcore's on_update), then the plugin hooks */
static void frame(double dt)
{
    if (g_host.pcore && g_host.pcore->step)
        g_host.pcore->step(dt);
    if (g_desc && g_desc->on_update)
        g_desc->on_update(&g_host, dt);
}

static void tap(int vk)
{
    g_keys[vk] = true;
    frame(1.0 / 60.0);
    g_keys[vk] = false;
    frame(1.0 / 60.0);
}

/* pcore_sdk_get_transform only range-checks the id, so liveness goes through the render query */
static bool body_alive(PCoreWorld *w, int id)
{
    return pcore_sdk_get_body_render_data(w, id, NULL, NULL, NULL, NULL);
}

static int live_bodies(PCoreWorld *w)
{
    int n = pcore_sdk_get_body_count(w);
    int live = 0;
    for (int i = 0; i < n; ++i)
        if (body_alive(w, i))
            live++;
    return live;
}

static bool world_finite(PCoreWorld *w)
{
    int n = pcore_sdk_get_body_count(w);
    for (int i = 0; i < n; ++i)
    {
        PCoreVec3 p;
        PCoreQuat q;
        if (!pcore_sdk_get_transform(w, i, &p, &q))
            continue;
        if (!isfinite(p.x) || !isfinite(p.y) || !isfinite(p.z))
            return false;
    }
    return true;
}

int main(void)
{
    printf("======== demo plugin smoke (headless) ========\n");
    {
        const char *v = getenv("DEMO_VERBOSE");
        g_verbose = v ? atoi(v) : 0;
    }
    fflush(stdout);
    const size_t base_blocks = g_live_blocks;
    const size_t base_bytes = g_live_bytes;

    memset(&g_host, 0, sizeof(g_host));
    memset(&g_cam, 0, sizeof(g_cam));
    g_cam.valid = true;
    g_cam.eye = (BaseVec3){0.0, 6.0, -14.0};
    g_cam.target = (BaseVec3){0.0, 2.0, 0.0};
    g_cam.up = (BaseVec3){0.0, 1.0, 0.0};
    g_cam.fov_deg = 55.0;
    g_host.pcore = &g_pcore_srv;
    g_host.renderer = &g_render_srv;
    g_host.player = &g_player_srv;
    g_host.log_info = host_log;
    g_host.tracked_body_id = -1;

    g_desc = get_plugin_descriptor();
    check("plugin: descriptor exposes the three callbacks", g_desc && g_desc->on_load && g_desc->on_update &&
                                                               g_desc->on_unload,
          g_desc ? "load/update/unload" : "NULL descriptor");
    check("plugin: name is 'demo' and it depends on 'pcore'",
          g_desc && !strcmp(g_desc->name, "demo") && !strcmp(g_desc->parent_name, "pcore"), "demo <- pcore");

    bool loaded = g_desc->on_load(&g_host);
    DemoContext *ctx = demo_ctx();
    check("plugin: on_load builds a world and hooks the step pointer",
          loaded && ctx->world && g_host.world_ctx == (void *)ctx->world && g_host.pcore->step != fake_step,
          "world_ctx published, pcore->step replaced");

    /* ---------- every scene ---------- */
    const int key_for_scene[10] = {'1', '2', '3', '4', '5', '6', '7', '8', '9', '0'};
    for (int s = 0; s < 10; ++s)
    {
        char buf[256];
        tap(key_for_scene[s]);
        int bodies = pcore_sdk_get_body_count(ctx->world);
        bool want_em = (s == 7); /* scene 8: charges in em, magnets in em2 */
        bool want_optics = (s == 8 || s == 9);
        int bad = 0;
        for (int f = 0; f < 240; ++f)
        {
            frame(1.0 / 60.0);
            if ((f % 20) == 0 && !world_finite(ctx->world))
                bad = 1;
        }
        int steps = g_step_calls;
        snprintf(buf, sizeof(buf), "scene %d '%s': %d bodies, em=%d optics=%d, %d frames", (s + 1) % 10,
                 ctx->scene ? ctx->scene->name : "?", bodies, ctx->em != NULL, ctx->optics != NULL, steps);
        check("scene: builds, runs and stays finite", ctx->scene_index == s && bodies > 0 && !bad &&
                                                         (ctx->em != NULL) == want_em &&
                                                         (ctx->em2 != NULL) == want_em &&
                                                         (ctx->optics != NULL) == want_optics,
              buf);
        /* the world must keep a sane body count (no runaway spawning) */
        snprintf(buf, sizeof(buf), "%d bodies after 240 frames", pcore_sdk_get_body_count(ctx->world));
        check("scene: body count stays inside the pool (marker reuse, no runaway spawning)",
              pcore_sdk_get_body_count(ctx->world) < 600, buf);
    }

    /* ---------- scene 5 must actually lift off, scene 8 must actually gyrate ---------- */
    {
        tap('5');
        PCoreVec3 p0 = {0, 0, 0};
        PCoreQuat q0;
        pcore_sdk_get_transform(ctx->world, ctx->rocket_id, &p0, &q0);
        for (int f = 0; f < 180; ++f)
            frame(1.0 / 60.0);
        PCoreVec3 p1 = {0, 0, 0};
        PCoreQuat q1;
        pcore_sdk_get_transform(ctx->world, ctx->rocket_id, &p1, &q1);
        char buf[256];
        snprintf(buf, sizeof(buf), "rocket climbed %.2f m in 3 s, mass %.2f kg, fuel %.2f", p1.y - p0.y,
                 pcore_sdk_get_mass(ctx->world, ctx->rocket_id), ctx->rocket_fuel);
        check("scene 5: the rocket really lifts off (thrust/weight > 1)", p1.y - p0.y > 3.0, buf);

        tap('8');
        /* sample the charge velocity twice, one second apart, and compare the swept angle with qB/m */
        int probe = (int)ctx->diag[2];
        PCoreVec3 v0;
        pcore_sdk_get_velocity(ctx->world, probe, &v0, NULL);
        double speed0 = sqrt(v0.x * v0.x + v0.y * v0.y + v0.z * v0.z);
        double a0 = atan2(v0.z, v0.x);
        for (int f = 0; f < 60; ++f)
            frame(1.0 / 60.0);
        PCoreVec3 v1;
        pcore_sdk_get_velocity(ctx->world, probe, &v1, NULL);
        double speed1 = sqrt(v1.x * v1.x + v1.y * v1.y + v1.z * v1.z);
        double a1 = atan2(v1.z, v1.x);
        double swept = a1 - a0;
        while (swept > 3.14159265358979323846)
            swept -= 2.0 * 3.14159265358979323846;
        while (swept < -3.14159265358979323846)
            swept += 2.0 * 3.14159265358979323846;
        snprintf(buf, sizeof(buf), "|v| %.4f -> %.4f (constant), swept %.3f rad/s vs qB/m = 1.600", speed0, speed1,
                 fabs(swept));
        check("scene 8: the charge circles at qB/m and keeps its speed", fabs(speed1 - speed0) < 1e-9 &&
                                                                         fabs(fabs(swept) - 1.6) < 0.12,
              buf);

        /* The magnets must not rotate: in a pure dipole setup every field is parallel to their
           moments, so any spin at all means something else is torquing them. Measured before the
           two-context split: the outermost magnet was driven to 50 rad/s by the charges' rotating
           Biot-Savart field (an induction motor at the demo's exaggerated mu0/4pi). */
        double worst_spin = 0.0;
        int magnets_seen = 0;
        for (int i = 8; i < 12; ++i)
        {
            PCoreVec3 lin, ang;
            if (!pcore_sdk_get_velocity(ctx->world, (int)ctx->diag[i], &lin, &ang))
                continue;
            double w = sqrt(ang.x * ang.x + ang.y * ang.y + ang.z * ang.z);
            if (w > worst_spin)
                worst_spin = w;
            magnets_seen++;
        }
        snprintf(buf, sizeof(buf), "%d magnets tracked, worst |omega| = %.2e rad/s (must be 0)", magnets_seen,
                 worst_spin);
        check("scene 8: the permanent magnets never spin up", magnets_seen == 4 && worst_spin < 1e-9, buf);
    }

    /* ---------- picker on the zero-g plate ---------- */
    tap('4'); /* Dzhanibekov: one dynamic plate at (0,3,0) */
    {
        g_cam.eye = (BaseVec3){0.0, 3.0, -8.0};
        g_cam.target = (BaseVec3){0.0, 3.0, 0.0};
        for (int f = 0; f < 10; ++f)
            frame(1.0 / 60.0);
        int before = ctx->tracked_id;
        tap('G');
        int grabbed = ctx->pick.active;
        int anchor = ctx->pick.anchor_id;
        int joint = ctx->pick.joint_id;
        PCoreVec3 p0 = {0, 0, 0};
        PCoreQuat q0;
        pcore_sdk_get_transform(ctx->world, ctx->pick.body_id, &p0, &q0);
        /* drag: pull the camera back and let the spring follow */
        g_cam.eye = (BaseVec3){0.0, 6.0, -20.0};
        g_cam.target = (BaseVec3){0.0, 3.0, 0.0};
        for (int f = 0; f < 120; ++f)
            frame(1.0 / 60.0);
        PCoreVec3 p1 = {0, 0, 0};
        PCoreQuat q1;
        pcore_sdk_get_transform(ctx->world, ctx->pick.body_id, &p1, &q1); /* the id stays valid while grabbed */
        int anchor_alive = pcore_sdk_get_transform(ctx->world, anchor, NULL, NULL) ? 1 : 0;
        char buf[256];
        double moved = sqrt((p1.x - p0.x) * (p1.x - p0.x) + (p1.y - p0.y) * (p1.y - p0.y) +
                            (p1.z - p0.z) * (p1.z - p0.z));
        snprintf(buf, sizeof(buf), "grabbed tracked body %d -> %d, anchor %d joint %d, moved %.3f m", before,
                 ctx->pick.body_id, anchor, joint, moved);
        check("picker: G casts the camera ray, builds the anchor + soft joint and drags the body",
              grabbed && anchor_alive && moved > 0.2, buf);
        tap('G');
        snprintf(buf, sizeof(buf), "active=%d anchor=%d", ctx->pick.active, ctx->pick.anchor_id);
        check("picker: releasing G removes the joint and the anchor", !ctx->pick.active && !body_alive(ctx->world, anchor),
              buf);
    }

    /* ---------- generic keys ---------- */
    {
        /* body_count is the slot high-water mark, so count *live* bodies instead: slot recycling
           is exactly what makes the raw count stay flat */
        int before = live_bodies(ctx->world);
        tap('B');
        int spawned = live_bodies(ctx->world);
        tap('V');
        int removed = live_bodies(ctx->world);
        char buf[200];
        snprintf(buf, sizeof(buf), "live bodies %d -> spawn %d -> remove %d (slots %d)", before, spawned, removed,
                 pcore_sdk_get_body_count(ctx->world));
        check("keys: B spawns a body and V recycles one", spawned == before + 1 && removed == spawned - 1, buf);
        tap('T'); /* raycast log only: must not crash */
        tap('R'); /* reset the current scene */
        check("keys: T (raycast) and R (reset) run without breaking the world",
              pcore_sdk_get_body_count(ctx->world) > 0 && world_finite(ctx->world), "world still finite");
    }

    /* ---------- switching scenes must free the wing contexts ---------- */
    {
        size_t blocks_at_optics = 0;
        tap('9'); /* mirror scene: optics context alive */
        blocks_at_optics = g_live_blocks;
        tap('1'); /* back to a core scene: optics must be destroyed */
        char buf[200];
        snprintf(buf, sizeof(buf), "optics scene %lu blocks -> core scene %lu blocks, optics=%d", (unsigned long)blocks_at_optics,
                 (unsigned long)g_live_blocks, ctx->optics != NULL);
        check("lifecycle: switching away from a wing scene destroys its addon context",
              ctx->optics == NULL && ctx->em == NULL && g_live_blocks < blocks_at_optics, buf);
    }

    /* ---------- unload ---------- */
    g_desc->on_unload(&g_host);
    char buf[200];
    snprintf(buf, sizeof(buf), "live blocks %lu (baseline %lu), live bytes %ld (baseline %ld)",
             (unsigned long)g_live_blocks, (unsigned long)base_blocks, (long)g_live_bytes, (long)base_bytes);
    check("unload: every engine block released (world + shapes + addons)", g_live_blocks == base_blocks &&
                                                                              g_live_bytes == base_bytes,
          buf);
    check("unload: the step pointer is restored", g_host.pcore->step == fake_step, "pcore->step back to the host");

    printf("\npassed %d, failed %d\n", g_pass, g_fail);
    return g_fail == 0 ? 0 : 1;
}
