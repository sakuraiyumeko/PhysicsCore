#include "base_api.h"
#include "pcore_api.h"
#include "pcore_debug_draw.h" /* pure-function edge table: no world access, no allocation */
#include <math.h>
#include <stddef.h>
#include <string.h>

#define PCORE_RENDER_MAX_PARTS 16

/* ---------------------------------------------------------------------------
   View wireframe edge-table cache (**on the render-bridge side**, the kernel keeps none)
   Before commit 3 the edge table lived in PCoreWorld.debug_edges[], so a render query wrote back into the world;
   now that pcore_debug_build_convex_edges() is a pure function, keep a small table keyed by "vertex stream pointer":
   a shape asset's vertex pointer is stable, so the pointer is the key and a hit skips the O(n^4) face enumeration.
   --------------------------------------------------------------------------- */
#define EDGE_CACHE_SLOTS 64
#define EDGE_MAX_PER_PART 128 /* hull caps at 24 vertices, at most 3F-6 edges, 128 is plenty */

typedef struct
{
    const double *points;
    int point_count;
    int edge_count;
    int edges[2 * EDGE_MAX_PER_PART];
} EdgeCacheSlot;

static EdgeCacheSlot g_edge_cache[EDGE_CACHE_SLOTS];

static const int *render_edges_for(const PCoreRenderPart *pr, int *out_edge_count)
{
    *out_edge_count = 0;
    if (!pr || !pr->points || pr->point_count < 4)
        return NULL;
    for (int i = 0; i < EDGE_CACHE_SLOTS; ++i)
    {
        if (g_edge_cache[i].points == pr->points)
        {
            *out_edge_count = g_edge_cache[i].edge_count;
            return g_edge_cache[i].edge_count > 0 ? g_edge_cache[i].edges : NULL;
        }
    }
    /* Find an empty slot (first time this shape shows up); if full, overwrite slot 0, worst case is one extra recompute */
    int slot = 0;
    for (int i = 0; i < EDGE_CACHE_SLOTS; ++i)
    {
        if (!g_edge_cache[i].points)
        {
            slot = i;
            break;
        }
    }
    EdgeCacheSlot *dst = &g_edge_cache[slot];
    dst->points = pr->points;
    dst->point_count = pr->point_count;
    dst->edge_count = pcore_debug_build_convex_edges(pr->points, pr->point_count, dst->edges, EDGE_MAX_PER_PART);
    *out_edge_count = dst->edge_count;
    return dst->edge_count > 0 ? dst->edges : NULL;
}

static BaseHost *g_host = NULL;

static void quat_rotate(BaseQuat q, double x, double y, double z, double *out_x, double *out_y, double *out_z)
{
    /* v' = v + 2w(q x v) + 2 q x (q x v) */
    double qx = q.x, qy = q.y, qz = q.z, qw = q.w;
    double cx = qy * z - qz * y;
    double cy = qz * x - qx * z;
    double cz = qx * y - qy * x;
    double ccx = qy * cz - qz * cy;
    double ccy = qz * cx - qx * cz;
    double ccz = qx * cy - qy * cx;
    *out_x = x + 2.0 * (qw * cx + ccx);
    *out_y = y + 2.0 * (qw * cy + ccy);
    *out_z = z + 2.0 * (qw * cz + ccz);
}

/* Hue per sub-part index for compounds, so the eye can tell which part is which */
static void part_color(int part_idx, float out[3])
{
    double h = fmod(0.08 + 0.17 * (double)part_idx, 1.0);
    double s = 0.62;
    double v = 0.95;
    double i = floor(h * 6.0);
    double f = h * 6.0 - i;
    double p = v * (1.0 - s);
    double q = v * (1.0 - s * f);
    double t = v * (1.0 - s * (1.0 - f));
    double r = v, g = t, b = p;
    switch (((int)i) % 6)
    {
    case 0: r = v; g = t; b = p; break;
    case 1: r = q; g = v; b = p; break;
    case 2: r = p; g = v; b = t; break;
    case 3: r = p; g = q; b = v; break;
    case 4: r = t; g = p; b = v; break;
    default: r = v; g = p; b = q; break;
    }
    out[0] = (float)r;
    out[1] = (float)g;
    out[2] = (float)b;
}

static PCoreWorld *get_world(void)
{
    return (g_host && g_host->world_ctx) ? (PCoreWorld *)g_host->world_ctx : NULL;
}

static void srv_step(double dt)
{
    PCoreWorld *w = get_world();
    if (w)
        pcore_sdk_step(w, dt, 4, 14);
}

static int srv_get_render_bodies(RenderBodyDesc *out_buf, int max_count)
{
    PCoreWorld *w = get_world();
    if (!w)
        return 0;
    int tracked = g_host ? g_host->tracked_body_id : -1;
    int total = pcore_sdk_get_body_count(w);
    int out_idx = 0;

    for (int i = 0; i < total && out_idx < max_count; ++i)
    {
        int shape = 0;
        PCoreVec3 pos = {0, 0, 0}, ext = {0, 0, 0};
        PCoreQuat rot = {1, 0, 0, 0};
        /* Skip recycled empty slots and static Mesh bodies (shape == 3) */
        if (!pcore_sdk_get_body_render_data(w, i, &shape, &pos, &rot, &ext) || shape == 3)
            continue;

        PCoreRenderPart parts[PCORE_RENDER_MAX_PARTS];
        int part_count = pcore_sdk_get_body_render_parts(w, i, parts, PCORE_RENDER_MAX_PARTS);
        if (part_count <= 0)
            continue;

        bool is_compound = (shape == 5);
        for (int p = 0; p < part_count && out_idx < max_count; ++p)
        {
            const PCoreRenderPart *pr = &parts[p];
            RenderBodyDesc *dst = &out_buf[out_idx++];
            dst->shape = pr->shape;
            dst->rot = (BaseQuat){rot.w, rot.x, rot.y, rot.z};
            dst->half_ext = (BaseVec3){pr->half_ext.x, pr->half_ext.y, pr->half_ext.z};
            dst->points = pr->points;
            dst->point_count = pr->point_count;
            dst->edges = render_edges_for(pr, &dst->edge_count); /* the kernel no longer supplies it, compute it here */

            if (is_compound)
            {
                double wx, wy, wz;
                quat_rotate(dst->rot, pr->local_pos.x, pr->local_pos.y, pr->local_pos.z, &wx, &wy, &wz);
                dst->pos = (BaseVec3){pos.x + wx, pos.y + wy, pos.z + wz};
                part_color(p, dst->color);
            }
            else
            {
                dst->pos = (BaseVec3){pos.x, pos.y, pos.z};
                if (pr->shape == 0)
                {
                    dst->color[0] = (i == tracked) ? 0.20f : 0.95f;
                    dst->color[1] = (i == tracked) ? 0.95f : 0.30f;
                    dst->color[2] = (i == tracked) ? 0.85f : 0.30f;
                }
                else if (pr->shape == 2)
                {
                    dst->color[0] = (i == tracked) ? 0.95f : 0.40f;
                    dst->color[1] = (i == tracked) ? 0.55f : 0.90f;
                    dst->color[2] = 0.65f;
                }
                else if (pr->shape == 4)
                {
                    dst->color[0] = (i == tracked) ? 1.00f : 0.35f;
                    dst->color[1] = (i == tracked) ? 0.60f : 0.85f;
                    dst->color[2] = 0.95f;
                }
                else
                {
                    dst->color[0] = (i == tracked) ? 0.95f : 0.90f;
                    dst->color[1] = (i == tracked) ? 0.45f : 0.70f;
                    dst->color[2] = 0.25f;
                }
            }
        }
    }
    return out_idx;
}

static bool srv_get_body_transform(int body_id, BaseVec3 *out_pos, BaseQuat *out_rot)
{
    PCoreWorld *w = get_world();
    if (!w)
        return false;
    PCoreVec3 pos;
    PCoreQuat rot;
    if (!pcore_sdk_get_transform(w, body_id, &pos, &rot))
        return false;
    *out_pos = (BaseVec3){pos.x, pos.y, pos.z};
    *out_rot = (BaseQuat){rot.w, rot.x, rot.y, rot.z};
    return true;
}

static PCoreService g_pcore_srv = {
    srv_step,
    srv_get_render_bodies,
    srv_get_body_transform};

static bool on_load(BaseHost *host)
{
    g_host = host;
    host->pcore = &g_pcore_srv;
    return true;
}

/* The step used to be called directly here, which made it impossible for a sibling plugin to
   interleave per-substep work (addons/em needs pcore_em_step before every substep). Routing it
   through the published service pointer gives exactly one official seam, and behaviour is
   unchanged when nothing overrides it. */
static void on_update(BaseHost *host, double dt)
{
    if (host && host->pcore && host->pcore->step)
        host->pcore->step(dt);
    else
        srv_step(dt);
}

static void on_unload(BaseHost *host)
{
    (void)host;
    g_host = NULL;
}

static PluginDescriptor g_desc = {"pcore", "base", on_load, on_update, on_unload};
PLUGIN_EXPORT PluginDescriptor *get_plugin_descriptor(void) { return &g_desc; }
