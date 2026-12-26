#include "base_api.h"
#include "pcore_api.h"
#include <stddef.h>

static BaseHost *g_host = NULL;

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
    int n = (total < max_count) ? total : max_count;
    int out_idx = 0;

    for (int i = 0; i < n; ++i)
    {
        int shape = 0;
        PCoreVec3 pos = {0}, ext = {0};
        PCoreQuat rot = {1, 0, 0, 0};
        // 已销毁回收的空槽位或静态 Mesh（shape == 3）跳过盒子渲染
        if (!pcore_sdk_get_body_render_data(w, i, &shape, &pos, &rot, &ext) || shape == 3)
            continue;

        RenderBodyDesc *dst = &out_buf[out_idx++];
        dst->shape = shape;
        dst->pos = (BaseVec3){pos.x, pos.y, pos.z};
        dst->rot = (BaseQuat){rot.w, rot.x, rot.y, rot.z};
        dst->half_ext = (BaseVec3){ext.x, ext.y, ext.z};

        if (shape == 0)
        {
            dst->color[0] = (i == tracked) ? 0.20f : 0.95f;
            dst->color[1] = (i == tracked) ? 0.95f : 0.30f;
            dst->color[2] = (i == tracked) ? 0.85f : 0.30f;
        }
        else if (shape == 2)
        {
            dst->color[0] = (i == tracked) ? 0.95f : 0.40f;
            dst->color[1] = (i == tracked) ? 0.55f : 0.90f;
            dst->color[2] = 0.65f;
        }
        else
        {
            dst->color[0] = (i == tracked) ? 0.95f : 0.90f;
            dst->color[1] = (i == tracked) ? 0.45f : 0.70f;
            dst->color[2] = 0.25f;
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

static void on_update(BaseHost *host, double dt)
{
    (void)host;
    srv_step(dt);
}

static void on_unload(BaseHost *host)
{
    (void)host;
    g_host = NULL;
}

static PluginDescriptor g_desc = {"pcore", "base", on_load, on_update, on_unload};
PLUGIN_EXPORT PluginDescriptor *get_plugin_descriptor(void) { return &g_desc; }
