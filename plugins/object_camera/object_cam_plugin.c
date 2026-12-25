#include "base_api.h"
#include <stddef.h>

static bool on_load(BaseHost *host)
{
    (void)host;
    return true;
}
static void on_update(BaseHost *host, double dt)
{
    (void)dt;
    if (host->active_camera_mode != 1 || !host->renderer || !host->pcore)
        return;
    // 追踪 0 号核心木板（g_tracked_box = 0），实时跟随物体飞行与翻滚！
    BaseVec3 box_pos = {0, 2, 0};
    BaseQuat box_rot = {1, 0, 0, 0};
    host->pcore->get_body_transform(0, &box_pos, &box_rot);
    CameraView view = {
        true,
        {box_pos.x - 3.5, box_pos.y + 2.0, box_pos.z + 5.0},
        box_pos,
        {0.0, 1.0, 0.0},
        65.0};
    RenderBodyDesc bodies[128];
    int count = host->pcore->get_render_bodies(bodies, 128);
    host->renderer->begin_frame(&view);
    host->renderer->draw_grid();
    for (int i = 0; i < count; ++i)
    {
        host->renderer->draw_body(&bodies[i]);
    }
    host->renderer->end_frame();
}
static PluginDescriptor g_desc = {"object_camera", "renderer", on_load, on_update, NULL};
PLUGIN_EXPORT PluginDescriptor *get_plugin_descriptor(void) { return &g_desc; }
