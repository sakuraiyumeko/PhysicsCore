#include "base_api.h"
#include <stddef.h>
static BaseHost *g_host = NULL;
static void update_object_cam(double dt, CameraView *out_cam)
{
    (void)dt;
    if (!g_host || !g_host->pcore || !out_cam)
        return;
    int target_id = (g_host->tracked_body_id >= 0) ? g_host->tracked_body_id : 0;
    BaseVec3 box_pos = {0, 2, 0};
    BaseQuat box_rot = {1, 0, 0, 0};
    g_host->pcore->get_body_transform(target_id, &box_pos, &box_rot);
    out_cam->valid = true;
    out_cam->eye = (BaseVec3){box_pos.x - 3.5, box_pos.y + 2.0, box_pos.z + 5.0};
    out_cam->target = box_pos;
    out_cam->up = (BaseVec3){0.0, 1.0, 0.0};
    out_cam->fov_deg = 65.0;
}
static PlayerService g_obj_cam_srv = {update_object_cam};
static bool on_load(BaseHost *host)
{
    g_host = host;
    return true;
}
static void on_update(BaseHost *host, double dt)
{
    (void)dt;
    if (!host)
        return;
    if (host->active_camera_mode == 1)
    {
        host->player = &g_obj_cam_srv;
    }
}
static void on_unload(BaseHost *host)
{
    (void)host;
    g_host = NULL;
}
static PluginDescriptor g_desc = {"object_camera", "renderer", on_load, on_update, on_unload};
PLUGIN_EXPORT PluginDescriptor *get_plugin_descriptor(void) { return &g_desc; }
