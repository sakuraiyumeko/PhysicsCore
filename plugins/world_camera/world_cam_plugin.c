#include "base_api.h"
#include <math.h>
static double g_yaw = 0.0, g_pitch = -0.35;
static BaseVec3 g_eye = {0.0, 6.0, 14.0};
static bool g_space_lock = false, g_r_lock = false;
static void render_scene(BaseHost *host, const CameraView *view)
{
    RenderBodyDesc bodies[128];
    int count = host->pcore->get_render_bodies(bodies, 128);
    host->renderer->begin_frame(view);
    host->renderer->draw_grid();
    for (int i = 0; i < count; ++i)
    {
        host->renderer->draw_body(&bodies[i]);
    }
    host->renderer->end_frame();
}
static bool on_load(BaseHost *host)
{
    (void)host;
    return true;
}
static void on_update(BaseHost *host, double dt)
{
    if (!host->renderer || !host->pcore)
        return;
    // 全局交互：按 R 重置物理世界
    bool r_down = host->renderer->is_key_pressed('R');
    if (r_down && !g_r_lock)
        host->pcore->reset_demo();
    g_r_lock = r_down;
    // 仅当当前激活摄像机为 world_camera (0) 时接管视角与渲染
    if (host->active_camera_mode != 0)
        return;
    double rot_spd = 1.8 * dt, move_spd = 9.0 * dt;
    if (host->renderer->is_key_pressed(0x25))
        g_yaw -= rot_spd; // Left
    if (host->renderer->is_key_pressed(0x27))
        g_yaw += rot_spd; // Right
    if (host->renderer->is_key_pressed(0x26))
        g_pitch += rot_spd; // Up
    if (host->renderer->is_key_pressed(0x28))
        g_pitch -= rot_spd; // Down
    BaseVec3 fwd = {sin(g_yaw) * cos(g_pitch), sin(g_pitch), -cos(g_yaw) * cos(g_pitch)};
    BaseVec3 right = {cos(g_yaw), 0.0, sin(g_yaw)};
    if (host->renderer->is_key_pressed('W'))
    {
        g_eye.x += fwd.x * move_spd;
        g_eye.y += fwd.y * move_spd;
        g_eye.z += fwd.z * move_spd;
    }
    if (host->renderer->is_key_pressed('S'))
    {
        g_eye.x -= fwd.x * move_spd;
        g_eye.y -= fwd.y * move_spd;
        g_eye.z -= fwd.z * move_spd;
    }
    if (host->renderer->is_key_pressed('A'))
    {
        g_eye.x -= right.x * move_spd;
        g_eye.z -= right.z * move_spd;
    }
    if (host->renderer->is_key_pressed('D'))
    {
        g_eye.x += right.x * move_spd;
        g_eye.z += right.z * move_spd;
    }
    // 按空格键朝准星方向给所有物体施加脉冲冲量！
    bool sp_down = host->renderer->is_key_pressed(0x20);
    if (sp_down && !g_space_lock)
        host->pcore->shoot_impulse(g_eye, fwd, 12.0);
    g_space_lock = sp_down;
    CameraView view = {
        true, g_eye, {g_eye.x + fwd.x, g_eye.y + fwd.y, g_eye.z + fwd.z}, {0.0, 1.0, 0.0}, 60.0};
    render_scene(host, &view);
}
static PluginDescriptor g_desc = {"world_camera", "renderer", on_load, on_update, NULL};

PLUGIN_EXPORT PluginDescriptor *get_plugin_descriptor(void) { return &g_desc; }
