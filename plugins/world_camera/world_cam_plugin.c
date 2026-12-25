#include "base_api.h"
#include <math.h>
static BaseHost* g_host = NULL;
static double g_cam_x = 0.0;
static double g_cam_y = 5.0;
static double g_cam_z = 14.0;
static double g_yaw = 0.0;
static double g_pitch = -0.25;
static void update_world_cam(double dt, CameraView* out_cam) {
if (!g_host || !g_host->renderer || !out_cam) return;
RendererService* r = g_host->renderer;
if (g_host->active_camera_mode != 0) return;
double rot_speed = 1.6 * dt;
if (r->is_key_pressed(0x25)) g_yaw -= rot_speed;   // VK_LEFT
if (r->is_key_pressed(0x27)) g_yaw += rot_speed;   // VK_RIGHT
if (r->is_key_pressed(0x26)) g_pitch += rot_speed; // VK_UP
if (r->is_key_pressed(0x28)) g_pitch -= rot_speed; // VK_DOWN
if (g_pitch > 1.45) g_pitch = 1.45;
if (g_pitch < -1.45) g_pitch = -1.45;
double cp = cos(g_pitch);
BaseVec3 fwd = {sin(g_yaw) * cp, sin(g_pitch), -cos(g_yaw) * cp};
BaseVec3 right = {cos(g_yaw), 0.0, sin(g_yaw)};
double move_speed = 10.0 * dt;
if (r->is_key_pressed('W')) { g_cam_x += fwd.x * move_speed; g_cam_y += fwd.y * move_speed; g_cam_z += fwd.z * move_speed; }
if (r->is_key_pressed('S')) { g_cam_x -= fwd.x * move_speed; g_cam_y -= fwd.y * move_speed; g_cam_z -= fwd.z * move_speed; }
if (r->is_key_pressed('A')) { g_cam_x -= right.x * move_speed; g_cam_z -= right.z * move_speed; }
if (r->is_key_pressed('D')) { g_cam_x += right.x * move_speed; g_cam_z += right.z * move_speed; }
if (r->is_key_pressed('E')) { g_cam_y += move_speed; }
if (r->is_key_pressed('Q')) { g_cam_y -= move_speed; }
out_cam->valid = true;
out_cam->eye = (BaseVec3){g_cam_x, g_cam_y, g_cam_z};
out_cam->target = (BaseVec3){g_cam_x + fwd.x, g_cam_y + fwd.y, g_cam_z + fwd.z};
out_cam->up = (BaseVec3){0.0, 1.0, 0.0};
out_cam->fov_deg = 55.0;
}
static PlayerService g_world_cam_srv = {update_world_cam};
static bool on_load(BaseHost* host) {
g_host = host;
host->active_camera_mode = 0;
host->player = &g_world_cam_srv;
return true;
}
static void on_update(BaseHost* host, double dt) {
(void)dt;
if (!host) return;
if (host->active_camera_mode == 0) {
host->player = &g_world_cam_srv;
}
}
static void on_unload(BaseHost* host) {
(void)host;
g_host = NULL;
}
static PluginDescriptor g_desc = {"world_camera", "renderer", on_load, on_update, on_unload};
PLUGIN_EXPORT PluginDescriptor* get_plugin_descriptor(void) { return &g_desc; }
