#ifndef BASE_API_H
#define BASE_API_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef _WIN32
#define PLUGIN_EXPORT __declspec(dllexport)
#else
#define PLUGIN_EXPORT
#endif

typedef struct { double x, y, z; } BaseVec3;
typedef struct { double w, x, y, z; } BaseQuat;

typedef struct {
    int shape;
    BaseVec3 pos;
    BaseQuat rot;
    BaseVec3 half_ext;
    float color[3];
    /* 凸包（shape == 4）才填：points 是 3 * point_count 的 xyz 流，
       edges 是 2 * edge_count 的顶点索引对，点都在部件局部坐标里。
       复合体会被拆成多条 RenderBodyDesc，每条已经是自己的世界位置。 */
    const double* points;
    int point_count;
    const int* edges;
    int edge_count;
} RenderBodyDesc;

typedef struct {
    bool valid;
    BaseVec3 eye;
    BaseVec3 target;
    BaseVec3 up;
    double fov_deg;
} CameraView;

typedef struct {
    void (*step)(double dt);
    int  (*get_render_bodies)(RenderBodyDesc* out_buf, int max_count);
    bool (*get_body_transform)(int body_id, BaseVec3* out_pos, BaseQuat* out_rot);
} PCoreService;

typedef struct {
    bool (*is_window_open)(void);
    void (*begin_frame)(const CameraView* cam);
    void (*draw_grid)(void);
    void (*draw_body)(const RenderBodyDesc* body);
    void (*end_frame)(void);
    bool (*is_key_pressed)(int vk_code);
} RendererService;

typedef struct {
    void (*update_player)(double dt, CameraView* out_cam);
} PlayerService;

typedef struct {
    PCoreService*    pcore;
    RendererService* renderer;
    PlayerService*   player;
    void*            world_ctx;
    int              tracked_body_id;
    int              active_camera_mode;
    void (*on_reset_scene)(void);
    void (*log_info)(const char* tag, const char* msg);
} BaseHost;

typedef struct {
    const char* name;
    const char* parent_name;
    bool (*on_load)(BaseHost* host);
    void (*on_update)(BaseHost* host, double dt);
    void (*on_unload)(BaseHost* host);
} PluginDescriptor;

typedef PluginDescriptor* (*GetPluginDescFn)(void);

#endif
