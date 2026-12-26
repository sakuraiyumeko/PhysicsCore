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
} RenderBodyDesc;

typedef struct {
    bool valid;
    BaseVec3 eye;
    BaseVec3 target;
    BaseVec3 up;
    double fov_deg;
} CameraView;

typedef struct {
    bool hit;
    int body_id;
    int plane_id;
    BaseVec3 point;
    BaseVec3 normal;
    double distance;
} BaseRayHit;

typedef struct {
    void (*step)(double dt);
    int  (*get_render_bodies)(RenderBodyDesc* out_buf, int max_count);
    bool (*get_body_transform)(int body_id, BaseVec3* out_pos, BaseQuat* out_rot);

    void* (*create_world)(void);
    void  (*destroy_world)(void* world_ptr);
    void  (*init_tables)(void);
    void  (*register_material)(int id, double e, double mu, double cd1, double cd2, double rot_drag);
    void  (*set_pair)(int id_a, int id_b, double e, double mu);

    void   (*world_init)(void* world_ptr, double gravity, double medium_density);
    int    (*world_add_sphere)(void* world_ptr, BaseVec3 pos, double radius, double mass, int mat_id);
    int    (*world_add_box)(void* world_ptr, BaseVec3 pos, BaseVec3 half_extents, double mass, int mat_id);
    int    (*world_add_capsule)(void* world_ptr, BaseVec3 pos, double radius, double half_height, double mass, int mat_id);
    int    (*world_add_plane)(void* world_ptr, BaseVec3 point, BaseVec3 normal, int mat_id);
    int    (*world_add_ball_joint)(void* world_ptr, int body_a, int body_b, BaseVec3 anchor_a, BaseVec3 anchor_b);
    int    (*world_add_distance_joint)(void* world_ptr, int body_a, int body_b, BaseVec3 anchor_a, BaseVec3 anchor_b, double rest_length);
    int    (*world_add_hinge_joint)(void* world_ptr, int body_a, int body_b, BaseVec3 anchor_a, BaseVec3 anchor_b, BaseVec3 axis_a, BaseVec3 axis_b);
    int    (*world_add_slider_joint)(void* world_ptr, int body_a, int body_b, BaseVec3 anchor_a, BaseVec3 anchor_b, BaseVec3 axis_a, BaseVec3 axis_b, double rest_offset);
    void   (*world_set_joint_softness)(void* world_ptr, int joint_id, double frequency_hz, double damping, bool tension_only);
    void   (*world_set_joint_limit)(void* world_ptr, int joint_id, bool enable, double lower_limit, double upper_limit);
    void   (*world_set_joint_motor)(void* world_ptr, int joint_id, bool enable, double motor_speed, double max_motor_force);
    void   (*world_set_ccd)(void* world_ptr, int body_id, double motion_threshold);
    void   (*world_set_momentum)(void* world_ptr, int body_id, BaseVec3 mom);
    void   (*world_set_mass)(void* world_ptr, int body_id, double mass);
    double (*world_get_mass)(void* world_ptr, int body_id);
    int    (*world_get_body_count)(void* world_ptr);
    void   (*world_apply_impulse)(void* world_ptr, int body_id, BaseVec3 impulse, BaseVec3 contact_r);
    void   (*world_step)(void* world_ptr, double dt, int solver_iterations);
    bool   (*world_raycast)(const void* world_ptr, BaseVec3 origin, BaseVec3 dir, double max_dist, uint32_t layer_mask, BaseRayHit* out_hit);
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

typedef void (*SceneBuildFn)(void);

typedef struct {
    void (*register_scene)(const char* title, SceneBuildFn build_fn);
} SceneService;

typedef struct {
    PCoreService*    pcore;
    RendererService* renderer;
    PlayerService*   player;
    SceneService*    scene;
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
