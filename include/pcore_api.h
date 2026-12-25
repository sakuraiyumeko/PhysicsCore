#ifndef PCORE_API_H
#define PCORE_API_H

#include <stdbool.h>

#ifdef _WIN32
  #ifdef PCORE_BUILD_DLL
    #define PCORE_API __declspec(dllexport)
  #else
    #define PCORE_API __declspec(dllimport)
  #endif
#else
  #define PCORE_API
#endif

#ifdef __cplusplus
extern "C" {
#endif

typedef struct PCoreWorld PCoreWorld;

typedef struct { double x, y, z; } PCoreVec3;
typedef struct { double w, x, y, z; } PCoreQuat;

// World lifecycle
PCORE_API PCoreWorld* pcore_sdk_create_world(double gravity, double medium_density);
PCORE_API void        pcore_sdk_destroy_world(PCoreWorld* w);
PCORE_API void        pcore_sdk_step(PCoreWorld* w, double dt, int sub_steps, int solver_iterations);

// Data-driven materials
PCORE_API bool pcore_sdk_load_materials(const char* mat_path, const char* pair_path);
PCORE_API int  pcore_sdk_find_material(const char* name);

// Rigid bodies (auto mass from volume * density)
PCORE_API int  pcore_sdk_add_sphere(PCoreWorld* w, PCoreVec3 pos, double radius, int mat_id, bool is_static);
PCORE_API int  pcore_sdk_add_box(PCoreWorld* w, PCoreVec3 pos, PCoreVec3 half_extents, int mat_id, bool is_static);
PCORE_API int  pcore_sdk_add_plane(PCoreWorld* w, PCoreVec3 point, PCoreVec3 normal, int mat_id);

// Constraints & Route-B Softness
PCORE_API int  pcore_sdk_add_ball_joint(PCoreWorld* w, int body_a, int body_b, PCoreVec3 anchor_a, PCoreVec3 anchor_b);
PCORE_API int  pcore_sdk_add_distance_joint(PCoreWorld* w, int body_a, int body_b, PCoreVec3 anchor_a, PCoreVec3 anchor_b, double rest_len);
PCORE_API int  pcore_sdk_add_hinge_joint(PCoreWorld* w, int body_a, int body_b, PCoreVec3 anchor_a, PCoreVec3 anchor_b, PCoreVec3 axis_a, PCoreVec3 axis_b);
PCORE_API int  pcore_sdk_add_slider_joint(PCoreWorld* w, int body_a, int body_b, PCoreVec3 anchor_a, PCoreVec3 anchor_b, PCoreVec3 axis_a, PCoreVec3 axis_b, double rest_offset);
PCORE_API void pcore_sdk_set_joint_softness(PCoreWorld* w, int joint_id, double freq_hz, double damping, bool tension_only);

// State query & impulse
PCORE_API void   pcore_sdk_apply_impulse(PCoreWorld* w, int body_id, PCoreVec3 impulse, PCoreVec3 local_offset);
PCORE_API bool   pcore_sdk_get_transform(const PCoreWorld* w, int body_id, PCoreVec3* out_pos, PCoreQuat* out_rot);
PCORE_API double pcore_sdk_get_mass(const PCoreWorld* w, int body_id);

#ifdef __cplusplus
}
#endif

#endif
