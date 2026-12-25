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

// World lifecycle & stepping
PCORE_API PCoreWorld* pcore_sdk_create_world(double gravity, double medium_density);
PCORE_API void        pcore_sdk_destroy_world(PCoreWorld* w);
PCORE_API void        pcore_sdk_step(PCoreWorld* w, double dt, int sub_steps, int solver_iterations);

// Pure memory material & surface interaction tables
PCORE_API void pcore_sdk_init_tables(void);
PCORE_API void pcore_sdk_register_material(int id, double e, double mu, double cd1, double cd2, double rot_drag);
PCORE_API void pcore_sdk_set_pair(int id_a, int id_b, double e, double mu);

// Atomic rigid bodies
PCORE_API int  pcore_sdk_add_sphere(PCoreWorld* w, PCoreVec3 pos, double radius, double mass, int mat_id);
PCORE_API int  pcore_sdk_add_box(PCoreWorld* w, PCoreVec3 pos, PCoreVec3 half_extents, double mass, int mat_id);
PCORE_API int  pcore_sdk_add_plane(PCoreWorld* w, PCoreVec3 point, PCoreVec3 normal, int mat_id);

// Atomic constraints & Route-B softness
PCORE_API int  pcore_sdk_add_ball_joint(PCoreWorld* w, int body_a, int body_b, PCoreVec3 anchor_a, PCoreVec3 anchor_b);
PCORE_API int  pcore_sdk_add_distance_joint(PCoreWorld* w, int body_a, int body_b, PCoreVec3 anchor_a, PCoreVec3 anchor_b, double rest_len);
PCORE_API int  pcore_sdk_add_hinge_joint(PCoreWorld* w, int body_a, int body_b, PCoreVec3 anchor_a, PCoreVec3 anchor_b, PCoreVec3 axis_a, PCoreVec3 axis_b);
PCORE_API int  pcore_sdk_add_slider_joint(PCoreWorld* w, int body_a, int body_b, PCoreVec3 anchor_a, PCoreVec3 anchor_b, PCoreVec3 axis_a, PCoreVec3 axis_b, double rest_offset);
PCORE_API void pcore_sdk_set_joint_softness(PCoreWorld* w, int joint_id, double freq_hz, double damping, bool tension_only);

// State query & atomic impulse
PCORE_API void   pcore_sdk_apply_impulse(PCoreWorld* w, int body_id, PCoreVec3 impulse, PCoreVec3 local_offset);
PCORE_API void   pcore_sdk_set_momentum(PCoreWorld* w, int body_id, PCoreVec3 mom);
PCORE_API void   pcore_sdk_set_mass(PCoreWorld* w, int body_id, double mass);
PCORE_API double pcore_sdk_get_mass(const PCoreWorld* w, int body_id);
PCORE_API int    pcore_sdk_get_body_count(const PCoreWorld* w);
PCORE_API bool   pcore_sdk_get_transform(const PCoreWorld* w, int body_id, PCoreVec3* out_pos, PCoreQuat* out_rot);

#ifdef __cplusplus
}
#endif

#endif
