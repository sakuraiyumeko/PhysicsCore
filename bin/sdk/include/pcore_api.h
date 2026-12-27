#ifndef PCORE_API_H
#define PCORE_API_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef _WIN32
  #ifdef PCORE_BUILD_DLL
    #define PCORE_API __declspec(dllexport)
  #elif defined(PCORE_USE_DLL)
    #define PCORE_API __declspec(dllimport)
  #else
    #define PCORE_API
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

typedef struct {
    PCoreVec3 min;
    PCoreVec3 max;
} PCoreAABBInfo;

/* 可插拔内存分配器。user 会原样传回两个钩子。
   只提供 alloc / free：引擎的堆分配只有"建时一次分配、销毁时整块释放"一种形态，
   没有任何路径需要原地扩容（新增一个永远不被调用的 realloc 只会变成死 API）。 */
typedef struct {
    void* user;
    void* (*alloc)(void* user, size_t size);
    void  (*free)(void* user, void* ptr);
} PCoreAllocatorSpec;

/* 单调微秒时钟钩子：返回递增的微秒数（值本身无绝对意义，只看差）。 */
typedef double (*PCoreClockFn)(void* ctx);

typedef struct {
    int body_a;
    int body_b;
    int plane_idx;
    PCoreVec3 normal;
    PCoreVec3 contact_point;
    double penetration;
    double normal_impulse;
} PCoreContactInfo;

typedef struct {
    bool hit;
    int body_id;
    int plane_id;
    PCoreVec3 point;
    PCoreVec3 normal;
    double distance;
} PCoreRayHitInfo;

/* 一个刚体的可绘制部件。复合体会被拆成多个部件，各自带自己的局部位置。
   points/edges 指向 SDK 内部数据，在对应形状被销毁前一直有效，不要 free。 */
typedef struct {
    int shape;            /* 0 球 / 1 盒 / 2 胶囊 / 4 凸包 */
    PCoreVec3 local_pos;  /* 相对父体（单体恒为 0） */
    PCoreVec3 half_ext;   /* 球/盒/胶囊用 */
    const double* points; /* 3 * point_count，部件局部坐标；非凸包为 NULL */
    int point_count;
    const int* edges;     /* 2 * edge_count，顶点索引；非凸包为 NULL */
    int edge_count;
} PCoreRenderPart;

// World lifecycle & stepping
PCORE_API PCoreWorld* pcore_sdk_create_world(double gravity, double medium_density);
/* 带自定义内存分配器构造世界：spec 为 NULL 等同 pcore_sdk_create_world。
   世界内部所有堆分配（形状顶点/平面、网格三角形与 BVH、惰性调试棱表）
   以及 PCoreWorld 自身都走这三个钩子；alloc / free 必须同时给。 */
PCORE_API PCoreWorld* pcore_sdk_create_world_ex(double gravity, double medium_density,
                                               const PCoreAllocatorSpec* allocator);
PCORE_API void        pcore_sdk_world_init(PCoreWorld* w, double gravity, double medium_density);
PCORE_API void        pcore_sdk_destroy_world(PCoreWorld* w);
PCORE_API void        pcore_sdk_step(PCoreWorld* w, double dt, int sub_steps, int solver_iterations);
/* 注入单调微秒时钟（剖析器用）。now_us 为 NULL 则回到平台默认。 */
PCORE_API void        pcore_sdk_set_clock(PCoreWorld* w, PCoreClockFn now_us, void* ctx);

// Per-world material & surface interaction tables
PCORE_API void pcore_sdk_init_tables(PCoreWorld* w);
PCORE_API void pcore_sdk_register_material(PCoreWorld* w, int id, double e, double mu, double cd1, double cd2, double rot_drag);
PCORE_API void pcore_sdk_set_pair(PCoreWorld* w, int id_a, int id_b, double e, double mu);

// Atomic rigid bodies, filters & CCD
PCORE_API int  pcore_sdk_add_sphere(PCoreWorld* w, PCoreVec3 pos, double radius, double mass, int mat_id);
PCORE_API int  pcore_sdk_add_capsule(PCoreWorld* w, PCoreVec3 pos, double radius, double half_height, double mass, int mat_id);
PCORE_API int  pcore_sdk_add_box(PCoreWorld* w, PCoreVec3 pos, PCoreVec3 half_extents, double mass, int mat_id);
PCORE_API int  pcore_sdk_add_plane(PCoreWorld* w, PCoreVec3 point, PCoreVec3 normal, int mat_id);
PCORE_API void pcore_sdk_set_collision_filter(PCoreWorld* w, int body_id, uint32_t category_bits, uint32_t mask_bits);
PCORE_API void pcore_sdk_set_ccd(PCoreWorld* w, int body_id, double motion_threshold);

// Atomic constraints & softness / limits / motors
PCORE_API int  pcore_sdk_add_ball_joint(PCoreWorld* w, int body_a, int body_b, PCoreVec3 anchor_a, PCoreVec3 anchor_b);
PCORE_API int  pcore_sdk_add_distance_joint(PCoreWorld* w, int body_a, int body_b, PCoreVec3 anchor_a, PCoreVec3 anchor_b, double rest_len);
PCORE_API int  pcore_sdk_add_hinge_joint(PCoreWorld* w, int body_a, int body_b, PCoreVec3 anchor_a, PCoreVec3 anchor_b, PCoreVec3 axis_a, PCoreVec3 axis_b);
PCORE_API int  pcore_sdk_add_slider_joint(PCoreWorld* w, int body_a, int body_b, PCoreVec3 anchor_a, PCoreVec3 anchor_b, PCoreVec3 axis_a, PCoreVec3 axis_b, double rest_offset);
PCORE_API void pcore_sdk_set_joint_softness(PCoreWorld* w, int joint_id, double freq_hz, double damping, bool tension_only);
PCORE_API void pcore_sdk_set_joint_limit(PCoreWorld* w, int joint_id, bool enable, double lower_limit, double upper_limit);
PCORE_API void pcore_sdk_set_joint_collide_connected(PCoreWorld* w, int joint_id, bool enable);
PCORE_API void pcore_sdk_set_joint_motor(PCoreWorld* w, int joint_id, bool enable, double motor_speed, double max_motor_force);

// State query & atomic force/impulse
PCORE_API void   pcore_sdk_apply_impulse(PCoreWorld* w, int body_id, PCoreVec3 impulse, PCoreVec3 world_offset);
PCORE_API void   pcore_sdk_apply_force(PCoreWorld* w, int body_id, PCoreVec3 force, PCoreVec3 world_offset);
PCORE_API void   pcore_sdk_apply_torque(PCoreWorld* w, int body_id, PCoreVec3 torque);
PCORE_API void   pcore_sdk_set_momentum(PCoreWorld* w, int body_id, PCoreVec3 mom);
PCORE_API void   pcore_sdk_set_mass(PCoreWorld* w, int body_id, double mass);
PCORE_API void   pcore_sdk_set_rotation(PCoreWorld* w, int body_id, PCoreQuat rot);
PCORE_API double pcore_sdk_get_mass(const PCoreWorld* w, int body_id);
PCORE_API int    pcore_sdk_get_body_count(const PCoreWorld* w);
PCORE_API bool   pcore_sdk_get_transform(const PCoreWorld* w, int body_id, PCoreVec3* out_pos, PCoreQuat* out_rot);
PCORE_API bool   pcore_sdk_get_body_render_data(const PCoreWorld* w, int body_id, int* out_shape, PCoreVec3* out_pos, PCoreQuat* out_rot, PCoreVec3* out_half_ext);
PCORE_API int    pcore_sdk_get_body_render_parts(const PCoreWorld* w, int body_id, PCoreRenderPart* out_parts, int max_parts);
PCORE_API bool   pcore_sdk_get_body_aabb(const PCoreWorld* w, int body_id, PCoreAABBInfo* out_aabb);
PCORE_API int    pcore_sdk_get_contact_count(const PCoreWorld* w);
PCORE_API bool   pcore_sdk_get_contact(const PCoreWorld* w, int index, PCoreContactInfo* out_info);

// Geometric queries
PCORE_API bool pcore_sdk_raycast(const PCoreWorld* w, PCoreVec3 origin, PCoreVec3 dir, double max_dist, uint32_t layer_mask, PCoreRayHitInfo* out_hit);
PCORE_API int  pcore_sdk_overlap_sphere(const PCoreWorld* w, PCoreVec3 center, double radius, uint32_t layer_mask, int* out_body_ids, int max_results);
PCORE_API int  pcore_sdk_overlap_aabb(const PCoreWorld* w, PCoreAABBInfo box, uint32_t layer_mask, int* out_body_ids, int max_results);

// Step profiler (seven sub-stages, microseconds)
typedef struct {
    double t_gravity;
    double t_integrate;
    double t_broadphase;
    double t_narrowphase;
    double t_vel_solver;
    double t_pos_solver;
    double t_sleep;
} PCoreStepStatsInfo;

PCORE_API void pcore_sdk_set_step_profiling(PCoreWorld* w, bool enable);
PCORE_API bool pcore_sdk_get_step_stats(const PCoreWorld* w, PCoreStepStatsInfo* out_stats);

// Inverse-square gravity sources (a = mu * rhat / r^2, mu = G*M)
PCORE_API int  pcore_sdk_add_gravity_source(PCoreWorld* w, PCoreVec3 pos, double mu);
PCORE_API int  pcore_sdk_add_gravity_source_for_body(PCoreWorld* w, int body_id, double mu);
PCORE_API void pcore_sdk_clear_gravity_sources(PCoreWorld* w);
PCORE_API void pcore_sdk_set_gravity_source_pos(PCoreWorld* w, int source_idx, PCoreVec3 pos);
PCORE_API void pcore_sdk_set_gravity_source_mu(PCoreWorld* w, int source_idx, double mu);
PCORE_API void pcore_sdk_set_gravity_softening(PCoreWorld* w, double softening);
PCORE_API void pcore_sdk_set_circular_orbit(PCoreWorld* w, int body_id, int source_idx);

// Shared Collision Shape & Mesh Assets
PCORE_API int  pcore_sdk_create_sphere_shape(PCoreWorld* w, double radius);
PCORE_API int  pcore_sdk_create_box_shape(PCoreWorld* w, PCoreVec3 half_extents);
PCORE_API int  pcore_sdk_create_capsule_shape(PCoreWorld* w, double radius, double half_height);
PCORE_API int  pcore_sdk_create_mesh_shape(PCoreWorld* w, const PCoreVec3* vertices, int vertex_count, const int* indices, int index_count);
PCORE_API int  pcore_sdk_create_convex_shape(PCoreWorld* w, const PCoreVec3* vertices, int vertex_count);
PCORE_API int  pcore_sdk_create_compound_shape(PCoreWorld* w, const int* child_shape_ids, const PCoreVec3* local_positions, const double* weights, int child_count);
/* 带子形状朝向（PCoreQuat，可为 NULL = 全部单位四元数）。零四元数内部退化为单位四元数。 */
PCORE_API int  pcore_sdk_create_compound_shape_ex(PCoreWorld* w, const int* child_shape_ids, const PCoreVec3* local_positions,
                                                  const PCoreQuat* local_rotations, const double* weights, int child_count);
PCORE_API bool pcore_sdk_destroy_shape(PCoreWorld* w, int shape_id);

// Instance creation & slot recycling
PCORE_API int  pcore_sdk_add_body_with_shape(PCoreWorld* w, int shape_id, PCoreVec3 pos, double mass, int mat_id);
PCORE_API bool pcore_sdk_remove_body(PCoreWorld* w, int body_id);
PCORE_API bool pcore_sdk_remove_joint(PCoreWorld* w, int joint_id);

#ifdef __cplusplus
}
#endif

#endif
