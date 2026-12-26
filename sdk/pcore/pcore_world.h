#ifndef PCORE_WORLD_H
#define PCORE_WORLD_H
#include "pcore_types.h"
typedef struct PCoreWorld
{
    PCoreMaterial materials[PCORE_MAX_MATERIALS];
    PCorePairProp pair_table[PCORE_PAIR_TABLE_SIZE];
    PCoreShapeAsset shapes[PCORE_MAX_SHAPES];
    PCoreBody bodies[PCORE_MAX_BODIES];
    int body_count;
    int free_bodies[PCORE_MAX_BODIES];
    int free_body_count;
    PCorePlane planes[PCORE_MAX_PLANES];
    int plane_count;
    PCoreJoint joints[PCORE_MAX_JOINTS];
    int joint_count;
    int free_joints[PCORE_MAX_JOINTS];
    int free_joint_count;
    /* 接触流形双缓冲：manifolds / prev_manifolds 是指向下面两块的指针，
       外部代码 w->manifolds[i] 的写法完全不变，但每帧不再需要 memcpy */
    PCoreManifold manifold_bufs[2][PCORE_MAX_BODIES * PCORE_MANIFOLD_CAP_MULT];
    int cur_manifold_buf;
    PCoreManifold *manifolds;
    PCoreManifold *prev_manifolds;
    int manifold_count;
    int prev_manifold_count;
    /* 持久化 SAP：索引数组跨帧复用，靠插入排序吃到帧间连贯性 */
    int sap_indices[PCORE_MAX_BODIES];
    int sap_count;
    bool sap_member[PCORE_MAX_BODIES];
    /* 平方反比引力源（可选，与标量 gravity 叠加使用） */
    PCoreGravitySource gravity_sources[PCORE_MAX_GRAVITY_SOURCES];
    int gravity_source_count;
    double gravity_softening;
    double gravity;
    double medium_density;
} PCoreWorld;
void pcore_init_tables(PCoreWorld *w);
void pcore_register_material(PCoreWorld *w, int id, PCoreMaterial mat);
void pcore_set_pair(PCoreWorld *w, int id_a, int id_b, double e, double mu);
// Shared Collision Shape, Mesh, Convex Hull & Compound Assets
int pcore_world_create_sphere_shape(PCoreWorld *w, double radius);
int pcore_world_create_box_shape(PCoreWorld *w, Vec3 half_extents);
int pcore_world_create_capsule_shape(PCoreWorld *w, double radius, double half_height);
int pcore_world_create_mesh_shape(PCoreWorld *w, const Vec3 *vertices, int vertex_count, const int *indices, int index_count);
int pcore_world_create_convex_shape(PCoreWorld *w, const Vec3 *vertices, int vertex_count);
int pcore_world_create_compound_shape(PCoreWorld *w, const int *child_shape_ids, const Vec3 *local_positions, const double *weights, int child_count);
bool pcore_world_destroy_shape(PCoreWorld *w, int shape_id);
// World init 是完全重置：会停用所有刚体并释放形共享形状（包括凸包与复合体）。
// 第一次使用前必须先把 PCoreWorld 整体清零（pcore_sdk_create_world 已经做了），
// 否则它会去 free 形状表里的野指针。
void pcore_world_init(PCoreWorld *w, double gravity, double medium_density);
void pcore_world_clear_shapes(PCoreWorld *w);
int pcore_world_add_body_with_shape(PCoreWorld *w, int shape_id, Vec3 pos, double mass, int mat_id);
int pcore_world_add_sphere(PCoreWorld *w, Vec3 pos, double radius, double mass, int mat_id);
int pcore_world_add_capsule(PCoreWorld *w, Vec3 pos, double radius, double half_height, double mass, int mat_id);
int pcore_world_add_box(PCoreWorld *w, Vec3 pos, Vec3 half_extents, double mass, int mat_id);
bool pcore_world_remove_body(PCoreWorld *w, int body_id);
int pcore_world_add_plane(PCoreWorld *w, Vec3 point, Vec3 normal, int mat_id);
int pcore_world_add_ball_joint(PCoreWorld *w, int body_a, int body_b, Vec3 anchor_a, Vec3 anchor_b);
int pcore_world_add_distance_joint(PCoreWorld *w, int body_a, int body_b, Vec3 anchor_a, Vec3 anchor_b, double rest_length);
int pcore_world_add_hinge_joint(PCoreWorld *w, int body_a, int body_b, Vec3 anchor_a, Vec3 anchor_b, Vec3 axis_a, Vec3 axis_b);
int pcore_world_add_slider_joint(PCoreWorld *w, int body_a, int body_b, Vec3 anchor_a, Vec3 anchor_b, Vec3 axis_a, Vec3 axis_b, double rest_offset);
bool pcore_world_remove_joint(PCoreWorld *w, int joint_id);
void pcore_world_set_joint_softness(PCoreWorld *w, int joint_id, double frequency_hz, double damping, bool tension_only);
void pcore_world_set_joint_limit(PCoreWorld *w, int joint_id, bool enable, double lower_limit, double upper_limit);
void pcore_world_set_joint_motor(PCoreWorld *w, int joint_id, bool enable, double motor_speed, double max_motor_force);
void pcore_world_set_mass(PCoreWorld *w, int body_id, double mass);
void pcore_world_set_rotation(PCoreWorld *w, int body_id, Quat rot);
void pcore_world_set_collision_filter(PCoreWorld *w, int body_id, uint32_t category_bits, uint32_t mask_bits);
void pcore_world_set_ccd(PCoreWorld *w, int body_id, double motion_threshold);
bool pcore_world_get_body_aabb(const PCoreWorld *w, int body_id, PCoreAABB *out_aabb);
void pcore_world_apply_impulse(PCoreWorld *w, int body_id, Vec3 impulse, Vec3 contact_r);
void pcore_world_apply_force(PCoreWorld *w, int body_id, Vec3 force, Vec3 contact_r);
void pcore_world_apply_torque(PCoreWorld *w, int body_id, Vec3 torque);
void pcore_world_clear_forces(PCoreWorld *w);

// 平方反比引力
int  pcore_world_add_gravity_source(PCoreWorld *w, Vec3 pos, double mu);
int  pcore_world_add_gravity_source_for_body(PCoreWorld *w, int body_id, double mu);
void pcore_world_clear_gravity_sources(PCoreWorld *w);
void pcore_world_set_gravity_source_pos(PCoreWorld *w, int idx, Vec3 pos);
void pcore_world_set_gravity_source_mu(PCoreWorld *w, int idx, double mu);
void pcore_world_set_gravity_softening(PCoreWorld *w, double softening);
void pcore_world_set_circular_orbit(PCoreWorld *w, int body_id, int source_idx);
void pcore_world_step(PCoreWorld *w, double dt, int solver_iterations);
#endif