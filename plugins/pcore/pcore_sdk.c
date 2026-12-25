#include "pcore_api.h"
#include "pcore_world.h"
#include <stdlib.h>

static inline Vec3 to_v3(PCoreVec3 v) { return (Vec3){v.x, v.y, v.z}; }

PCORE_API PCoreWorld* pcore_sdk_create_world(double gravity, double medium_density) {
    PCoreWorld* w = (PCoreWorld*)calloc(1, sizeof(PCoreWorld));
    if (w) pcore_world_init(w, gravity, medium_density);
    return w;
}

PCORE_API void pcore_sdk_destroy_world(PCoreWorld* w) {
    free(w);
}

PCORE_API void pcore_sdk_step(PCoreWorld* w, double dt, int sub_steps, int solver_iterations) {
    if (!w || dt <= 0.0) return;
    if (sub_steps < 1) sub_steps = 1;
    double sub_dt = dt / (double)sub_steps;
    for (int i = 0; i < sub_steps; ++i) {
        pcore_world_step(w, sub_dt, solver_iterations);
    }
}

PCORE_API bool pcore_sdk_load_materials(const char* mat_path, const char* pair_path) {
    return pcore_load_materials_from_files(mat_path, pair_path);
}

PCORE_API int pcore_sdk_find_material(const char* name) {
    return pcore_find_material_id(name);
}

PCORE_API int pcore_sdk_add_sphere(PCoreWorld* w, PCoreVec3 pos, double radius, int mat_id, bool is_static) {
    if (!w) return -1;
    return pcore_world_add_sphere_auto(w, to_v3(pos), radius, mat_id, is_static);
}

PCORE_API int pcore_sdk_add_box(PCoreWorld* w, PCoreVec3 pos, PCoreVec3 half_extents, int mat_id, bool is_static) {
    if (!w) return -1;
    return pcore_world_add_box_auto(w, to_v3(pos), to_v3(half_extents), mat_id, is_static);
}

PCORE_API int pcore_sdk_add_plane(PCoreWorld* w, PCoreVec3 point, PCoreVec3 normal, int mat_id) {
    if (!w) return -1;
    return pcore_world_add_plane(w, to_v3(point), to_v3(normal), mat_id);
}

PCORE_API int pcore_sdk_add_ball_joint(PCoreWorld* w, int body_a, int body_b, PCoreVec3 anchor_a, PCoreVec3 anchor_b) {
    if (!w) return -1;
    return pcore_world_add_ball_joint(w, body_a, body_b, to_v3(anchor_a), to_v3(anchor_b));
}

PCORE_API int pcore_sdk_add_distance_joint(PCoreWorld* w, int body_a, int body_b, PCoreVec3 anchor_a, PCoreVec3 anchor_b, double rest_len) {
    if (!w) return -1;
    return pcore_world_add_distance_joint(w, body_a, body_b, to_v3(anchor_a), to_v3(anchor_b), rest_len);
}

PCORE_API int pcore_sdk_add_hinge_joint(PCoreWorld* w, int body_a, int body_b, PCoreVec3 anchor_a, PCoreVec3 anchor_b, PCoreVec3 axis_a, PCoreVec3 axis_b) {
    if (!w) return -1;
    return pcore_world_add_hinge_joint(w, body_a, body_b, to_v3(anchor_a), to_v3(anchor_b), to_v3(axis_a), to_v3(axis_b));
}

PCORE_API int pcore_sdk_add_slider_joint(PCoreWorld* w, int body_a, int body_b, PCoreVec3 anchor_a, PCoreVec3 anchor_b, PCoreVec3 axis_a, PCoreVec3 axis_b, double rest_offset) {
    if (!w) return -1;
    return pcore_world_add_slider_joint(w, body_a, body_b, to_v3(anchor_a), to_v3(anchor_b), to_v3(axis_a), to_v3(axis_b), rest_offset);
}

PCORE_API void pcore_sdk_set_joint_softness(PCoreWorld* w, int joint_id, double freq_hz, double damping, bool tension_only) {
    if (w) pcore_world_set_joint_softness(w, joint_id, freq_hz, damping, tension_only);
}

PCORE_API void pcore_sdk_apply_impulse(PCoreWorld* w, int body_id, PCoreVec3 impulse, PCoreVec3 local_offset) {
    if (w) pcore_world_apply_impulse(w, body_id, to_v3(impulse), to_v3(local_offset));
}

PCORE_API bool pcore_sdk_get_transform(const PCoreWorld* w, int body_id, PCoreVec3* out_pos, PCoreQuat* out_rot) {
    if (!w || body_id < 0 || body_id >= w->body_count) return false;
    const PCoreBody* b = &w->bodies[body_id];
    if (out_pos) *out_pos = (PCoreVec3){b->pos.x, b->pos.y, b->pos.z};
    if (out_rot) *out_rot = (PCoreQuat){b->rot.w, b->rot.x, b->rot.y, b->rot.z};
    return true;
}

PCORE_API double pcore_sdk_get_mass(const PCoreWorld* w, int body_id) {
    if (!w || body_id < 0 || body_id >= w->body_count) return 0.0;
    return w->bodies[body_id].mass;
}
