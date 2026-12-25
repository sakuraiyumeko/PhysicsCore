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

PCORE_API void pcore_sdk_init_tables(void) {
    pcore_init_tables();
}

PCORE_API void pcore_sdk_register_material(int id, double e, double mu, double cd1, double cd2, double rot_drag) {
    pcore_register_material(id, (PCoreMaterial){e, mu, cd1, cd2, rot_drag});
}

PCORE_API void pcore_sdk_set_pair(int id_a, int id_b, double e, double mu) {
    pcore_set_pair(id_a, id_b, e, mu);
}

PCORE_API int pcore_sdk_add_sphere(PCoreWorld* w, PCoreVec3 pos, double radius, double mass, int mat_id) {
    if (!w) return -1;
    return pcore_world_add_sphere(w, to_v3(pos), radius, mass, mat_id);
}

PCORE_API int pcore_sdk_add_box(PCoreWorld* w, PCoreVec3 pos, PCoreVec3 half_extents, double mass, int mat_id) {
    if (!w) return -1;
    return pcore_world_add_box(w, to_v3(pos), to_v3(half_extents), mass, mat_id);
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

PCORE_API void pcore_sdk_set_momentum(PCoreWorld* w, int body_id, PCoreVec3 mom) {
    if (!w || body_id < 0 || body_id >= w->body_count) return;
    w->bodies[body_id].mom = to_v3(mom);
}

PCORE_API void pcore_sdk_set_mass(PCoreWorld* w, int body_id, double mass) {
    if (!w || body_id < 0 || body_id >= w->body_count) return;
    PCoreBody* b = &w->bodies[body_id];
    b->mass = mass;
    if (mass > 0.0) {
        if (b->shape == PCORE_SHAPE_SPHERE) {
            double inv_i = 2.5 / (mass * b->radius * b->radius);
            b->inv_inertia_b = (Vec3){inv_i, inv_i, inv_i};
        } else {
            Vec3 h = b->half_extents;
            b->inv_inertia_b.x = 3.0 / (mass * (h.y * h.y + h.z * h.z));
            b->inv_inertia_b.y = 3.0 / (mass * (h.x * h.x + h.z * h.z));
            b->inv_inertia_b.z = 3.0 / (mass * (h.x * h.x + h.y * h.y));
        }
    }
}

PCORE_API double pcore_sdk_get_mass(const PCoreWorld* w, int body_id) {
    if (!w || body_id < 0 || body_id >= w->body_count) return 0.0;
    return w->bodies[body_id].mass;
}

PCORE_API int pcore_sdk_get_body_count(const PCoreWorld* w) {
    return w ? w->body_count : 0;
}

PCORE_API bool pcore_sdk_get_transform(const PCoreWorld* w, int body_id, PCoreVec3* out_pos, PCoreQuat* out_rot) {
    if (!w || body_id < 0 || body_id >= w->body_count) return false;
    const PCoreBody* b = &w->bodies[body_id];
    if (out_pos) *out_pos = (PCoreVec3){b->pos.x, b->pos.y, b->pos.z};
    if (out_rot) *out_rot = (PCoreQuat){b->rot.w, b->rot.x, b->rot.y, b->rot.z};
    return true;
}
