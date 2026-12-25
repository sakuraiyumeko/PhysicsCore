#include "base_api.h"
#include "pcore_world.h"
#include "pcore_single.h"
#include <stdlib.h>
#include <math.h>

static BaseHost* g_host = NULL;

static PCoreWorld* get_world(void) {
    return (g_host && g_host->world_ctx) ? (PCoreWorld*)g_host->world_ctx : NULL;
}

static void srv_step(double dt) {
    PCoreWorld* w = get_world();
    if (!w) return;
    int sub_steps = 4;
    double sub_dt = dt / (double)sub_steps;
    for (int i = 0; i < sub_steps; ++i) {
        pcore_world_step(w, sub_dt, 32);
    }
}

static void srv_reset_demo(void) {
    if (g_host && g_host->on_reset_scene) {
        g_host->on_reset_scene();
    }
}

static void srv_shoot_impulse(BaseVec3 origin, BaseVec3 dir, double strength) {
    PCoreWorld* w = get_world();
    if (!w) return;
    Vec3 blast_pos = {
        origin.x + dir.x * 6.0,
        origin.y + dir.y * 6.0,
        origin.z + dir.z * 6.0
    };
    double max_radius = 18.0;
    double base_impulse = strength * 1200.0;

    for (int i = 0; i < w->body_count; ++i) {
        PCoreBody* b = &w->bodies[i];
        if (!b->active || b->mass <= 0.0) continue;

        double dx = b->pos.x - blast_pos.x;
        double dy = b->pos.y - blast_pos.y;
        double dz = b->pos.z - blast_pos.z;
        double dist = sqrt(dx * dx + dy * dy + dz * dz);
        if (dist >= max_radius) continue;

        double falloff = 1.0 - (dist / max_radius);
        falloff = falloff * falloff;

        Vec3 radial = (dist > 1e-4)
            ? (Vec3){dx / dist, dy / dist, dz / dist}
            : (Vec3){dir.x, dir.y + 0.5, dir.z};

        double mag = base_impulse * falloff;
        Vec3 imp = {radial.x * mag, (radial.y + 0.35) * mag, radial.z * mag};
        Vec3 r_offset = {radial.z * 0.12, 0.05, -radial.x * 0.12};
        pcore_world_apply_impulse(w, i, imp, r_offset);
    }
}

static int srv_get_render_bodies(RenderBodyDesc* out_buf, int max_count) {
    PCoreWorld* w = get_world();
    if (!w) return 0;
    int tracked = g_host ? g_host->tracked_body_id : -1;
    int n = (w->body_count < max_count) ? w->body_count : max_count;
    for (int i = 0; i < n; ++i) {
        const PCoreBody* b = &w->bodies[i];
        out_buf[i].shape = (int)b->shape;
        out_buf[i].pos = (BaseVec3){b->pos.x, b->pos.y, b->pos.z};
        out_buf[i].rot = (BaseQuat){b->rot.w, b->rot.x, b->rot.y, b->rot.z};
        if (b->shape == PCORE_SHAPE_SPHERE) {
            out_buf[i].half_ext = (BaseVec3){b->radius, b->radius, b->radius};
            out_buf[i].color[0] = 0.25f;
            out_buf[i].color[1] = 0.75f;
            out_buf[i].color[2] = 0.95f;
        } else {
            out_buf[i].half_ext = (BaseVec3){b->half_extents.x, b->half_extents.y, b->half_extents.z};
            out_buf[i].color[0] = (i == tracked) ? 0.95f : 0.90f;
            out_buf[i].color[1] = (i == tracked) ? 0.45f : 0.70f;
            out_buf[i].color[2] = 0.25f;
        }
    }
    return n;
}

static bool srv_get_body_transform(int body_id, BaseVec3* out_pos, BaseQuat* out_rot) {
    PCoreWorld* w = get_world();
    if (!w || body_id < 0 || body_id >= w->body_count) return false;
    PCoreBody* b = &w->bodies[body_id];
    *out_pos = (BaseVec3){b->pos.x, b->pos.y, b->pos.z};
    *out_rot = (BaseQuat){b->rot.w, b->rot.x, b->rot.y, b->rot.z};
    return true;
}

static void* srv_create_world(void) {
    return calloc(1, sizeof(PCoreWorld));
}

static void srv_destroy_world(void* world_ptr) {
    free(world_ptr);
}

static void srv_register_material(int id, double e, double mu, double cd1, double cd2, double rot_drag) {
    PCoreMaterial m = {0};
    m.surface_id = id;
    m.density = 1.0;
    m.restitution = e;
    m.friction = mu;
    m.drag_cd1 = cd1;
    m.drag_cd2 = cd2;
    m.rot_drag = rot_drag;
    pcore_register_material(id, m);
}

static void srv_world_init(void* world_ptr, double gravity, double medium_density) {
    if (world_ptr) pcore_world_init((PCoreWorld*)world_ptr, gravity, medium_density);
}

static int srv_world_add_sphere(void* world_ptr, BaseVec3 pos, double radius, double mass, int mat_id) {
    if (!world_ptr) return -1;
    return pcore_world_add_sphere((PCoreWorld*)world_ptr, (Vec3){pos.x, pos.y, pos.z}, radius, mass, mat_id);
}

static int srv_world_add_box(void* world_ptr, BaseVec3 pos, BaseVec3 h, double mass, int mat_id) {
    if (!world_ptr) return -1;
    return pcore_world_add_box((PCoreWorld*)world_ptr, (Vec3){pos.x, pos.y, pos.z}, (Vec3){h.x, h.y, h.z}, mass, mat_id);
}

static int srv_world_add_sphere_auto(void* world_ptr, BaseVec3 pos, double radius, int mat_id, bool is_static) {
    if (!world_ptr) return -1;
    return pcore_world_add_sphere_auto((PCoreWorld*)world_ptr, (Vec3){pos.x, pos.y, pos.z}, radius, mat_id, is_static);
}

static int srv_world_add_box_auto(void* world_ptr, BaseVec3 pos, BaseVec3 h, int mat_id, bool is_static) {
    if (!world_ptr) return -1;
    return pcore_world_add_box_auto((PCoreWorld*)world_ptr, (Vec3){pos.x, pos.y, pos.z}, (Vec3){h.x, h.y, h.z}, mat_id, is_static);
}

static int srv_world_add_plane(void* world_ptr, BaseVec3 point, BaseVec3 normal, int mat_id) {
    if (!world_ptr) return -1;
    return pcore_world_add_plane((PCoreWorld*)world_ptr, (Vec3){point.x, point.y, point.z}, (Vec3){normal.x, normal.y, normal.z}, mat_id);
}

static int srv_world_add_ball_joint(void* world_ptr, int body_a, int body_b, BaseVec3 a_loc, BaseVec3 b_loc) {
    if (!world_ptr) return -1;
    return pcore_world_add_ball_joint((PCoreWorld*)world_ptr, body_a, body_b,
                                      (Vec3){a_loc.x, a_loc.y, a_loc.z},
                                      (Vec3){b_loc.x, b_loc.y, b_loc.z});
}

static int srv_world_add_distance_joint(void* world_ptr, int body_a, int body_b, BaseVec3 a_loc, BaseVec3 b_loc, double rest_len) {
    if (!world_ptr) return -1;
    return pcore_world_add_distance_joint((PCoreWorld*)world_ptr, body_a, body_b,
                                          (Vec3){a_loc.x, a_loc.y, a_loc.z},
                                          (Vec3){b_loc.x, b_loc.y, b_loc.z},
                                          rest_len);
}

static int srv_world_add_hinge_joint(void* world_ptr, int body_a, int body_b, BaseVec3 a_loc, BaseVec3 b_loc, BaseVec3 ax_a, BaseVec3 ax_b) {
    if (!world_ptr) return -1;
    return pcore_world_add_hinge_joint((PCoreWorld*)world_ptr, body_a, body_b,
                                       (Vec3){a_loc.x, a_loc.y, a_loc.z},
                                       (Vec3){b_loc.x, b_loc.y, b_loc.z},
                                       (Vec3){ax_a.x, ax_a.y, ax_a.z},
                                       (Vec3){ax_b.x, ax_b.y, ax_b.z});
}

static int srv_world_add_slider_joint(void* world_ptr, int body_a, int body_b, BaseVec3 a_loc, BaseVec3 b_loc, BaseVec3 ax_a, BaseVec3 ax_b, double rest_offset) {
    if (!world_ptr) return -1;
    return pcore_world_add_slider_joint((PCoreWorld*)world_ptr, body_a, body_b,
                                        (Vec3){a_loc.x, a_loc.y, a_loc.z},
                                        (Vec3){b_loc.x, b_loc.y, b_loc.z},
                                        (Vec3){ax_a.x, ax_a.y, ax_a.z},
                                        (Vec3){ax_b.x, ax_b.y, ax_b.z},
                                        rest_offset);
}

static void srv_world_set_joint_softness(void* world_ptr, int joint_id, double freq_hz, double damping, bool tension_only) {
    if (world_ptr) pcore_world_set_joint_softness((PCoreWorld*)world_ptr, joint_id, freq_hz, damping, tension_only);
}

static void srv_world_set_momentum(void* world_ptr, int body_id, BaseVec3 mom) {
    PCoreWorld* w = (PCoreWorld*)world_ptr;
    if (!w || body_id < 0 || body_id >= w->body_count) return;
    w->bodies[body_id].mom = (Vec3){mom.x, mom.y, mom.z};
}

static void srv_world_set_mass(void* world_ptr, int body_id, double mass) {
    PCoreWorld* w = (PCoreWorld*)world_ptr;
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

static double srv_world_get_mass(void* world_ptr, int body_id) {
    PCoreWorld* w = (PCoreWorld*)world_ptr;
    if (!w || body_id < 0 || body_id >= w->body_count) return 0.0;
    return w->bodies[body_id].mass;
}

static void srv_world_apply_impulse(void* world_ptr, int body_id, BaseVec3 imp, BaseVec3 r) {
    if (!world_ptr) return;
    pcore_world_apply_impulse((PCoreWorld*)world_ptr, body_id, (Vec3){imp.x, imp.y, imp.z}, (Vec3){r.x, r.y, r.z});
}

static void srv_world_step(void* world_ptr, double dt, int solver_iterations) {
    if (world_ptr) pcore_world_step((PCoreWorld*)world_ptr, dt, solver_iterations);
}

static PCoreService g_pcore_srv = {
    srv_step,
    srv_reset_demo,
    srv_shoot_impulse,
    srv_get_render_bodies,
    srv_get_body_transform,
    srv_create_world,
    srv_destroy_world,
    pcore_init_tables,
    srv_register_material,
    pcore_set_pair,
    pcore_load_materials_from_files,
    pcore_find_material_id,
    srv_world_init,
    srv_world_add_sphere,
    srv_world_add_box,
    srv_world_add_sphere_auto,
    srv_world_add_box_auto,
    srv_world_add_plane,
    srv_world_add_ball_joint,
    srv_world_add_distance_joint,
    srv_world_add_hinge_joint,
    srv_world_add_slider_joint,
    srv_world_set_joint_softness,
    srv_world_set_momentum,
    srv_world_set_mass,
    srv_world_get_mass,
    srv_world_apply_impulse,
    srv_world_step
};

static bool on_load(BaseHost* host) {
    g_host = host;
    host->pcore = &g_pcore_srv;
    return true;
}

static void on_update(BaseHost* host, double dt) {
    (void)host;
    srv_step(dt);
}

static void on_unload(BaseHost* host) {
    (void)host;
    g_host = NULL;
}

static PluginDescriptor g_desc = {"pcore", "base", on_load, on_update, on_unload};
PLUGIN_EXPORT PluginDescriptor* get_plugin_descriptor(void) { return &g_desc; }