#ifndef PCORE_WORLD_H
#define PCORE_WORLD_H
#include "pcore_types.h"
typedef struct PCoreWorld
{
    PCoreBody bodies[PCORE_MAX_BODIES];
    int body_count;
    PCorePlane planes[PCORE_MAX_PLANES];
    int plane_count;
    PCoreJoint joints[PCORE_MAX_JOINTS];
    int joint_count;
    PCoreManifold manifolds[PCORE_MAX_BODIES * 4];
    int manifold_count;
    PCoreManifold prev_manifolds[PCORE_MAX_BODIES * 4];
    int prev_manifold_count;
    double gravity;
    double medium_density;
} PCoreWorld;

void pcore_init_tables(void);
void pcore_register_material(int id, PCoreMaterial mat);
void pcore_set_pair(int id_a, int id_b, double e, double mu);
bool pcore_load_materials_from_files(const char *mat_path, const char *pair_path);
int  pcore_find_material_id(const char *name);

void pcore_world_init(PCoreWorld *w, double gravity, double medium_density);
int  pcore_world_add_sphere(PCoreWorld *w, Vec3 pos, double radius, double mass, int mat_id);
int  pcore_world_add_box(PCoreWorld *w, Vec3 pos, Vec3 half_extents, double mass, int mat_id);
int  pcore_world_add_sphere_auto(PCoreWorld *w, Vec3 pos, double radius, int mat_id, bool is_static);
int  pcore_world_add_box_auto(PCoreWorld *w, Vec3 pos, Vec3 half_extents, int mat_id, bool is_static);
int  pcore_world_add_plane(PCoreWorld *w, Vec3 point, Vec3 normal, int mat_id);
int  pcore_world_add_ball_joint(PCoreWorld *w, int body_a, int body_b, Vec3 anchor_a, Vec3 anchor_b);
int  pcore_world_add_distance_joint(PCoreWorld *w, int body_a, int body_b, Vec3 anchor_a, Vec3 anchor_b, double rest_length);
int  pcore_world_add_hinge_joint(PCoreWorld *w, int body_a, int body_b, Vec3 anchor_a, Vec3 anchor_b, Vec3 axis_a, Vec3 axis_b);
void pcore_world_apply_impulse(PCoreWorld *w, int body_id, Vec3 impulse, Vec3 contact_r);
void pcore_world_step(PCoreWorld *w, double dt, int solver_iterations);
void pcore_world_set_joint_softness(PCoreWorld *w, int joint_id, double frequency_hz, double damping, bool tension_only);
int pcore_world_add_slider_joint(PCoreWorld *w, int body_a, int body_b, Vec3 anchor_a, Vec3 anchor_b, Vec3 axis_a, Vec3 axis_b, double rest_offset);
#endif
