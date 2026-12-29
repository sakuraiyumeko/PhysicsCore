#include "pcore_api.h"
#include "pcore_field.h"
#include "pcore_platform.h"
#include "pcore_query.h"
#include "pcore_surface.h"
#include "pcore_world.h"
#include <string.h>

static inline Vec3 to_v3(PCoreVec3 v) { return (Vec3){v.x, v.y, v.z}; }

PCORE_API PCoreWorld *pcore_sdk_create_world(double gravity, double medium_density)
{
    return pcore_sdk_create_world_ex(gravity, medium_density, NULL);
}

/* Construction with a custom allocator: the world itself comes from the same allocator,
   so pcore_sdk_destroy_world copying the allocator to the stack and freeing it afterwards is self-consistent. */
PCORE_API PCoreWorld *pcore_sdk_create_world_ex(double gravity, double medium_density,
                                                const PCoreAllocatorSpec *spec)
{
    PCoreAllocator alloc;
    pcore_allocator_set_default(&alloc);
    if (spec)
    {
        if (!spec->alloc || !spec->free)
            return NULL;
        alloc.ctx = spec->user;
        alloc.alloc = spec->alloc;
        alloc.free = spec->free;
    }
    PCoreWorld *w = (PCoreWorld *)pcore_allocator_alloc(&alloc, sizeof(PCoreWorld));
    if (!w)
        return NULL;
    /* Must be zeroed as a whole: pcore_world_init frees pointers in the shape table - never gamble on garbage */
    memset(w, 0, sizeof(PCoreWorld));
    w->allocator = alloc;
    w->clock_hook = NULL; /* NULL = use the platform default clock */
    w->clock_ctx = NULL;
    pcore_init_tables(w);
    pcore_world_init(w, gravity, medium_density);
    return w;
}

PCORE_API void pcore_sdk_set_clock(PCoreWorld *w, PCoreClockFn now_us, void *ctx)
{
    if (!w)
        return;
    /* Public PCoreClockFn matches internal PCoreClockHook in signature (double(void*)),
       only the typedef names differ (redline 3: public/internal types keep different names), so assign directly. */
    w->clock_hook = now_us;
    w->clock_ctx = ctx;
}

PCORE_API void pcore_sdk_world_init(PCoreWorld *w, double gravity, double medium_density)
{
    pcore_world_init(w, gravity, medium_density);
}

PCORE_API void pcore_sdk_step(PCoreWorld *w, double dt, int sub_steps, int solver_iterations)
{
    if (!w || dt <= 0.0)
        return;
    if (sub_steps < 1)
        sub_steps = 1;
    double sub_dt = dt / (double)sub_steps;
    for (int i = 0; i < sub_steps; ++i)
    {
        pcore_world_step(w, sub_dt, solver_iterations);
    }
}

PCORE_API void pcore_sdk_init_tables(PCoreWorld *w)
{
    pcore_init_tables(w);
}

PCORE_API void pcore_sdk_register_material(PCoreWorld *w, int id, double e, double mu, double cd1, double cd2, double rot_drag)
{
    pcore_register_material(w, id, (PCoreMaterial){e, mu, cd1, cd2, rot_drag});
}

PCORE_API void pcore_sdk_set_pair(PCoreWorld *w, int id_a, int id_b, double e, double mu)
{
    pcore_set_pair(w, id_a, id_b, e, mu);
}

PCORE_API int pcore_sdk_add_sphere(PCoreWorld *w, PCoreVec3 pos, double radius, double mass, int mat_id)
{
    return pcore_world_add_sphere(w, to_v3(pos), radius, mass, mat_id);
}

PCORE_API int pcore_sdk_add_capsule(PCoreWorld *w, PCoreVec3 pos, double radius, double half_height, double mass, int mat_id)
{
    return pcore_world_add_capsule(w, to_v3(pos), radius, half_height, mass, mat_id);
}

PCORE_API int pcore_sdk_add_box(PCoreWorld *w, PCoreVec3 pos, PCoreVec3 half_extents, double mass, int mat_id)
{
    return pcore_world_add_box(w, to_v3(pos), to_v3(half_extents), mass, mat_id);
}

PCORE_API int pcore_sdk_add_plane(PCoreWorld *w, PCoreVec3 point, PCoreVec3 normal, int mat_id)
{
    return pcore_world_add_plane(w, to_v3(point), to_v3(normal), mat_id);
}

PCORE_API void pcore_sdk_set_collision_filter(PCoreWorld *w, int body_id, uint32_t category_bits, uint32_t mask_bits)
{
    pcore_world_set_collision_filter(w, body_id, category_bits, mask_bits);
}

PCORE_API void pcore_sdk_set_ccd(PCoreWorld *w, int body_id, double motion_threshold)
{
    pcore_world_set_ccd(w, body_id, motion_threshold);
}

PCORE_API int pcore_sdk_add_ball_joint(PCoreWorld *w, int body_a, int body_b, PCoreVec3 anchor_a, PCoreVec3 anchor_b)
{
    return pcore_world_add_ball_joint(w, body_a, body_b, to_v3(anchor_a), to_v3(anchor_b));
}

PCORE_API int pcore_sdk_add_distance_joint(PCoreWorld *w, int body_a, int body_b, PCoreVec3 anchor_a, PCoreVec3 anchor_b, double rest_len)
{
    return pcore_world_add_distance_joint(w, body_a, body_b, to_v3(anchor_a), to_v3(anchor_b), rest_len);
}

PCORE_API int pcore_sdk_add_hinge_joint(PCoreWorld *w, int body_a, int body_b, PCoreVec3 anchor_a, PCoreVec3 anchor_b, PCoreVec3 axis_a, PCoreVec3 axis_b)
{
    return pcore_world_add_hinge_joint(w, body_a, body_b, to_v3(anchor_a), to_v3(anchor_b), to_v3(axis_a), to_v3(axis_b));
}

PCORE_API int pcore_sdk_add_slider_joint(PCoreWorld *w, int body_a, int body_b, PCoreVec3 anchor_a, PCoreVec3 anchor_b, PCoreVec3 axis_a, PCoreVec3 axis_b, double rest_offset)
{
    return pcore_world_add_slider_joint(w, body_a, body_b, to_v3(anchor_a), to_v3(anchor_b), to_v3(axis_a), to_v3(axis_b), rest_offset);
}

PCORE_API int pcore_sdk_add_6dof_joint(PCoreWorld *w, int body_a, int body_b, PCoreVec3 anchor_a, PCoreVec3 anchor_b,
                                       PCoreQuat frame_a, PCoreQuat frame_b)
{
    Quat fa = (Quat){frame_a.w, frame_a.x, frame_a.y, frame_a.z};
    Quat fb = (Quat){frame_b.w, frame_b.x, frame_b.y, frame_b.z};
    return pcore_world_add_6dof_joint(w, body_a, body_b, to_v3(anchor_a), to_v3(anchor_b), fa, fb);
}
PCORE_API void pcore_sdk_set_6dof_axis_limit(PCoreWorld *w, int joint_id, int axis, bool enable, double lower, double upper)
{
    pcore_world_set_6dof_axis_limit(w, joint_id, axis, enable, lower, upper);
}
PCORE_API void pcore_sdk_set_6dof_axis_soft(PCoreWorld *w, int joint_id, int axis, double frequency_hz, double damping_ratio)
{
    pcore_world_set_6dof_axis_soft(w, joint_id, axis, frequency_hz, damping_ratio);
}
PCORE_API void pcore_sdk_set_6dof_axis_drive(PCoreWorld *w, int joint_id, int axis, bool enable, double target_pos,
                                             double target_vel, double stiffness, double damping, double max_impulse)
{
    pcore_world_set_6dof_axis_drive(w, joint_id, axis, enable, target_pos, target_vel, stiffness, damping, max_impulse);
}

PCORE_API void pcore_sdk_set_joint_softness(PCoreWorld *w, int joint_id, double freq_hz, double damping, bool tension_only)
{
    pcore_world_set_joint_softness(w, joint_id, freq_hz, damping, tension_only);
}

PCORE_API void pcore_sdk_set_joint_limit(PCoreWorld *w, int joint_id, bool enable, double lower_limit, double upper_limit)
{
    pcore_world_set_joint_limit(w, joint_id, enable, lower_limit, upper_limit);
}

PCORE_API void pcore_sdk_set_ball_joint_limit(PCoreWorld *w, int joint_id, bool enable_cone, double cone_max_angle,
                                               bool enable_twist, double twist_lower, double twist_upper,
                                               PCoreVec3 ref_axis_a, PCoreVec3 ref_axis_b)
{
    pcore_world_set_ball_joint_limit(w, joint_id, enable_cone, cone_max_angle, enable_twist, twist_lower, twist_upper,
                                     to_v3(ref_axis_a), to_v3(ref_axis_b));
}

PCORE_API void pcore_sdk_set_ball_joint_drive(PCoreWorld *w, int joint_id, bool enable, PCoreQuat target_rot,
                                              double stiffness, double damping, double max_impulse)
{
    Quat q = (Quat){target_rot.w, target_rot.x, target_rot.y, target_rot.z};
    pcore_world_set_ball_joint_drive(w, joint_id, enable, q, stiffness, damping, max_impulse);
}

PCORE_API void pcore_sdk_set_joint_collide_connected(PCoreWorld *w, int joint_id, bool enable)
{
    pcore_world_set_joint_collide_connected(w, joint_id, enable);
}
PCORE_API void pcore_sdk_set_joint_motor(PCoreWorld *w, int joint_id, bool enable, double motor_speed, double max_motor_force)
{
    pcore_world_set_joint_motor(w, joint_id, enable, motor_speed, max_motor_force);
}

PCORE_API void pcore_sdk_apply_impulse(PCoreWorld *w, int body_id, PCoreVec3 impulse, PCoreVec3 local_offset)
{
    pcore_world_apply_impulse(w, body_id, to_v3(impulse), to_v3(local_offset));
}

PCORE_API void pcore_sdk_apply_force(PCoreWorld *w, int body_id, PCoreVec3 force, PCoreVec3 local_offset)
{
    pcore_world_apply_force(w, body_id, to_v3(force), to_v3(local_offset));
}

PCORE_API void pcore_sdk_apply_torque(PCoreWorld *w, int body_id, PCoreVec3 torque)
{
    pcore_world_apply_torque(w, body_id, to_v3(torque));
}

PCORE_API void pcore_sdk_set_momentum(PCoreWorld *w, int body_id, PCoreVec3 mom)
{
    if (!w || body_id < 0 || body_id >= w->body_count)
        return;
    PCoreBody *b = &w->bodies[body_id];
    Vec3 m = to_v3(mom);
    /* Setting momentum is setting velocity: non-zero momentum must wake a sleeping body,
       otherwise "impulse applied but nothing moves" becomes the hardest class of bug to chase. */
    if (m.x != 0.0 || m.y != 0.0 || m.z != 0.0)
    {
        b->sleeping = false;
        b->sleep_timer = 0.0;
    }
    b->mom = m;
}

PCORE_API void pcore_sdk_set_mass(PCoreWorld *w, int body_id, double mass)
{
    pcore_world_set_mass(w, body_id, mass);
}

/* ---- Batch TA: per-body policy wrappers (no type adaptation needed, so they forward directly) ---- */
PCORE_API void pcore_sdk_set_body_allow_sleep(PCoreWorld *w, int body_id, bool allow_sleep)
{
    pcore_world_set_body_allow_sleep(w, body_id, allow_sleep);
}

PCORE_API void pcore_sdk_set_body_gravity_scale(PCoreWorld *w, int body_id, double scale)
{
    pcore_world_set_body_gravity_scale(w, body_id, scale);
}

PCORE_API void pcore_sdk_set_body_damping(PCoreWorld *w, int body_id, double linear_damping,
                                          double angular_damping)
{
    pcore_world_set_body_damping(w, body_id, linear_damping, angular_damping);
}

PCORE_API void pcore_sdk_set_contact_listener(PCoreWorld *w, PCoreContactEventFn fn, void *ctx)
{
    pcore_world_set_contact_listener(w, fn, ctx);
}

PCORE_API void pcore_sdk_set_rotation(PCoreWorld *w, int body_id, PCoreQuat rot)
{
    pcore_world_set_rotation(w, body_id, (Quat){rot.w, rot.x, rot.y, rot.z});
}

PCORE_API double pcore_sdk_get_mass(const PCoreWorld *w, int body_id)
{
    if (!w || body_id < 0 || body_id >= w->body_count)
        return 0.0;
    return w->bodies[body_id].mass;
}

PCORE_API int pcore_sdk_get_body_material(const PCoreWorld *w, int body_id)
{
    if (!w || body_id < 0 || body_id >= w->body_count || !w->bodies[body_id].active)
        return -1;
    return w->bodies[body_id].mat_id;
}

PCORE_API int pcore_sdk_get_plane_material(const PCoreWorld *w, int plane_id)
{
    if (!w || plane_id < 0 || plane_id >= w->plane_count)
        return -1;
    return w->planes[plane_id].mat_id;
}

PCORE_API int pcore_sdk_get_body_count(const PCoreWorld *w)
{
    return w ? w->body_count : 0;
}

PCORE_API bool pcore_sdk_get_transform(const PCoreWorld *w, int body_id, PCoreVec3 *out_pos, PCoreQuat *out_rot)
{
    if (!w || body_id < 0 || body_id >= w->body_count)
        return false;
    const PCoreBody *b = &w->bodies[body_id];
    if (out_pos)
        *out_pos = (PCoreVec3){b->pos.x, b->pos.y, b->pos.z};
    if (out_rot)
        *out_rot = (PCoreQuat){b->rot.w, b->rot.x, b->rot.y, b->rot.z};
    return true;
}

PCORE_API bool pcore_sdk_get_body_render_data(const PCoreWorld *w, int body_id, int *out_shape, PCoreVec3 *out_pos, PCoreQuat *out_rot, PCoreVec3 *out_half_ext)
{
    if (!w || body_id < 0 || body_id >= w->body_count || !w->bodies[body_id].active)
        return false;
    const PCoreBody *b = &w->bodies[body_id];
    if (out_shape)
        *out_shape = (int)b->shape;
    if (out_pos)
        *out_pos = (PCoreVec3){b->pos.x, b->pos.y, b->pos.z};
    if (out_rot)
        *out_rot = (PCoreQuat){b->rot.w, b->rot.x, b->rot.y, b->rot.z};
    if (out_half_ext)
    {
        if (b->shape == PCORE_SHAPE_SPHERE)
            *out_half_ext = (PCoreVec3){b->radius, b->radius, b->radius};
        else if (b->shape == PCORE_SHAPE_CAPSULE)
            *out_half_ext = (PCoreVec3){b->radius, b->half_extents.y, b->radius};
        else
            *out_half_ext = (PCoreVec3){b->half_extents.x, b->half_extents.y, b->half_extents.z};
    }
    return true;
}

/* Display half-extents for rendering: sphere (r,r,r), capsule (r,half_h,r), otherwise the half extents.
   Note bare spheres (from add_sphere) have no shape_asset and half_extents is always 0, so radius must be used. */
static Vec3 display_half_ext(PCoreShape type, double radius, Vec3 half_ext)
{
    if (type == PCORE_SHAPE_SPHERE)
        return (Vec3){radius, radius, radius};
    if (type == PCORE_SHAPE_CAPSULE)
        return (Vec3){radius, half_ext.y, radius};
    return half_ext;
}

/* Fill one drawable part. Since commit 3 the **view edge table is out of the kernel entirely**:
   only the vertex stream (the collision data itself) is handed out; edges / edge_count stay NULL / 0.
   Callers that want wireframes call pcore_debug_build_convex_edges() into their own buffer.
   So this function is read-only: no more writing to the world just to lazily build caches. */
static void fill_render_part(PCoreRenderPart *p, PCoreShape type, Vec3 half_ext, Vec3 local_pos,
                             const PCoreShapeAsset *asset, Quat local_rot)
{
    Vec3 disp = display_half_ext(type, asset ? asset->radius : 0.0, half_ext);
    p->shape = (int)type;
    p->local_pos = (PCoreVec3){local_pos.x, local_pos.y, local_pos.z};
    p->local_rot = (PCoreQuat){local_rot.w, local_rot.x, local_rot.y, local_rot.z};
    p->half_ext = (PCoreVec3){disp.x, disp.y, disp.z};
    p->points = NULL;
    p->point_count = 0;
    p->edges = NULL;
    p->edge_count = 0;
    if (type == PCORE_SHAPE_CONVEX && asset && asset->convex_verts)
    {
        /* Vec3 is three consecutive doubles, hand it out for the render layer (read-only, lifetime tied to the shape asset) */
        p->points = (const double *)asset->convex_verts;
        p->point_count = asset->convex_vert_count;
    }
}

PCORE_API int pcore_sdk_get_body_render_parts(const PCoreWorld *w, int body_id, PCoreRenderPart *out_parts, int max_parts)
{
    if (!w || !out_parts || max_parts <= 0)
        return 0;
    if (body_id < 0 || body_id >= w->body_count || !w->bodies[body_id].active)
        return 0;
    const PCoreBody *b = &w->bodies[body_id];

    if (b->shape == PCORE_SHAPE_COMPOUND && b->shape_asset)
    {
        int n = 0;
        for (int c = 0; c < b->shape_asset->child_count && n < max_parts; ++c)
        {
            const PCoreCompoundChild *ch = &b->shape_asset->children[c];
            if (!ch->child_asset)
                continue;
            fill_render_part(&out_parts[n], ch->child_asset->type, ch->child_asset->half_extents, ch->local_pos,
                             ch->child_asset, ch->local_rot);
            n++;
        }
        return n;
    }

    fill_render_part(&out_parts[0], b->shape, b->half_extents, (Vec3){0.0, 0.0, 0.0}, b->shape_asset,
                     (Quat){1.0, 0.0, 0.0, 0.0});
    /* Bare shapes have no shape_asset, so the size has to come from the body's own radius */
    Vec3 disp = display_half_ext(b->shape, b->radius, b->half_extents);
    out_parts[0].half_ext = (PCoreVec3){disp.x, disp.y, disp.z};
    return 1;
}

PCORE_API bool pcore_sdk_get_body_aabb(const PCoreWorld *w, int body_id, PCoreAABBInfo *out_aabb)
{
    if (!w || !out_aabb)
        return false;
    PCoreAABB box;
    if (!pcore_world_get_body_aabb(w, body_id, &box))
        return false;
    out_aabb->min = (PCoreVec3){box.min.x, box.min.y, box.min.z};
    out_aabb->max = (PCoreVec3){box.max.x, box.max.y, box.max.z};
    return true;
}

PCORE_API int pcore_sdk_get_contact_count(const PCoreWorld *w)
{
    return w ? w->contacts.count : 0;
}

PCORE_API bool pcore_sdk_get_contact(const PCoreWorld *w, int index, PCoreContactInfo *out_info)
{
    if (!w || !out_info || index < 0 || index >= w->contacts.count)
        return false;
    const PCoreManifold *m = &w->contacts.manifolds[index];
    out_info->body_a = m->body_a;
    out_info->body_b = m->body_b;
    out_info->plane_idx = m->plane_idx;
    out_info->normal = (PCoreVec3){m->normal.x, m->normal.y, m->normal.z};
    double sum_jn = 0.0, max_pen = 0.0;
    Vec3 avg_pt = {0.0, 0.0, 0.0};
    for (int i = 0; i < m->point_count; ++i)
    {
        sum_jn += m->points[i].acc_jn;
        if (m->points[i].penetration > max_pen)
            max_pen = m->points[i].penetration;
        avg_pt.x += m->points[i].world_pt.x;
        avg_pt.y += m->points[i].world_pt.y;
        avg_pt.z += m->points[i].world_pt.z;
    }
    if (m->point_count > 0)
    {
        double inv_c = 1.0 / (double)m->point_count;
        avg_pt.x *= inv_c;
        avg_pt.y *= inv_c;
        avg_pt.z *= inv_c;
    }
    out_info->contact_point = (PCoreVec3){avg_pt.x, avg_pt.y, avg_pt.z};
    out_info->penetration = max_pen;
    out_info->normal_impulse = sum_jn;
    return true;
}

PCORE_API bool pcore_sdk_raycast(const PCoreWorld *w, PCoreVec3 origin, PCoreVec3 dir, double max_dist, uint32_t layer_mask, PCoreRayHitInfo *out_hit)
{
    if (!w || !out_hit)
        return false;
    PCoreRayHit hit;
    if (!pcore_world_raycast(w, to_v3(origin), to_v3(dir), max_dist, layer_mask, &hit))
    {
        out_hit->hit = false;
        return false;
    }
    out_hit->hit = true;
    out_hit->body_id = hit.body_id;
    out_hit->plane_id = hit.plane_id;
    out_hit->point = (PCoreVec3){hit.point.x, hit.point.y, hit.point.z};
    out_hit->normal = (PCoreVec3){hit.normal.x, hit.normal.y, hit.normal.z};
    out_hit->distance = hit.distance;
    return true;
}

PCORE_API int pcore_sdk_overlap_sphere(const PCoreWorld *w, PCoreVec3 center, double radius, uint32_t layer_mask, int *out_body_ids, int max_results)
{
    return pcore_world_overlap_sphere(w, to_v3(center), radius, layer_mask, out_body_ids, max_results);
}

PCORE_API int pcore_sdk_overlap_aabb(const PCoreWorld *w, PCoreAABBInfo box, uint32_t layer_mask, int *out_body_ids, int max_results)
{
    PCoreAABB b = {to_v3(box.min), to_v3(box.max)};
    return pcore_world_overlap_aabb(w, b, layer_mask, out_body_ids, max_results);
}

PCORE_API void pcore_sdk_destroy_world(PCoreWorld *w)
{
    if (!w)
        return;
    /* Redline 5: copy the allocator to the stack first, then destroy shapes and debug edge
       tables in order, and free PCoreWorld itself with the **local allocator** - w is unusable by then. */
    PCoreAllocator alloc = w->allocator;
    pcore_world_clear_shapes(w); /* shape assets + lazy debug edge tables are reclaimed here */
    pcore_allocator_free(&alloc, w);
}

PCORE_API int pcore_sdk_create_sphere_shape(PCoreWorld *w, double radius)
{
    return pcore_world_create_sphere_shape(w, radius);
}

PCORE_API int pcore_sdk_create_box_shape(PCoreWorld *w, PCoreVec3 half_extents)
{
    return pcore_world_create_box_shape(w, to_v3(half_extents));
}

PCORE_API int pcore_sdk_create_capsule_shape(PCoreWorld *w, double radius, double half_height)
{
    return pcore_world_create_capsule_shape(w, radius, half_height);
}

PCORE_API int pcore_sdk_create_mesh_shape(PCoreWorld *w, const PCoreVec3 *vertices, int vertex_count, const int *indices, int index_count)
{
    return pcore_world_create_mesh_shape(w, (const Vec3 *)vertices, vertex_count, indices, index_count);
}

PCORE_API bool pcore_sdk_destroy_shape(PCoreWorld *w, int shape_id)
{
    return pcore_world_destroy_shape(w, shape_id);
}

PCORE_API int pcore_sdk_add_body_with_shape(PCoreWorld *w, int shape_id, PCoreVec3 pos, double mass, int mat_id)
{
    return pcore_world_add_body_with_shape(w, shape_id, to_v3(pos), mass, mat_id);
}

PCORE_API bool pcore_sdk_remove_body(PCoreWorld *w, int body_id)
{
    return pcore_world_remove_body(w, body_id);
}

PCORE_API bool pcore_sdk_remove_joint(PCoreWorld *w, int joint_id)
{
    return pcore_world_remove_joint(w, joint_id);
}

PCORE_API int pcore_sdk_create_convex_shape(PCoreWorld *w, const PCoreVec3 *vertices, int vertex_count)
{
    return pcore_world_create_convex_shape(w, (const Vec3 *)vertices, vertex_count);
}

PCORE_API void pcore_sdk_set_position(PCoreWorld *w, int body_id, PCoreVec3 pos)
{
    pcore_world_set_position(w, body_id, to_v3(pos));
}

PCORE_API bool pcore_sdk_get_velocity(const PCoreWorld *w, int body_id, PCoreVec3 *out_lin_vel, PCoreVec3 *out_ang_vel)
{
    if (!w || body_id < 0 || body_id >= w->body_count || !w->bodies[body_id].active)
        return false;
    const PCoreBody *b = &w->bodies[body_id];
    bool has_vel = (b->mass > 0.0 && !b->sleeping);
    if (out_lin_vel)
    {
        *out_lin_vel = has_vel ? (PCoreVec3){b->mom.x / b->mass, b->mom.y / b->mass, b->mom.z / b->mass}
                               : (PCoreVec3){0.0, 0.0, 0.0};
    }
    if (out_ang_vel)
    {
        Vec3 av = pcore_world_get_angular_velocity(w, body_id);
        *out_ang_vel = (PCoreVec3){av.x, av.y, av.z};
    }
    return true;
}

PCORE_API void pcore_sdk_set_angular_momentum(PCoreWorld *w, int body_id, PCoreVec3 ang_mom)
{
    pcore_world_set_angular_momentum(w, body_id, to_v3(ang_mom));
}

PCORE_API int pcore_sdk_create_func_surface_shape(PCoreWorld *w, PCoreSurfaceHeightFn height_fn,
                                                 PCoreSurfaceGradFn grad_fn, PCoreSurfaceDomainFn domain_fn,
                                                 void *ctx, PCoreVec3 bounds_min, PCoreVec3 bounds_max)
{
#if PCORE_ENABLE_SURFACE
    /* The public typedefs and the internal hooks have identical signatures, only the names differ
       (boundary isolation rule), so the assignment needs no cast. */
    return pcore_surface_create_shape(w, height_fn, grad_fn, domain_fn, ctx, to_v3(bounds_min), to_v3(bounds_max));
#else
    (void)w;
    (void)height_fn;
    (void)grad_fn;
    (void)domain_fn;
    (void)ctx;
    (void)bounds_min;
    (void)bounds_max;
    return -1; /* built without PCORE_ENABLE_SURFACE */
#endif
}

/* Adapter for the one place where the public/internal split really does need a cast:
   PCoreVec3 and Vec3 are two distinct (but layout-identical) struct types, so the two function
   pointer types are formally incompatible. The cast is applied once, at registration, through
   void(*)(void) to keep -Wcast-function-type quiet; the hot path pays nothing. */
/* Type-safe bridge between the public PCoreVec3 callback and the internal Vec3 hook.
   The old code pushed PCoreForceFieldFn through void(*)(void) and had pcore_field.c call it as a
   different type -- undefined behaviour (C11 6.3.2.3p8) that happened to work on x86-64. Here the
   trampoline IS a PCoreForceFieldHook, converts field by field, and calls the user function through
   its own type. */
static Vec3 sdk_force_field_bridge(int body_id, Vec3 pos, Vec3 vel, double mass, double sim_time, void *ctx)
{
    const PCoreForceFieldUser *u = (const PCoreForceFieldUser *)ctx;
    const PCoreVec3 p = {pos.x, pos.y, pos.z};
    const PCoreVec3 v = {vel.x, vel.y, vel.z};
    const PCoreVec3 f = u->user_fn(body_id, p, v, mass, sim_time, u->user_ctx);
    return (Vec3){f.x, f.y, f.z};
}

PCORE_API int pcore_sdk_add_force_field(PCoreWorld *w, PCoreForceFieldFn fn, void *ctx, uint32_t layer_mask)
{
#if PCORE_ENABLE_FIELD
    if (!fn)
        return -1;
    return pcore_field_add_bridged(w, sdk_force_field_bridge, fn, ctx, layer_mask);
#else
    (void)w;
    (void)fn;
    (void)ctx;
    (void)layer_mask;
    return -1; /* built without PCORE_ENABLE_FIELD */
#endif
}

PCORE_API bool pcore_sdk_remove_force_field(PCoreWorld *w, int field_id)
{
#if PCORE_ENABLE_FIELD
    return pcore_field_remove(w, field_id);
#else
    (void)w;
    (void)field_id;
    return false;
#endif
}

PCORE_API void pcore_sdk_clear_force_fields(PCoreWorld *w)
{
#if PCORE_ENABLE_FIELD
    pcore_field_clear(w);
#else
    (void)w;
#endif
}

PCORE_API int pcore_sdk_create_compound_shape(PCoreWorld *w, const int *child_shape_ids, const PCoreVec3 *local_positions, const double *weights, int child_count)
{
    return pcore_world_create_compound_shape(w, child_shape_ids, (const Vec3 *)local_positions, weights, child_count);
}

PCORE_API int pcore_sdk_create_compound_shape_ex(PCoreWorld *w, const int *child_shape_ids,
                                                 const PCoreVec3 *local_positions, const PCoreQuat *local_rotations,
                                                 const double *weights, int child_count)
{
    /* PCoreQuat matches the internal Quat layout (four doubles w,x,y,z), hand it to the world layer directly */
    return pcore_world_create_compound_shape_ex(w, child_shape_ids, (const Vec3 *)local_positions,
                                                (const Quat *)local_rotations, weights, child_count);
}

PCORE_API void pcore_sdk_set_step_profiling(PCoreWorld *w, bool enable)
{
    pcore_world_set_profiling(w, enable);
}

PCORE_API bool pcore_sdk_get_step_stats(const PCoreWorld *w, PCoreStepStatsInfo *out_stats)
{
    if (!w || !out_stats)
        return false;
    out_stats->t_gravity = w->stats.t_gravity;
    out_stats->t_integrate = w->stats.t_integrate;
    out_stats->t_broadphase = w->stats.t_broadphase;
    out_stats->t_narrowphase = w->stats.t_narrowphase;
    out_stats->t_vel_solver = w->stats.t_vel_solver;
    out_stats->t_pos_solver = w->stats.t_pos_solver;
    out_stats->t_sleep = w->stats.t_sleep;
    return w->stats.enabled != 0;
}
