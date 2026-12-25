#include "pcore_joint.h"
#include "pcore_single.h"
#include <math.h>
#include <stddef.h>

#define PI_VAL 3.14159265358979323846

enum
{
    AX_X = 0,
    AX_Y = 1,
    AX_Z = 2,
    AX_DIM = 3
};

static inline Vec3 v3_add(Vec3 a, Vec3 b) { return (Vec3){a.x + b.x, a.y + b.y, a.z + b.z}; }
static inline Vec3 v3_sub(Vec3 a, Vec3 b) { return (Vec3){a.x - b.x, a.y - b.y, a.z - b.z}; }
static inline Vec3 v3_scale(Vec3 a, double s) { return (Vec3){a.x * s, a.y * s, a.z * s}; }
static inline double v3_dot(Vec3 a, Vec3 b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
static inline Vec3 v3_cross(Vec3 a, Vec3 b)
{
    return (Vec3){a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x};
}
static inline double v3_len(Vec3 a) { return sqrt(v3_dot(a, a)); }
static inline Vec3 v3_norm(Vec3 a)
{
    double l = v3_len(a);
    return (l > 1e-12) ? v3_scale(a, 1.0 / l) : (Vec3){0.0, 0.0, 1.0};
}

static void build_axis_tangents(Vec3 axis, Vec3 *t1, Vec3 *t2)
{
    Vec3 ref = (fabs(axis.x) < 0.7) ? (Vec3){1.0, 0.0, 0.0} : (Vec3){0.0, 1.0, 0.0};
    *t1 = v3_norm(v3_cross(axis, ref));
    *t2 = v3_cross(axis, *t1);
}

static Vec3 local_to_world_vec(const Vec3 axes[AX_DIM], Vec3 local)
{
    return v3_add(v3_add(v3_scale(axes[AX_X], local.x), v3_scale(axes[AX_Y], local.y)),
                  v3_scale(axes[AX_Z], local.z));
}

static double angular_inv_inertia_along_dir(const PCoreBody *b, const Vec3 axes[AX_DIM], Vec3 dir)
{
    if (!b || b->mass <= 0.0)
        return 0.0;
    double cx = v3_dot(dir, axes[AX_X]);
    double cy = v3_dot(dir, axes[AX_Y]);
    double cz = v3_dot(dir, axes[AX_Z]);
    return cx * cx * b->inv_inertia_b.x + cy * cy * b->inv_inertia_b.y + cz * cz * b->inv_inertia_b.z;
}

static void eval_joint_dir_terms(const PCoreBody *a, const PCoreBody *b, const Vec3 ax_a[AX_DIM], const Vec3 ax_b[AX_DIM],
                                 Vec3 r_a, Vec3 r_b, Vec3 dir, double *out_prel, double *out_denom)
{
    bool a_dyn = (a && a->mass > 0.0);
    bool b_dyn = (b && b->mass > 0.0);
    Vec3 wa = a_dyn ? pcore_single_ang_vel(a, ax_a) : (Vec3){0, 0, 0};
    Vec3 wb = b_dyn ? pcore_single_ang_vel(b, ax_b) : (Vec3){0, 0, 0};
    Vec3 pa = a_dyn ? v3_add(a->mom, v3_scale(v3_cross(wa, r_a), a->mass)) : (Vec3){0, 0, 0};
    Vec3 pb = b_dyn ? v3_add(b->mom, v3_scale(v3_cross(wb, r_b), b->mass)) : (Vec3){0, 0, 0};
    if (a_dyn && b_dyn)
    {
        Vec3 prel = v3_sub(v3_scale(pa, b->mass), v3_scale(pb, a->mass));
        *out_prel = v3_dot(prel, dir);
        double rot = a->mass * b->mass * (pcore_single_rot_inv_inertia(a, ax_a, r_a, dir) + pcore_single_rot_inv_inertia(b, ax_b, r_b, dir));
        *out_denom = (a->mass + b->mass) + rot;
    }
    else if (a_dyn)
    {
        *out_prel = v3_dot(pa, dir);
        *out_denom = 1.0 + a->mass * pcore_single_rot_inv_inertia(a, ax_a, r_a, dir);
    }
    else
    {
        *out_prel = -v3_dot(pb, dir);
        *out_denom = 1.0 + b->mass * pcore_single_rot_inv_inertia(b, ax_b, r_b, dir);
    }
}

static void apply_joint_impulse(PCoreBody *a, PCoreBody *b, bool a_dyn, bool b_dyn, Vec3 r_a, Vec3 r_b, Vec3 imp)
{
    if (a_dyn)
    {
        a->sleeping = false;
        a->sleep_timer = 0.0;
        a->mom = v3_sub(a->mom, imp);
        a->ang_mom = v3_sub(a->ang_mom, v3_cross(r_a, imp));
    }
    if (b_dyn)
    {
        b->sleeping = false;
        b->sleep_timer = 0.0;
        b->mom = v3_add(b->mom, imp);
        b->ang_mom = v3_add(b->ang_mom, v3_cross(r_b, imp));
    }
}

static double compute_1d_impulse_step(double prel, double denom, double base_m, double pos_err,
                                      double freq_hz, double damping, double dt, double *acc_j, bool tension_only)
{
    double d_j = 0.0;
    if (freq_hz <= 0.0)
    {
        d_j = prel / denom;
    }
    else
    {
        double m_eff = base_m / denom;
        double omega = 2.0 * PI_VAL * freq_hz;
        double k = m_eff * omega * omega;
        double c = (damping > 0.0) ? damping : 0.0;
        double k_dt = k * dt;
        double c_plus_kdt = c + k_dt;
        if (c_plus_kdt <= 1e-12)
            return 0.0;

        // Dimensionally exact CFM & ERP in momentum space:
        // c_plus_kdt has units of kg/s, so cfm = base_m / (dt * c_plus_kdt) is dimensionless!
        double cfm = base_m / (dt * c_plus_kdt);
        double beta = k_dt / c_plus_kdt;
        double bias_p = -(beta / dt) * pos_err * base_m;
        double soft_denom = denom + cfm;
        d_j = (prel + bias_p - (*acc_j) * cfm) / soft_denom;
    }

    double old_j = *acc_j;
    double new_j = old_j + d_j;
    if (tension_only && new_j > 0.0)
    {
        new_j = 0.0;
    }
    *acc_j = new_j;
    return new_j - old_j;
}

static void solve_distance_1d(PCoreBody *a, PCoreBody *b, bool a_dyn, bool b_dyn,
                              const Vec3 ax_a[AX_DIM], const Vec3 ax_b[AX_DIM],
                              Vec3 r_a, Vec3 r_b, Vec3 world_a, Vec3 world_b,
                              PCoreJoint *j, double base_m, double dt)
{
    Vec3 diff = v3_sub(world_b, world_a);
    double cur_len = v3_len(diff);
    if (cur_len <= 0.0)
        return;

    double stretch = cur_len - j->data.dist.rest_length;
    if (j->tension_only && stretch <= 0.0 && j->data.dist.acc_j <= 0.0)
    {
        j->data.dist.acc_j = 0.0;
        return;
    }

    Vec3 dir = v3_scale(diff, 1.0 / cur_len);
    double prel, denom;
    eval_joint_dir_terms(a, b, ax_a, ax_b, r_a, r_b, dir, &prel, &denom);

    double d_j = compute_1d_impulse_step(prel, denom, base_m, stretch,
                                         j->frequency_hz, j->damping, dt,
                                         &j->data.dist.acc_j, j->tension_only);
    apply_joint_impulse(a, b, a_dyn, b_dyn, r_a, r_b, v3_scale(dir, d_j));
}

static void solve_ball_3d(PCoreBody *a, PCoreBody *b, bool a_dyn, bool b_dyn,
                          const Vec3 ax_a[AX_DIM], const Vec3 ax_b[AX_DIM],
                          Vec3 r_a, Vec3 r_b, Vec3 diff,
                          double freq_hz, double damping, double *acc_j3,
                          double base_m, double dt)
{
    Vec3 basis[3] = {{1.0, 0.0, 0.0}, {0.0, 1.0, 0.0}, {0.0, 0.0, 1.0}};
    double err[3] = {diff.x, diff.y, diff.z};
    for (int k = 0; k < 3; ++k)
    {
        double prel, denom;
        eval_joint_dir_terms(a, b, ax_a, ax_b, r_a, r_b, basis[k], &prel, &denom);
        double d_j = compute_1d_impulse_step(prel, denom, base_m, err[k],
                                             freq_hz, damping, dt, &acc_j3[k], false);
        apply_joint_impulse(a, b, a_dyn, b_dyn, r_a, r_b, v3_scale(basis[k], d_j));
    }
}

static void solve_hinge_5d(PCoreBody *a, PCoreBody *b, bool a_dyn, bool b_dyn,
                           const Vec3 ax_a[AX_DIM], const Vec3 ax_b[AX_DIM],
                           Vec3 r_a, Vec3 r_b, Vec3 diff,
                           PCoreJoint *j, double base_m, double dt)
{
    solve_ball_3d(a, b, a_dyn, b_dyn, ax_a, ax_b, r_a, r_b, diff,
                  j->frequency_hz, j->damping, j->data.hinge.acc_j, base_m, dt);

    Vec3 ha = v3_norm(local_to_world_vec(ax_a, j->data.hinge.local_axis_a));
    Vec3 t1, t2;
    build_axis_tangents(ha, &t1, &t2);
    Vec3 tangents[2] = {t1, t2};

    for (int k = 0; k < 2; ++k)
    {
        Vec3 wa = a_dyn ? pcore_single_ang_vel(a, ax_a) : (Vec3){0, 0, 0};
        Vec3 wb = b_dyn ? pcore_single_ang_vel(b, ax_b) : (Vec3){0, 0, 0};
        double rel_w = v3_dot(v3_sub(wa, wb), tangents[k]);
        double inv_i = (a_dyn ? angular_inv_inertia_along_dir(a, ax_a, tangents[k]) : 0.0) +
                       (b_dyn ? angular_inv_inertia_along_dir(b, ax_b, tangents[k]) : 0.0);
        if (inv_i > 1e-12)
        {
            double ang_j = rel_w / inv_i;
            Vec3 ang_imp = v3_scale(tangents[k], ang_j);
            if (a_dyn)
                a->ang_mom = v3_sub(a->ang_mom, ang_imp);
            if (b_dyn)
                b->ang_mom = v3_add(b->ang_mom, ang_imp);
        }
    }
}

static void quat_integrate_small_angle(Quat *q, Vec3 dtheta)
{
    Quat dq = {
        0.5 * (-dtheta.x * q->x - dtheta.y * q->y - dtheta.z * q->z),
        0.5 * (dtheta.x * q->w + dtheta.y * q->z - dtheta.z * q->y),
        0.5 * (-dtheta.x * q->z + dtheta.y * q->w + dtheta.z * q->x),
        0.5 * (dtheta.x * q->y - dtheta.y * q->x + dtheta.z * q->w)};
    q->w += dq.w;
    q->x += dq.x;
    q->y += dq.y;
    q->z += dq.z;
    double n = sqrt(q->w * q->w + q->x * q->x + q->y * q->y + q->z * q->z);
    if (n > 1e-12)
    {
        q->w /= n;
        q->x /= n;
        q->y /= n;
        q->z /= n;
    }
}

void pcore_joint_solve_velocity(PCoreBody *bodies, PCoreJoint *j, double dt)
{
    if (!j || !j->active || dt <= 1e-12)
        return;

    PCoreBody *a = &bodies[j->body_a];
    PCoreBody *b = (j->body_b >= 0) ? &bodies[j->body_b] : NULL;
    bool a_dyn = (a && a->active && a->mass > 0.0);
    bool b_dyn = (b && b->active && b->mass > 0.0);
    if (!a_dyn && !b_dyn)
        return;

    Vec3 ax_a[AX_DIM], ax_b[AX_DIM];
    Vec3 r_a = {0, 0, 0}, r_b = {0, 0, 0};
    Vec3 world_a, world_b;

    pcore_single_quat_axes(a->rot, ax_a);
    if (a_dyn)
    {
        r_a = local_to_world_vec(ax_a, j->local_anchor_a);
        world_a = v3_add(a->pos, r_a);
    }
    else
    {
        world_a = v3_add(a->pos, j->local_anchor_a);
    }

    if (b)
    {
        pcore_single_quat_axes(b->rot, ax_b);
        if (b_dyn)
        {
            r_b = local_to_world_vec(ax_b, j->local_anchor_b);
            world_b = v3_add(b->pos, r_b);
        }
        else
        {
            world_b = v3_add(b->pos, j->local_anchor_b);
        }
    }
    else
    {
        world_b = j->local_anchor_b;
    }

    double base_m = (a_dyn && b_dyn) ? (a->mass + b->mass) : (a_dyn ? a->mass : b->mass);
    Vec3 diff = v3_sub(world_b, world_a);

    switch (j->type)
    {
    case PCORE_JOINT_DISTANCE:
        solve_distance_1d(a, b, a_dyn, b_dyn, ax_a, ax_b, r_a, r_b, world_a, world_b, j, base_m, dt);
        break;
    case PCORE_JOINT_BALL:
        solve_ball_3d(a, b, a_dyn, b_dyn, ax_a, ax_b, r_a, r_b, diff, j->frequency_hz, j->damping, j->data.ball.acc_j, base_m, dt);
        break;
    case PCORE_JOINT_HINGE:
        solve_hinge_5d(a, b, a_dyn, b_dyn, ax_a, ax_b, r_a, r_b, diff, j, base_m, dt);
        break;
    }
}
void pcore_joint_solve_position(PCoreBody *bodies, const PCoreJoint *j)
{
    if (!j || !j->active || j->frequency_hz > 0.0)
        return;
    PCoreBody *a = &bodies[j->body_a];
    PCoreBody *b = (j->body_b >= 0) ? &bodies[j->body_b] : NULL;
    bool a_dyn = (a && a->active && a->mass > 0.0);
    bool b_dyn = (b && b->active && b->mass > 0.0);
    if (!a_dyn && !b_dyn)
        return;
    Vec3 ax_a[AX_DIM], ax_b[AX_DIM];
    Vec3 r_a = {0, 0, 0}, r_b = {0, 0, 0};
    Vec3 world_a, world_b;
    pcore_single_quat_axes(a->rot, ax_a);
    if (a_dyn)
    {
        r_a = local_to_world_vec(ax_a, j->local_anchor_a);
        world_a = v3_add(a->pos, r_a);
    }
    else
    {
        world_a = v3_add(a->pos, j->local_anchor_a);
    }
    if (b)
    {
        pcore_single_quat_axes(b->rot, ax_b);
        if (b_dyn)
        {
            r_b = local_to_world_vec(ax_b, j->local_anchor_b);
            world_b = v3_add(b->pos, r_b);
        }
        else
        {
            world_b = v3_add(b->pos, j->local_anchor_b);
        }
    }
    else
    {
        world_b = j->local_anchor_b;
    }
    Vec3 diff = v3_sub(world_b, world_a);
    Vec3 corr = {0, 0, 0};
    if (j->type == PCORE_JOINT_BALL || j->type == PCORE_JOINT_HINGE)
    {
        corr = v3_scale(diff, 0.35);
    }
    else if (j->type == PCORE_JOINT_DISTANCE)
    {
        double cur_len = v3_len(diff);
        if (cur_len <= 0.0)
            return;
        double err = cur_len - j->data.dist.rest_length;
        if (j->tension_only && err <= 0.0)
            return;
        corr = v3_scale(diff, (err / cur_len) * 0.35);
    }
    if (a_dyn && b_dyn)
    {
        double tm = a->mass + b->mass;
        a->pos = v3_add(a->pos, v3_scale(corr, b->mass / tm));
        b->pos = v3_sub(b->pos, v3_scale(corr, a->mass / tm));
    }
    else if (a_dyn)
    {
        a->pos = v3_add(a->pos, corr);
    }
    else
    {
        b->pos = v3_sub(b->pos, corr);
    }
    if (j->type == PCORE_JOINT_HINGE)
    {
        Vec3 ha = v3_norm(local_to_world_vec(ax_a, j->data.hinge.local_axis_a));
        Vec3 hb = b ? v3_norm(local_to_world_vec(ax_b, j->data.hinge.local_axis_b)) : v3_norm(j->data.hinge.local_axis_b);
        Vec3 axis_err = v3_cross(ha, hb);
        if (a_dyn && b_dyn)
        {
            double tm = a->mass + b->mass;
            quat_integrate_small_angle(&a->rot, v3_scale(axis_err, 0.35 * (b->mass / tm)));
            quat_integrate_small_angle(&b->rot, v3_scale(axis_err, -0.35 * (a->mass / tm)));
        }
        else if (a_dyn)
        {
            quat_integrate_small_angle(&a->rot, v3_scale(axis_err, 0.35));
        }
        else
        {
            quat_integrate_small_angle(&b->rot, v3_scale(axis_err, -0.35));
        }
    }
}