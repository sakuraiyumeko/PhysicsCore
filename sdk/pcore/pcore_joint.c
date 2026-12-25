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
    return (l > 1e-12) ? v3_scale(a, 1.0 / l) : (Vec3){0.0, 1.0, 0.0};
}
static inline double clamp_d(double v, double lo, double hi)
{
    return (v < lo) ? lo : ((v > hi) ? hi : v);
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

static void apply_angular_impulse(PCoreBody *a, PCoreBody *b, bool a_dyn, bool b_dyn, Vec3 ang_imp)
{
    if (a_dyn)
    {
        a->sleeping = false;
        a->sleep_timer = 0.0;
        a->ang_mom = v3_sub(a->ang_mom, ang_imp);
    }
    if (b_dyn)
    {
        b->sleeping = false;
        b->sleep_timer = 0.0;
        b->ang_mom = v3_add(b->ang_mom, ang_imp);
    }
}

static void eval_joint_vel_and_inv_mass(const PCoreBody *a, const PCoreBody *b, const Vec3 ax_a[AX_DIM], const Vec3 ax_b[AX_DIM],
                                        Vec3 r_a, Vec3 r_b, Vec3 dir, double *out_vrel_b_minus_a, double *out_inv_mass)
{
    bool a_dyn = (a && a->mass > 0.0);
    bool b_dyn = (b && b->mass > 0.0);
    Vec3 va = {0, 0, 0}, vb = {0, 0, 0};
    double inv_m = 0.0;

    if (a_dyn)
    {
        Vec3 wa = pcore_single_ang_vel(a, ax_a);
        va = v3_add(v3_scale(a->mom, 1.0 / a->mass), v3_cross(wa, r_a));
        inv_m += (1.0 / a->mass) + pcore_single_rot_inv_inertia(a, ax_a, r_a, dir);
    }
    if (b_dyn)
    {
        Vec3 wb = pcore_single_ang_vel(b, ax_b);
        vb = v3_add(v3_scale(b->mom, 1.0 / b->mass), v3_cross(wb, r_b));
        inv_m += (1.0 / b->mass) + pcore_single_rot_inv_inertia(b, ax_b, r_b, dir);
    }
    *out_vrel_b_minus_a = v3_dot(v3_sub(vb, va), dir);
    *out_inv_mass = inv_m;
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

static double compute_1d_impulse_si(double vrel_ba, double inv_mass, double pos_err,
                                    double freq_hz, double damping, double dt, double *acc_j, bool tension_only)
{
    if (inv_mass <= 1e-12)
        return 0.0;

    double d_j = 0.0;
    if (freq_hz <= 0.0)
    {
        d_j = -vrel_ba / inv_mass;
    }
    else
    {
        double m_eff = 1.0 / inv_mass;
        double omega = 2.0 * PI_VAL * freq_hz;
        double k = m_eff * omega * omega;
        double c = (damping > 0.0) ? damping : 0.0;
        double h = dt;
        double denom_k = h * (c + h * k);
        if (denom_k <= 1e-12)
            return 0.0;

        double gamma = 1.0 / denom_k;
        double beta = (h * k) / (c + h * k);
        double bias_v = (beta / h) * pos_err;
        d_j = (-vrel_ba - bias_v - (*acc_j) * gamma) / (inv_mass + gamma);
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

static double compute_hinge_angle(const PCoreBody *b, const Vec3 ax_a[AX_DIM], const Vec3 ax_b[AX_DIM], const PCoreJoint *j)
{
    Vec3 ha = v3_norm(local_to_world_vec(ax_a, j->data.hinge.local_axis_a));
    Vec3 ref_a = local_to_world_vec(ax_a, j->data.hinge.local_ref_a);
    Vec3 ref_b = b ? local_to_world_vec(ax_b, j->data.hinge.local_ref_b) : j->data.hinge.local_ref_b;

    // 投影到垂直于铰链轴 ha 的平面内计算有符号夹角
    ref_a = v3_sub(ref_a, v3_scale(ha, v3_dot(ref_a, ha)));
    ref_b = v3_sub(ref_b, v3_scale(ha, v3_dot(ref_b, ha)));
    double la = v3_len(ref_a);
    double lb = v3_len(ref_b);
    if (la <= 1e-9 || lb <= 1e-9)
        return 0.0;
    ref_a = v3_scale(ref_a, 1.0 / la);
    ref_b = v3_scale(ref_b, 1.0 / lb);

    double cos_a = v3_dot(ref_a, ref_b);
    double sin_a = v3_dot(v3_cross(ref_a, ref_b), ha);
    return atan2(sin_a, cos_a);
}

static void solve_distance_1d(PCoreBody *a, PCoreBody *b, bool a_dyn, bool b_dyn,
                              const Vec3 ax_a[AX_DIM], const Vec3 ax_b[AX_DIM],
                              Vec3 r_a, Vec3 r_b, Vec3 world_a, Vec3 world_b,
                              PCoreJoint *j, double dt)
{
    Vec3 diff = v3_sub(world_b, world_a);
    double cur_len = v3_len(diff);
    if (cur_len <= 0.0)
        return;

    double stretch = cur_len - j->data.dist.rest_length;
    if (j->tension_only && stretch <= 0.0 && j->data.dist.acc_j >= 0.0)
    {
        j->data.dist.acc_j = 0.0;
        return;
    }

    Vec3 dir = v3_scale(diff, 1.0 / cur_len);
    double vrel, inv_m;
    eval_joint_vel_and_inv_mass(a, b, ax_a, ax_b, r_a, r_b, dir, &vrel, &inv_m);

    double d_j = compute_1d_impulse_si(vrel, inv_m, stretch,
                                       j->frequency_hz, j->damping, dt,
                                       &j->data.dist.acc_j, j->tension_only);
    apply_joint_impulse(a, b, a_dyn, b_dyn, r_a, r_b, v3_scale(dir, d_j));
}

static void solve_ball_3d(PCoreBody *a, PCoreBody *b, bool a_dyn, bool b_dyn,
                          const Vec3 ax_a[AX_DIM], const Vec3 ax_b[AX_DIM],
                          Vec3 r_a, Vec3 r_b, Vec3 diff,
                          double freq_hz, double damping, double *acc_j3, double dt)
{
    Vec3 basis[3] = {{1.0, 0.0, 0.0}, {0.0, 1.0, 0.0}, {0.0, 0.0, 1.0}};
    double err[3] = {diff.x, diff.y, diff.z};
    for (int k = 0; k < 3; ++k)
    {
        double vrel, inv_m;
        eval_joint_vel_and_inv_mass(a, b, ax_a, ax_b, r_a, r_b, basis[k], &vrel, &inv_m);
        double d_j = compute_1d_impulse_si(vrel, inv_m, err[k],
                                           freq_hz, damping, dt, &acc_j3[k], false);
        apply_joint_impulse(a, b, a_dyn, b_dyn, r_a, r_b, v3_scale(basis[k], d_j));
    }
}

static void solve_hinge_5d(PCoreBody *a, PCoreBody *b, bool a_dyn, bool b_dyn,
                           const Vec3 ax_a[AX_DIM], const Vec3 ax_b[AX_DIM],
                           Vec3 r_a, Vec3 r_b, Vec3 diff,
                           PCoreJoint *j, double dt)
{
    solve_ball_3d(a, b, a_dyn, b_dyn, ax_a, ax_b, r_a, r_b, diff,
                  j->frequency_hz, j->damping, j->data.hinge.acc_j, dt);

    Vec3 ha = v3_norm(local_to_world_vec(ax_a, j->data.hinge.local_axis_a));
    Vec3 t1, t2;
    build_axis_tangents(ha, &t1, &t2);
    Vec3 tangents[2] = {t1, t2};

    // 1. 锁定垂直于铰链轴的 2 个旋转自由度
    for (int k = 0; k < 2; ++k)
    {
        Vec3 wa = a_dyn ? pcore_single_ang_vel(a, ax_a) : (Vec3){0, 0, 0};
        Vec3 wb = b_dyn ? pcore_single_ang_vel(b, ax_b) : (Vec3){0, 0, 0};
        double rel_w = v3_dot(v3_sub(wb, wa), tangents[k]);
        double inv_i = (a_dyn ? angular_inv_inertia_along_dir(a, ax_a, tangents[k]) : 0.0) +
                       (b_dyn ? angular_inv_inertia_along_dir(b, ax_b, tangents[k]) : 0.0);
        if (inv_i > 1e-12)
        {
            double ang_j = -rel_w / inv_i;
            apply_angular_impulse(a, b, a_dyn, b_dyn, v3_scale(tangents[k], ang_j));
        }
    }

    double axial_inv_i = (a_dyn ? angular_inv_inertia_along_dir(a, ax_a, ha) : 0.0) +
                         (b_dyn ? angular_inv_inertia_along_dir(b, ax_b, ha) : 0.0);
    if (axial_inv_i <= 1e-12)
        return;

    // 2. 铰链旋转电机（Motor）
    if (j->enable_motor && j->max_motor_force > 0.0)
    {
        Vec3 wa = a_dyn ? pcore_single_ang_vel(a, ax_a) : (Vec3){0, 0, 0};
        Vec3 wb = b_dyn ? pcore_single_ang_vel(b, ax_b) : (Vec3){0, 0, 0};
        double rel_w = v3_dot(v3_sub(wb, wa), ha);
        double d_imp = (j->motor_speed - rel_w) / axial_inv_i;
        double max_imp = j->max_motor_force * dt;
        double old_imp = j->data.hinge.acc_motor_j;
        double new_imp = clamp_d(old_imp + d_imp, -max_imp, max_imp);
        j->data.hinge.acc_motor_j = new_imp;
        apply_angular_impulse(a, b, a_dyn, b_dyn, v3_scale(ha, new_imp - old_imp));
    }

    // 3. 铰链角度限位（Angular Limit）
    if (j->enable_limit && j->lower_limit <= j->upper_limit)
    {
        double angle = compute_hinge_angle(b, ax_a, ax_b, j);
        Vec3 wa = a_dyn ? pcore_single_ang_vel(a, ax_a) : (Vec3){0, 0, 0};
        Vec3 wb = b_dyn ? pcore_single_ang_vel(b, ax_b) : (Vec3){0, 0, 0};
        double rel_w = v3_dot(v3_sub(wb, wa), ha);

        if (angle <= j->lower_limit)
        {

            double d_imp = -rel_w / axial_inv_i;
            double old_imp = j->data.hinge.acc_limit_j;
            double new_imp = (old_imp + d_imp > 0.0) ? (old_imp + d_imp) : 0.0;
            j->data.hinge.acc_limit_j = new_imp;
            apply_angular_impulse(a, b, a_dyn, b_dyn, v3_scale(ha, new_imp - old_imp));
        }
        else if (angle >= j->upper_limit)
        {
            double d_imp = -rel_w / axial_inv_i;
            double old_imp = j->data.hinge.acc_limit_j;
            double new_imp = (old_imp + d_imp < 0.0) ? (old_imp + d_imp) : 0.0;
            j->data.hinge.acc_limit_j = new_imp;
            apply_angular_impulse(a, b, a_dyn, b_dyn, v3_scale(ha, new_imp - old_imp));
        }
        else
        {
            j->data.hinge.acc_limit_j = 0.0;
        }
    }
}
static void solve_slider_5d(PCoreBody *a, PCoreBody *b, bool a_dyn, bool b_dyn,
                            const Vec3 ax_a[AX_DIM], const Vec3 ax_b[AX_DIM],
                            Vec3 r_a, Vec3 r_b, Vec3 diff,
                            PCoreJoint *j, double dt)
{
    // 1. 锁定 3 个旋转自由度
    Vec3 rot_basis[3] = {{1.0, 0.0, 0.0}, {0.0, 1.0, 0.0}, {0.0, 0.0, 1.0}};
    for (int k = 0; k < 3; ++k)
    {
        Vec3 wa = a_dyn ? pcore_single_ang_vel(a, ax_a) : (Vec3){0, 0, 0};
        Vec3 wb = b_dyn ? pcore_single_ang_vel(b, ax_b) : (Vec3){0, 0, 0};
        double rel_w = v3_dot(v3_sub(wb, wa), rot_basis[k]);
        double inv_i = (a_dyn ? angular_inv_inertia_along_dir(a, ax_a, rot_basis[k]) : 0.0) +
                       (b_dyn ? angular_inv_inertia_along_dir(b, ax_b, rot_basis[k]) : 0.0);
        if (inv_i > 1e-12)
        {
            double ang_j = -rel_w / inv_i;
            apply_angular_impulse(a, b, a_dyn, b_dyn, v3_scale(rot_basis[k], ang_j));
        }
    }
    // 2. 锁定垂直于导轨的 2 个平移自由度
    Vec3 rail = b ? v3_norm(local_to_world_vec(ax_b, j->data.slider.local_axis_b))
                  : v3_norm(j->data.slider.local_axis_b);
    Vec3 t1, t2;
    build_axis_tangents(rail, &t1, &t2);
    Vec3 perp[2] = {t1, t2};
    for (int k = 0; k < 2; ++k)
    {
        double vrel, inv_m;
        eval_joint_vel_and_inv_mass(a, b, ax_a, ax_b, r_a, r_b, perp[k], &vrel, &inv_m);
        if (inv_m > 1e-12)
        {
            double d_j = -vrel / inv_m;
            apply_joint_impulse(a, b, a_dyn, b_dyn, r_a, r_b, v3_scale(perp[k], d_j));
        }
    }
    double cur_offset = v3_dot(diff, rail);
    // 3. 导轨方向软弹簧驱动
    if (j->frequency_hz > 0.0)
    {
        double offset_err = cur_offset - j->data.slider.rest_offset;
        if (j->tension_only && offset_err <= 0.0 && j->data.slider.acc_j[2] >= 0.0)
        {
            j->data.slider.acc_j[2] = 0.0;
        }
        else
        {
            double vrel, inv_m;
            eval_joint_vel_and_inv_mass(a, b, ax_a, ax_b, r_a, r_b, rail, &vrel, &inv_m);
            double d_j = compute_1d_impulse_si(vrel, inv_m, offset_err,
                                               j->frequency_hz, j->damping, dt,
                                               &j->data.slider.acc_j[2], j->tension_only);
            apply_joint_impulse(a, b, a_dyn, b_dyn, r_a, r_b, v3_scale(rail, d_j));
        }
    }
    // 4. 滑块直线电机（Linear Motor）
    if (j->enable_motor && j->max_motor_force > 0.0)
    {
        double vrel, inv_m;
        eval_joint_vel_and_inv_mass(a, b, ax_a, ax_b, r_a, r_b, rail, &vrel, &inv_m);
        if (inv_m > 1e-12)
        {
            double d_imp = (j->motor_speed - vrel) / inv_m;
            double max_imp = j->max_motor_force * dt;
            double old_imp = j->data.slider.acc_motor_j;
            double new_imp = clamp_d(old_imp + d_imp, -max_imp, max_imp);
            j->data.slider.acc_motor_j = new_imp;
            apply_joint_impulse(a, b, a_dyn, b_dyn, r_a, r_b, v3_scale(rail, new_imp - old_imp));
        }
    }
    // 5. 滑块行程限位（Linear Limit）
    if (j->enable_limit && j->lower_limit <= j->upper_limit)
    {
        double vrel, inv_m;
        eval_joint_vel_and_inv_mass(a, b, ax_a, ax_b, r_a, r_b, rail, &vrel, &inv_m);
        if (inv_m > 1e-12)
        {
            if (cur_offset <= j->lower_limit)
            {
                double d_imp = -vrel / inv_m;
                double old_imp = j->data.slider.acc_limit_j;
                double new_imp = (old_imp + d_imp > 0.0) ? (old_imp + d_imp) : 0.0;
                j->data.slider.acc_limit_j = new_imp;
                apply_joint_impulse(a, b, a_dyn, b_dyn, r_a, r_b, v3_scale(rail, new_imp - old_imp));
            }
            else if (cur_offset >= j->upper_limit)
            {
                double d_imp = -vrel / inv_m;
                double old_imp = j->data.slider.acc_limit_j;
                double new_imp = (old_imp + d_imp < 0.0) ? (old_imp + d_imp) : 0.0;
                j->data.slider.acc_limit_j = new_imp;
                apply_joint_impulse(a, b, a_dyn, b_dyn, r_a, r_b, v3_scale(rail, new_imp - old_imp));
            }
            else
            {
                j->data.slider.acc_limit_j = 0.0;
            }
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
    Vec3 diff = v3_sub(world_b, world_a);
    switch (j->type)
    {
    case PCORE_JOINT_DISTANCE:
        solve_distance_1d(a, b, a_dyn, b_dyn, ax_a, ax_b, r_a, r_b, world_a, world_b, j, dt);
        break;
    case PCORE_JOINT_BALL:
        solve_ball_3d(a, b, a_dyn, b_dyn, ax_a, ax_b, r_a, r_b, diff, j->frequency_hz, j->damping, j->data.ball.acc_j, dt);
        break;
    case PCORE_JOINT_HINGE:
        solve_hinge_5d(a, b, a_dyn, b_dyn, ax_a, ax_b, r_a, r_b, diff, j, dt);
        break;
    case PCORE_JOINT_SLIDER:
        solve_slider_5d(a, b, a_dyn, b_dyn, ax_a, ax_b, r_a, r_b, diff, j, dt);
        break;
    }
}
void pcore_joint_solve_position(PCoreBody *bodies, const PCoreJoint *j)
{
    if (!j || !j->active)
        return;
    if (j->frequency_hz > 0.0 && j->type != PCORE_JOINT_SLIDER && !j->enable_limit)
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
    if (j->frequency_hz <= 0.0)
    {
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
    }
    if (j->type == PCORE_JOINT_SLIDER)
    {
        Vec3 rail = b ? v3_norm(local_to_world_vec(ax_b, j->data.slider.local_axis_b))
                      : v3_norm(j->data.slider.local_axis_b);
        double along = v3_dot(diff, rail);
        Vec3 perp_err = v3_sub(diff, v3_scale(rail, along));
        corr = v3_scale(perp_err, 0.35);
        // 滑块行程限位位置纠偏
        if (j->enable_limit && j->lower_limit <= j->upper_limit)
        {
            double limit_err = 0.0;
            if (along < j->lower_limit)
                limit_err = along - j->lower_limit;
            else if (along > j->upper_limit)
                limit_err = along - j->upper_limit;
            if (fabs(limit_err) > 1e-5)
                corr = v3_add(corr, v3_scale(rail, limit_err * 0.35));
        }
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
        // 铰链角度限位位置纠偏
        if (j->enable_limit && j->lower_limit <= j->upper_limit)
        {
            double angle = compute_hinge_angle(b, ax_a, ax_b, j);
            double ang_err = 0.0;
            if (angle < j->lower_limit)
                ang_err = angle - j->lower_limit;
            else if (angle > j->upper_limit)
                ang_err = angle - j->upper_limit;
            if (fabs(ang_err) > 1e-5)
                axis_err = v3_add(axis_err, v3_scale(ha, ang_err));
        }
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
    else if (j->type == PCORE_JOINT_SLIDER && b)
    {
        Vec3 rot_err = v3_add(v3_cross(ax_a[0], ax_b[0]),
                              v3_add(v3_cross(ax_a[1], ax_b[1]),
                                     v3_cross(ax_a[2], ax_b[2])));
        if (a_dyn && b_dyn)
        {
            double tm = a->mass + b->mass;
            quat_integrate_small_angle(&a->rot, v3_scale(rot_err, 0.25 * (b->mass / tm)));
            quat_integrate_small_angle(&b->rot, v3_scale(rot_err, -0.25 * (a->mass / tm)));
        }
        else if (a_dyn)
        {
            quat_integrate_small_angle(&a->rot, v3_scale(rot_err, 0.25));
        }
        else
        {
            quat_integrate_small_angle(&b->rot, v3_scale(rot_err, -0.25));
        }
    }
    else if (j->type == PCORE_JOINT_SLIDER && !b && a_dyn)
    {
        Vec3 ha = v3_norm(local_to_world_vec(ax_a, j->data.slider.local_axis_a));
        Vec3 hw = v3_norm(j->data.slider.local_axis_b);
        Vec3 axis_err = v3_cross(ha, hw);
        quat_integrate_small_angle(&a->rot, v3_scale(axis_err, 0.35));
    }
}