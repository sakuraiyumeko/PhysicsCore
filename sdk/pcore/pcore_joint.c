#include "pcore_joint.h"
/* 关节纠偏比例等常量统一在 pcore_config.h 里，本文件不再重复定义 */
#include "pcore_single.h"
#include <math.h>
#include <stddef.h>
#include "pcore_math.h"


enum
{
    AX_X = 0,
    AX_Y = 1,
    AX_Z = 2,
    AX_DIM = 3
};

static void build_axis_tangents(Vec3 axis, Vec3 *t1, Vec3 *t2)
{
    Vec3 ref = (fabs(axis.x) < 0.7) ? (Vec3){1.0, 0.0, 0.0} : (Vec3){0.0, 1.0, 0.0};
    *t1 = v3_norm(v3_cross(axis, ref));
    *t2 = v3_cross(axis, *t1);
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
        double omega = 2.0 * PCORE_PI * freq_hz;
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
    Vec3 ha = v3_norm(dir_local_to_world(ax_a, j->data.hinge.local_axis_a));
    Vec3 ref_a = dir_local_to_world(ax_a, j->data.hinge.local_ref_a);
    Vec3 ref_b = b ? dir_local_to_world(ax_b, j->data.hinge.local_ref_b) : j->data.hinge.local_ref_b;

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

static double solve_distance_1d(PCoreBody *a, PCoreBody *b, bool a_dyn, bool b_dyn,
                              const Vec3 ax_a[AX_DIM], const Vec3 ax_b[AX_DIM],
                              Vec3 r_a, Vec3 r_b, Vec3 world_a, Vec3 world_b,
                              PCoreJoint *j, double dt)
{
    Vec3 diff = v3_sub(world_b, world_a);
    double cur_len = v3_len(diff);
    if (cur_len <= 0.0)
        return 0.0;

    double stretch = cur_len - j->data.dist.rest_length;
    if (j->tension_only && stretch <= 0.0 && j->data.dist.acc_j >= 0.0)
    {
        j->data.dist.acc_j = 0.0;
        return 0.0;
    }

    Vec3 dir = v3_scale(diff, 1.0 / cur_len);
    double vrel, inv_m;
    eval_joint_vel_and_inv_mass(a, b, ax_a, ax_b, r_a, r_b, dir, &vrel, &inv_m);

    double d_j = compute_1d_impulse_si(vrel, inv_m, stretch,
                                       j->frequency_hz, j->damping, dt,
                                       &j->data.dist.acc_j, j->tension_only);
    apply_joint_impulse(a, b, a_dyn, b_dyn, r_a, r_b, v3_scale(dir, d_j));
    return fabs(d_j);
}

static double solve_ball_3d(PCoreBody *a, PCoreBody *b, bool a_dyn, bool b_dyn,
                          const Vec3 ax_a[AX_DIM], const Vec3 ax_b[AX_DIM],
                          Vec3 r_a, Vec3 r_b, Vec3 diff,
                          double freq_hz, double damping, double *acc_j3, double dt)
{
    Vec3 basis[3] = {{1.0, 0.0, 0.0}, {0.0, 1.0, 0.0}, {0.0, 0.0, 1.0}};
    double err[3] = {diff.x, diff.y, diff.z};
    double max_d = 0.0;
    for (int k = 0; k < 3; ++k)
    {
        double vrel, inv_m;
        eval_joint_vel_and_inv_mass(a, b, ax_a, ax_b, r_a, r_b, basis[k], &vrel, &inv_m);
        double d_j = compute_1d_impulse_si(vrel, inv_m, err[k],
                                           freq_hz, damping, dt, &acc_j3[k], false);
        apply_joint_impulse(a, b, a_dyn, b_dyn, r_a, r_b, v3_scale(basis[k], d_j));
        if (fabs(d_j) > max_d)
            max_d = fabs(d_j);
    }
    return max_d;
}

static double solve_hinge_5d(PCoreBody *a, PCoreBody *b, bool a_dyn, bool b_dyn,
                           const Vec3 ax_a[AX_DIM], const Vec3 ax_b[AX_DIM],
                           Vec3 r_a, Vec3 r_b, Vec3 diff,
                           PCoreJoint *j, double dt)
{
    double max_d = solve_ball_3d(a, b, a_dyn, b_dyn, ax_a, ax_b, r_a, r_b, diff,
                                 j->frequency_hz, j->damping, j->data.hinge.acc_j, dt);

    Vec3 ha = v3_norm(dir_local_to_world(ax_a, j->data.hinge.local_axis_a));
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
            if (fabs(ang_j) > max_d)
                max_d = fabs(ang_j);
        }
    }

    double axial_inv_i = (a_dyn ? angular_inv_inertia_along_dir(a, ax_a, ha) : 0.0) +
                         (b_dyn ? angular_inv_inertia_along_dir(b, ax_b, ha) : 0.0);
    if (axial_inv_i <= 1e-12)
        return max_d;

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
        if (fabs(new_imp - old_imp) > max_d)
            max_d = fabs(new_imp - old_imp);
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
            /* 温和偏置：越界深度减掉死区后按比例回推，单向钳位（只推不拉） */
            double exceed = (j->lower_limit - angle) - PCORE_JOINT_LIMIT_SLOP;
            double bias = (exceed > 0.0) ? (PCORE_JOINT_LIMIT_BETA * exceed / dt) : 0.0;
            double d_imp = (bias - rel_w) / axial_inv_i;
            double old_imp = j->data.hinge.acc_limit_j;
            double new_imp = (old_imp + d_imp > 0.0) ? (old_imp + d_imp) : 0.0;
            j->data.hinge.acc_limit_j = new_imp;
            apply_angular_impulse(a, b, a_dyn, b_dyn, v3_scale(ha, new_imp - old_imp));
            if (fabs(new_imp - old_imp) > max_d)
                max_d = fabs(new_imp - old_imp);
        }
        else if (angle >= j->upper_limit)
        {
            double exceed = (angle - j->upper_limit) - PCORE_JOINT_LIMIT_SLOP;
            double bias = (exceed > 0.0) ? (PCORE_JOINT_LIMIT_BETA * exceed / dt) : 0.0;
            double d_imp = (-bias - rel_w) / axial_inv_i;
            double old_imp = j->data.hinge.acc_limit_j;
            double new_imp = (old_imp + d_imp < 0.0) ? (old_imp + d_imp) : 0.0;
            j->data.hinge.acc_limit_j = new_imp;
            apply_angular_impulse(a, b, a_dyn, b_dyn, v3_scale(ha, new_imp - old_imp));
            if (fabs(new_imp - old_imp) > max_d)
                max_d = fabs(new_imp - old_imp);
        }
        else
        {
            j->data.hinge.acc_limit_j = 0.0;
        }
    }
    return max_d;
}
static double solve_slider_5d(PCoreBody *a, PCoreBody *b, bool a_dyn, bool b_dyn,
                            const Vec3 ax_a[AX_DIM], const Vec3 ax_b[AX_DIM],
                            Vec3 r_a, Vec3 r_b, Vec3 diff,
                            PCoreJoint *j, double dt)
{
    // 1. 锁定 3 个旋转自由度
    double max_d = 0.0;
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
            if (fabs(ang_j) > max_d)
                max_d = fabs(ang_j);
        }
    }
    // 2. 锁定垂直于导轨的 2 个平移自由度
    Vec3 rail = b ? v3_norm(dir_local_to_world(ax_b, j->data.slider.local_axis_b))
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
            if (fabs(d_j) > max_d)
                max_d = fabs(d_j);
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
            if (fabs(d_j) > max_d)
                max_d = fabs(d_j);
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
            if (fabs(new_imp - old_imp) > max_d)
                max_d = fabs(new_imp - old_imp);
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
                double exceed = (j->lower_limit - cur_offset) - PCORE_JOINT_LIMIT_SLOP;
                double bias = (exceed > 0.0) ? (PCORE_JOINT_LIMIT_BETA * exceed / dt) : 0.0;
                double d_imp = (bias - vrel) / inv_m;
                double old_imp = j->data.slider.acc_limit_j;
                double new_imp = (old_imp + d_imp > 0.0) ? (old_imp + d_imp) : 0.0;
                j->data.slider.acc_limit_j = new_imp;
                apply_joint_impulse(a, b, a_dyn, b_dyn, r_a, r_b, v3_scale(rail, new_imp - old_imp));
                if (fabs(new_imp - old_imp) > max_d)
                    max_d = fabs(new_imp - old_imp);
            }
            else if (cur_offset >= j->upper_limit)
            {
                double exceed = (cur_offset - j->upper_limit) - PCORE_JOINT_LIMIT_SLOP;
                double bias = (exceed > 0.0) ? (PCORE_JOINT_LIMIT_BETA * exceed / dt) : 0.0;
                double d_imp = (-bias - vrel) / inv_m;
                double old_imp = j->data.slider.acc_limit_j;
                double new_imp = (old_imp + d_imp < 0.0) ? (old_imp + d_imp) : 0.0;
                j->data.slider.acc_limit_j = new_imp;
                apply_joint_impulse(a, b, a_dyn, b_dyn, r_a, r_b, v3_scale(rail, new_imp - old_imp));
                if (fabs(new_imp - old_imp) > max_d)
                    max_d = fabs(new_imp - old_imp);
            }
            else
            {
                j->data.slider.acc_limit_j = 0.0;
            }
        }
    }
    return max_d;
}
/* 关节姿态纠偏：世界系左乘增量，走精确指数映射。
   原来的一阶增量在大角度纠偏时会掉模长、偏方向（一阶误差 O(|dθ|²)），
   exp map 对任意角度都精确。 */
static void quat_integrate_small_angle(Quat *q, Vec3 dtheta)
{
    *q = pcore_quat_mul(pcore_quat_from_rotvec(dtheta), *q);
}
/* ---------- 关节跨帧热启动 ----------
   把上一帧末的累计冲量乘 PCORE_WARM_START_FACTOR 后先施加到刚体上，同时把结构体里
   存的值也缩放同样的倍数：
   - soft 约束的 gamma 阻尼项是 (*acc_j) * gamma，钳位边界 clamp_d 也按 acc 计算，
     施加值与存储值不一致会让第一个迭代轮就解出错误的增量；
   - 方向必须在**世界系**上重算（锚点随刚体转动），所以这里跟 solve_velocity 用同一套
     前导：算世界锚点、铰链轴、导轨轴，再按各关节类型的累加器方向施加。
   hinge / slider 的 acc_ang_j 目前没有任何代码写入（旋转锁是硬约束、不累计），
   这里明确跳过，不做无意义的缩放。 */
void pcore_joint_warm_start(PCoreBody *bodies, PCoreJoint *j, double dt)
{
    (void)dt;
    if (!j || !j->active)
        return;
    PCoreBody *a = &bodies[j->body_a];
    PCoreBody *b = (j->body_b >= 0) ? &bodies[j->body_b] : NULL;
    bool a_dyn = (a && a->active && a->mass > 0.0 && !a->sleeping);
    bool b_dyn = (b && b->active && b->mass > 0.0 && !b->sleeping);
    if (!a_dyn && !b_dyn)
        return;

    Vec3 ax_a[AX_DIM], ax_b[AX_DIM];
    Vec3 r_a = {0, 0, 0}, r_b = {0, 0, 0};
    Vec3 world_a, world_b;
    pcore_single_quat_axes(a->rot, ax_a);
    {
        /* 世界锚点**永远**过旋转：静态刚体也会被外部摆朝向，锚点必须跟着转。
           力臂 r_a 只在动态侧填——静态侧我们本来就不施加冲量。 */
        Vec3 arm_a = dir_local_to_world(ax_a, j->local_anchor_a);
        world_a = v3_add(a->pos, arm_a);
        if (a_dyn)
            r_a = arm_a;
    }
    if (b)
    {
        pcore_single_quat_axes(b->rot, ax_b);
        Vec3 arm_b = dir_local_to_world(ax_b, j->local_anchor_b);
        world_b = v3_add(b->pos, arm_b);
        if (b_dyn)
            r_b = arm_b;
    }
    else
    {
        world_b = j->local_anchor_b;
    }

    const double f = PCORE_WARM_START_FACTOR;
    Vec3 imp = {0.0, 0.0, 0.0};
    Vec3 ang_imp = {0.0, 0.0, 0.0};

    switch (j->type)
    {
    case PCORE_JOINT_DISTANCE:
    {
        Vec3 diff = v3_sub(world_b, world_a);
        double len = v3_len(diff);
        if (len > PCORE_MIN_DIST_EPS)
        {
            Vec3 dir = v3_scale(diff, 1.0 / len);
            j->data.dist.acc_j *= f;
            imp = v3_scale(dir, j->data.dist.acc_j);
        }
        else
        {
            j->data.dist.acc_j = 0.0;
        }
        break;
    }
    case PCORE_JOINT_BALL:
    {
        Vec3 basis[3] = {{1.0, 0.0, 0.0}, {0.0, 1.0, 0.0}, {0.0, 0.0, 1.0}};
        for (int k = 0; k < 3; ++k)
        {
            j->data.ball.acc_j[k] *= f;
            imp = v3_add(imp, v3_scale(basis[k], j->data.ball.acc_j[k]));
        }
        break;
    }
    case PCORE_JOINT_HINGE:
    {
        Vec3 basis[3] = {{1.0, 0.0, 0.0}, {0.0, 1.0, 0.0}, {0.0, 0.0, 1.0}};
        for (int k = 0; k < 3; ++k)
        {
            j->data.hinge.acc_j[k] *= f;
            imp = v3_add(imp, v3_scale(basis[k], j->data.hinge.acc_j[k]));
        }
        Vec3 ha = v3_norm(dir_local_to_world(ax_a, j->data.hinge.local_axis_a));
        j->data.hinge.acc_motor_j *= f;
        j->data.hinge.acc_limit_j *= f;
        ang_imp = v3_scale(ha, j->data.hinge.acc_motor_j + j->data.hinge.acc_limit_j);
        break;
    }
    case PCORE_JOINT_SLIDER:
    {
        Vec3 rail = b ? v3_norm(dir_local_to_world(ax_b, j->data.slider.local_axis_b))
                      : v3_norm(j->data.slider.local_axis_b);
        j->data.slider.acc_j[2] *= f;
        j->data.slider.acc_motor_j *= f;
        j->data.slider.acc_limit_j *= f;
        imp = v3_scale(rail, j->data.slider.acc_j[2] + j->data.slider.acc_motor_j + j->data.slider.acc_limit_j);
        break;
    }
    }

    /* 线性部分必须带上力臂的角向项（cross(r, imp)），否则等于丢了一半角动量：
       布娃娃这种多刚体组装会立刻被注入能量飞出去——这个坑实测踩过。
       轴向的电机/限位冲量是纯力矩，单独加在 ang_imp 上。 */
    if (a_dyn)
    {
        a->mom = v3_sub(a->mom, imp);
        a->ang_mom = v3_sub(a->ang_mom, v3_add(v3_cross(r_a, imp), ang_imp));
    }
    if (b_dyn)
    {
        b->mom = v3_add(b->mom, imp);
        b->ang_mom = v3_add(b->ang_mom, v3_add(v3_cross(r_b, imp), ang_imp));
    }
}

double pcore_joint_solve_velocity(PCoreBody *bodies, PCoreJoint *j, double dt)
{
    if (!j || !j->active || dt <= 1e-12)
        return 0.0;
    PCoreBody *a = &bodies[j->body_a];
    PCoreBody *b = (j->body_b >= 0) ? &bodies[j->body_b] : NULL;
    bool a_dyn = (a && a->active && a->mass > 0.0);
    bool b_dyn = (b && b->active && b->mass > 0.0);
    if (!a_dyn && !b_dyn)
        return 0.0;
    /* 两侧都是"静态或已休眠"就整条关节跳过：休眠岛的唤醒由 island_wake_pass 在
       求解器之前统一处理，关节不能再把睡着的一侧拉起来。 */
    if ((!a_dyn || a->sleeping) && (!b_dyn || b->sleeping))
        return 0.0;
    Vec3 ax_a[AX_DIM], ax_b[AX_DIM];
    Vec3 r_a = {0, 0, 0}, r_b = {0, 0, 0};
    Vec3 world_a, world_b;
    pcore_single_quat_axes(a->rot, ax_a);
    {
        /* 静态侧同样过旋转（力臂保持 0）——见 warm_start 里的说明 */
        Vec3 arm_a = dir_local_to_world(ax_a, j->local_anchor_a);
        world_a = v3_add(a->pos, arm_a);
        if (a_dyn)
            r_a = arm_a;
    }
    if (b)
    {
        pcore_single_quat_axes(b->rot, ax_b);
        Vec3 arm_b = dir_local_to_world(ax_b, j->local_anchor_b);
        world_b = v3_add(b->pos, arm_b);
        if (b_dyn)
            r_b = arm_b;
    }
    else
    {
        world_b = j->local_anchor_b;
    }
    Vec3 diff = v3_sub(world_b, world_a);
    switch (j->type)
    {
    case PCORE_JOINT_DISTANCE:
        return solve_distance_1d(a, b, a_dyn, b_dyn, ax_a, ax_b, r_a, r_b, world_a, world_b, j, dt);
    case PCORE_JOINT_BALL:
        return solve_ball_3d(a, b, a_dyn, b_dyn, ax_a, ax_b, r_a, r_b, diff, j->frequency_hz, j->damping,
                             j->data.ball.acc_j, dt);
    case PCORE_JOINT_HINGE:
        return solve_hinge_5d(a, b, a_dyn, b_dyn, ax_a, ax_b, r_a, r_b, diff, j, dt);
    case PCORE_JOINT_SLIDER:
        return solve_slider_5d(a, b, a_dyn, b_dyn, ax_a, ax_b, r_a, r_b, diff, j, dt);
    }
    return 0.0;
}
void pcore_joint_solve_position(PCoreBody *bodies, const PCoreJoint *j)
{
    if (!j || !j->active)
        return;
    /* 同 solve_velocity：两侧都睡着（或静态）就别动它们 */
    {
        const PCoreBody *ja = &bodies[j->body_a];
        const PCoreBody *jb = (j->body_b >= 0) ? &bodies[j->body_b] : NULL;
        bool a_dyn = (ja->active && ja->mass > 0.0);
        bool b_dyn = (jb && jb->active && jb->mass > 0.0);
        if ((!a_dyn || ja->sleeping) && (!b_dyn || jb->sleeping))
            return;
    }
    if (j->frequency_hz > 0.0 && j->type != PCORE_JOINT_SLIDER && !j->enable_limit)
        return;
    PCoreBody *a = &bodies[j->body_a];
    PCoreBody *b = (j->body_b >= 0) ? &bodies[j->body_b] : NULL;
    bool a_dyn = (a && a->active && a->mass > 0.0);
    bool b_dyn = (b && b->active && b->mass > 0.0);
    if (!a_dyn && !b_dyn)
        return;
    /* 两侧都是"静态或已休眠"就整条关节跳过：休眠岛的唤醒由 island_wake_pass 在
       求解器之前统一处理，关节不能再把睡着的一侧拉起来。 */
    if ((!a_dyn || a->sleeping) && (!b_dyn || b->sleeping))
        return;
    Vec3 ax_a[AX_DIM], ax_b[AX_DIM];
    Vec3 world_a, world_b;
    /* 位置层只用世界锚点算误差，不需要力矩臂；静态侧同样必须过旋转 */
    pcore_single_quat_axes(a->rot, ax_a);
    world_a = v3_add(a->pos, dir_local_to_world(ax_a, j->local_anchor_a));
    if (b)
    {
        pcore_single_quat_axes(b->rot, ax_b);
        world_b = v3_add(b->pos, dir_local_to_world(ax_b, j->local_anchor_b));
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
            corr = v3_scale(diff, PCORE_JOINT_POS_BETA);
        }
        else if (j->type == PCORE_JOINT_DISTANCE)
        {
            double cur_len = v3_len(diff);
            if (cur_len <= 0.0)
                return;
            double err = cur_len - j->data.dist.rest_length;
            if (j->tension_only && err <= 0.0)
                return;
            corr = v3_scale(diff, (err / cur_len) * PCORE_JOINT_POS_BETA);
        }
    }
    if (j->type == PCORE_JOINT_SLIDER)
    {
        Vec3 rail = b ? v3_norm(dir_local_to_world(ax_b, j->data.slider.local_axis_b))
                      : v3_norm(j->data.slider.local_axis_b);
        double along = v3_dot(diff, rail);
        Vec3 perp_err = v3_sub(diff, v3_scale(rail, along));
        corr = v3_scale(perp_err, PCORE_JOINT_POS_BETA);
        // 滑块行程限位位置纠偏
        if (j->enable_limit && j->lower_limit <= j->upper_limit)
        {
            double limit_err = 0.0;
            if (along < j->lower_limit)
                limit_err = along - j->lower_limit;
            else if (along > j->upper_limit)
                limit_err = along - j->upper_limit;
            if (fabs(limit_err) > 1e-5)
                corr = v3_add(corr, v3_scale(rail, limit_err * PCORE_JOINT_POS_BETA));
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
        Vec3 ha = v3_norm(dir_local_to_world(ax_a, j->data.hinge.local_axis_a));
        Vec3 hb = b ? v3_norm(dir_local_to_world(ax_b, j->data.hinge.local_axis_b)) : v3_norm(j->data.hinge.local_axis_b);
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
            quat_integrate_small_angle(&a->rot, v3_scale(axis_err, PCORE_JOINT_POS_BETA * (b->mass / tm)));
            quat_integrate_small_angle(&b->rot, v3_scale(axis_err, -PCORE_JOINT_POS_BETA * (a->mass / tm)));
        }
        else if (a_dyn)
        {
            quat_integrate_small_angle(&a->rot, v3_scale(axis_err, PCORE_JOINT_POS_BETA));
        }
        else
        {
            quat_integrate_small_angle(&b->rot, v3_scale(axis_err, -PCORE_JOINT_POS_BETA));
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
            quat_integrate_small_angle(&a->rot, v3_scale(rot_err, PCORE_JOINT_SLIDER_ROT_BETA * (b->mass / tm)));
            quat_integrate_small_angle(&b->rot, v3_scale(rot_err, -PCORE_JOINT_SLIDER_ROT_BETA * (a->mass / tm)));
        }
        else if (a_dyn)
        {
            quat_integrate_small_angle(&a->rot, v3_scale(rot_err, PCORE_JOINT_SLIDER_ROT_BETA));
        }
        else
        {
            quat_integrate_small_angle(&b->rot, v3_scale(rot_err, -PCORE_JOINT_SLIDER_ROT_BETA));
        }
    }
    else if (j->type == PCORE_JOINT_SLIDER && !b && a_dyn)
    {
        /* 单端滑块：锁定**全部 3 个**旋转自由度。
           只对 rail 一根轴做叉乘误差只能锁 1 个自由度，滑块还能绕 rail 自转、
           以及绕两个横向轴摆——那正是"滑块装上去却是歪的"的来源。
           这里用创建时记下的正交参考基，对三根轴各做一次叉乘误差，和双体分支同构。 */
        Vec3 n_world = v3_norm(j->data.slider.local_axis_b);
        Vec3 r_world = v3_norm(j->data.slider.local_ref_b);
        Vec3 n_a = v3_norm(dir_local_to_world(ax_a, j->data.slider.local_axis_a));
        Vec3 r_a = v3_norm(dir_local_to_world(ax_a, j->data.slider.local_ref_a));
        Vec3 t_n = v3_cross(n_a, n_world);
        Vec3 t_r = v3_cross(r_a, r_world);
        /* 第三根轴由前两根叉乘得到（保证误差项总是三维正交基，不会漏自由度） */
        Vec3 b_n = v3_cross(n_a, r_a);
        Vec3 b_w = v3_cross(n_world, r_world);
        Vec3 t_b = v3_cross(b_n, b_w);
        Vec3 rot_err = v3_add(t_n, v3_add(t_r, t_b));
        quat_integrate_small_angle(&a->rot, v3_scale(rot_err, PCORE_JOINT_SLIDER_ROT_BETA));
    }
}