#include "pcore_single.h"
#include <math.h>
enum
{
    AX_X = 0,
    AX_Y = 1,
    AX_Z = 2,
    AX_DIM = 3
};
static inline Vec3 v3_add(Vec3 a, Vec3 b) { return (Vec3){a.x + b.x, a.y + b.y, a.z + b.z}; }
static inline Vec3 v3_scale(Vec3 a, double s) { return (Vec3){a.x * s, a.y * s, a.z * s}; }
static inline Vec3 v3_sub(Vec3 a, Vec3 b) { return (Vec3){a.x - b.x, a.y - b.y, a.z - b.z}; }
static inline double v3_dot(Vec3 a, Vec3 b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
static inline Vec3 v3_cross(Vec3 a, Vec3 b)
{
    return (Vec3){a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x};
}
static inline double v3_len(Vec3 a) { return sqrt(v3_dot(a, a)); }
void pcore_single_quat_axes(Quat q, Vec3 axes[AX_DIM])
{
    double xx = q.x * q.x, yy = q.y * q.y, zz = q.z * q.z;
    double xy = q.x * q.y, xz = q.x * q.z, yz = q.y * q.z;
    double wx = q.w * q.x, wy = q.w * q.y, wz = q.w * q.z;
    axes[AX_X] = (Vec3){1.0 - 2.0 * (yy + zz), 2.0 * (xy + wz), 2.0 * (xz - wy)};
    axes[AX_Y] = (Vec3){2.0 * (xy - wz), 1.0 - 2.0 * (xx + zz), 2.0 * (yz + wx)};
    axes[AX_Z] = (Vec3){2.0 * (xz + wy), 2.0 * (yz - wx), 1.0 - 2.0 * (xx + yy)};
}
Vec3 pcore_single_ang_vel(const PCoreBody *b, const Vec3 axes[AX_DIM])
{
    if (b->mass <= 0.0)
        return (Vec3){0, 0, 0};
    double lx = v3_dot(b->ang_mom, axes[AX_X]) * b->inv_inertia_b.x;
    double ly = v3_dot(b->ang_mom, axes[AX_Y]) * b->inv_inertia_b.y;
    double lz = v3_dot(b->ang_mom, axes[AX_Z]) * b->inv_inertia_b.z;
    return v3_add(v3_add(v3_scale(axes[AX_X], lx), v3_scale(axes[AX_Y], ly)), v3_scale(axes[AX_Z], lz));
}
double pcore_single_rot_inv_inertia(const PCoreBody *b, const Vec3 axes[AX_DIM], Vec3 r, Vec3 dir)
{
    if (b->mass <= 0.0)
        return 0.0;
    Vec3 rc = v3_cross(r, dir);
    double cx = v3_dot(rc, axes[AX_X]);
    double cy = v3_dot(rc, axes[AX_Y]);
    double cz = v3_dot(rc, axes[AX_Z]);
    return cx * cx * b->inv_inertia_b.x + cy * cy * b->inv_inertia_b.y + cz * cz * b->inv_inertia_b.z;
}
void pcore_single_apply_impulse(PCoreBody *b, Vec3 impulse, Vec3 r)
{
    if (!b || b->mass <= 0.0)
        return;
    if (v3_dot(impulse, impulse) > 1e-8)
    {
        b->sleeping = false;
        b->sleep_timer = 0.0;
    }
    b->mom = v3_add(b->mom, impulse);
    b->ang_mom = v3_add(b->ang_mom, v3_cross(r, impulse));
}
void pcore_single_apply_force(PCoreBody *b, Vec3 force, Vec3 r)
{
    if (!b || b->mass <= 0.0)
        return;
    if (v3_dot(force, force) > 1e-8)
    {
        b->sleeping = false;
        b->sleep_timer = 0.0;
    }
    b->force = v3_add(b->force, force);
    b->torque = v3_add(b->torque, v3_cross(r, force));
}
static double compute_projected_area(const PCoreBody *b, const Vec3 axes[AX_DIM])
{
    if (b->shape == PCORE_SHAPE_SPHERE)
    {
        return 3.14159265358979323846 * b->radius * b->radius;
    }
    if (b->shape == PCORE_SHAPE_CAPSULE)
    {
        double r = b->radius;
        double h = b->half_extents.y;
        double circle_area = 3.14159265358979323846 * r * r;
        double side_area = 4.0 * r * h;
        double p_len = v3_len(b->mom);
        if (p_len < 1e-9)
            return circle_area + 0.5 * side_area;
        Vec3 dir = v3_scale(b->mom, 1.0 / p_len);
        double cos_theta = fabs(v3_dot(axes[AX_Y], dir));
        double sin_theta = sqrt((1.0 - cos_theta * cos_theta > 0.0) ? (1.0 - cos_theta * cos_theta) : 0.0);
        return circle_area + side_area * sin_theta;
    }
    double ax = 4.0 * b->half_extents.y * b->half_extents.z;
    double ay = 4.0 * b->half_extents.x * b->half_extents.z;
    double az = 4.0 * b->half_extents.x * b->half_extents.y;
    double p_len = v3_len(b->mom);
    if (p_len < 1e-9)
        return (ax + ay + az) / 3.0;
    Vec3 dir = v3_scale(b->mom, 1.0 / p_len);
    return ax * fabs(v3_dot(axes[AX_X], dir)) + ay * fabs(v3_dot(axes[AX_Y], dir)) + az * fabs(v3_dot(axes[AX_Z], dir));
}

/* f(y) = y - 1 + e^(-y)。它就是 "dt - tau*(1-e)" 去掉 tau 因子后的部分。
   直接算 dt - k_impulse 会在 dt/tau 很小时把两个 dt 量级的数相减，只剩两三位有效数字；
   小 y 走泰勒展开（y²/2 - y³/6 + y⁴/24 - y⁵/120）就能保住全精度。 */
static double exp_lag_factor(double y)
{
    if (y < 1e-3)
    {
        double y2 = y * y;
        return y2 * (0.5 - y * (1.0 / 6.0) + y2 * (1.0 / 24.0 - y * (1.0 / 120.0)));
    }
    return y + expm1(-y);
}

void pcore_single_step(PCoreBody *b, const PCoreMaterial *mat, double dt, double g, double density,
                       bool advance_position)
{
    if (!b->active || b->mass <= 0.0 || b->sleeping)
        return;
    Vec3 axes[AX_DIM];
    pcore_single_quat_axes(b->rot, axes);
    // 0. 外部持续力矩（力不再在这里做一阶欧拉预加，改由下面的闭式解一起吃进去）
    b->ang_mom = v3_add(b->ang_mom, v3_scale(b->torque, dt));
    // 1. 恒力向量：外部持续力 + 匀强重力
    Vec3 f_total = b->force;
    f_total.y -= b->mass * g;
    // 2. 动态迎风面积与瞬时有效空气阻力 k_eff
    double s_proj = compute_projected_area(b, axes);
    double p_mag = v3_len(b->mom);
    double k_eff = density * s_proj * (mat->drag_cd1 + mat->drag_cd2 * (p_mag / b->mass));
    /* 阻力小到可以忽略时走精确的匀加速极限，别让 1e-8 的夹底值
       变成一股一直在偷偷减速的假阻力 */
    bool no_drag = (k_eff < 1e-8);
    if (no_drag)
        k_eff = 1e-8;
    // 3. 闭式指数解析步进，三轴统一
    //      dp/dt = F_total - p/tau,        tau = m / k_eff
    //      p(t)  = p_inf + (p0 - p_inf) e^(-t/tau),          p_inf = F_total * tau
    //      x(dt) = (p0 - p_inf)/k_eff * (1 - e) + p_inf/m * dt
    //    把 p_inf 提出来改写成下面三个量，等价但不会在 tau 很大时大数相消：
    //      k_impulse    = ∫0^dt e^(-t/tau) dt      = tau * (1 - e)      （无阻力 = dt）
    //      k_lag_scaled = tau * (dt - k_impulse)                       （无阻力 = dt²/2）
    //      Δx = p0 * k_impulse / m + F_total * k_lag_scaled / m
    //      p1 = p0 * e + F_total * k_impulse
    double tau = b->mass / k_eff;
    double y = dt / tau;
    double decay;
    double k_impulse;
    double k_lag_scaled;
    if (no_drag)
    {
        decay = 1.0;
        k_impulse = dt;
        k_lag_scaled = 0.5 * dt * dt;
    }
    else
    {
        decay = exp(-y);
        k_impulse = tau * (-expm1(-y));
        k_lag_scaled = tau * tau * exp_lag_factor(y);
    }
    if (advance_position)
    {
        Vec3 dpos = v3_add(v3_scale(b->mom, k_impulse / b->mass),
                           v3_scale(f_total, k_lag_scaled / b->mass));
        b->pos = v3_add(b->pos, dpos);
    }
    b->mom = v3_add(v3_scale(b->mom, decay), v3_scale(f_total, k_impulse));
    // 4. 纯角动量指数阻尼与四元数积分
    double rot_decay = exp(-(mat->rot_drag * density / b->mass) * dt);
    b->ang_mom = v3_scale(b->ang_mom, rot_decay);
    Vec3 w = pcore_single_ang_vel(b, axes);
    Quat dq = {
        0.5 * (-w.x * b->rot.x - w.y * b->rot.y - w.z * b->rot.z),
        0.5 * (w.x * b->rot.w + w.y * b->rot.z - w.z * b->rot.y),
        0.5 * (-w.x * b->rot.z + w.y * b->rot.w + w.z * b->rot.x),
        0.5 * (w.x * b->rot.y - w.y * b->rot.x + w.z * b->rot.w)};
    b->rot.w += dq.w * dt;
    b->rot.x += dq.x * dt;
    b->rot.y += dq.y * dt;
    b->rot.z += dq.z * dt;
    double qn = sqrt(b->rot.w * b->rot.w + b->rot.x * b->rot.x + b->rot.y * b->rot.y + b->rot.z * b->rot.z);
    if (qn > 1e-12)
    {
        b->rot.w /= qn;
        b->rot.x /= qn;
        b->rot.y /= qn;
        b->rot.z /= qn;
    }
}
