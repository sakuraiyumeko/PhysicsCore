#include "pcore_single.h"
#include <math.h>
#include "pcore_math.h"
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
/* 把任意角动量按步初体轴系惯量逆映射成世界系角速度 */
static inline Vec3 ang_vel_from_L(const PCoreBody *b, const Vec3 axes[AX_DIM], Vec3 L)
{
    double lx = v3_dot(L, axes[AX_X]) * b->inv_inertia_b.x;
    double ly = v3_dot(L, axes[AX_Y]) * b->inv_inertia_b.y;
    double lz = v3_dot(L, axes[AX_Z]) * b->inv_inertia_b.z;
    return v3_add(v3_add(v3_scale(axes[AX_X], lx), v3_scale(axes[AX_Y], ly)), v3_scale(axes[AX_Z], lz));
}

/* f(y) = y - 1 + e^(-y)。它就是 "dt - tau*(1-e)" 去掉 tau 因子后的部分。
   直接算 dt - k_impulse 会在 dt/tau 很小时把两个 dt 量级的数相减，只剩两三位有效数字；
   小 y 走泰勒展开（y²/2 - y³/6 + y⁴/24 - y⁵/120）就能保住全精度。 */
/* ---------- 二次风阻的共线闭式解 ----------
   模型（与引擎 k_eff 的瞬时形式同源）：dp/dt = F - (k2/m²) p |p|，
   k2 = ρ·S_proj·cd2。上式只在"F 与 p 共线"（或 p≡0）时能解析积分，
   一旦三维不共线就退回瞬时 k_eff 的指数解（见调用点）。

   三条分支都用无大数相消/无溢出的写法：
   - 纯减速（F=0）：p1 = p0/(1+αΔt)，Δx = (m/k2)ln(1+αΔt)·p̂0，
     用 log1p 而不是 log(1+x)，Δt 很小时也保精度；
   - 顺风加速：p = p_t·tanh(...)，Δx 里要 ln(cosh τ)。**不能直接算 cosh(τ)**，
     τ 一大就 Inf；用等价式 |τ| + log1p(exp(-2|τ|)) - ln2，τ 取多大都不溢出；
   - 逆风减速：p = p_t·tan(θ0 - β p_t t)，Δx 用 ln(cosθ)。
     若 Δt 跨过速度归零点 t_apex，先精确推进到 p=0，再用剩下的时间走顺风分支——
     跨零点后阻力方向翻转，单段 arctan 公式会给出完全错误的终态。 */
static double ln_cosh(double x)
{
    double a = fabs(x);
    /* M_LN2 不在 -std=c11 的 math.h 里（那是 POSIX 扩展），直接写常量 */
    return a + log1p(exp(-2.0 * a)) - 0.6931471805599453;
}

typedef struct
{
    Vec3 mom; /* 步末动量 */
    Vec3 dpos;
} SingleQuadResult;

/* 返回 false 表示"本步不适用共线闭式"（非共线 / 混合阻力），调用方退回指数解。 */
static bool quad_drag_collinear_step(const PCoreBody *b, Vec3 f_total, double dt, double rho_s_cd2,
                                     SingleQuadResult *out)
{
    const double m = b->mass;
    const double k2 = rho_s_cd2;
    if (!(k2 > 0.0) || !(dt > 0.0) || !(m > 0.0))
        return false;
    const double beta = k2 / (m * m); /* β = k2/m²，单位 1/(kg·m) */
    const Vec3 p0v = b->mom;
    const double p0 = v3_len(p0v);
    const double f_mag = v3_len(f_total);

    /* 参考方向：有动量就用动量方向，否则用外力方向；两者都没有 → 没有运动，无需求解 */
    Vec3 dir;
    if (p0 > PCORE_MIN_DRAG_COEFF)
        dir = v3_scale(p0v, 1.0 / p0);
    else if (f_mag > PCORE_EPSILON)
        dir = v3_scale(f_total, 1.0 / f_mag);
    else
    {
        out->mom = p0v;
        out->dpos = v3_scale(p0v, dt / m);
        return true;
    }
    /* 共线性判定：外力必须与参考方向平行（p0≈0 时天然满足） */
    double f_along = v3_dot(f_total, dir);
    if (p0 > PCORE_MIN_DRAG_EPS)
    {
        Vec3 f_perp = v3_sub(f_total, v3_scale(dir, f_along));
        if (v3_len(f_perp) > PCORE_MIN_DRAG_EPS * (1.0 + f_mag))
            return false; /* 非共线：退回指数解 */
    }

    if (p0 <= PCORE_MIN_DRAG_EPS && f_mag <= PCORE_EPSILON)
    {
        out->mom = (Vec3){0, 0, 0};
        out->dpos = (Vec3){0, 0, 0};
        return true;
    }

    if (f_mag <= PCORE_EPSILON)
    {
        /* ---- 纯减速（无外力）：p0/(1+αΔt) ---- */
        double alpha = beta * p0;
        double denom = 1.0 + alpha * dt;
        double p1 = p0 / denom;
        double dx = (m / k2) * log1p(alpha * dt);
        out->mom = v3_scale(dir, p1);
        out->dpos = v3_scale(dir, dx);
        return true;
    }

    /* 有外力：终端动量 p_t = m·sqrt(|F|/k2)，顺风/逆风看 f_along 的符号 */
    double p_term = m * sqrt(f_mag / k2);
    double rate = beta * p_term; /* 1/s */
    if (!(p_term > 0.0) || !(rate > 0.0))
        return false;
    double u0 = p0 / p_term;

    if (f_along >= 0.0)
    {
        /* ---- 顺风：p = p_t·tanh(atanh(u0) + rate·t) ---- */
        if (u0 >= 1.0)
            u0 = 1.0 - 1e-12; /* 已经超过终端速度：夹一下，避免 atanh 发散 */
        double a0 = atanh(u0);
        double a1 = a0 + rate * dt;
        double p1 = p_term * tanh(a1);
        double dx = (m / k2) * (ln_cosh(a1) - ln_cosh(a0));
        out->mom = v3_scale(dir, p1);
        out->dpos = v3_scale(dir, dx);
        return true;
    }

    /* ---- 逆风：先看这一步会不会跨过速度归零点 ---- */
    double theta0 = atan(u0);          /* atan(p0/p_t) */
    double t_apex = theta0 / rate;     /* 抵达 p=0 的时刻 */
    if (dt <= t_apex)
    {
        double theta1 = theta0 - rate * dt;
        double p1 = p_term * tan(theta1);
        /* ∫ tan(θ0 - Bs) ds = (1/B)[ln cos θ1 - ln cos θ0]，再乘 p_t/m = m/k2。
           注意顺序：θ1 < θ0 且 cos θ1 > cos θ0，所以位移为正（还在朝 +dir 走）。 */
        double dx = (m / k2) * (log(cos(theta1)) - log(cos(theta0)));
        out->mom = v3_scale(dir, p1);
        out->dpos = v3_scale(dir, dx);
        return true;
    }
    /* 跨零点：第一段走到 p=0，第二段顺着外力反向加速 */
    double dx1 = (m / k2) * (-log(cos(theta0))); /* ln cos θ1 = ln cos 0 = 0 */
    double rest = dt - t_apex;
    double a1 = rate * rest; /* 第二段起点 p=0 -> atanh(0)=0 */
    double p2 = p_term * tanh(a1);
    double dx2 = (m / k2) * ln_cosh(a1); /* ln cosh(0)=0 */
    /* 第一段运动沿 +dir（减速），第二段沿 -dir（反向加速） */
    out->mom = v3_scale(dir, -p2);
    out->dpos = v3_add(v3_scale(dir, dx1), v3_scale(dir, -dx2));
    return true;
}

void pcore_single_step(PCoreBody *b, const PCoreMaterial *mat, double dt, double g, double density, double s_proj,
                       bool advance_position)
{
    if (!b->active || b->mass <= 0.0 || b->sleeping)
        return;
    Vec3 axes[AX_DIM];
    pcore_single_quat_axes(b->rot, axes);
    // 0. 外力与力矩都不再在步首做一阶欧拉预加：力在同一条闭式解里，力矩在下面第 4 步的闭式解里
    // 1. 恒力向量：外部持续力 + 匀强重力
    Vec3 f_total = b->force;
    f_total.y -= b->mass * g;
    // 2. 瞬时有效空气阻力 k_eff（迎风面积由调用方按形状策略算好传入）
    double p_mag = v3_len(b->mom);
    double k_eff = density * s_proj * (mat->drag_cd1 + mat->drag_cd2 * (p_mag / b->mass));
    /* 阻力小到可以忽略时走精确的匀加速极限，别让 1e-8 的夹底值
       变成一股一直在偷偷减速的假阻力 */
    bool no_drag = (k_eff < 1e-8);
    if (no_drag)
        k_eff = 1e-8;
    /* 3a. 先试**二次风阻的共线闭式解**（cd1 可忽略 + F 与 p 共线时精确）。
       这条分支只在 k2>0 时启用，所以真空场景（medium_density=0）逐位不受影响；
       非共线或混合阻力会在函数内部返回 false，自动落回下面的指数解。 */
    if (density > 0.0 && s_proj > 0.0 && mat->drag_cd2 > 0.0)
    {
        double k1 = density * s_proj * mat->drag_cd1;
        double k2 = density * s_proj * mat->drag_cd2;
        /* "cd1 可忽略"必须按**速度尺度**判，不能按当前 k_eff 判：
           速度为 0 时 k_eff 恒为 0（no_drag），那会把"从静止顺风起步"错判成无阻力。
           速度尺度取 max(当前速度, 终端速度, 1 m/s)，起手静止时也不会退化。 */
        double v_now = v3_len(b->mom) / b->mass;
        double f_mag0 = v3_len(f_total);
        double v_term0 = (f_mag0 > PCORE_EPSILON) ? sqrt(f_mag0 / k2) : 0.0;
        double v_scale = fmax(1.0, fmax(v_now, v_term0));
        if (k1 <= PCORE_QUAD_DRAG_LINEAR_REL * k2 * v_scale)
        {
            SingleQuadResult qr;
            if (quad_drag_collinear_step(b, f_total, dt, k2, &qr))
            {
                if (advance_position)
                    b->pos = v3_add(b->pos, qr.dpos);
                b->mom = qr.mom;
                goto after_translation;
            }
        }
    }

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
    /* 标签后面必须先有一条语句，C11 不允许"标签紧跟声明"（-Wpedantic 会报） */
after_translation:;
    // 4. 恒定力矩 + 旋转阻尼的闭式解，姿态用指数映射一次性左乘
    //    dL/dt = tau - gamma*L,  gamma = rot_drag * rho / m
    //    L1  = L0 e^(-y) + tau * (1 - e^(-y)) / gamma
    //    L̄   = L0*phi1 + tau*phi2  （子步内平均角动量，phi1 = (1-e)/y，
    //                              phi2 = (y-1+e)/(gamma*y) = exp_lag_factor(y)/(gamma*y)）
    //    q   <- rotvec( Ī⁻¹ L̄ · dt ) ⊗ q
    double gamma = (mat->rot_drag * density) / b->mass;
    Vec3 L0 = b->ang_mom;
    Vec3 L1;
    Vec3 Lavg;
    if (gamma > 1e-12)
    {
        double y = gamma * dt;
        double one_minus = -expm1(-y);
        L1 = v3_add(v3_scale(L0, exp(-y)), v3_scale(b->torque, one_minus / gamma));
        double phi1 = one_minus / y;
        double phi2 = exp_lag_factor(y) / (gamma * y);
        Lavg = v3_add(v3_scale(L0, phi1), v3_scale(b->torque, phi2));
    }
    else
    {
        /* 无阻尼：L 线性增长，平均角动量取中点（精确二阶） */
        L1 = v3_add(L0, v3_scale(b->torque, dt));
        Lavg = v3_add(L0, v3_scale(b->torque, 0.5 * dt));
    }
    b->ang_mom = L1;
    {
        /* 本步内冻结步初的世界系惯量张量方向（axes 就是步初的体轴） */
        Vec3 w_bar = ang_vel_from_L(b, axes, Lavg);
        Vec3 theta = v3_scale(w_bar, dt);
        b->rot = pcore_quat_mul(pcore_quat_from_rotvec(theta), b->rot);
    }
}
