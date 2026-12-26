#ifndef PCORE_MATH_H
#define PCORE_MATH_H

/* 引擎内部的公共数学层：只放 static inline，零运行时开销。
   所有 .c 文件都从这里拿向量、坐标变换、四元数与指数滞后因子，
   不要再在各自文件里重复定义一份。 */

#include <math.h>

#include "pcore_types.h"

#define PCORE_MATH_EPS 1e-12

/* ---------- 向量 / 标量 ---------- */

static inline Vec3 v3_add(Vec3 a, Vec3 b) { return (Vec3){a.x + b.x, a.y + b.y, a.z + b.z}; }
static inline Vec3 v3_sub(Vec3 a, Vec3 b) { return (Vec3){a.x - b.x, a.y - b.y, a.z - b.z}; }
static inline Vec3 v3_scale(Vec3 a, double s) { return (Vec3){a.x * s, a.y * s, a.z * s}; }
static inline double v3_dot(Vec3 a, Vec3 b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
static inline double v3_len_sq(Vec3 a) { return v3_dot(a, a); }
static inline double v3_len(Vec3 a) { return sqrt(v3_len_sq(a)); }
static inline Vec3 v3_cross(Vec3 a, Vec3 b)
{
    return (Vec3){a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x};
}
static inline Vec3 v3_norm(Vec3 a)
{
    double l = v3_len(a);
    return (l > PCORE_MATH_EPS) ? v3_scale(a, 1.0 / l) : (Vec3){0.0, 0.0, 0.0};
}
static inline double clamp_d(double v, double lo, double hi) { return (v < lo) ? lo : ((v > hi) ? hi : v); }

/* 给定单位法线，构造一组正交切向基 */
static inline void build_tangent_basis(Vec3 n, Vec3 *t1, Vec3 *t2)
{
    Vec3 up = (fabs(n.x) < 0.7) ? (Vec3){1.0, 0.0, 0.0} : (Vec3){0.0, 1.0, 0.0};
    Vec3 a = v3_cross(n, up);
    double l = v3_len(a);
    *t1 = (l > PCORE_MATH_EPS) ? v3_scale(a, 1.0 / l) : (Vec3){1.0, 0.0, 0.0};
    *t2 = v3_cross(n, *t1);
}

/* ---------- 坐标变换（axes 为体轴系基底，按列展开） ---------- */

static inline Vec3 local_to_world(const PCoreBody *b, const Vec3 axes[3], Vec3 p)
{
    return (Vec3){
        b->pos.x + axes[0].x * p.x + axes[1].x * p.y + axes[2].x * p.z,
        b->pos.y + axes[0].y * p.x + axes[1].y * p.y + axes[2].y * p.z,
        b->pos.z + axes[0].z * p.x + axes[1].z * p.y + axes[2].z * p.z};
}

static inline Vec3 world_to_local(const PCoreBody *b, const Vec3 axes[3], Vec3 p)
{
    Vec3 d = v3_sub(p, b->pos);
    return (Vec3){v3_dot(d, axes[0]), v3_dot(d, axes[1]), v3_dot(d, axes[2])};
}

static inline Vec3 dir_local_to_world(const Vec3 axes[3], Vec3 d)
{
    return (Vec3){
        axes[0].x * d.x + axes[1].x * d.y + axes[2].x * d.z,
        axes[0].y * d.x + axes[1].y * d.y + axes[2].y * d.z,
        axes[0].z * d.x + axes[1].z * d.y + axes[2].z * d.z};
}

static inline Vec3 dir_world_to_local(const Vec3 axes[3], Vec3 d)
{
    return (Vec3){v3_dot(d, axes[0]), v3_dot(d, axes[1]), v3_dot(d, axes[2])};
}

/* ---------- 指数滞后因子 ---------- */

/* f(y) = y - 1 + e^(-y)。
   直接算 dt - tau*(1-e) 会在 y 很小时把两个同量级的数相减，
   只剩两三位有效数字；小 y 走泰勒展开（y²/2 - y³/6 + y⁴/24 - y⁵/120）保住全精度。 */
static inline double exp_lag_factor(double y)
{
    if (y < 1e-3)
    {
        double y2 = y * y;
        return y2 * (0.5 - y * (1.0 / 6.0) + y2 * (1.0 / 24.0 - y * (1.0 / 120.0)));
    }
    return y + expm1(-y);
}

/* ---------- 四元数 ---------- */

/* 旋转矢量 -> 单位四元数： dq = (cos(θ/2), sin(θ/2)/θ · vecθ)
   |θ|² < 1e-16 时用四阶泰勒，避免除零与 NaN。 */
static inline Quat pcore_quat_from_rotvec(Vec3 theta)
{
    double th2 = v3_dot(theta, theta);
    double c;
    double s;
    if (th2 < 1e-16)
    {
        /* cos(θ/2) ≈ 1 - θ²/8,  sin(θ/2)/θ ≈ 1/2 - θ²/48 */
        c = 1.0 - th2 / 8.0;
        s = 0.5 - th2 / 48.0;
    }
    else
    {
        double th = sqrt(th2);
        double half = 0.5 * th;
        c = cos(half);
        s = sin(half) / th;
    }
    return (Quat){c, theta.x * s, theta.y * s, theta.z * s};
}

/* 标准哈密顿乘法（世界系左乘增量用），结果归一化兜底 */
static inline Quat pcore_quat_mul(Quat a, Quat b)
{
    Quat r;
    r.w = a.w * b.w - (a.x * b.x + a.y * b.y + a.z * b.z);
    r.x = a.w * b.x + b.w * a.x + (a.y * b.z - a.z * b.y);
    r.y = a.w * b.y + b.w * a.y + (a.z * b.x - a.x * b.z);
    r.z = a.w * b.z + b.w * a.z + (a.x * b.y - a.y * b.x);
    double n = sqrt(r.w * r.w + r.x * r.x + r.y * r.y + r.z * r.z);
    if (n > PCORE_MATH_EPS)
    {
        r.w /= n;
        r.x /= n;
        r.y /= n;
        r.z /= n;
    }
    else
    {
        r = (Quat){1.0, 0.0, 0.0, 0.0};
    }
    return r;
}

#endif
