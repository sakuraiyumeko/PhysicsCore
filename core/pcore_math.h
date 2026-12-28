#ifndef PCORE_MATH_H
#define PCORE_MATH_H

/* Engine-internal common math layer: static inline only, zero runtime cost.
   Every .c file gets vectors, coordinate transforms, quaternions and the exponential lag factor
   from here; do not define another copy locally in each file. */

#include <math.h>

#include "pcore_types.h"

/* Body-axis indices: pcore_single.c / pcore_pair.c / pcore_joint.c each used to carry an identical
   copy of this enum; now it is defined once, in the math layer. */
enum
{
    AX_X = 0,
    AX_Y = 1,
    AX_Z = 2,
    AX_DIM = 3
};

/* ---------- vectors / scalars ---------- */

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

/* Build an orthonormal tangent basis from a unit normal */
static inline void build_tangent_basis(Vec3 n, Vec3 *t1, Vec3 *t2)
{
    Vec3 up = (fabs(n.x) < 0.7) ? (Vec3){1.0, 0.0, 0.0} : (Vec3){0.0, 1.0, 0.0};
    Vec3 a = v3_cross(n, up);
    double l = v3_len(a);
    *t1 = (l > PCORE_MATH_EPS) ? v3_scale(a, 1.0 / l) : (Vec3){1.0, 0.0, 0.0};
    *t2 = v3_cross(n, *t1);
}

/* ---------- coordinate transforms (axes are the body frame basis, laid out by column) ---------- */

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

/* ---------- exponential lag factor ---------- */

/* f(y) = y - 1 + e^(-y).
   Computing dt - tau*(1-e) directly subtracts two same-magnitude numbers when y is tiny,
   leaving only two or three significant digits; small y takes the Taylor expansion
   (y²/2 - y³/6 + y⁴/24 - y⁵/120) to keep full precision. */
static inline double exp_lag_factor(double y)
{
    if (y < 1e-3)
    {
        double y2 = y * y;
        return y2 * (0.5 - y * (1.0 / 6.0) + y2 * (1.0 / 24.0 - y * (1.0 / 120.0)));
    }
    return y + expm1(-y);
}

/* ---------- quaternions ---------- */

/* Rotation vector -> unit quaternion: dq = (cos(θ/2), sin(θ/2)/θ · vecθ)
   For |θ|² < 1e-16 use a fourth-order Taylor branch to avoid division by zero and NaN. */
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

/* Standard Hamilton product (used for world-space left-multiplied increments), result renormalised as a safety net */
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

/* Quaternion -> the three body-frame basis vectors (world space). axes[k] = R·e_k.
   This used to be an external symbol in pcore_single.c, but it is pure math and every module needs
   it; hoisting it here lets convex / mesh / pair / joint / shape stop depending on pcore_single.h. */
static inline void pcore_single_quat_axes(Quat q, Vec3 axes[AX_DIM])
{
    double xx = q.x * q.x, yy = q.y * q.y, zz = q.z * q.z;
    double xy = q.x * q.y, xz = q.x * q.z, yz = q.y * q.z;
    double wx = q.w * q.x, wy = q.w * q.y, wz = q.w * q.z;
    axes[AX_X] = (Vec3){1.0 - 2.0 * (yy + zz), 2.0 * (xy + wz), 2.0 * (xz - wy)};
    axes[AX_Y] = (Vec3){2.0 * (xy - wz), 1.0 - 2.0 * (xx + zz), 2.0 * (yz + wx)};
    axes[AX_Z] = (Vec3){2.0 * (xz + wy), 2.0 * (yz - wx), 1.0 - 2.0 * (xx + yy)};
}

/* Recover world-space angular velocity from world-space angular momentum (via the body-frame inverse
   inertia).
   Like quat_axes this is pure math: joint and pair need it, they should not have to depend on pcore_single.h. */
static inline Vec3 pcore_single_ang_vel(const PCoreBody *b, const Vec3 axes[AX_DIM])
{
    if (b->mass <= 0.0)
        return (Vec3){0, 0, 0};
    double lx = v3_dot(b->ang_mom, axes[AX_X]) * b->inv_inertia_b.x;
    double ly = v3_dot(b->ang_mom, axes[AX_Y]) * b->inv_inertia_b.y;
    double lz = v3_dot(b->ang_mom, axes[AX_Z]) * b->inv_inertia_b.z;
    return v3_add(v3_add(v3_scale(axes[AX_X], lx), v3_scale(axes[AX_Y], ly)), v3_scale(axes[AX_Z], lz));
}

/* Angular effective inverse mass along dir: the squared body-frame components of rc = r × dir,
   weighted by the inv_I components. */
static inline double pcore_single_rot_inv_inertia(const PCoreBody *b, const Vec3 axes[AX_DIM], Vec3 r, Vec3 dir)
{
    if (b->mass <= 0.0)
        return 0.0;
    Vec3 rc = v3_cross(r, dir);
    double cx = v3_dot(rc, axes[AX_X]);
    double cy = v3_dot(rc, axes[AX_Y]);
    double cz = v3_dot(rc, axes[AX_Z]);
    return cx * cx * b->inv_inertia_b.x + cy * cy * b->inv_inertia_b.y + cz * cz * b->inv_inertia_b.z;
}

/* ---------- contact-point pruning (pure geometry, independent of the solver) ----------
   Keep the PCORE_MAX_MANIFOLD_POINTS points with the largest support area. Narrow-phase detection,
   compound-plane merging and persistent-manifold refresh all share this one selection logic -- it
   used to live in pcore_pair.h, so pcore_convex.c had to include the whole solver header just to
   use this single function (an inverted dependency). */
int pcore_pair_select_points(const PCoreContactPoint *pts, int count, int *out_keep);
int pcore_pair_prune_points(PCoreContactPoint *pts, int count);

#endif
