#include "pcore_joint.h"
/* Joint correction ratios and friends live in pcore_config.h; not redefined here */
#include <math.h>
#include <stddef.h>
#include "pcore_math.h"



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
    if (inv_mass <= PCORE_JOINT_INV_MASS_EPS)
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
        if (denom_k <= PCORE_JOINT_INV_MASS_EPS)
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

    // Project into the plane perpendicular to hinge axis ha to get a signed angle
    ref_a = v3_sub(ref_a, v3_scale(ha, v3_dot(ref_a, ha)));
    ref_b = v3_sub(ref_b, v3_scale(ha, v3_dot(ref_b, ha)));
    double la = v3_len(ref_a);
    double lb = v3_len(ref_b);
    if (la <= PCORE_JOINT_AXIS_EPS || lb <= PCORE_JOINT_AXIS_EPS)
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

/* ---- T2.1/T2.2/T2.3: ball-socket cone + twist limits and target-orientation drive --------------
   Everything below is reached only through the enable_cone / enable_twist / enable_drive switches,
   which the SDK setters leave at false. A plain ball joint therefore runs exactly the code path it
   ran before (zero-drift rule). */

/* Axis carried by each body, world space. body_b may be -1 (single-ended joint against the world). */
static Vec3 ball_ref_axis_world(const PCoreBody *b, const Vec3 ax[AX_DIM], Vec3 local_ref)
{
    Vec3 v = b ? dir_local_to_world(ax, local_ref) : local_ref;
    double n = v3_len(v);
    if (n <= PCORE_JOINT_AXIS_EPS)
        return (Vec3){0.0, 1.0, 0.0};
    return v3_scale(v, 1.0 / n);
}

/* Signed twist of B about A's reference axis, relative to A, in (-pi, pi].
   Swing-twist decomposition of the relative quaternion: the twist is the component of the relative
   rotation axis along the reference axis. */
static double compute_ball_twist(const PCoreBody *a, const PCoreBody *b, const Vec3 ax_a[AX_DIM],
                                 const Vec3 ax_b[AX_DIM], const PCoreJoint *j)
{
    Vec3 n = ball_ref_axis_world(a, ax_a, j->data.ball.local_ref_a);
    (void)ax_b;
    if (!b)
        return 0.0;
    Quat qa = a->rot;
    Quat qb = b->rot;
    double rw = qa.w * qb.w + qa.x * qb.x + qa.y * qb.y + qa.z * qb.z;
    double rx = qa.w * qb.x - qb.w * qa.x - (qa.y * qb.z - qa.z * qb.y);
    double ry = qa.w * qb.y - qb.w * qa.y - (qa.z * qb.x - qa.x * qb.z);
    double rz = qa.w * qb.z - qb.w * qa.z - (qa.x * qb.y - qa.y * qb.x);
    double along = rx * n.x + ry * n.y + rz * n.z;
    return 2.0 * atan2(along, rw);
}

/* Rotation vector (world) that takes orientation q_from onto q_to. */
static Vec3 quat_rotation_error(Quat q_from, Quat q_to)
{
    double w = q_to.w * q_from.w + q_to.x * q_from.x + q_to.y * q_from.y + q_to.z * q_from.z;
    double x = -q_to.w * q_from.x + q_to.x * q_from.w - (q_to.y * q_from.z - q_to.z * q_from.y);
    double y = -q_to.w * q_from.y + q_to.y * q_from.w - (q_to.z * q_from.x - q_to.x * q_from.z);
    double z = -q_to.w * q_from.z + q_to.z * q_from.w - (q_to.x * q_from.y - q_to.y * q_from.x);
    if (w < 0.0)
    {
        w = -w;
        x = -x;
        y = -y;
        z = -z;
    }
    double vn = sqrt(x * x + y * y + z * z);
    if (vn <= PCORE_MATH_EPS)
        return (Vec3){0, 0, 0};
    double ang = 2.0 * atan2(vn, w);
    return (Vec3){x * ang / vn, y * ang / vn, z * ang / vn};
}

/* T2.4: one axis of a general 6-DOF joint.
   linear: a linear row along the axis; angular: a rotational row about it. Both support
   lock/limit ([0,0] is just a limit), a soft spring (frequency + damping ratio turned into
   k / c from the effective mass so the units stay physical), and a position/velocity drive with
   an impulse cap. */
static double solve_6dof_axis(PCoreBody *a, PCoreBody *b, bool a_dyn, bool b_dyn, const Vec3 ax_a[AX_DIM],
                              const Vec3 ax_b[AX_DIM], Vec3 r_a, Vec3 r_b, Vec3 diff, Vec3 dir, bool angular,
                              int axis, double dt, PCoreJoint6DOFData *d)
{
    double vrel;
    double inv_m;
    if (angular)
    {
        Vec3 wa = a_dyn ? pcore_single_ang_vel(a, ax_a) : (Vec3){0, 0, 0};
        Vec3 wb = b_dyn ? pcore_single_ang_vel(b, ax_b) : (Vec3){0, 0, 0};
        vrel = v3_dot(v3_sub(wb, wa), dir);
        inv_m = (a_dyn ? angular_inv_inertia_along_dir(a, ax_a, dir) : 0.0) +
                (b_dyn ? angular_inv_inertia_along_dir(b, ax_b, dir) : 0.0);
    }
    else
    {
        eval_joint_vel_and_inv_mass(a, b, ax_a, ax_b, r_a, r_b, dir, &vrel, &inv_m);
    }
    if (inv_m <= PCORE_JOINT_INV_MASS_EPS)
        return 0.0;

    /* Signed coordinate and its error against the joint frame. */
    double coord;
    if (angular)
    {
        Quat qa_w = pcore_quat_mul(a->rot, d->frame_a);
        Quat qb_w = pcore_quat_mul(b ? b->rot : (Quat){1.0, 0.0, 0.0, 0.0}, d->frame_b);
        Vec3 rv = quat_rotation_error(qa_w, qb_w);
        coord = v3_dot(rv, dir);
    }
    else
    {
        coord = v3_dot(diff, dir);
    }

    unsigned char bit = (unsigned char)(1u << axis);
    double j = 0.0;
    if (d->drive_mask & bit)
    {
        double k = d->stiff[axis];
        double c = d->damp[axis];
        double cap = d->max_imp[axis];
        double want = ((coord - d->tgt_pos[axis]) * k + (vrel - d->tgt_vel[axis]) * c) * dt;
        want = -want;
        double acc = d->acc[axis] + want;
        if (cap > 0.0)
        {
            if (acc > cap)
                acc = cap;
            if (acc < -cap)
                acc = -cap;
        }
        j = acc - d->acc[axis];
        d->acc[axis] = acc;
    }
    else if (d->soft_mask & bit)
    {
        /* omega = 2*pi*f ; k = omega^2/inv_m ; c = 2*zeta*omega/inv_m  (physical spring in impulse form) */
        double omega = 2.0 * PCORE_PI * d->soft_freq[axis];
        double zeta = d->soft_ratio[axis];
        double k = omega * omega / inv_m;
        double c = 2.0 * zeta * omega / inv_m;
        double acc = d->acc[axis] + (-(coord * k + vrel * c)) * dt;
        j = acc - d->acc[axis];
        d->acc[axis] = acc;
    }
    else if (d->locked_mask & bit)
    {
        double lo = d->lower[axis];
        double hi = d->upper[axis];
        if (coord <= lo)
        {
            double exceed = (lo - coord) - PCORE_JOINT_LIMIT_SLOP;
            double bias = (exceed > 0.0) ? (PCORE_JOINT_LIMIT_BETA * exceed / dt) : 0.0;
            double d_imp = (bias - vrel) / inv_m;
            double old = d->acc[axis];
            double nw = (old + d_imp > 0.0) ? (old + d_imp) : 0.0;
            d->acc[axis] = nw;
            j = nw - old;
        }
        else if (coord >= hi)
        {
            double exceed = (coord - hi) - PCORE_JOINT_LIMIT_SLOP;
            double bias = (exceed > 0.0) ? (PCORE_JOINT_LIMIT_BETA * exceed / dt) : 0.0;
            double d_imp = (-bias - vrel) / inv_m;
            double old = d->acc[axis];
            double nw = (old + d_imp < 0.0) ? (old + d_imp) : 0.0;
            d->acc[axis] = nw;
            j = nw - old;
        }
        else
        {
            d->acc[axis] = 0.0;
            return 0.0;
        }
    }
    else
    {
        d->acc[axis] = 0.0;
        return 0.0;
    }

    if (angular)
        apply_angular_impulse(a, b, a_dyn, b_dyn, v3_scale(dir, j));
    else
        apply_joint_impulse(a, b, a_dyn, b_dyn, r_a, r_b, v3_scale(dir, j));
    return fabs(j);
}

static double solve_6dof(PCoreBody *a, PCoreBody *b, bool a_dyn, bool b_dyn, const Vec3 ax_a[AX_DIM],
                         const Vec3 ax_b[AX_DIM], Vec3 r_a, Vec3 r_b, Vec3 diff, PCoreJoint *j,
                         PCoreJoint6DOFData *d, double dt)
{
    (void)j;
    double md = 0.0;
    Vec3 basis[3] = {{1.0, 0.0, 0.0}, {0.0, 1.0, 0.0}, {0.0, 0.0, 1.0}};
    for (int k = 0; k < 3; ++k)
    {
        Vec3 dl = dir_local_to_world(ax_a, basis[k]);
        double v = solve_6dof_axis(a, b, a_dyn, b_dyn, ax_a, ax_b, r_a, r_b, diff, dl, false, k, dt, d);
        if (v > md)
            md = v;
    }
    for (int k = 0; k < 3; ++k)
    {
        Vec3 dl = dir_local_to_world(ax_a, basis[k]);
        double v = solve_6dof_axis(a, b, a_dyn, b_dyn, ax_a, ax_b, r_a, r_b, diff, dl, true, 3 + k, dt, d);
        if (v > md)
            md = v;
    }
    return md;
}


/* Swing (cone) limit: one angular row along the direction that carries B's axis back towards A's. */
static double solve_ball_cone(PCoreBody *a, PCoreBody *b, bool a_dyn, bool b_dyn, const Vec3 ax_a[AX_DIM],
                              const Vec3 ax_b[AX_DIM], PCoreJoint *j, Vec3 ra, Vec3 rb, double theta, double dt)
{
    /* Rotating about u = rb x ra moves rb towards ra, i.e. it closes the cone. */
    Vec3 u = v3_cross(rb, ra);
    double ul = v3_len(u);
    if (ul <= PCORE_JOINT_AXIS_EPS)
    {
        j->data.ball.acc_cone = 0.0;
        return 0.0;
    }
    u = v3_scale(u, 1.0 / ul);
    /* Inactive while strictly inside the cone (leaves the free swing untouched). */
    if (theta < j->data.ball.cone_max_angle - PCORE_JOINT_LIMIT_SLOP)
    {
        j->data.ball.acc_cone = 0.0;
        return 0.0;
    }
    double inv_i = (a_dyn ? angular_inv_inertia_along_dir(a, ax_a, u) : 0.0) +
                   (b_dyn ? angular_inv_inertia_along_dir(b, ax_b, u) : 0.0);
    if (inv_i <= PCORE_JOINT_INV_MASS_EPS)
        return 0.0;
    Vec3 wa = a_dyn ? pcore_single_ang_vel(a, ax_a) : (Vec3){0, 0, 0};
    Vec3 wb = b_dyn ? pcore_single_ang_vel(b, ax_b) : (Vec3){0, 0, 0};
    double exceed = (theta - j->data.ball.cone_max_angle) - PCORE_JOINT_LIMIT_SLOP;
    double bias = (exceed > 0.0) ? (PCORE_JOINT_LIMIT_BETA * exceed / dt) : 0.0;
    double rel_w = v3_dot(v3_sub(wb, wa), u);
    double d_imp = (bias - rel_w) / inv_i;
    double old_imp = j->data.ball.acc_cone;
    double new_imp = (old_imp + d_imp > 0.0) ? (old_imp + d_imp) : 0.0; /* one-way: push only */
    j->data.ball.acc_cone = new_imp;
    apply_angular_impulse(a, b, a_dyn, b_dyn, v3_scale(u, new_imp - old_imp));
    return fabs(new_imp - old_imp);
}

/* Twist limit: same one-way biased row as the hinge angular limit, about the reference axis. */
static double solve_ball_twist(PCoreBody *a, PCoreBody *b, bool a_dyn, bool b_dyn, const Vec3 ax_a[AX_DIM],
                               const Vec3 ax_b[AX_DIM], PCoreJoint *j, double dt)
{
    Vec3 n = ball_ref_axis_world(a, ax_a, j->data.ball.local_ref_a);
    double inv_i = (a_dyn ? angular_inv_inertia_along_dir(a, ax_a, n) : 0.0) +
                   (b_dyn ? angular_inv_inertia_along_dir(b, ax_b, n) : 0.0);
    if (inv_i <= PCORE_JOINT_INV_MASS_EPS)
        return 0.0;
    /* Swing-twist decomposition is only meaningful while the relative rotation stays in the
       near hemisphere: as q.w -> 0 the twist angle flips between +pi and -pi, and feeding that jump
       into the Baumgarte bias pumps energy straight into the body (a tumbling ragdoll hits this).
       Past the guard the swing row still owns the geometry, so nothing is left unconstrained. */
    {
        double w = a->rot.w * b->rot.w + a->rot.x * b->rot.x + a->rot.y * b->rot.y + a->rot.z * b->rot.z;
        if (w < PCORE_BALL_TWIST_MIN_W)
        {
            j->data.ball.acc_twist = 0.0;
            return 0.0;
        }
    }
    double angle = compute_ball_twist(a, b, ax_a, ax_b, j);
    Vec3 wa = a_dyn ? pcore_single_ang_vel(a, ax_a) : (Vec3){0, 0, 0};
    Vec3 wb = b_dyn ? pcore_single_ang_vel(b, ax_b) : (Vec3){0, 0, 0};
    double rel_w = v3_dot(v3_sub(wb, wa), n);
    double old_imp = j->data.ball.acc_twist;
    double new_imp;
    if (angle <= j->data.ball.twist_lower)
    {
        /* Bias only past the slop, but the row always kills outward velocity once the limit is
           reached -- an early return here would let the body keep spinning inside [limit, limit+slop]
           and produce a constant drift. The hinge limit does the same. */
        double exceed = (j->data.ball.twist_lower - angle) - PCORE_JOINT_LIMIT_SLOP;
        double bias = (exceed > 0.0) ? (PCORE_JOINT_LIMIT_BETA * exceed / dt) : 0.0;
        if (bias > PCORE_BALL_TWIST_MAX_BIAS)
            bias = PCORE_BALL_TWIST_MAX_BIAS;
        double d_imp = (bias - rel_w) / inv_i;
        new_imp = (old_imp + d_imp > 0.0) ? (old_imp + d_imp) : 0.0;
    }
    else if (angle >= j->data.ball.twist_upper)
    {
        double exceed = (angle - j->data.ball.twist_upper) - PCORE_JOINT_LIMIT_SLOP;
        double bias = (exceed > 0.0) ? (PCORE_JOINT_LIMIT_BETA * exceed / dt) : 0.0;
        if (bias > PCORE_BALL_TWIST_MAX_BIAS)
            bias = PCORE_BALL_TWIST_MAX_BIAS;
        double d_imp = (-bias - rel_w) / inv_i;
        new_imp = (old_imp + d_imp < 0.0) ? (old_imp + d_imp) : 0.0;
    }
    else
    {
        j->data.ball.acc_twist = 0.0;
        return 0.0;
    }
    j->data.ball.acc_twist = new_imp;
    apply_angular_impulse(a, b, a_dyn, b_dyn, v3_scale(n, new_imp - old_imp));
    return fabs(new_imp - old_imp);
}

/* T2.3: PD drive towards target_rot (B's orientation in A's frame). Velocity layer only, so a soft
   joint (frequency_hz > 0) keeps its own position correction and the two never fight. */
static double solve_ball_drive(PCoreBody *a, PCoreBody *b, bool a_dyn, bool b_dyn, const Vec3 ax_a[AX_DIM],
                               const Vec3 ax_b[AX_DIM], PCoreJoint *j, double dt)
{
    if (!b || !b_dyn)
        return 0.0;
    if (j->data.ball.drive_stiffness <= 0.0 && j->data.ball.drive_damping <= 0.0)
        return 0.0;
    Quat q_target = pcore_quat_mul(a->rot, j->data.ball.target_rot);
    Vec3 err = quat_rotation_error(b->rot, q_target);
    Vec3 wa = a_dyn ? pcore_single_ang_vel(a, ax_a) : (Vec3){0, 0, 0};
    Vec3 wb = pcore_single_ang_vel(b, ax_b);
    Vec3 w_rel = v3_sub(wb, wa);
    Vec3 torque = v3_sub(v3_scale(err, j->data.ball.drive_stiffness), v3_scale(w_rel, j->data.ball.drive_damping));
    Vec3 want = v3_scale(torque, dt);
    Vec3 acc = v3_add(j->data.ball.acc_drive, want);
    double cap = j->data.ball.drive_max_impulse;
    if (cap > 0.0)
    {
        double n = v3_len(acc);
        if (n > cap)
            acc = v3_scale(acc, cap / n);
    }
    Vec3 delta = v3_sub(acc, j->data.ball.acc_drive);
    j->data.ball.acc_drive = acc;
    apply_angular_impulse(a, b, a_dyn, b_dyn, delta);
    return v3_len(delta);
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
    build_tangent_basis(ha, &t1, &t2);
    Vec3 tangents[2] = {t1, t2};

    // 1. Lock the 2 rotational DOFs perpendicular to the hinge axis
    for (int k = 0; k < 2; ++k)
    {
        Vec3 wa = a_dyn ? pcore_single_ang_vel(a, ax_a) : (Vec3){0, 0, 0};
        Vec3 wb = b_dyn ? pcore_single_ang_vel(b, ax_b) : (Vec3){0, 0, 0};
        double rel_w = v3_dot(v3_sub(wb, wa), tangents[k]);
        double inv_i = (a_dyn ? angular_inv_inertia_along_dir(a, ax_a, tangents[k]) : 0.0) +
                       (b_dyn ? angular_inv_inertia_along_dir(b, ax_b, tangents[k]) : 0.0);
        if (inv_i > PCORE_JOINT_INV_MASS_EPS)
        {
            double ang_j = -rel_w / inv_i;
            apply_angular_impulse(a, b, a_dyn, b_dyn, v3_scale(tangents[k], ang_j));
            if (fabs(ang_j) > max_d)
                max_d = fabs(ang_j);
        }
    }

    double axial_inv_i = (a_dyn ? angular_inv_inertia_along_dir(a, ax_a, ha) : 0.0) +
                         (b_dyn ? angular_inv_inertia_along_dir(b, ax_b, ha) : 0.0);
    if (axial_inv_i <= PCORE_JOINT_INV_MASS_EPS)
        return max_d;

    // 2. Hinge rotation motor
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

    // 3. Hinge angular limit
    if (j->enable_limit && j->lower_limit <= j->upper_limit)
    {
        double angle = compute_hinge_angle(b, ax_a, ax_b, j);
        Vec3 wa = a_dyn ? pcore_single_ang_vel(a, ax_a) : (Vec3){0, 0, 0};
        Vec3 wb = b_dyn ? pcore_single_ang_vel(b, ax_b) : (Vec3){0, 0, 0};
        double rel_w = v3_dot(v3_sub(wb, wa), ha);

        if (angle <= j->lower_limit)
        {
            /* Gentle bias: proportional push-back on the overshoot past the slop, one-way clamp (push only, never pull) */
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
    // 1. Lock all 3 rotational DOFs
    double max_d = 0.0;
    Vec3 rot_basis[3] = {{1.0, 0.0, 0.0}, {0.0, 1.0, 0.0}, {0.0, 0.0, 1.0}};
    for (int k = 0; k < 3; ++k)
    {
        Vec3 wa = a_dyn ? pcore_single_ang_vel(a, ax_a) : (Vec3){0, 0, 0};
        Vec3 wb = b_dyn ? pcore_single_ang_vel(b, ax_b) : (Vec3){0, 0, 0};
        double rel_w = v3_dot(v3_sub(wb, wa), rot_basis[k]);
        double inv_i = (a_dyn ? angular_inv_inertia_along_dir(a, ax_a, rot_basis[k]) : 0.0) +
                       (b_dyn ? angular_inv_inertia_along_dir(b, ax_b, rot_basis[k]) : 0.0);
        if (inv_i > PCORE_JOINT_INV_MASS_EPS)
        {
            double ang_j = -rel_w / inv_i;
            apply_angular_impulse(a, b, a_dyn, b_dyn, v3_scale(rot_basis[k], ang_j));
            if (fabs(ang_j) > max_d)
                max_d = fabs(ang_j);
        }
    }
    // 2. Lock the 2 translational DOFs perpendicular to the rail
    Vec3 rail = b ? v3_norm(dir_local_to_world(ax_b, j->data.slider.local_axis_b))
                  : v3_norm(j->data.slider.local_axis_b);
    Vec3 t1, t2;
    build_tangent_basis(rail, &t1, &t2);
    Vec3 perp[2] = {t1, t2};
    for (int k = 0; k < 2; ++k)
    {
        double vrel, inv_m;
        eval_joint_vel_and_inv_mass(a, b, ax_a, ax_b, r_a, r_b, perp[k], &vrel, &inv_m);
        if (inv_m > PCORE_JOINT_INV_MASS_EPS)
        {
            double d_j = -vrel / inv_m;
            apply_joint_impulse(a, b, a_dyn, b_dyn, r_a, r_b, v3_scale(perp[k], d_j));
            if (fabs(d_j) > max_d)
                max_d = fabs(d_j);
        }
    }
    double cur_offset = v3_dot(diff, rail);
    // 3. Soft spring drive along the rail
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
    // 4. Slider linear motor
    if (j->enable_motor && j->max_motor_force > 0.0)
    {
        double vrel, inv_m;
        eval_joint_vel_and_inv_mass(a, b, ax_a, ax_b, r_a, r_b, rail, &vrel, &inv_m);
        if (inv_m > PCORE_JOINT_INV_MASS_EPS)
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
    // 5. Slider travel limit
    if (j->enable_limit && j->lower_limit <= j->upper_limit)
    {
        double vrel, inv_m;
        eval_joint_vel_and_inv_mass(a, b, ax_a, ax_b, r_a, r_b, rail, &vrel, &inv_m);
        if (inv_m > PCORE_JOINT_INV_MASS_EPS)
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
/* Joint orientation correction: left-multiply a world-frame increment using the exact exponential map.
   The old first-order increment lost norm and tilted direction on large corrections (O(|dtheta|^2)
   first-order error); the exp map is exact for any angle. */
static void quat_integrate_small_angle(Quat *q, Vec3 dtheta)
{
    *q = pcore_quat_mul(pcore_quat_from_rotvec(dtheta), *q);
}
/* Joint solve frame: body pointers + dynamicness + body axes + world anchors + lever arms.
   The three solve stages (warm_start / velocity / position) each used to duplicate this,
   now computed once in eval_joint_frame:
   - world anchors **always** go through the rotation (static bodies get their orientation set
     from outside too, so the anchor must follow);
   - lever arms r_a / r_b are filled on the dynamic side only - static sides get no impulse anyway. */
typedef struct
{
    PCoreBody *a;
    PCoreBody *b; /* NULL for single-ended joints (body_b == -1) */
    /* Two separate notions, do not mix them:
       a_dyn   = mass > 0 (dispatch in the velocity/position stages; sleeping bodies still take part)
       a_awake = a_dyn && !sleeping (warm-start notion: a sleeping body never got nor gave an old impulse) */
    bool a_dyn, b_dyn;
    bool a_awake, b_awake;
    Vec3 ax_a[AX_DIM];
    Vec3 ax_b[AX_DIM];
    Vec3 arm_a; /* lever arm of the body-space anchor rotated to world (not filtered by dynamicness) */
    Vec3 arm_b;
    Vec3 world_a;
    Vec3 world_b;
} JointFrame;

static void eval_joint_frame(PCoreBody *bodies, const PCoreJoint *j, JointFrame *f)
{
    f->a = &bodies[j->body_a];
    f->b = (j->body_b >= 0) ? &bodies[j->body_b] : NULL;
    f->a_dyn = (f->a->active && f->a->mass > 0.0);
    f->b_dyn = (f->b && f->b->active && f->b->mass > 0.0);
    f->a_awake = f->a_dyn && !f->a->sleeping;
    f->b_awake = f->b_dyn && !f->b->sleeping;
    f->arm_a = (Vec3){0, 0, 0};
    f->arm_b = (Vec3){0, 0, 0};

    pcore_single_quat_axes(f->a->rot, f->ax_a);
    f->arm_a = dir_local_to_world(f->ax_a, j->local_anchor_a);
    f->world_a = v3_add(f->a->pos, f->arm_a);

    if (f->b)
    {
        pcore_single_quat_axes(f->b->rot, f->ax_b);
        f->arm_b = dir_local_to_world(f->ax_b, j->local_anchor_b);
        f->world_b = v3_add(f->b->pos, f->arm_b);
    }
    else
    {
        /* Single-ended joint: local_anchor_b is already a world position */
        f->world_b = j->local_anchor_b;
    }
}

void pcore_joint_warm_start(PCoreBody *bodies, PCoreJoint *j, double dt)
{
    (void)dt;
    if (!j || !j->active)
        return;
    JointFrame fr;
    eval_joint_frame(bodies, j, &fr);
    PCoreBody *a = fr.a;
    PCoreBody *b = fr.b;
    bool a_dyn = fr.a_awake; /* warm start: the sleeping side does not take the old impulse */
    bool b_dyn = fr.b_awake;
    const Vec3 *ax_a = fr.ax_a;
    const Vec3 *ax_b = fr.ax_b;
    Vec3 r_a = a_dyn ? fr.arm_a : (Vec3){0, 0, 0};
    Vec3 r_b = b_dyn ? fr.arm_b : (Vec3){0, 0, 0};
    Vec3 world_a = fr.world_a, world_b = fr.world_b;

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
    case PCORE_JOINT_6DOF:
        /* No warm start: the per-axis impulses live in the world's cold array, which this function
           does not receive. Cold-starting a 6DOF joint only costs a few extra iterations. */
        break;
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

    /* The linear part must carry the lever-arm angular term (cross(r, imp)), otherwise half the angular
       momentum is dropped: a multi-body assembly like a ragdoll instantly gets energy injected and flies
       apart - this trap was hit for real. Axial motor/limit impulses are pure torques, added separately
       through ang_imp. */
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

double pcore_joint_solve_velocity(PCoreBody *bodies, PCoreJoint *j, double dt, PCoreJoint6DOFData *cold)
{
    if (!j || !j->active || dt <= PCORE_JOINT_MIN_DT)
        return 0.0;
    JointFrame fr;
    eval_joint_frame(bodies, j, &fr);
    PCoreBody *a = fr.a;
    PCoreBody *b = fr.b;
    bool a_dyn = fr.a_dyn;
    bool b_dyn = fr.b_dyn;
    if (!a_dyn && !b_dyn)
        return 0.0;
    /* If both sides are "static or asleep", skip the whole joint: island wake-up is handled
       uniformly by island_wake_pass before the solver, so a joint must not wake a sleeping side. */
    if (!fr.a_awake && !fr.b_awake)
        return 0.0;
    const Vec3 *ax_a = fr.ax_a;
    const Vec3 *ax_b = fr.ax_b;
    Vec3 r_a = a_dyn ? fr.arm_a : (Vec3){0, 0, 0};
    Vec3 r_b = b_dyn ? fr.arm_b : (Vec3){0, 0, 0};
    Vec3 world_a = fr.world_a, world_b = fr.world_b;
    Vec3 diff = v3_sub(world_b, world_a);
    switch (j->type)
    {
    case PCORE_JOINT_DISTANCE:
        return solve_distance_1d(a, b, a_dyn, b_dyn, ax_a, ax_b, r_a, r_b, world_a, world_b, j, dt);
    case PCORE_JOINT_BALL:
    {
        double md = solve_ball_3d(a, b, a_dyn, b_dyn, ax_a, ax_b, r_a, r_b, diff, j->frequency_hz, j->damping,
                                  j->data.ball.acc_j, dt);
        if (j->data.ball.enable_cone || j->data.ball.enable_twist)
        {
            Vec3 ra = ball_ref_axis_world(a, ax_a, j->data.ball.local_ref_a);
            Vec3 rb = ball_ref_axis_world(b, ax_b, j->data.ball.local_ref_b);
            double c = v3_dot(ra, rb);
            c = (c > 1.0) ? 1.0 : ((c < -1.0) ? -1.0 : c);
            double theta = acos(c);
            if (j->data.ball.enable_cone)
            {
                double d = solve_ball_cone(a, b, a_dyn, b_dyn, ax_a, ax_b, j, ra, rb, theta, dt);
                if (d > md)
                    md = d;
            }
            if (j->data.ball.enable_twist)
            {
                double d = solve_ball_twist(a, b, a_dyn, b_dyn, ax_a, ax_b, j, dt);
                if (d > md)
                    md = d;
            }
        }
        if (j->data.ball.enable_drive)
        {
            double d = solve_ball_drive(a, b, a_dyn, b_dyn, ax_a, ax_b, j, dt);
            if (d > md)
                md = d;
        }
        return md;
    }
    case PCORE_JOINT_HINGE:
        return solve_hinge_5d(a, b, a_dyn, b_dyn, ax_a, ax_b, r_a, r_b, diff, j, dt);
    case PCORE_JOINT_SLIDER:
        return solve_slider_5d(a, b, a_dyn, b_dyn, ax_a, ax_b, r_a, r_b, diff, j, dt);
    case PCORE_JOINT_6DOF:
        if (!cold)
            return 0.0;
        return solve_6dof(a, b, a_dyn, b_dyn, ax_a, ax_b, r_a, r_b, diff, j, cold, dt);
    }
    return 0.0;
}
void pcore_joint_solve_position(PCoreBody *bodies, const PCoreJoint *j)
{
    if (!j || !j->active)
        return;
    /* Same as solve_velocity: both sides asleep (or static) means leave them alone */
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
    JointFrame fr;
    eval_joint_frame(bodies, j, &fr);
    PCoreBody *a = fr.a;
    PCoreBody *b = fr.b;
    bool a_dyn = fr.a_dyn;
    bool b_dyn = fr.b_dyn;
    if (!a_dyn && !b_dyn)
        return;
    /* If both sides are "static or asleep", skip the whole joint: island wake-up is handled
       uniformly by island_wake_pass before the solver, so a joint must not wake a sleeping side. */
    if (!fr.a_awake && !fr.b_awake)
        return;
    const Vec3 *ax_a = fr.ax_a;
    const Vec3 *ax_b = fr.ax_b;
    /* The position stage needs only the world anchors for the error; no lever arms */
    Vec3 world_a = fr.world_a, world_b = fr.world_b;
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
        // Slider travel limit position correction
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
        // Hinge angular limit position correction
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
    else if (j->type == PCORE_JOINT_BALL && b)
    {
        /* T2.1/T2.2 position correction: rotate the pair back inside the cone / twist band.
           Only runs when a limit is enabled, so a plain ball joint is untouched. */
        if (j->data.ball.enable_cone)
        {
            Vec3 ra = ball_ref_axis_world(a, ax_a, j->data.ball.local_ref_a);
            Vec3 rb = ball_ref_axis_world(b, ax_b, j->data.ball.local_ref_b);
            double c = v3_dot(ra, rb);
            c = (c > 1.0) ? 1.0 : ((c < -1.0) ? -1.0 : c);
            double theta = acos(c);
            if (theta > j->data.ball.cone_max_angle + 1e-5)
            {
                Vec3 u = v3_cross(rb, ra);
                double ul = v3_len(u);
                if (ul > PCORE_JOINT_AXIS_EPS)
                {
                    u = v3_scale(u, (theta - j->data.ball.cone_max_angle) * PCORE_JOINT_POS_BETA / ul);
                    if (a_dyn && b_dyn)
                    {
                        double tm = a->mass + b->mass;
                        quat_integrate_small_angle(&a->rot, v3_scale(u, -b->mass / tm));
                        quat_integrate_small_angle(&b->rot, v3_scale(u, a->mass / tm));
                    }
                    else if (b_dyn)
                        quat_integrate_small_angle(&b->rot, u);
                    else if (a_dyn)
                        quat_integrate_small_angle(&a->rot, v3_scale(u, -1.0));
                }
            }
        }
        if (j->data.ball.enable_twist)
        {
            Vec3 n = ball_ref_axis_world(a, ax_a, j->data.ball.local_ref_a);
            double ang = compute_ball_twist(a, b, ax_a, ax_b, j);
            Vec3 corr = (Vec3){0, 0, 0};
            if (ang > j->data.ball.twist_upper + 1e-5)
                corr = v3_scale(n, -(ang - j->data.ball.twist_upper) * PCORE_JOINT_POS_BETA);
            else if (ang < j->data.ball.twist_lower - 1e-5)
                corr = v3_scale(n, (j->data.ball.twist_lower - ang) * PCORE_JOINT_POS_BETA);
            if (v3_len(corr) > 0.0)
            {
                if (a_dyn && b_dyn)
                {
                    double tm = a->mass + b->mass;
                    quat_integrate_small_angle(&a->rot, v3_scale(corr, -b->mass / tm));
                    quat_integrate_small_angle(&b->rot, v3_scale(corr, a->mass / tm));
                }
                else if (b_dyn)
                    quat_integrate_small_angle(&b->rot, corr);
                else if (a_dyn)
                    quat_integrate_small_angle(&a->rot, v3_scale(corr, -1.0));
            }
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
        /* Single-ended slider: lock **all 3** rotational DOFs.
           A cross error on the rail axis alone pins just 1 DOF - the slider could still spin about the
           rail and tilt about both lateral axes, which is exactly what makes a mounted slider come out
           crooked. Use the orthonormal reference basis recorded at creation, one cross error per axis,
           mirroring the two-body branch. */
        Vec3 n_world = v3_norm(j->data.slider.local_axis_b);
        Vec3 r_world = v3_norm(j->data.slider.local_ref_b);
        Vec3 n_a = v3_norm(dir_local_to_world(ax_a, j->data.slider.local_axis_a));
        Vec3 r_a = v3_norm(dir_local_to_world(ax_a, j->data.slider.local_ref_a));
        Vec3 t_n = v3_cross(n_a, n_world);
        Vec3 t_r = v3_cross(r_a, r_world);
        /* Third axis = cross of the first two (the error term stays a full 3D orthonormal basis, no DOF missed) */
        Vec3 b_n = v3_cross(n_a, r_a);
        Vec3 b_w = v3_cross(n_world, r_world);
        Vec3 t_b = v3_cross(b_n, b_w);
        Vec3 rot_err = v3_add(t_n, v3_add(t_r, t_b));
        quat_integrate_small_angle(&a->rot, v3_scale(rot_err, PCORE_JOINT_SLIDER_ROT_BETA));
    }
}