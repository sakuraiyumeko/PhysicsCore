/* Batch TB · T2.1 / T2.2 / T2.3 acceptance: ball-socket cone + twist limits and target-orientation drive.
 *
 * Every assertion is a直接量: an angle measured against the limit that the SDK was told to enforce,
 * or an angular acceleration taken from the first step's exact impulse. No "looks stable" checks.
 */
#include "pcore_api.h"
#include "pcore_world.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

static int g_pass = 0;
static int g_fail = 0;

#define CHECK(cond, ...)                                                                                               \
    do                                                                                                                 \
    {                                                                                                                  \
        if (cond)                                                                                                      \
        {                                                                                                              \
            ++g_pass;                                                                                                  \
        }                                                                                                              \
        else                                                                                                           \
        {                                                                                                              \
            ++g_fail;                                                                                                  \
            printf("FAIL %s:%d  ", __FILE__, __LINE__);                                                                \
            printf(__VA_ARGS__);                                                                                       \
            printf("\n");                                                                                              \
        }                                                                                                              \
    } while (0)

#define SLOP PCORE_JOINT_LIMIT_SLOP
#define DEG (3.14159265358979323846 / 180.0)

typedef struct
{
    double max_sweep;      /* largest angle ever observed between the two ref axes */
    double end_sweep;
    double end_twist;
    int steps;             /* steps actually integrated */
} Probe;

static PCoreWorld *mk_world(void)
{
    PCoreWorld *w = pcore_sdk_create_world(0.0, 0.0);
    pcore_sdk_init_tables(w);
    pcore_sdk_register_material(w, 0, 0.0, 0.0, 0.0, 0.0, 0.0);
    return w;
}

/* Body-frame axis -> world */
static void quat_axis_world(PCoreQuat q, double lx, double ly, double lz, double *out)
{
    /* rotate (lx,ly,lz) by q */
    double ux = q.x, uy = q.y, uz = q.z, uw = q.w;
    double dot = ux * lx + uy * ly + uz * lz;
    double cx = uy * lz - uz * ly;
    double cy = uz * lx - ux * lz;
    double cz = ux * ly - uy * lx;
    out[0] = lx * (2.0 * uw * uw - 1.0) + 2.0 * dot * ux + 2.0 * uw * cx;
    out[1] = ly * (2.0 * uw * uw - 1.0) + 2.0 * dot * uy + 2.0 * uw * cy;
    out[2] = lz * (2.0 * uw * uw - 1.0) + 2.0 * dot * uz + 2.0 * uw * cz;
}

/* Swing angle between the two reference axes (cone opening), radians. */
static double sweep_angle(const PCoreWorld *w, int id_a, int id_b, double ax, double ay, double az)
{
    PCoreVec3 pa, pb;
    PCoreQuat qa, qb;
    pcore_sdk_get_transform(w, id_a, &pa, &qa);
    pcore_sdk_get_transform(w, id_b, &pb, &qb);
    double va[3], vb[3];
    quat_axis_world(qa, ax, ay, az, va);
    quat_axis_world(qb, ax, ay, az, vb);
    double d = va[0] * vb[0] + va[1] * vb[1] + va[2] * vb[2];
    if (d > 1.0)
        d = 1.0;
    if (d < -1.0)
        d = -1.0;
    return acos(d);
}

/* Twist angle of B about A's reference axis, relative to A, radians.
   Exact for a joint whose swing is zero; that is the configuration T2.2 drives into. */
static double twist_angle(const PCoreWorld *w, int id_a, int id_b, double ax, double ay, double az)
{
    PCoreVec3 pa, pb;
    PCoreQuat qa, qb;
    pcore_sdk_get_transform(w, id_a, &pa, &qa);
    pcore_sdk_get_transform(w, id_b, &pb, &qb);
    /* q_rel = conj(qa) * qb */
    double rw = qa.w * qb.w + qa.x * qb.x + qa.y * qb.y + qa.z * qb.z;
    double rx = qa.w * qb.x - qb.w * qa.x - (qa.y * qb.z - qa.z * qb.y);
    double ry = qa.w * qb.y - qb.w * qa.y - (qa.z * qb.x - qa.x * qb.z);
    double rz = qa.w * qb.z - qb.w * qa.z - (qa.x * qb.y - qa.y * qb.x);
    if (rw < 0.0) /* keep the shortest description */
    {
        rw = -rw;
        rx = -rx;
        ry = -ry;
        rz = -rz;
    }
    double n[3];
    quat_axis_world(qa, ax, ay, az, n);
    double along = rx * n[0] + ry * n[1] + rz * n[2];
    return 2.0 * atan2(along, rw);
}

/* ---- T2.1 cone ---------------------------------------------------------- */

static void t2_1_cone_limit(void)
{
    PCoreWorld *w = mk_world();
    int anchor = pcore_sdk_add_box(w, (PCoreVec3){0, 0, 0}, (PCoreVec3){0.05, 0.05, 0.05}, 0.0, 0);
    int blade = pcore_sdk_add_box(w, (PCoreVec3){0, 0, 0}, (PCoreVec3){0.20, 0.05, 0.05}, 1.0, 0);
    int j = pcore_sdk_add_ball_joint(w, anchor, blade, (PCoreVec3){0, 0, 0}, (PCoreVec3){0, 0, 0});
    const double cone_max = 30.0 * DEG;
    pcore_sdk_set_ball_joint_limit(w, j, true, cone_max, false, 0.0, 0.0, (PCoreVec3){0, 1, 0}, (PCoreVec3){0, 1, 0});

    /* 6 rad/s about X. The angular momentum has to be built from the real inertia -- handing the
       body 12 kg*m^2/s on a blade whose I_x is 1.67e-3 would be 7200 rad/s, i.e. 30 rad per step,
       which no limit can catch and would make this test measure tunnelling instead of the clamp. */
    const double i_x = (0.05 * 0.05 + 0.05 * 0.05) / 3.0;
    pcore_sdk_set_angular_momentum(w, blade, (PCoreVec3){6.0 * i_x, 0.0, 0.0});

    double max_sweep = 0.0;
    for (int i = 0; i < 1200; ++i)
    {
        pcore_sdk_step(w, 1.0 / 240.0, 1, 8);
        double s = sweep_angle(w, anchor, blade, 0, 1, 0);
        if (s > max_sweep)
            max_sweep = s;
    }
    CHECK(max_sweep <= cone_max + SLOP, "T2.1 cone overshoot %.6f rad > limit+slop %.6f", max_sweep, cone_max + SLOP);
    CHECK(max_sweep > cone_max - 0.05, "T2.1 cone was never reached (max %.6f rad) -- test is vacuous", max_sweep);
    printf("  T2.1 cone   max_sweep=%.6f rad (limit %.6f, slop %.4f)\n", max_sweep, cone_max, SLOP);
    pcore_sdk_destroy_world(w);
}

/* ---- T2.2 twist --------------------------------------------------------- */

static void t2_2_twist_limit(void)
{
    PCoreWorld *w = mk_world();
    int anchor = pcore_sdk_add_box(w, (PCoreVec3){0, 0, 0}, (PCoreVec3){0.05, 0.05, 0.05}, 0.0, 0);
    int rotor = pcore_sdk_add_box(w, (PCoreVec3){0, 0, 0}, (PCoreVec3){0.20, 0.20, 0.20}, 1.0, 0);
    int j = pcore_sdk_add_ball_joint(w, anchor, rotor, (PCoreVec3){0, 0, 0}, (PCoreVec3){0, 0, 0});
    const double upper = 0.30;
    pcore_sdk_set_ball_joint_limit(w, j, false, 0.0, true, -upper, upper, (PCoreVec3){0, 1, 0}, (PCoreVec3){0, 1, 0});

    /* 180 deg/s of twist about the reference axis, again from the true inertia. */
    const double i_y = (0.20 * 0.20 + 0.20 * 0.20) / 3.0;
    pcore_sdk_set_angular_momentum(w, rotor, (PCoreVec3){0.0, 3.14159265358979323846 * i_y, 0.0});

    /* 1/2000 s steps: one step of pi rad/s advances 1.6e-3 rad, below the 2e-3 slop, so the
       measured overshoot is the solver's, not the sampling grid's. */
    double max_twist = 0.0;
    for (int i = 0; i < 4000; ++i)
    {
        pcore_sdk_step(w, 1.0 / 2000.0, 1, 8);
        double t = twist_angle(w, anchor, rotor, 0, 1, 0);
        if (t > max_twist)
            max_twist = t;
    }
    double end = twist_angle(w, anchor, rotor, 0, 1, 0);
    CHECK(max_twist <= upper + SLOP, "T2.2 twist overshoot %.6f rad > %.6f", max_twist, upper + SLOP);
    CHECK(end > upper - 0.05, "T2.2 rotor did not reach the twist limit (end %.6f rad)", end);
    printf("  T2.2 twist  max=%.6f end=%.6f rad (upper %.4f)\n", max_twist, end, upper);
    pcore_sdk_destroy_world(w);
}

/* ---- T2.3 target-orientation drive ------------------------------------- */

static double box_inertia_y(double half)
{
    /* solid box: I = m/3 * (hx^2 + hz^2) with m = 1 */
    return (half * half + half * half) / 3.0;
}

static void t2_3_drive(void)
{
    PCoreWorld *w = mk_world();
    int anchor = pcore_sdk_add_box(w, (PCoreVec3){0, 0, 0}, (PCoreVec3){0.05, 0.05, 0.05}, 0.0, 0);
    const double half = 0.20;
    int rotor = pcore_sdk_add_box(w, (PCoreVec3){0, 0, 0}, (PCoreVec3){half, half, half}, 1.0, 0);
    int j = pcore_sdk_add_ball_joint(w, anchor, rotor, (PCoreVec3){0, 0, 0}, (PCoreVec3){0, 0, 0});

    /* 30 deg about X, critically damped: c = 2*sqrt(k*I) */
    const double k = 2.0;
    double I = box_inertia_y(half);
    double c = 2.0 * sqrt(k * I);
    double ang = 30.0 * DEG;
    PCoreQuat target = (PCoreQuat){cos(ang * 0.5), sin(ang * 0.5), 0.0, 0.0};
    pcore_sdk_set_ball_joint_drive(w, j, true, target, k, c, 1e9);

    /* Error = angle between the rotor's Y axis and the *target* Y axis (the target is a 30 deg
       rotation about X, so its Y axis is (0, cos30, sin30)). Measuring raw sweep would just report
       the target angle back. */
    double ty[3];
    quat_axis_world(target, 0, 1, 0, ty);
    double peak_err = 0.0;
    double peak = 0.0;
    for (int i = 0; i < 1200; ++i)
    {
        pcore_sdk_step(w, 1.0 / 240.0, 1, 8);
        double s = sweep_angle(w, anchor, rotor, 0, 1, 0);
        if (s > peak)
            peak = s;
        PCoreVec3 pr;
        PCoreQuat qr;
        pcore_sdk_get_transform(w, rotor, &pr, &qr);
        double ry[3];
        quat_axis_world(qr, 0, 1, 0, ry);
        double d = ry[0] * ty[0] + ry[1] * ty[1] + ry[2] * ty[2];
        d = (d > 1.0) ? 1.0 : ((d < -1.0) ? -1.0 : d);
        double e = acos(d);
        if (e > peak_err)
            peak_err = e;
    }
    double end = peak_err == 0.0 ? 0.0 : 0.0;
    {
        PCoreVec3 pr;
        PCoreQuat qr;
        pcore_sdk_get_transform(w, rotor, &pr, &qr);
        double ry[3];
        quat_axis_world(qr, 0, 1, 0, ry);
        double d = ry[0] * ty[0] + ry[1] * ty[1] + ry[2] * ty[2];
        d = (d > 1.0) ? 1.0 : ((d < -1.0) ? -1.0 : d);
        end = acos(d);
    }
    CHECK(end < 1e-4, "T2.3 steady-state error %.8f rad >= 1e-4", end);
    CHECK(peak < ang * 1.02, "T2.3 overshoot %.6f rad (target %.6f, allowed 2%%)", peak, ang);
    printf("  T2.3 drive  end=%.3e rad peak=%.6f rad (target %.6f, overshoot %.2f%%)\n", end, peak, ang,
           100.0 * (peak - ang) / ang);
    pcore_sdk_destroy_world(w);

    /* Impulse clamp: first step must deliver exactly max_impulse of angular impulse. */
    PCoreWorld *w2 = mk_world();
    int a2 = pcore_sdk_add_box(w2, (PCoreVec3){0, 0, 0}, (PCoreVec3){0.05, 0.05, 0.05}, 0.0, 0);
    int r2 = pcore_sdk_add_box(w2, (PCoreVec3){0, 0, 0}, (PCoreVec3){half, half, half}, 1.0, 0);
    int j2 = pcore_sdk_add_ball_joint(w2, a2, r2, (PCoreVec3){0, 0, 0}, (PCoreVec3){0, 0, 0});
    PCoreQuat big = (PCoreQuat){cos(90.0 * DEG * 0.5), sin(90.0 * DEG * 0.5), 0.0, 0.0};
    const double cap = 0.02; /* N*m*s */
    pcore_sdk_set_ball_joint_drive(w2, j2, true, big, 1e6, 0.0, cap);
    double dt = 1.0 / 240.0;
    pcore_sdk_step(w2, dt, 1, 1);
    PCoreVec3 lv, av;
    pcore_sdk_get_velocity(w2, r2, &lv, &av);
    double omega = sqrt(av.x * av.x + av.y * av.y + av.z * av.z);
    double alpha = omega / dt;
    double expect = (cap / dt) / I;
    double rel = fabs(alpha - expect) / expect;
    CHECK(rel < 1e-12, "T2.3 impulse clamp alpha=%.12g expect=%.12g rel=%.3e", alpha, expect, rel);
    printf("  T2.3 clamp  alpha=%.12g rad/s^2  expect tau_max/I=%.12g  rel=%.2e\n", alpha, expect, rel);
    pcore_sdk_destroy_world(w2);
}

int main(void)
{
    printf("pcore_ball_joint\n");
    t2_1_cone_limit();
    t2_2_twist_limit();
    t2_3_drive();
    printf("passed %d, failed %d\n", g_pass, g_fail);
    return g_fail == 0 ? 0 : 1;
}
