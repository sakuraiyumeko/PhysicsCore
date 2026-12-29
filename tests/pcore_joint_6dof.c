/* Batch TB · T2.4 acceptance: general 6-DOF joint.
 *
 * Axis convention under test: 0..2 = A-frame X/Y/Z translation, 3..5 = A-frame X/Y/Z rotation.
 * Every assertion is a direct measurement of one axis while the other five stay free, which is
 * exactly what "independent DOF" has to mean.
 */
#include "pcore_api.h"
#include "pcore_world.h"

#include <math.h>
#include <stdio.h>

static int g_pass = 0;
static int g_fail = 0;
#define CHECK(cond, ...)                                                                                               \
    do                                                                                                                 \
    {                                                                                                                  \
        if (cond)                                                                                                      \
            ++g_pass;                                                                                                  \
        else                                                                                                           \
        {                                                                                                              \
            ++g_fail;                                                                                                  \
            printf("FAIL %s:%d  ", __FILE__, __LINE__);                                                                \
            printf(__VA_ARGS__);                                                                                       \
            printf("\n");                                                                                              \
        }                                                                                                              \
    } while (0)

static PCoreWorld *mk_world(void)
{
    PCoreWorld *w = pcore_sdk_create_world(0.0, 0.0);
    pcore_sdk_init_tables(w);
    pcore_sdk_register_material(w, 0, 0.0, 0.0, 0.0, 0.0, 0.0);
    return w;
}

/* Lock exactly one translational axis and shove the body along all three: the locked one must not
   move, the other two must. */
static void t2_4_lock_translation(int axis, const char *name)
{
    PCoreWorld *w = mk_world();
    int anchor = pcore_sdk_add_box(w, (PCoreVec3){0, 0, 0}, (PCoreVec3){0.05, 0.05, 0.05}, 0.0, 0);
    int body = pcore_sdk_add_box(w, (PCoreVec3){0, 0, 0}, (PCoreVec3){0.1, 0.1, 0.1}, 1.0, 0);
    PCoreQuat id = (PCoreQuat){1, 0, 0, 0};
    int j = pcore_sdk_add_6dof_joint(w, anchor, body, (PCoreVec3){0, 0, 0}, (PCoreVec3){0, 0, 0}, id, id);
    pcore_sdk_set_6dof_axis_limit(w, j, axis, true, 0.0, 0.0);

    w->bodies[body].mom = (Vec3){1.0, 1.0, 1.0};
    for (int i = 0; i < 400; ++i)
        pcore_sdk_step(w, 1.0 / 240.0, 1, 8);

    PCoreVec3 p;
    PCoreQuat q;
    pcore_sdk_get_transform(w, body, &p, &q);
    double c[3] = {p.x, p.y, p.z};
    double locked = fabs(c[axis]);
    double free_sum = 0.0;
    for (int k = 0; k < 3; ++k)
        if (k != axis)
            free_sum += fabs(c[k]);
    /* The predicate is "that axis' velocity is exactly zero"; the residual position is bounded by the
       limit slop, which is what a discrete one-way row can promise (no position layer for 6DOF). */
    PCoreVec3 lv, av;
    pcore_sdk_get_velocity(w, body, &lv, &av);
    double v[3] = {lv.x, lv.y, lv.z};
    CHECK(fabs(v[axis]) < 1e-12, "T2.4 lock axis %d (%s): locked axis velocity %.3e m/s", axis, name, v[axis]);
    CHECK(locked <= PCORE_JOINT_LIMIT_SLOP + 1e-12, "T2.4 lock axis %d (%s): drift %.3e > slop", axis, name, locked);
    CHECK(free_sum > 1e-3, "T2.4 lock axis %d (%s): free axes barely moved (%.3e) -- test is vacuous", axis, name,
          free_sum);
    printf("  T2.4 lock %-2s  locked|%.3e|  free_sum|%.4f|\n", name, locked, free_sum);
    pcore_sdk_destroy_world(w);
}

/* Drive all six axes to a target pose and check the residual. */
static void t2_4_drive_all(void)
{
    PCoreWorld *w = mk_world();
    int anchor = pcore_sdk_add_box(w, (PCoreVec3){0, 0, 0}, (PCoreVec3){0.05, 0.05, 0.05}, 0.0, 0);
    int body = pcore_sdk_add_box(w, (PCoreVec3){0, 0, 0}, (PCoreVec3){0.1, 0.1, 0.1}, 1.0, 0);
    PCoreQuat id = (PCoreQuat){1, 0, 0, 0};
    int j = pcore_sdk_add_6dof_joint(w, anchor, body, (PCoreVec3){0, 0, 0}, (PCoreVec3){0, 0, 0}, id, id);
    const double tp[3] = {0.15, -0.10, 0.05};
    const double tr[3] = {0.10, -0.05, 0.20};
    /* Gains from the real inertia (m = 1, box half extent 0.1 -> I = 2*0.01/3), critically damped at
       omega = 30 rad/s. Hand-picked gains that ignore I are unstable on the angular rows. */
    const double i_body = (0.01 + 0.01) / 3.0;
    const double omega = 30.0;
    const double kl = 1.0 * omega * omega;
    const double cl = 2.0 * 1.0 * omega;
    const double ka = i_body * omega * omega;
    const double ca = 2.0 * i_body * omega;
    for (int k = 0; k < 3; ++k)
    {
        pcore_sdk_set_6dof_axis_drive(w, j, k, true, tp[k], 0.0, kl, cl, 0.0);
        pcore_sdk_set_6dof_axis_drive(w, j, 3 + k, true, tr[k], 0.0, ka, ca, 0.0);
    }
    for (int i = 0; i < 4000; ++i)
        pcore_sdk_step(w, 1.0 / 240.0, 1, 32);

    PCoreVec3 p;
    PCoreQuat q;
    pcore_sdk_get_transform(w, body, &p, &q);
    double e[3] = {fabs(p.x - tp[0]), fabs(p.y - tp[1]), fabs(p.z - tp[2])};
    /* Rotation residual. The joint drives the three rotation-vector *components*, so the target is
       the exponential map of (tr[0], tr[1], tr[2]) -- not the Hamilton product of three half-angle
       quaternions, which differs at second order (~1e-4 rad here) and would look like solver error. */
    double th = sqrt(tr[0] * tr[0] + tr[1] * tr[1] + tr[2] * tr[2]);
    double tq[4];
    if (th > 1e-12)
    {
        double sh = sin(th / 2) / th;
        tq[0] = cos(th / 2);
        tq[1] = tr[0] * sh;
        tq[2] = tr[1] * sh;
        tq[3] = tr[2] * sh;
    }
    else
    {
        tq[0] = 1.0;
        tq[1] = tq[2] = tq[3] = 0.0;
    }
    double dot = fabs(q.w * tq[0] + q.x * tq[1] + q.y * tq[2] + q.z * tq[3]);
    dot = (dot > 1.0) ? 1.0 : dot;
    double ang_err = 2.0 * acos(dot);
    double worst = e[0] > e[1] ? (e[0] > e[2] ? e[0] : e[2]) : (e[1] > e[2] ? e[1] : e[2]);
    CHECK(worst < 1e-4, "T2.4 drive: worst linear error %.3e m >= 1e-4", worst);
    CHECK(ang_err < 1e-4, "T2.4 drive: rotation error %.3e rad >= 1e-4", ang_err);
    printf("  T2.4 drive  lin_err=%.3e m  ang_err=%.3e rad\n", worst, ang_err);
    pcore_sdk_destroy_world(w);
}

int main(void)
{
    printf("pcore_joint_6dof\n");
    t2_4_lock_translation(0, "X");
    t2_4_lock_translation(1, "Y");
    t2_4_lock_translation(2, "Z");
    t2_4_drive_all();
    printf("passed %d, failed %d\n", g_pass, g_fail);
    return g_fail == 0 ? 0 : 1;
}
