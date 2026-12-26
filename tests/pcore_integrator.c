/* 积分器专项：闭式指数解是否真的解对了 */
#include "pcore_api.h"
#include <math.h>
#include <stdio.h>

static int g_fail = 0;
static void check(const char *name, int ok, const char *detail)
{
    printf("%-46s %s  %s\n", name, ok ? "PASS" : "FAIL", detail ? detail : "");
    if (!ok)
        g_fail++;
}

static PCoreWorld *mk(double gravity, double density)
{
    PCoreWorld *w = pcore_sdk_create_world(gravity, density);
    pcore_sdk_init_tables(w);
    for (int i = 0; i < 8; ++i)
        pcore_sdk_register_material(w, i, 0.0, 0.0, 0.0, 0.0, 0.0);
    return w;
}

static PCoreVec3 pos(PCoreWorld *w, int id)
{
    PCoreVec3 p = {0, 0, 0};
    PCoreQuat q;
    pcore_sdk_get_transform(w, id, &p, &q);
    return p;
}

/* 无阻力自由落体：闭式解应该精确给出 y = y0 + v0 t - ½ g t² */
static void test_free_fall_exact(void)
{
    const double g = 9.8, dt = 1.0 / 120.0;
    const int steps = 600;
    const double y0 = 100.0, v0 = -3.0;

    PCoreWorld *w = mk(g, 0.0);
    int b = pcore_sdk_add_sphere(w, (PCoreVec3){0, y0, 0}, 0.2, 2.0, 0);
    pcore_sdk_set_momentum(w, b, (PCoreVec3){0, v0 * 2.0, 0});
    for (int i = 0; i < steps; ++i)
        pcore_sdk_step(w, dt, 1, 1);

    double t = steps * dt;
    double expect = y0 + v0 * t - 0.5 * g * t * t;
    double got = pos(w, b).y;
    char buf[192];
    snprintf(buf, sizeof(buf), "实测 %.9f 解析 %.9f 误差 %.2e (相对 %.2e)", got, expect, fabs(got - expect),
             fabs(got - expect) / fabs(expect));
    check("自由落体与解析抛物线一致（<1e-9）", fabs(got - expect) < 1e-9, buf);
    pcore_sdk_destroy_world(w);
}

/* 恒外力 + 无阻力：x(t) = ½ (F/m) t² */
static void test_constant_force_exact(void)
{
    const double dt = 1.0 / 240.0;
    const int steps = 480;
    const double mass = 3.0, fx = 12.0;

    PCoreWorld *w = mk(0.0, 0.0);
    int b = pcore_sdk_add_sphere(w, (PCoreVec3){0, 0, 0}, 0.2, mass, 0);
    for (int i = 0; i < steps; ++i)
    {
        pcore_sdk_apply_force(w, b, (PCoreVec3){fx, 0, 0}, (PCoreVec3){0, 0, 0});
        pcore_sdk_step(w, dt, 1, 1);
    }
    double t = steps * dt;
    double expect = 0.5 * (fx / mass) * t * t;
    double got = pos(w, b).x;
    char buf[192];
    snprintf(buf, sizeof(buf), "实测 %.9f 解析 %.9f 误差 %.2e", got, expect, fabs(got - expect));
    check("恒外力下 x=½at²（<1e-6）", fabs(got - expect) < 1e-6, buf);
    pcore_sdk_destroy_world(w);
}

/* 有阻力时的终端速度应趋于 F/k_eff */
static void test_terminal_velocity(void)
{
    const double mass = 2.0, fx = 40.0, density = 1.0;
    PCoreWorld *w = mk(0.0, density);
    /* cd1 = 0.5，迎风面积由球体半径决定；这里直接标定 k = density * area * cd1 */
    pcore_sdk_register_material(w, 1, 0.0, 0.0, 0.5, 0.0, 0.0);
    int b = pcore_sdk_add_sphere(w, (PCoreVec3){0, 0, 0}, 0.5, mass, 1);
    for (int i = 0; i < 20000; ++i)
    {
        pcore_sdk_apply_force(w, b, (PCoreVec3){fx, 0, 0}, (PCoreVec3){0, 0, 0});
        pcore_sdk_step(w, 1.0 / 120.0, 1, 1);
    }
    /* 位置差分求末速度 */
    PCoreVec3 p0 = pos(w, b);
    pcore_sdk_apply_force(w, b, (PCoreVec3){fx, 0, 0}, (PCoreVec3){0, 0, 0});
    pcore_sdk_step(w, 1.0 / 120.0, 1, 1);
    PCoreVec3 p1 = pos(w, b);
    double v = (p1.x - p0.x) / (1.0 / 120.0);
    /* 球体投影面积 = πr²（各向同性），k = density * πr² * cd1 */
    double area = 3.14159265358979323846 * 0.5 * 0.5;
    double k = density * area * 0.5;
    double expect = fx / k;
    char buf[192];
    snprintf(buf, sizeof(buf), "末速度 %.4f，理论 F/k = %.4f", v, expect);
    check("阻力下稳到终端速度 F/k_eff", fabs(v - expect) / expect < 0.02, buf);
    pcore_sdk_destroy_world(w);
}

/* 斜向恒力：速度方向应沿力方向（HUD 里"侧风"就是这个） */
static void test_diagonal_force_direction(void)
{
    PCoreWorld *w = mk(0.0, 0.0);
    int b = pcore_sdk_add_sphere(w, (PCoreVec3){0, 0, 0}, 0.2, 1.0, 0);
    for (int i = 0; i < 240; ++i)
    {
        pcore_sdk_apply_force(w, b, (PCoreVec3){1.0, 2.0, -3.0}, (PCoreVec3){0, 0, 0});
        pcore_sdk_step(w, 1.0 / 120.0, 1, 1);
    }
    PCoreVec3 p = pos(w, b);
    char buf[192];
    snprintf(buf, sizeof(buf), "位移比 x:y:z = %.4f : %.4f : %.4f", p.x, p.y, p.z);
    /* 力比例 1:2:-3，位移应该同比例 */
    check("三轴位移比等于力比", fabs(p.y / p.x - 2.0) < 1e-9 && fabs(p.z / p.x + 3.0) < 1e-9, buf);
    pcore_sdk_destroy_world(w);
}

/* 有引力源时一致性：μ→0 的源不应改变自由落体（只多了分裂误差） */
static void test_source_path_consistency(void)
{
    const double g = 9.8, dt = 1.0 / 240.0;
    const int steps = 240;
    PCoreWorld *w = mk(g, 0.0);
    int b = pcore_sdk_add_sphere(w, (PCoreVec3){0, 50, 0}, 0.2, 1.0, 0);
    pcore_sdk_add_gravity_source(w, (PCoreVec3){1000, 0, 0}, 0.0); /* 零引力，只让分裂路径生效 */
    for (int i = 0; i < steps; ++i)
        pcore_sdk_step(w, dt, 1, 1);
    double t = steps * dt;
    double expect = 50.0 - 0.5 * g * t * t;
    double got = pos(w, b).y;
    /* 算子分裂下匀强重力只作为阶段 B 的冲量踢动，位置少了每步 ½gΔt² 的项，
       偏差应该正好等于 N·½gΔt²。这里断言它是这个可预测值，而不是随便一个数。 */
    double predicted = 0.5 * g * dt * dt * (double)steps;
    char buf[192];
    snprintf(buf, sizeof(buf), "偏差 %.6f，解析预测 N·½gΔt² = %.6f", got - expect, predicted);
    check("分裂路径的偏差等于解析预测的一阶项", fabs((got - expect) - predicted) < 0.05 * predicted, buf);
    pcore_sdk_destroy_world(w);
}

int main(void)
{
    printf("== 积分器验证 ==\n");
    test_free_fall_exact();
    test_constant_force_exact();
    test_terminal_velocity();
    test_diagonal_force_direction();
    test_source_path_consistency();
    printf("\n失败项: %d\n", g_fail);
    return g_fail == 0 ? 0 : 1;
}
