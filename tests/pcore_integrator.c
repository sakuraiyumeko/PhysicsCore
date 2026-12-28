/* Integrator spot checks: does the closed-form exponential solution actually solve it? */
#include "pcore_api.h"
#include "pcore_gravity_api.h" /* gravity wing: the seven source entry points moved out of the microkernel */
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

/* Drag-free free fall: the closed form must give y = y0 + v0*t - 0.5*g*t^2 exactly */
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
    snprintf(buf, sizeof(buf), "measured %.9f analytic %.9f error %.2e (relative %.2e)", got, expect, fabs(got - expect),
             fabs(got - expect) / fabs(expect));
    check("free fall matches analytic parabola (<1e-9)", fabs(got - expect) < 1e-9, buf);
    pcore_sdk_destroy_world(w);
}

/* Constant force, no drag: x(t) = 0.5*(F/m)*t^2 */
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
    snprintf(buf, sizeof(buf), "measured %.9f analytic %.9f error %.2e", got, expect, fabs(got - expect));
    check("constant force gives x=0.5*a*t^2 (<1e-6)", fabs(got - expect) < 1e-6, buf);
    pcore_sdk_destroy_world(w);
}

/* With drag the terminal velocity must approach F/k_eff */
static void test_terminal_velocity(void)
{
    const double mass = 2.0, fx = 40.0, density = 1.0;
    PCoreWorld *w = mk(0.0, density);
    /* cd1 = 0.5; frontal area comes from the sphere radius. Calibrate k = density * area * cd1 directly here */
    pcore_sdk_register_material(w, 1, 0.0, 0.0, 0.5, 0.0, 0.0);
    int b = pcore_sdk_add_sphere(w, (PCoreVec3){0, 0, 0}, 0.5, mass, 1);
    for (int i = 0; i < 20000; ++i)
    {
        pcore_sdk_apply_force(w, b, (PCoreVec3){fx, 0, 0}, (PCoreVec3){0, 0, 0});
        pcore_sdk_step(w, 1.0 / 120.0, 1, 1);
    }
    /* finite-difference the final velocity from positions */
    PCoreVec3 p0 = pos(w, b);
    pcore_sdk_apply_force(w, b, (PCoreVec3){fx, 0, 0}, (PCoreVec3){0, 0, 0});
    pcore_sdk_step(w, 1.0 / 120.0, 1, 1);
    PCoreVec3 p1 = pos(w, b);
    double v = (p1.x - p0.x) / (1.0 / 120.0);
    /* sphere projected area = pi*r^2 (isotropic), k = density * pi*r^2 * cd1 */
    double area = 3.14159265358979323846 * 0.5 * 0.5;
    double k = density * area * 0.5;
    double expect = fx / k;
    char buf[192];
    snprintf(buf, sizeof(buf), "terminal velocity %.4f, theoretical F/k = %.4f", v, expect);
    check("with drag settles at terminal velocity F/k_eff", fabs(v - expect) / expect < 0.02, buf);
    pcore_sdk_destroy_world(w);
}

/* Oblique constant force: velocity must follow the force direction (this is the HUD "side wind") */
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
    snprintf(buf, sizeof(buf), "displacement ratio x:y:z = %.4f : %.4f : %.4f", p.x, p.y, p.z);
    /* force ratio 1:2:-3, displacement must share the same ratio */
    check("axis displacement ratios equal force ratios", fabs(p.y / p.x - 2.0) < 1e-9 && fabs(p.z / p.x + 3.0) < 1e-9, buf);
    pcore_sdk_destroy_world(w);
}

/* Consistency with a source present: a mu -> 0 source must not perturb free fall (only splitting error is left) */
static void test_source_path_consistency(void)
{
    const double g = 9.8, dt = 1.0 / 240.0;
    const int steps = 240;
    PCoreWorld *w = mk(g, 0.0);
    int b = pcore_sdk_add_sphere(w, (PCoreVec3){0, 50, 0}, 0.2, 1.0, 0);
    pcore_sdk_add_gravity_source(w, (PCoreVec3){1000, 0, 0}, 0.0); /* zero gravity: only force the split path on */
    for (int i = 0; i < steps; ++i)
        pcore_sdk_step(w, dt, 1, 1);
    double t = steps * dt;
    double expect = 50.0 - 0.5 * g * t * t;
    double got = pos(w, b).y;
    /* Uniform gravity now shares the 4th-order symplectic scheme with inverse-square gravity,
       so free fall in a mixed field must match the analytic parabola: no N*0.5*g*dt^2 truncation term left */
    char buf[192];
    snprintf(buf, sizeof(buf), "measured %.12f analytic %.12f diff %.2e", got, expect, fabs(got - expect));
    check("mixed-field fall matches analytic (<1e-12)", fabs(got - expect) < 1e-12, buf);
    pcore_sdk_destroy_world(w);
}

int main(void)
{
    printf("== integrator check ==\n");
    test_free_fall_exact();
    test_constant_force_exact();
    test_terminal_velocity();
    test_diagonal_force_direction();
    test_source_path_consistency();
    printf("\nfailures: %d\n", g_fail);
    return g_fail == 0 ? 0 : 1;
}
