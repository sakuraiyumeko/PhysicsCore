/* Inverse-square gravity: circular orbit, Kepler's third law, ellipse, figure-eight 3-body */
#include "pcore_api.h"
#include "pcore_gravity_api.h" /* gravity wing: the seven source entry points moved out of the microkernel */
#include <math.h>
#include <stdio.h>

static int g_fail = 0;
static void check(const char *name, int ok, const char *detail)
{
    printf("%-44s %s  %s\n", name, ok ? "PASS" : "FAIL", detail ? detail : "");
    if (!ok)
        g_fail++;
}

static PCoreWorld *fresh_world(void)
{
    PCoreWorld *w = pcore_sdk_create_world(0.0, 0.0); /* uniform gravity off, keep inverse-square only */
    pcore_sdk_init_tables(w);
    for (int i = 0; i < 8; ++i)
        pcore_sdk_register_material(w, i, 0.2, 0.7, 0.0, 0.0, 0.0);
    return w;
}

static PCoreVec3 pos_of(PCoreWorld *w, int id)
{
    PCoreVec3 p = {0, 0, 0};
    PCoreQuat q;
    pcore_sdk_get_transform(w, id, &p, &q);
    return p;
}

static double dist_to(PCoreVec3 p, PCoreVec3 c)
{
    double dx = p.x - c.x, dy = p.y - c.y, dz = p.z - c.z;
    return sqrt(dx * dx + dy * dy + dz * dz);
}

/* Circular orbit: radius must barely drift and the period must match T = 2*pi*sqrt(r^3/mu) */
static void test_circular_orbit(void)
{
    const double mu = 40.0;
    const double r0 = 2.0;
    PCoreWorld *w = fresh_world();
    int src = pcore_sdk_add_gravity_source(w, (PCoreVec3){0, 0, 0}, mu);
    int body = pcore_sdk_add_sphere(w, (PCoreVec3){r0, 0, 0}, 0.12, 1.0, 0);
    pcore_sdk_set_collision_filter(w, body, 1u, 1u);
    pcore_sdk_set_circular_orbit(w, body, src);

    const double period = 2.0 * 3.14159265358979323846 * sqrt(r0 * r0 * r0 / mu);
    double rmin = 1e9, rmax = -1e9;
    int steps = (int)(10.0 * period * 120.0);
    for (int i = 0; i < steps; ++i)
    {
        pcore_sdk_step(w, 1.0 / 120.0, 4, 8);
        PCoreVec3 p = pos_of(w, body);
        double d = dist_to(p, (PCoreVec3){0, 0, 0});
        if (d < rmin)
            rmin = d;
        if (d > rmax)
            rmax = d;
    }
    char buf[192];
    snprintf(buf, sizeof(buf), "r in [%.4f, %.4f] start %.2f, 10 periods", rmin, rmax, r0);
    check("circular orbit radius drift < 3%", (rmax - rmin) / r0 < 0.03 && rmin > r0 * 0.97, buf);

    /* Period: the time to come back near the start must match the analytic value */
    double t = 0.0;
    int crossings = 0;
    PCoreVec3 prev = pos_of(w, body);
    double prev_x = prev.x;
    for (int i = 0; i < (int)(3.0 * period * 120.0); ++i)
    {
        pcore_sdk_step(w, 1.0 / 120.0, 4, 8);
        t += 1.0 / 120.0;
        PCoreVec3 p = pos_of(w, body);
        if (prev_x > r0 * 0.999 && p.x <= r0 * 0.999)
            crossings++;
        prev_x = p.x;
    }
    double t_measured = t / (double)(crossings ? crossings : 1);
    snprintf(buf, sizeof(buf), "measured %.3f s, analytic %.3f s", t_measured, period);
    check("orbit period matches analytic (<1%)", crossings >= 2 && fabs(t_measured - period) / period < 0.01, buf);
    pcore_sdk_destroy_world(w);
}

static void test_kepler_third_law(void)
{
    const double mu = 100.0;
    double radii[2] = {1.5, 4.0};
    double periods[2] = {0, 0};
    for (int k = 0; k < 2; ++k)
    {
        PCoreWorld *w = fresh_world();
        int src = pcore_sdk_add_gravity_source(w, (PCoreVec3){0, 0, 0}, mu);
        int body = pcore_sdk_add_sphere(w, (PCoreVec3){radii[k], 0, 0}, 0.1, 1.0, 0);
        pcore_sdk_set_collision_filter(w, body, 1u, 1u);
        pcore_sdk_set_circular_orbit(w, body, src);
        double prev_x = pos_of(w, body).x;
        double t = 0.0, last_cross = 0.0;
        int crossings = 0;
        int guard = 0;
        while (crossings < 3 && guard < 200000)
        {
            pcore_sdk_step(w, 1.0 / 120.0, 4, 8);
            t += 1.0 / 120.0;
            guard++;
            double x = pos_of(w, body).x;
            if (prev_x > radii[k] * 0.999 && x <= radii[k] * 0.999)
            {
                if (crossings > 0)
                    periods[k] = t - last_cross;
                last_cross = t;
                crossings++;
            }
            prev_x = x;
        }
        pcore_sdk_destroy_world(w);
    }
    char buf[192];
    double measured = (periods[1] > 0.0) ? (periods[1] / periods[0]) : 0.0;
    double analytic = pow(radii[1] / radii[0], 1.5);
    snprintf(buf, sizeof(buf), "T2/T1 measured %.4f, analytic (r2/r1)^1.5 = %.4f", measured, analytic);
    check("Kepler third law T ~ r^1.5", measured > 0.0 && fabs(measured - analytic) / analytic < 0.02, buf);
}

/* Ellipse: launch tangentially from r=4 at 0.62x circular speed; orbit must stay within a(1-e)..a(1+e) */
static void test_elliptic_orbit(void)
{
    const double mu = 40.0, r0 = 4.0;
    PCoreWorld *w = fresh_world();
    int src = pcore_sdk_add_gravity_source(w, (PCoreVec3){0, 0, 0}, mu);
    int body = pcore_sdk_add_sphere(w, (PCoreVec3){r0, 0, 0}, 0.1, 1.0, 0);
    pcore_sdk_set_collision_filter(w, body, 1u, 1u);
    pcore_sdk_set_circular_orbit(w, body, src);
    /* 0.62x circular speed: start point r0 becomes apoapsis (v < vc),
       semimajor a = 1/(2/r0 - v^2/mu), e = r0/a - 1 */
    pcore_sdk_set_momentum(w, body, (PCoreVec3){0.0, 0.0, -0.62 * sqrt(mu / r0) * 1.0});

    double v = 0.62 * sqrt(mu / r0);
    double a = 1.0 / (2.0 / r0 - v * v / mu);
    double ecc = fabs(r0 / a - 1.0);   /* start point is apoapsis, hence r0/a - 1 */
    double peri = a * (1.0 - ecc), aph = a * (1.0 + ecc);

    double rmin = 1e9, rmax = -1e9;
    for (int i = 0; i < 40000; ++i)
    {
        pcore_sdk_step(w, 1.0 / 120.0, 4, 8);
        double d = dist_to(pos_of(w, body), (PCoreVec3){0, 0, 0});
        if (d < rmin)
            rmin = d;
        if (d > rmax)
            rmax = d;
    }
    char buf[192];
    snprintf(buf, sizeof(buf), "r in [%.3f, %.3f] analytic [%.3f, %.3f]", rmin, rmax, peri, aph);
    check("elliptic apoapsis/periapsis match Kepler", fabs(rmin - peri) / peri < 0.05 && fabs(rmax - aph) / aph < 0.05, buf);
    pcore_sdk_destroy_world(w);
}

/* Figure-eight 3-body solution (Chenciner-Montgomery): three equal masses attracting each other */
static void test_figure_eight(void)
{
    const double s = 4.0;          /* scale the stick by 4x */
    const double mu = s * s * s;   /* keep the period: mu = s^3 (G=m=1) */
    PCoreWorld *w = fresh_world();
    double base_p[3][2] = {{-0.97000436, 0.24308753}, {0.0, 0.0}, {0.97000436, -0.24308753}};
    double base_v[3][2] = {{0.4662036850, 0.4323657300}, {-0.93240737, -0.86473146}, {0.4662036850, 0.4323657300}};
    int ids[3];
    for (int i = 0; i < 3; ++i)
    {
        ids[i] = pcore_sdk_add_sphere(w, (PCoreVec3){base_p[i][0] * s, base_p[i][1] * s, 0.0}, 0.10, 1.0, 0);
        pcore_sdk_set_collision_filter(w, ids[i], 1u, 1u); /* no body-body collision, gravity only */
        pcore_sdk_set_momentum(w, ids[i],
                               (PCoreVec3){base_v[i][0] * s, base_v[i][1] * s, 0.0});
        pcore_sdk_add_gravity_source_for_body(w, ids[i], mu);
    }

    const double period = 6.3259;
    double rmax = 0.0;
    double start[3][3];
    for (int i = 0; i < 3; ++i)
    {
        PCoreVec3 p = pos_of(w, ids[i]);
        start[i][0] = p.x;
        start[i][1] = p.y;
        start[i][2] = p.z;
    }

    int steps = (int)(period * 120.0);
    for (int k = 0; k < steps; ++k)
    {
        pcore_sdk_step(w, 1.0 / 120.0, 8, 8);
        for (int i = 0; i < 3; ++i)
        {
            PCoreVec3 p = pos_of(w, ids[i]);
            double r = sqrt(p.x * p.x + p.y * p.y);
            if (r > rmax)
                rmax = r;
        }
    }

    double worst = 0.0;
    char buf[192];
    for (int i = 0; i < 3; ++i)
    {
        PCoreVec3 p = pos_of(w, ids[i]);
        double d = sqrt((p.x - start[i][0]) * (p.x - start[i][0]) + (p.y - start[i][1]) * (p.y - start[i][1]));
        if (d > worst)
            worst = d;
    }
    snprintf(buf, sizeof(buf), "max deviation after one period %.3f (orbit size ~%.1f)", worst, s * 0.97);
    check("figure-eight returns after one period (<15%)", worst < 0.15 * s * 0.97, buf);
    snprintf(buf, sizeof(buf), "rmax=%.2f (expected ~%.2f)", rmax, s * 0.97);
    check("figure-eight stays bounded", rmax < s * 1.3, buf);
    pcore_sdk_destroy_world(w);
}

/* Head-on dive into the source: only softening keeps this NaN-free */
static void test_softening(void)
{
    PCoreWorld *w = fresh_world();
    pcore_sdk_add_gravity_source(w, (PCoreVec3){0, 0, 0}, 200.0);
    pcore_sdk_set_gravity_softening(w, 0.05);
    int body = pcore_sdk_add_sphere(w, (PCoreVec3){3, 0, 0}, 0.1, 1.0, 0);
    pcore_sdk_set_collision_filter(w, body, 1u, 1u);
    int ok = 1;
    for (int i = 0; i < 1200; ++i)
    {
        pcore_sdk_step(w, 1.0 / 120.0, 4, 8);
        PCoreVec3 p = pos_of(w, body);
        if (!isfinite(p.x) || !isfinite(p.y) || !isfinite(p.z))
        {
            ok = 0;
            break;
        }
    }
    char buf[192];
    PCoreVec3 p = pos_of(w, body);
    snprintf(buf, sizeof(buf), "end point (%.3f %.3f %.3f)", p.x, p.y, p.z);
    check("head-on dive stays finite with softening", ok, buf);
    pcore_sdk_destroy_world(w);
}

/* Must not sleep while a gravity source acts (apoapsis speed is tiny) */
static void test_no_sleep(void)
{
    const double mu = 40.0, r0 = 6.0;
    PCoreWorld *w = fresh_world();
    int src = pcore_sdk_add_gravity_source(w, (PCoreVec3){0, 0, 0}, mu);
    int body = pcore_sdk_add_sphere(w, (PCoreVec3){r0, 0, 0}, 0.1, 1.0, 0);
    pcore_sdk_set_collision_filter(w, body, 1u, 1u);
    pcore_sdk_set_circular_orbit(w, body, src);
    for (int i = 0; i < 4000; ++i)
        pcore_sdk_step(w, 1.0 / 120.0, 4, 8);
    char buf[192];
    double d = dist_to(pos_of(w, body), (PCoreVec3){0, 0, 0});
    snprintf(buf, sizeof(buf), "r=%.3f (start %.1f), would stall in place if asleep", d, r0);
    check("rigid body in gravity field never sleeps", fabs(d - r0) / r0 < 0.05, buf);
    pcore_sdk_destroy_world(w);
}

int main(void)
{
    printf("== inverse-square gravity check ==\n");
    test_circular_orbit();
    test_kepler_third_law();
    test_elliptic_orbit();
    test_figure_eight();
    test_softening();
    test_no_sleep();
    printf("\nfailures: %d\n", g_fail);
    return g_fail == 0 ? 0 : 1;
}
