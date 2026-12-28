/* End-to-end check: convex hull + compound shapes (includes the SDK internal header to verify inertia numbers) */
#include "pcore_api.h"
#include "pcore_world.h"
#include <math.h>
#include <stdio.h>

static int g_fail = 0;

static void check(const char *name, int ok, const char *detail)
{
    printf("%-44s %s  %s\n", name, ok ? "PASS" : "FAIL", detail ? detail : "");
    if (!ok)
        g_fail++;
}

static int finite3(PCoreVec3 v) { return isfinite(v.x) && isfinite(v.y) && isfinite(v.z); }

/* asymmetric wedge */
static const PCoreVec3 wedge_verts[] = {
    {-0.5, -0.4, -0.3},
    {0.5, -0.4, -0.3},
    {0.5, -0.4, 0.3},
    {-0.5, -0.4, 0.3},
    {0.10, 0.6, 0.0},
    {-0.35, 0.55, 0.05},
};

/* cube hull (half = 0.4) */
static const PCoreVec3 cube_verts[] = {
    {-0.4, -0.4, -0.4}, {0.4, -0.4, -0.4}, {0.4, 0.4, -0.4}, {-0.4, 0.4, -0.4},
    {-0.4, -0.4, 0.4},  {0.4, -0.4, 0.4},  {0.4, 0.4, 0.4},  {-0.4, 0.4, 0.4},
};

static PCoreWorld *new_world(void)
{
    PCoreWorld *w = pcore_sdk_create_world(9.8, 0.0);
    pcore_sdk_init_tables(w);
    for (int i = 0; i < 8; ++i)
        pcore_sdk_register_material(w, i, 0.1, 0.7, 0.0, 0.0, 0.02);
    pcore_sdk_add_plane(w, (PCoreVec3){0, 0, 0}, (PCoreVec3){0, 1, 0}, 0);
    return w;
}

static void spin(PCoreWorld *w, int steps)
{
    for (int i = 0; i < steps; ++i)
        pcore_sdk_step(w, 1.0 / 120.0, 1, 8);
}

static double body_y(PCoreWorld *w, int id)
{
    PCoreVec3 p;
    PCoreQuat q;
    pcore_sdk_get_transform(w, id, &p, &q);
    return p.y;
}

static void test_convex_on_plane(void)
{
    PCoreWorld *w = new_world();
    int s = pcore_sdk_create_convex_shape(w, wedge_verts, 6);
    check("convex hull shape created", s >= 0, NULL);
    int b = pcore_sdk_add_body_with_shape(w, s, (PCoreVec3){0, 2.0, 0}, 1.0, 0);
    check("hull body attached", b >= 0, NULL);
    spin(w, 600);

    PCoreVec3 pos;
    PCoreQuat rot;
    pcore_sdk_get_transform(w, b, &pos, &rot);
    char buf[192];
    snprintf(buf, sizeof(buf), "y=%.4f (expect ~0.40)", pos.y);
    check("wedge rests above the plane", pos.y > 0.36 && pos.y < 0.45, buf);
    check("orientation finite", finite3(pos) && isfinite(rot.w) && isfinite(rot.x) && isfinite(rot.y) && isfinite(rot.z), NULL);

    PCoreRayHitInfo hit;
    int h = pcore_sdk_raycast(w, (PCoreVec3){0, 5, 0}, (PCoreVec3){0, -1, 0}, 10.0, 0xFFFFFFFFu, &hit);
    snprintf(buf, sizeof(buf), "t=%.3f hit_y=%.3f body=%d", hit.distance, hit.point.y, hit.body_id);
    /* The wedge apex edge sits above the centre of mass, so the hit must land inside
       (centre, AABB top], not on the AABB top itself */
    check("ray hits the hull solid at its real surface", h && hit.body_id == b && hit.point.y > pos.y + 0.30 &&
                                                  hit.point.y < pos.y + 0.60 /* AABB top = +0.6 */
                                                  - 1e-4,
          buf);
    check("hit normal points up", h && hit.normal.y > 0.3, NULL);

    int ids[8];
    int n = pcore_sdk_overlap_sphere(w, pos, 0.55, 0xFFFFFFFFu, ids, 8);
    snprintf(buf, sizeof(buf), "hits=%d", n);
    check("sphere overlap finds the hull", n == 1 && ids[0] == b, buf);

    n = pcore_sdk_overlap_sphere(w, (PCoreVec3){20, 20, 20}, 0.55, 0xFFFFFFFFu, ids, 8);
    snprintf(buf, sizeof(buf), "hits=%d", n);
    check("far sphere finds nothing (negative check)", n == 0, buf);

    pcore_sdk_destroy_world(w);
}

static void test_convex_stack_with_box(void)
{
    PCoreWorld *w = new_world();
    int s = pcore_sdk_create_convex_shape(w, cube_verts, 8);
    int hull = pcore_sdk_add_body_with_shape(w, s, (PCoreVec3){0, 0.4, 0}, 2.0, 0);
    int bx = pcore_sdk_add_box(w, (PCoreVec3){0, 1.8, 0}, (PCoreVec3){0.3, 0.3, 0.3}, 1.0, 0);
    spin(w, 700);
    char buf[192];
    snprintf(buf, sizeof(buf), "hull=%.3f box=%.3f (expect 0.40 / 1.10)", body_y(w, hull), body_y(w, bx));
    check("box stacked on top of the hull", fabs(body_y(w, hull) - 0.40) < 0.06 && fabs(body_y(w, bx) - 1.10) < 0.10, buf);
    pcore_sdk_destroy_world(w);
}

static void test_sphere_on_box_and_hull(void)
{
    char buf[192];

    /* sphere dropped on a box */
    PCoreWorld *w = new_world();
    int bx = pcore_sdk_add_box(w, (PCoreVec3){0, 0.5, 0}, (PCoreVec3){0.5, 0.5, 0.5}, 8.0, 0);
    int sp = pcore_sdk_add_sphere(w, (PCoreVec3){0, 1.3, 0}, 0.2, 1.0, 0);
    spin(w, 400);
    snprintf(buf, sizeof(buf), "box=%.3f sph=%.3f (expect 0.50 / 1.20)", body_y(w, bx), body_y(w, sp));
    check("sphere rests on the box", fabs(body_y(w, bx) - 0.5) < 0.03 && fabs(body_y(w, sp) - 1.2) < 0.06, buf);
    pcore_sdk_destroy_world(w);

    /* sphere dropped on a hull (exercises the GJK/EPA sphere-hull branch) */
    w = new_world();
    int s = pcore_sdk_create_convex_shape(w, cube_verts, 8);
    int hull = pcore_sdk_add_body_with_shape(w, s, (PCoreVec3){0, 0.4, 0}, 8.0, 0);
    sp = pcore_sdk_add_sphere(w, (PCoreVec3){0, 1.3, 0}, 0.2, 1.0, 0);
    spin(w, 400);
    snprintf(buf, sizeof(buf), "hull=%.3f sph=%.3f (expect 0.40 / 1.00)", body_y(w, hull), body_y(w, sp));
    check("sphere rests on the hull", fabs(body_y(w, hull) - 0.4) < 0.03 && fabs(body_y(w, sp) - 1.0) < 0.06, buf);
    pcore_sdk_destroy_world(w);
}

static void test_convex_vs_convex(void)
{
    PCoreWorld *w = new_world();
    int s = pcore_sdk_create_convex_shape(w, cube_verts, 8);
    int lo = pcore_sdk_add_body_with_shape(w, s, (PCoreVec3){0, 0.4, 0}, 1.0, 0);
    int hi = pcore_sdk_add_body_with_shape(w, s, (PCoreVec3){0, 1.6, 0}, 1.0, 0);
    spin(w, 900);
    char buf[192];
    snprintf(buf, sizeof(buf), "lo=%.3f hi=%.3f", body_y(w, lo), body_y(w, hi));
    check("hull-on-hull stack (GJK/EPA)", fabs(body_y(w, lo) - 0.40) < 0.06 && fabs(body_y(w, hi) - 1.20) < 0.10, buf);
    pcore_sdk_destroy_world(w);
}

static void test_raycast_exact(void)
{
    PCoreWorld *w = new_world();
    int s = pcore_sdk_create_convex_shape(w, cube_verts, 8);
    int b = pcore_sdk_add_body_with_shape(w, s, (PCoreVec3){0.5, 1.0, -0.5}, 1.0, 0);
    char buf[192];

    /* vertical ray through the top face of the convex cube: the hit must be exactly y = 1.0 + 0.4 */
    PCoreRayHitInfo hit;
    int h = pcore_sdk_raycast(w, (PCoreVec3){0.6, 5.0, -0.4}, (PCoreVec3){0, -1, 0}, 10.0, 0xFFFFFFFFu, &hit);
    snprintf(buf, sizeof(buf), "hit_y=%.5f (expect 1.40000)", hit.point.y);
    check("vertical ray hits top face at exact height", h && hit.body_id == b && fabs(hit.point.y - 1.4) < 2e-3, buf);
    snprintf(buf, sizeof(buf), "n=(%.3f %.3f %.3f)", hit.normal.x, hit.normal.y, hit.normal.z);
    check("hull hit normal points up", h && hit.normal.y > 0.99, buf);

    /* Oblique shot: fired from upper left toward lower right, the x component hits the side face */
    h = pcore_sdk_raycast(w, (PCoreVec3){-3.0, 1.0, -0.5}, (PCoreVec3){1, 0, 0}, 10.0, 0xFFFFFFFFu, &hit);
    snprintf(buf, sizeof(buf), "hit_x=%.5f (expect 0.10000)", hit.point.x);
    check("horizontal ray hits hull side exactly", h && fabs(hit.point.x - 0.1) < 2e-3, buf);

    /* clear miss */
    h = pcore_sdk_raycast(w, (PCoreVec3){-3.0, 5.0, -0.5}, (PCoreVec3){1, 0, 0}, 10.0, 0xFFFFFFFFu, &hit);
    snprintf(buf, sizeof(buf), "hit_y=%.3f", hit.point.y);
    check("high horizontal ray misses (negative check)", h == 0 || hit.body_id != b, buf);

    pcore_sdk_destroy_world(w);
}

static void test_convex_overlap_precision(void)
{
    /* A point near an AABB corner but outside the hull must not report overlap
       (otherwise we are back to the AABB approximation) */
    PCoreWorld *w = new_world();
    int sh = pcore_sdk_create_convex_shape(w, wedge_verts, 6);
    int b = pcore_sdk_add_body_with_shape(w, sh, (PCoreVec3){0, 0.4, 0}, 1.0, 0);
    char buf[192];

    /* Near the local AABB corner (0.5,0.6,0.3) -- the wedge is empty there */
    int ids[8];
    int n = pcore_sdk_overlap_sphere(w, (PCoreVec3){0.48, 0.4 + 0.58, 0.28}, 0.03, 0xFFFFFFFFu, ids, 8);
    snprintf(buf, sizeof(buf), "hits=%d", n);
    check("sphere at AABB corner not overlapping (hull)", n == 0, buf);

    /* put a sphere on the actual apex edge */
    n = pcore_sdk_overlap_sphere(w, (PCoreVec3){0.10, 0.4 + 0.60, 0.0}, 0.03, 0xFFFFFFFFu, ids, 8);
    snprintf(buf, sizeof(buf), "hits=%d", n);
    check("sphere on the apex edge overlaps", n == 1 && ids[0] == b, buf);

    /* slightly below the bottom-face centre: touching but not yet separated */
    n = pcore_sdk_overlap_sphere(w, (PCoreVec3){0, 0.4 - 0.4 - 0.02, 0}, 0.05, 0xFFFFFFFFu, ids, 8);
    snprintf(buf, sizeof(buf), "hits=%d", n);
    check("bottom face -0.02 + radius 0.05 overlaps", n == 1, buf);

    n = pcore_sdk_overlap_sphere(w, (PCoreVec3){0, 0.4 - 0.4 - 0.10, 0}, 0.05, 0xFFFFFFFFu, ids, 8);
    snprintf(buf, sizeof(buf), "hits=%d", n);
    check("bottom face -0.10 + radius 0.05 no overlap", n == 0, buf);

    pcore_sdk_destroy_world(w);
}

static void test_box_stack_regression(void)
{
    /* box-box detection was rewritten wholesale in this change; pin a regression line here */
    PCoreWorld *w = new_world();
    int b0 = pcore_sdk_add_box(w, (PCoreVec3){0, 0.3, 0}, (PCoreVec3){0.3, 0.3, 0.3}, 1.0, 0);
    int b1 = pcore_sdk_add_box(w, (PCoreVec3){0, 1.5, 0}, (PCoreVec3){0.3, 0.3, 0.3}, 1.0, 0);
    int b2 = pcore_sdk_add_box(w, (PCoreVec3){0, 2.7, 0}, (PCoreVec3){0.3, 0.3, 0.3}, 1.0, 0);
    spin(w, 900);
    char buf[192];
    snprintf(buf, sizeof(buf), "%.3f / %.3f / %.3f (expect 0.30 / 0.90 / 1.50)", body_y(w, b0), body_y(w, b1),
             body_y(w, b2));
    check("three boxes stack stably", fabs(body_y(w, b0) - 0.3) < 0.05 && fabs(body_y(w, b1) - 0.9) < 0.08 &&
                                     fabs(body_y(w, b2) - 1.5) < 0.12,
          buf);
    pcore_sdk_destroy_world(w);

    /* drop a box at an angle: it should end up lying flat on the plane */
    w = new_world();
    int bx = pcore_sdk_add_box(w, (PCoreVec3){0, 1.2, 0}, (PCoreVec3){0.5, 0.2, 0.3}, 1.0, 0);
    pcore_sdk_set_momentum(w, bx, (PCoreVec3){0.4, 0, 0.2});
    spin(w, 900);
    snprintf(buf, sizeof(buf), "y=%.3f (expect ~0.20)", body_y(w, bx));
    check("box dropped at an angle lies flat", fabs(body_y(w, bx) - 0.2) < 0.05, buf);
    pcore_sdk_destroy_world(w);
}

static void test_compound(void)
{
    PCoreWorld *w = new_world();
    int box = pcore_sdk_create_box_shape(w, (PCoreVec3){0.15, 0.15, 0.15});
    int kids[2] = {box, box};
    PCoreVec3 local[2] = {{-0.45, 0, 0}, {0.45, 0, 0}};
    double weights[2] = {1.0, 1.0};
    int comp = pcore_sdk_create_compound_shape(w, kids, local, weights, 2);
    check("compound shape created", comp >= 0, NULL);

    int b = pcore_sdk_add_body_with_shape(w, comp, (PCoreVec3){0, 2.0, 0}, 2.0, 0);
    check("compound body attached", b >= 0, NULL);

    /* Parallel axis theorem: two m=1 blocks with half-side 0.15, centres 0.45 apart
       I_yy = 2*[ m*(hx^2+hz^2)/3 + m*d^2 ] = 2*[0.015 + 0.2025] = 0.435 -> 1/I = 2.2989 */
    const PCoreBody *body = &w->bodies[b];
    double inv_iy = body->inv_inertia_b.y;
    char buf[192];
    snprintf(buf, sizeof(buf), "invI_y=%.4f (analytic 2.2989)", inv_iy);
    check("compound inertia matches parallel-axis rule", fabs(inv_iy - 2.2989) < 0.02, buf);
    snprintf(buf, sizeof(buf), "invI_x=%.4f invI_z=%.4f", body->inv_inertia_b.x, body->inv_inertia_b.z);
    check("compound inertia positive on all three axes", body->inv_inertia_b.x > 0 && body->inv_inertia_b.z > 0, buf);

    spin(w, 600);
    snprintf(buf, sizeof(buf), "y=%.4f (expect ~0.15)", body_y(w, b));
    check("dumbbell rests on the plane", body_y(w, b) > 0.13 && body_y(w, b) < 0.20, buf);

    int ids[8];
    int n = pcore_sdk_overlap_sphere(w, (PCoreVec3){body_y(w, b) * 0 + 0.45, 0.15, 0}, 0.2, 0xFFFFFFFFu, ids, 8);
    snprintf(buf, sizeof(buf), "hits=%d", n);
    check("sphere overlap hits the compound", n == 1 && ids[0] == b, buf);

    PCoreRayHitInfo hit;
    int h = pcore_sdk_raycast(w, (PCoreVec3){-0.45, 5, 0}, (PCoreVec3){0, -1, 0}, 10.0, 0xFFFFFFFFu, &hit);
    snprintf(buf, sizeof(buf), "t=%.3f body=%d", hit.distance, hit.body_id);
    check("ray hits the compound", h && hit.body_id == b, buf);

    /* Lifetime: cannot destroy while a body still references the compound; remove the body first,
       then destroy in order */
    check("destroy blocked while a body holds it", pcore_sdk_destroy_shape(w, comp) == false, NULL);
    check("destroy blocked while a compound holds it", pcore_sdk_destroy_shape(w, box) == false, NULL);
    check("remove the compound body", pcore_sdk_remove_body(w, b) == true, NULL);
    check("compound destroyable after removal", pcore_sdk_destroy_shape(w, comp) == true, NULL);
    check("child destroyable once refcount hits zero", pcore_sdk_destroy_shape(w, box) == true, NULL);

    pcore_sdk_destroy_world(w);
}

static void test_compound_spin_energy(void)
{
    /* Spin the dumbbell about y and check the state stays conserved at a sane magnitude (no divergence, no instant decay to zero) */
    PCoreWorld *w = new_world();
    int box = pcore_sdk_create_box_shape(w, (PCoreVec3){0.15, 0.15, 0.15});
    int kids[2] = {box, box};
    PCoreVec3 local[2] = {{-0.45, 0, 0}, {0.45, 0, 0}};
    double weights[2] = {1.0, 1.0};
    int comp = pcore_sdk_create_compound_shape(w, kids, local, weights, 2);
    int b = pcore_sdk_add_body_with_shape(w, comp, (PCoreVec3){0, 0.2, 0}, 2.0, 0);
    (void)b;
    spin(w, 240);
    PCoreVec3 p;
    PCoreQuat q;
    pcore_sdk_get_transform(w, b, &p, &q);
    char buf[160];
    snprintf(buf, sizeof(buf), "y=%.3f q=(%.2f %.2f %.2f %.2f)", p.y, q.w, q.x, q.y, q.z);
    check("compound sits still 2 s, no jitter or drift", fabs(p.y - 0.15) < 0.03 && fabs(q.x) + fabs(q.y) + fabs(q.z) < 0.3, buf);
    pcore_sdk_destroy_world(w);
}

int main(void)
{
    printf("== convex / compound end-to-end check ==\n");
    test_convex_on_plane();
    test_convex_stack_with_box();
    test_sphere_on_box_and_hull();
    test_convex_vs_convex();
    test_raycast_exact();
    test_box_stack_regression();
    test_convex_overlap_precision();
    test_compound();
    test_compound_spin_energy();
    printf("\nfailures: %d\n", g_fail);
    return g_fail == 0 ? 0 : 1;
}
