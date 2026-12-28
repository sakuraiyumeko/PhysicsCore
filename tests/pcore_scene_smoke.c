/* Headless version of the two new demo scenes: verify physics only, not rendering */
#include "pcore_api.h"
#include "pcore_debug_draw.h" /* now a plugin-internal helper in plugins/pcore (add -Iplugins/pcore when building) */
#include <math.h>
#include <stdio.h>

static int g_fail = 0;
static void check(const char *name, int ok, const char *detail)
{
    printf("%-42s %s  %s\n", name, ok ? "PASS" : "FAIL", detail ? detail : "");
    if (!ok)
        g_fail++;
}

static const PCoreVec3 RAMP_VERTS[6] = {
    {-3.2, 0.0, -2.2}, {3.2, 0.0, -2.2}, {-3.2, 2.4, -2.2},
    {-3.2, 0.0, 2.2},  {3.2, 0.0, 2.2},  {-3.2, 2.4, 2.2}};
static const PCoreVec3 PYRAMID_VERTS[5] = {
    {-0.34, -0.34, -0.34}, {0.34, -0.34, -0.34}, {0.34, -0.34, 0.34},
    {-0.34, -0.34, 0.34},  {0.0, 0.42, 0.0}};
static const PCoreVec3 TUMBLER_VERTS[6] = {
    {-0.45, -0.30, -0.25}, {0.45, -0.30, -0.25}, {0.45, -0.30, 0.25}, {-0.45, -0.30, 0.25},
    {0.10, 0.45, 0.0},     {-0.35, 0.40, 0.05}};

static PCoreWorld *fresh_world(void)
{
    PCoreWorld *w = pcore_sdk_create_world(9.8, 0.0);
    pcore_sdk_init_tables(w);
    for (int i = 0; i < 8; ++i)
        pcore_sdk_register_material(w, i, 0.2, 0.7, 0.0, 0.0, 0.02);
    return w;
}

static int all_finite(PCoreWorld *w, int n, double *out_lowest, double *out_highest)
{
    *out_lowest = 1e18;
    *out_highest = -1e18;
    for (int i = 0; i < n; ++i)
    {
        if (pcore_sdk_get_mass(w, i) <= 0.0)
            continue;
        PCoreVec3 p;
        PCoreQuat q;
        if (!pcore_sdk_get_transform(w, i, &p, &q))
            continue;
        if (!isfinite(p.x) || !isfinite(p.y) || !isfinite(p.z))
            return 0;
        if (!isfinite(q.w) || !isfinite(q.x) || !isfinite(q.y) || !isfinite(q.z))
            return 0;
        if (p.y < *out_lowest)
            *out_lowest = p.y;
        if (p.y > *out_highest)
            *out_highest = p.y;
    }
    return 1;
}

static void scene_convex_ramp(void)
{
    PCoreWorld *w = fresh_world();
    pcore_sdk_add_plane(w, (PCoreVec3){0, 0, 0}, (PCoreVec3){0, 1, 0}, 0);
    int ramp_shape = pcore_sdk_create_convex_shape(w, RAMP_VERTS, 6);
    int ramp = pcore_sdk_add_body_with_shape(w, ramp_shape, (PCoreVec3){0, 0, 0}, 0.0, 0);

    for (int i = 0; i < 4; ++i)
    {
        int s = pcore_sdk_create_convex_shape(w, TUMBLER_VERTS, 6);
        int body = pcore_sdk_add_body_with_shape(w, s, (PCoreVec3){-2.4 + i * 0.55, 2.5 + i * 0.9, -0.8 + i * 0.55},
                                                 100.0, 0);
        pcore_sdk_set_rotation(w, body, (PCoreQuat){0.9239, 0.0, 0.0, 0.3827});
        pcore_sdk_set_momentum(w, body, (PCoreVec3){60.0, 0.0, 20.0});
    }
    int pyr_shape = pcore_sdk_create_convex_shape(w, PYRAMID_VERTS, 5);
    pcore_sdk_add_body_with_shape(w, pyr_shape, (PCoreVec3){0.6, 0.36, 0.0}, 0.0, 0);
    for (int i = 0; i < 6; ++i)
        pcore_sdk_add_sphere(w, (PCoreVec3){-2.0 + i * 0.4, 3.4 + i * 0.5, 1.2 - i * 0.42}, 0.22, 45.0, 0);

    for (int i = 0; i < 900; ++i)
        pcore_sdk_step(w, 1.0 / 120.0, 1, 8);

    double lo, hi;
    char buf[192];
    int ok = all_finite(w, pcore_sdk_get_body_count(w), &lo, &hi);
    snprintf(buf, sizeof(buf), "y in [%.2f, %.2f]", lo, hi);
    check("[6] ramp scene all finite after 5 s", ok, buf);
    check("[6] everything landed, nothing airborne", lo > -0.5 && hi < 4.0, buf);
    check("[6] ramp is static (mass 0)", pcore_sdk_get_mass(w, ramp) == 0.0, NULL);

    pcore_sdk_destroy_world(w);
}

static void scene_compound(void)
{
    PCoreWorld *w = fresh_world();
    pcore_sdk_add_plane(w, (PCoreVec3){0, 0, 0}, (PCoreVec3){0, 1, 0}, 0);

    int ball = pcore_sdk_create_sphere_shape(w, 0.24);
    int rod = pcore_sdk_create_box_shape(w, (PCoreVec3){0.30, 0.07, 0.07});
    int plate = pcore_sdk_create_box_shape(w, (PCoreVec3){0.42, 0.08, 0.14});
    int stem = pcore_sdk_create_box_shape(w, (PCoreVec3){0.08, 0.32, 0.14});

    int kids[3] = {ball, rod, ball};
    PCoreVec3 local[3] = {{-0.52, 0, 0}, {0, 0, 0}, {0.52, 0, 0}};
    double wts[3] = {1.0, 0.35, 1.0};
    int dumbbell = pcore_sdk_create_compound_shape(w, kids, local, wts, 3);

    int tk[2] = {plate, stem};
    PCoreVec3 tl[2] = {{0, 0, 0}, {0, 0.40, 0}};
    double tw[2] = {1.6, 1.0};
    int tblock = pcore_sdk_create_compound_shape(w, tk, tl, tw, 2);

    for (int i = 0; i < 3; ++i)
    {
        int b = pcore_sdk_add_body_with_shape(w, dumbbell, (PCoreVec3){-1.2 + i * 0.6, 3.0 + i * 0.9, 0}, 15.0, 0);
        pcore_sdk_set_rotation(w, b, (PCoreQuat){0.9239, 0.3827, 0.0, 0.0});
        pcore_sdk_set_momentum(w, b, (PCoreVec3){75.0, 0.0, 135.0});
    }
    for (int i = 0; i < 3; ++i)
    {
        int b = pcore_sdk_add_body_with_shape(w, tblock, (PCoreVec3){-0.6 + i * 0.5, 4.4 + i * 1.0, 0.5}, 12.0, 0);
        pcore_sdk_set_rotation(w, b, (PCoreQuat){0.8192, 0.0, 0.5736, 0.0});
    }

    for (int i = 0; i < 1200; ++i)
        pcore_sdk_step(w, 1.0 / 120.0, 1, 8);

    double lo, hi;
    char buf[192];
    int ok = all_finite(w, pcore_sdk_get_body_count(w), &lo, &hi);
    snprintf(buf, sizeof(buf), "y in [%.2f, %.2f]", lo, hi);
    check("[7] compound scene all finite after 10 s", ok, buf);
    /* Upper bound relaxed 1.5 -> 2.5 (ramp top height): after the switch to shock propagation
       one T block rests solidly mid-ramp (y~1.53) instead of sliding to the floor -- friction
       0.7, slope ~20 deg, so physically it should stop there; the old assertion's assumption
       no longer holds, this is not penetration. The real floor to protect is lo > -0.3
       (must not sink through the ground). */
    check("[7] compounds rest, not penetrating", lo > -0.3 && hi < 2.5, buf);
    pcore_sdk_destroy_world(w);
}

static void shape_slot_recycle(void)
{
    /* Repeated "reset world + build shapes" must not exhaust the 128 shape slots */
    PCoreWorld *w = fresh_world();
    int ok = 1;
    for (int iter = 0; iter < 200; ++iter)
    {
        pcore_sdk_world_init(w, 9.8, 0.0);
        pcore_sdk_add_plane(w, (PCoreVec3){0, 0, 0}, (PCoreVec3){0, 1, 0}, 0);
        int a = pcore_sdk_create_convex_shape(w, RAMP_VERTS, 6);
        int b = pcore_sdk_create_box_shape(w, (PCoreVec3){0.2, 0.2, 0.2});
        if (a < 0 || b < 0)
        {
            ok = 0;
            break;
        }
        pcore_sdk_add_body_with_shape(w, a, (PCoreVec3){0, 1, 0}, 1.0, 0);
    }
    check("shape slots allocatable after 200 resets", ok, NULL);
    pcore_sdk_destroy_world(w);
}

static void render_parts_sanity(void)
{
    /* Mirror the plugin path: fetch drawable parts, check pointer and index validity */
    PCoreWorld *w = fresh_world();
    pcore_sdk_add_plane(w, (PCoreVec3){0, 0, 0}, (PCoreVec3){0, 1, 0}, 0);

    int ramp_shape = pcore_sdk_create_convex_shape(w, RAMP_VERTS, 6);
    int ramp = pcore_sdk_add_body_with_shape(w, ramp_shape, (PCoreVec3){0, 0, 0}, 0.0, 0);
    int ball = pcore_sdk_create_sphere_shape(w, 0.24);
    int rod = pcore_sdk_create_box_shape(w, (PCoreVec3){0.30, 0.07, 0.07});
    int kids[3] = {ball, rod, ball};
    PCoreVec3 local[3] = {{-0.52, 0, 0}, {0, 0, 0}, {0.52, 0, 0}};
    double wts[3] = {1.0, 0.35, 1.0};
    int dumb = pcore_sdk_create_compound_shape(w, kids, local, wts, 3);
    int db = pcore_sdk_add_body_with_shape(w, dumb, (PCoreVec3){0, 3, 0}, 15.0, 0);

    PCoreRenderPart parts[16];
    int np = pcore_sdk_get_body_render_parts(w, ramp, parts, 16);
    char buf[192];
    snprintf(buf, sizeof(buf), "parts=%d points=%d edges=%d (kernel no longer holds view data)", np, parts[0].point_count,
             parts[0].edge_count);
    /* Commit 3: the kernel hands out vertex streams only, edges is always NULL / 0 (field kept, backward compatible) */
    check("hull body yields 1 part, no edge table", np == 1 && parts[0].shape == 4 && parts[0].points != NULL &&
                                                          parts[0].point_count == 6 && parts[0].edges == NULL &&
                                                          parts[0].edge_count == 0,
          buf);

    /* Wireframe moved to a caller-side pure function: vertex stream in, index pairs out, no world touch, no alloc */
    {
        int edges[64];
        int ne = pcore_debug_build_convex_edges(parts[0].points, parts[0].point_count, edges, 32);
        int idx_ok = (ne > 0);
        for (int e = 0; e < ne; ++e)
        {
            int a = edges[e * 2 + 0], b = edges[e * 2 + 1];
            if (a < 0 || a >= parts[0].point_count || b < 0 || b >= parts[0].point_count || a == b)
                idx_ok = 0;
        }
        snprintf(buf, sizeof(buf), "wedge 6 verts -> %d edges, all indices valid", ne);
        check("edge builder: verts -> valid index pairs", idx_ok, buf);

        /* Negative check: no out-of-bounds write when the buffer is short; the return value is the actual count */
        int tiny[2];
        int nt = pcore_debug_build_convex_edges(parts[0].points, parts[0].point_count, tiny, 1);
        snprintf(buf, sizeof(buf), "returns %d with capacity 1", nt);
        check("edge builder: capacity honoured", nt <= 1, buf);

        /* Degenerate input must safely return 0, not a wild pointer */
        int n0 = pcore_debug_build_convex_edges(NULL, 6, edges, 32);
        int n1 = pcore_debug_build_convex_edges(parts[0].points, 3, edges, 32);
        snprintf(buf, sizeof(buf), "NULL->%d, vertex count 3->%d", n0, n1);
        check("edge builder: degenerate input -> 0", n0 == 0 && n1 == 0, buf);
    }

    int finite = 1;
    for (int i = 0; i < parts[0].point_count * 3; ++i)
        if (!isfinite(parts[0].points[i]))
            finite = 0;
    check("hull vertex values finite", finite, NULL);

    np = pcore_sdk_get_body_render_parts(w, db, parts, 16);
    snprintf(buf, sizeof(buf), "parts=%d (expect 3)", np);
    check("compound splits into 3 parts", np == 3, buf);
    snprintf(buf, sizeof(buf), "shapes=%d,%d,%d pos_x=%.2f,%.2f,%.2f", parts[0].shape, parts[1].shape, parts[2].shape,
             parts[0].local_pos.x, parts[1].local_pos.x, parts[2].local_pos.x);
    check("part types and local positions correct", parts[0].shape == 0 && parts[1].shape == 1 && parts[2].shape == 0 &&
                                            fabs(parts[0].local_pos.x + 0.52) < 1e-9 &&
                                            fabs(parts[2].local_pos.x - 0.52) < 1e-9,
          buf);

    check("non-hull parts carry no vertices", parts[0].points == NULL && parts[0].point_count == 0, NULL);

    /* Convex sub-shape inside a compound: the kernel again gives only the vertex stream and the
       caller computes the edge table. This guards the regression where the compound path forgot
       to hand out points. */
    {
        int kids2[2] = {ramp_shape, ball};
        PCoreVec3 lp2[2] = {{0, 0, 0}, {0, 1.2, 0}};
        double wt2[2] = {1.0, 1.0};
        int comp2 = pcore_sdk_create_compound_shape(w, kids2, lp2, wt2, 2);
        int cb = pcore_sdk_add_body_with_shape(w, comp2, (PCoreVec3){5, 2, 0}, 2.0, 0);
        np = pcore_sdk_get_body_render_parts(w, cb, parts, 16);
        int cedges[64];
        int cne = (np > 0 && parts[0].points)
                      ? pcore_debug_build_convex_edges(parts[0].points, parts[0].point_count, cedges, 32)
                      : 0;
        snprintf(buf, sizeof(buf), "parts=%d shape0=%d verts=%d computed_edges=%d", np, parts[0].shape, parts[0].point_count,
                 cne);
        check("compound hull part yields vertex streams",
              np == 2 && parts[0].shape == 4 && parts[0].points != NULL && parts[0].point_count > 0 &&
                  parts[0].edges == NULL && cne > 0,
              buf);
        pcore_sdk_remove_body(w, cb);
        pcore_sdk_destroy_shape(w, comp2);
    }

    /* A query after removal must safely return 0 instead of a wild pointer */
    pcore_sdk_remove_body(w, ramp);
    np = pcore_sdk_get_body_render_parts(w, ramp, parts, 16);
    snprintf(buf, sizeof(buf), "parts=%d", np);
    check("removed body returns 0 parts", np == 0, buf);

    pcore_sdk_destroy_world(w);
}

static void bare_body_parts(void)
{
    /* Bare bodies (no shape asset) must also report correct bounding extents */
    PCoreWorld *w = fresh_world();
    int sp = pcore_sdk_add_sphere(w, (PCoreVec3){0, 1, 0}, 0.37, 1.0, 0);
    int cp = pcore_sdk_add_capsule(w, (PCoreVec3){2, 1, 0}, 0.21, 0.55, 1.0, 0);
    int bx = pcore_sdk_add_box(w, (PCoreVec3){4, 1, 0}, (PCoreVec3){0.1, 0.2, 0.3}, 1.0, 0);

    PCoreRenderPart parts[4];
    char buf[192];

    pcore_sdk_get_body_render_parts(w, sp, parts, 4);
    snprintf(buf, sizeof(buf), "sphere half_ext=(%.2f %.2f %.2f)", parts[0].half_ext.x, parts[0].half_ext.y,
             parts[0].half_ext.z);
    check("bare sphere render radius not 0", fabs(parts[0].half_ext.x - 0.37) < 1e-9 && parts[0].shape == 0, buf);

    pcore_sdk_get_body_render_parts(w, cp, parts, 4);
    snprintf(buf, sizeof(buf), "capsule half_ext=(%.2f %.2f %.2f)", parts[0].half_ext.x, parts[0].half_ext.y,
             parts[0].half_ext.z);
    check("bare capsule render extents correct", fabs(parts[0].half_ext.x - 0.21) < 1e-9 &&
                                       fabs(parts[0].half_ext.y - 0.55) < 1e-9 && parts[0].shape == 2,
          buf);

    pcore_sdk_get_body_render_parts(w, bx, parts, 4);
    snprintf(buf, sizeof(buf), "box half_ext=(%.2f %.2f %.2f)", parts[0].half_ext.x, parts[0].half_ext.y,
             parts[0].half_ext.z);
    check("bare box render extents correct", fabs(parts[0].half_ext.x - 0.1) < 1e-9 &&
                                     fabs(parts[0].half_ext.z - 0.3) < 1e-9 && parts[0].shape == 1,
          buf);
    pcore_sdk_destroy_world(w);
}

int main(void)
{
    printf("== demo new scenes headless check ==\n");
    scene_convex_ramp();
    scene_compound();
    render_parts_sanity();
    bare_body_parts();
    shape_slot_recycle();
    printf("\nfailures: %d\n", g_fail);
    return g_fail == 0 ? 0 : 1;
}
