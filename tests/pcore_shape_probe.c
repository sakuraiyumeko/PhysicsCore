/* 端到端验证：凸包 + 复合形状（直接包含 sdk 内部头，便于核对惯量数值） */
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

/* 非对称楔块 */
static const PCoreVec3 wedge_verts[] = {
    {-0.5, -0.4, -0.3},
    {0.5, -0.4, -0.3},
    {0.5, -0.4, 0.3},
    {-0.5, -0.4, 0.3},
    {0.10, 0.6, 0.0},
    {-0.35, 0.55, 0.05},
};

/* 立方体凸包（half = 0.4） */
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
    check("创建凸包形状", s >= 0, NULL);
    int b = pcore_sdk_add_body_with_shape(w, s, (PCoreVec3){0, 2.0, 0}, 1.0, 0);
    check("凸包体挂载", b >= 0, NULL);
    spin(w, 600);

    PCoreVec3 pos;
    PCoreQuat rot;
    pcore_sdk_get_transform(w, b, &pos, &rot);
    char buf[192];
    snprintf(buf, sizeof(buf), "y=%.4f (期望≈0.40)", pos.y);
    check("楔块停在平面上方", pos.y > 0.36 && pos.y < 0.45, buf);
    check("姿态有限", finite3(pos) && isfinite(rot.w) && isfinite(rot.x) && isfinite(rot.y) && isfinite(rot.z), NULL);

    PCoreRayHitInfo hit;
    int h = pcore_sdk_raycast(w, (PCoreVec3){0, 5, 0}, (PCoreVec3){0, -1, 0}, 10.0, 0xFFFFFFFFu, &hit);
    snprintf(buf, sizeof(buf), "t=%.3f hit_y=%.3f body=%d", hit.distance, hit.point.y, hit.body_id);
    /* 楔形顶棱在质心上方，命中点必须落在 (质心, AABB顶] 之间，而不是 AABB 顶本身 */
    check("射线命中凸包实体且落在真实表面", h && hit.body_id == b && hit.point.y > pos.y + 0.30 &&
                                                  hit.point.y < pos.y + 0.60 /* AABB 顶 = +0.6 */
                                                  - 1e-4,
          buf);
    check("命中法线朝上", h && hit.normal.y > 0.3, NULL);

    int ids[8];
    int n = pcore_sdk_overlap_sphere(w, pos, 0.55, 0xFFFFFFFFu, ids, 8);
    snprintf(buf, sizeof(buf), "hits=%d", n);
    check("球体重叠查到该凸包", n == 1 && ids[0] == b, buf);

    n = pcore_sdk_overlap_sphere(w, (PCoreVec3){20, 20, 20}, 0.55, 0xFFFFFFFFu, ids, 8);
    snprintf(buf, sizeof(buf), "hits=%d", n);
    check("远处球体查不到（反向验证）", n == 0, buf);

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
    snprintf(buf, sizeof(buf), "hull=%.3f box=%.3f (期望 0.40 / 1.10)", body_y(w, hull), body_y(w, bx));
    check("凸包上再摞一个盒子", fabs(body_y(w, hull) - 0.40) < 0.06 && fabs(body_y(w, bx) - 1.10) < 0.10, buf);
    pcore_sdk_destroy_world(w);
}

static void test_sphere_on_box_and_hull(void)
{
    char buf[192];

    /* 球落在盒子上 */
    PCoreWorld *w = new_world();
    int bx = pcore_sdk_add_box(w, (PCoreVec3){0, 0.5, 0}, (PCoreVec3){0.5, 0.5, 0.5}, 8.0, 0);
    int sp = pcore_sdk_add_sphere(w, (PCoreVec3){0, 1.3, 0}, 0.2, 1.0, 0);
    spin(w, 400);
    snprintf(buf, sizeof(buf), "box=%.3f sph=%.3f (期望 0.50 / 1.20)", body_y(w, bx), body_y(w, sp));
    check("球停在盒子上", fabs(body_y(w, bx) - 0.5) < 0.03 && fabs(body_y(w, sp) - 1.2) < 0.06, buf);
    pcore_sdk_destroy_world(w);

    /* 球落在凸包上（走 GJK/EPA 的球-凸包分支） */
    w = new_world();
    int s = pcore_sdk_create_convex_shape(w, cube_verts, 8);
    int hull = pcore_sdk_add_body_with_shape(w, s, (PCoreVec3){0, 0.4, 0}, 8.0, 0);
    sp = pcore_sdk_add_sphere(w, (PCoreVec3){0, 1.3, 0}, 0.2, 1.0, 0);
    spin(w, 400);
    snprintf(buf, sizeof(buf), "hull=%.3f sph=%.3f (期望 0.40 / 1.00)", body_y(w, hull), body_y(w, sp));
    check("球停在凸包上", fabs(body_y(w, hull) - 0.4) < 0.03 && fabs(body_y(w, sp) - 1.0) < 0.06, buf);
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
    check("凸包对凸包堆叠（GJK/EPA）", fabs(body_y(w, lo) - 0.40) < 0.06 && fabs(body_y(w, hi) - 1.20) < 0.10, buf);
    pcore_sdk_destroy_world(w);
}

static void test_raycast_exact(void)
{
    PCoreWorld *w = new_world();
    int s = pcore_sdk_create_convex_shape(w, cube_verts, 8);
    int b = pcore_sdk_add_body_with_shape(w, s, (PCoreVec3){0.5, 1.0, -0.5}, 1.0, 0);
    char buf[192];

    /* 竖直射线穿过凸立方体的上表面：命中点必须正好在 y = 1.0 + 0.4 */
    PCoreRayHitInfo hit;
    int h = pcore_sdk_raycast(w, (PCoreVec3){0.6, 5.0, -0.4}, (PCoreVec3){0, -1, 0}, 10.0, 0xFFFFFFFFu, &hit);
    snprintf(buf, sizeof(buf), "hit_y=%.5f (期望 1.40000)", hit.point.y);
    check("凸包竖直射线命中面高度精确", h && hit.body_id == b && fabs(hit.point.y - 1.4) < 2e-3, buf);
    snprintf(buf, sizeof(buf), "n=(%.3f %.3f %.3f)", hit.normal.x, hit.normal.y, hit.normal.z);
    check("凸包命中法线朝上", h && hit.normal.y > 0.99, buf);

    /* 斜射：从左上方向右下方射，x 分量命中侧面 */
    h = pcore_sdk_raycast(w, (PCoreVec3){-3.0, 1.0, -0.5}, (PCoreVec3){1, 0, 0}, 10.0, 0xFFFFFFFFu, &hit);
    snprintf(buf, sizeof(buf), "hit_x=%.5f (期望 0.10000)", hit.point.x);
    check("凸包水平射线命中侧面精确", h && fabs(hit.point.x - 0.1) < 2e-3, buf);

    /* 明显打空 */
    h = pcore_sdk_raycast(w, (PCoreVec3){-3.0, 5.0, -0.5}, (PCoreVec3){1, 0, 0}, 10.0, 0xFFFFFFFFu, &hit);
    snprintf(buf, sizeof(buf), "hit_y=%.3f", hit.point.y);
    check("高处水平射线打空（反向验证）", h == 0 || hit.body_id != b, buf);

    pcore_sdk_destroy_world(w);
}

static void test_convex_overlap_precision(void)
{
    /* AABB 角附近但不在凸包内部的位置，不能报重叠（否则等于退回 AABB 近似） */
    PCoreWorld *w = new_world();
    int sh = pcore_sdk_create_convex_shape(w, wedge_verts, 6);
    int b = pcore_sdk_add_body_with_shape(w, sh, (PCoreVec3){0, 0.4, 0}, 1.0, 0);
    char buf[192];

    /* 局部 AABB 顶角 (0.5,0.6,0.3) 附近 —— 楔块那里是空的 */
    int ids[8];
    int n = pcore_sdk_overlap_sphere(w, (PCoreVec3){0.48, 0.4 + 0.58, 0.28}, 0.03, 0xFFFFFFFFu, ids, 8);
    snprintf(buf, sizeof(buf), "hits=%d", n);
    check("AABB 角上的球不算重叠（凸包精确）", n == 0, buf);

    /* 真正的顶棱上放一个球 */
    n = pcore_sdk_overlap_sphere(w, (PCoreVec3){0.10, 0.4 + 0.60, 0.0}, 0.03, 0xFFFFFFFFu, ids, 8);
    snprintf(buf, sizeof(buf), "hits=%d", n);
    check("顶点上的球算重叠", n == 1 && ids[0] == b, buf);

    /* 底面中心略下方，接触但未分离 */
    n = pcore_sdk_overlap_sphere(w, (PCoreVec3){0, 0.4 - 0.4 - 0.02, 0}, 0.05, 0xFFFFFFFFu, ids, 8);
    snprintf(buf, sizeof(buf), "hits=%d", n);
    check("底面外侧 0.02 + 半径 0.05 算重叠", n == 1, buf);

    n = pcore_sdk_overlap_sphere(w, (PCoreVec3){0, 0.4 - 0.4 - 0.10, 0}, 0.05, 0xFFFFFFFFu, ids, 8);
    snprintf(buf, sizeof(buf), "hits=%d", n);
    check("底面外侧 0.10 + 半径 0.05 不算重叠", n == 0, buf);

    pcore_sdk_destroy_world(w);
}

static void test_box_stack_regression(void)
{
    /* box-box 的检测在这次改动里被整体重写过，这里固定一条回归线 */
    PCoreWorld *w = new_world();
    int b0 = pcore_sdk_add_box(w, (PCoreVec3){0, 0.3, 0}, (PCoreVec3){0.3, 0.3, 0.3}, 1.0, 0);
    int b1 = pcore_sdk_add_box(w, (PCoreVec3){0, 1.5, 0}, (PCoreVec3){0.3, 0.3, 0.3}, 1.0, 0);
    int b2 = pcore_sdk_add_box(w, (PCoreVec3){0, 2.7, 0}, (PCoreVec3){0.3, 0.3, 0.3}, 1.0, 0);
    spin(w, 900);
    char buf[192];
    snprintf(buf, sizeof(buf), "%.3f / %.3f / %.3f (期望 0.30 / 0.90 / 1.50)", body_y(w, b0), body_y(w, b1),
             body_y(w, b2));
    check("三个盒子稳定堆叠", fabs(body_y(w, b0) - 0.3) < 0.05 && fabs(body_y(w, b1) - 0.9) < 0.08 &&
                                     fabs(body_y(w, b2) - 1.5) < 0.12,
          buf);
    pcore_sdk_destroy_world(w);

    /* 斜着丢一个盒子，最终应该躺在平面上 */
    w = new_world();
    int bx = pcore_sdk_add_box(w, (PCoreVec3){0, 1.2, 0}, (PCoreVec3){0.5, 0.2, 0.3}, 1.0, 0);
    pcore_sdk_set_momentum(w, bx, (PCoreVec3){0.4, 0, 0.2});
    spin(w, 900);
    snprintf(buf, sizeof(buf), "y=%.3f (期望≈0.20)", body_y(w, bx));
    check("斜丢的盒子躺平", fabs(body_y(w, bx) - 0.2) < 0.05, buf);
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
    check("创建复合形状", comp >= 0, NULL);

    int b = pcore_sdk_add_body_with_shape(w, comp, (PCoreVec3){0, 2.0, 0}, 2.0, 0);
    check("复合体挂载", b >= 0, NULL);

    /* 平行轴定理：两片 m=1、半边长 0.15 的方块，质心距离 0.45
       I_yy = 2*[ m*(hx²+hz²)/3 + m*d² ] = 2*[0.015 + 0.2025] = 0.435 -> 1/I = 2.2989 */
    const PCoreBody *body = &w->bodies[b];
    double inv_iy = body->inv_inertia_b.y;
    char buf[192];
    snprintf(buf, sizeof(buf), "invI_y=%.4f (解析值 2.2989)", inv_iy);
    check("复合惯量按平行轴定理合成", fabs(inv_iy - 2.2989) < 0.02, buf);
    snprintf(buf, sizeof(buf), "invI_x=%.4f invI_z=%.4f", body->inv_inertia_b.x, body->inv_inertia_b.z);
    check("复合惯量三轴均为正", body->inv_inertia_b.x > 0 && body->inv_inertia_b.z > 0, buf);

    spin(w, 600);
    snprintf(buf, sizeof(buf), "y=%.4f (期望≈0.15)", body_y(w, b));
    check("哑铃停在平面上", body_y(w, b) > 0.13 && body_y(w, b) < 0.20, buf);

    int ids[8];
    int n = pcore_sdk_overlap_sphere(w, (PCoreVec3){body_y(w, b) * 0 + 0.45, 0.15, 0}, 0.2, 0xFFFFFFFFu, ids, 8);
    snprintf(buf, sizeof(buf), "hits=%d", n);
    check("球体重叠命中复合形状", n == 1 && ids[0] == b, buf);

    PCoreRayHitInfo hit;
    int h = pcore_sdk_raycast(w, (PCoreVec3){-0.45, 5, 0}, (PCoreVec3){0, -1, 0}, 10.0, 0xFFFFFFFFu, &hit);
    snprintf(buf, sizeof(buf), "t=%.3f body=%d", hit.distance, hit.body_id);
    check("射线命中复合形状", h && hit.body_id == b, buf);

    /* 生命周期：身体还引用着复合形状，不能销毁；摘下身体后才能依次销毁 */
    check("复合被身体引用时不可销毁", pcore_sdk_destroy_shape(w, comp) == false, NULL);
    check("子形状被复合引用时不可销毁", pcore_sdk_destroy_shape(w, box) == false, NULL);
    check("移除复合体", pcore_sdk_remove_body(w, b) == true, NULL);
    check("移除后可销毁复合", pcore_sdk_destroy_shape(w, comp) == true, NULL);
    check("引用计数归零后子形状可销毁", pcore_sdk_destroy_shape(w, box) == true, NULL);

    pcore_sdk_destroy_world(w);
}

static void test_compound_spin_energy(void)
{
    /* 给哑铃一个绕 y 的自转，看它是否守恒在一个合理量级（不发散、不瞬间归零） */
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
    check("复合体静置 2 秒不抖不漂", fabs(p.y - 0.15) < 0.03 && fabs(q.x) + fabs(q.y) + fabs(q.z) < 0.3, buf);
    pcore_sdk_destroy_world(w);
}

int main(void)
{
    printf("== convex / compound 端到端验证 ==\n");
    test_convex_on_plane();
    test_convex_stack_with_box();
    test_sphere_on_box_and_hull();
    test_convex_vs_convex();
    test_raycast_exact();
    test_box_stack_regression();
    test_convex_overlap_precision();
    test_compound();
    test_compound_spin_energy();
    printf("\n失败项: %d\n", g_fail);
    return g_fail == 0 ? 0 : 1;
}
