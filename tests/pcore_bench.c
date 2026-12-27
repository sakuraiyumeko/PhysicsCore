/* 阶段五 步骤二：细粒度剖析 + 60/30/15 FPS 临界点探测
   编译：见 tests/README.md 的 bench 一节
*/
#include "pcore_api.h"
#include "pcore_world.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>

#define TERRAIN_GRID 33 /* 32×32×2 = 2048 三角形地形 */

static double now_ms(void) { return (double)clock() * 1000.0 / CLOCKS_PER_SEC; }

static PCoreVec3 v3(double x, double y, double z)
{
    PCoreVec3 v = {x, y, z};
    return v;
}

/* 搭一个"高密度活跃"场景：BVH 地形底座 + 四壁 + 混装堆叠 + 微弱周期扰动 */
static PCoreWorld *build_scene(int n_bodies)
{
    static PCoreVec3 verts[TERRAIN_GRID * TERRAIN_GRID];
    static int indices[(TERRAIN_GRID - 1) * (TERRAIN_GRID - 1) * 6];

    PCoreWorld *w = pcore_sdk_create_world(9.8, 0.0);
    pcore_sdk_init_tables(w);
    pcore_sdk_register_material(w, 0, 0.15, 0.8, 0.0, 0.0, 0.02);
    pcore_sdk_register_material(w, 1, 0.30, 0.5, 0.0, 0.0, 0.02);

    for (int z = 0; z < TERRAIN_GRID; ++z)
    {
        for (int x = 0; x < TERRAIN_GRID; ++x)
        {
            double fx = (double)x - TERRAIN_GRID / 2;
            double fz = (double)z - TERRAIN_GRID / 2;
            verts[z * TERRAIN_GRID + x] = v3(fx, 0.25 * sin(fx * 0.5) * cos(fz * 0.5), fz);
        }
    }
    int ni = 0;
    for (int z = 0; z < TERRAIN_GRID - 1; ++z)
    {
        for (int x = 0; x < TERRAIN_GRID - 1; ++x)
        {
            int i0 = z * TERRAIN_GRID + x, i1 = i0 + 1, i2 = i0 + TERRAIN_GRID, i3 = i2 + 1;
            indices[ni++] = i0;
            indices[ni++] = i2;
            indices[ni++] = i1;
            indices[ni++] = i1;
            indices[ni++] = i2;
            indices[ni++] = i3;
        }
    }
    int ms = pcore_sdk_create_mesh_shape(w, verts, TERRAIN_GRID * TERRAIN_GRID, indices, ni);
    pcore_sdk_add_body_with_shape(w, ms, v3(0, 0, 0), 0.0, 0);

    /* 四壁：把堆叠限制在中间，避免全都滑散 */
    pcore_sdk_add_box(w, v3(0, 4, -3.4), v3(3.4, 4, 0.3), 0.0, 0);
    pcore_sdk_add_box(w, v3(0, 4, 3.4), v3(3.4, 4, 0.3), 0.0, 0);
    pcore_sdk_add_box(w, v3(-3.4, 4, 0), v3(0.3, 4, 3.4), 0.0, 0);
    pcore_sdk_add_box(w, v3(3.4, 4, 0), v3(0.3, 4, 3.4), 0.0, 0);

    /* 混装：方块 / 球 / 胶囊 / 小凸包，多层网格状码放 */
    PCoreVec3 oct[6] = {{0.28, 0, 0}, {-0.28, 0, 0}, {0, 0.28, 0}, {0, -0.28, 0}, {0, 0, 0.28}, {0, 0, -0.28}};
    int hull = pcore_sdk_create_convex_shape(w, oct, 6);
    int i = 0;
    const int side = 10;      /* 每层 10×10 = 100 个，密堆 */
    const double spacing = 0.60;
    int per_layer = side * side;
    while (i < n_bodies)
    {
        int layer = i / per_layer;
        int slot = i % per_layer;
        double gx = (slot % side) * spacing - 0.5 * (side - 1) * spacing;
        double gz = (slot / side) * spacing - 0.5 * (side - 1) * spacing;
        PCoreVec3 p = v3(gx, 1.0 + layer * 0.62, gz);
        int kind = i % 4;
        if (kind == 0)
            pcore_sdk_add_box(w, p, v3(0.28, 0.28, 0.28), 1.0, i % 2);
        else if (kind == 1)
            pcore_sdk_add_sphere(w, p, 0.26, 1.0, i % 2);
        else if (kind == 2)
            pcore_sdk_add_capsule(w, p, 0.18, 0.22, 1.0, i % 2);
        else
            pcore_sdk_add_body_with_shape(w, hull, p, 1.0, i % 2);
        i++;
    }
    return w;
}

typedef struct
{
    int n;
    double avg_ms;
    double fps;
    PCoreStepStatsInfo st;
    int contact_bodies;
    int manifolds;
    int islands;
    int solve_count;
    long skips;
} Row;

static Row run_scale(int n_bodies, int frames)
{
    Row r;
    r.n = n_bodies;
    PCoreWorld *w = build_scene(n_bodies);
    pcore_sdk_set_step_profiling(w, 1);

    /* 先跑 60 帧让堆叠接触上 */
    for (int f = 0; f < 60; ++f)
        pcore_sdk_step(w, 1.0 / 120.0, 1, 8);

    double sum[7];
    for (int i = 0; i < 7; ++i)
        sum[i] = 0.0;

    double t0 = now_ms();
    for (int f = 0; f < frames; ++f)
    {
        /* 微弱周期扰动：保持绝大多数刚体持续处于接触活跃状态 */
        for (int b = 0; b < n_bodies; b += 7)
            pcore_sdk_apply_force(w, b, v3(0.6 * sin(f * 0.1 + b), 0.0, 0.6 * cos(f * 0.13 + b)), v3(0, 0, 0));
        pcore_sdk_step(w, 1.0 / 120.0, 1, 8);
        pcore_sdk_get_step_stats(w, &r.st);
        sum[0] += r.st.t_gravity;
        sum[1] += r.st.t_integrate;
        sum[2] += r.st.t_broadphase;
        sum[3] += r.st.t_narrowphase;
        sum[4] += r.st.t_vel_solver;
        sum[5] += r.st.t_pos_solver;
        sum[6] += r.st.t_sleep;
    }
    double elapsed = now_ms() - t0;
    r.avg_ms = elapsed / (double)frames;
    r.fps = (r.avg_ms > 0.0) ? (1000.0 / r.avg_ms) : 0.0;
    r.st.t_gravity = sum[0] / frames;
    r.st.t_integrate = sum[1] / frames;
    r.st.t_broadphase = sum[2] / frames;
    r.st.t_narrowphase = sum[3] / frames;
    r.st.t_vel_solver = sum[4] / frames;
    r.st.t_pos_solver = sum[5] / frames;
    r.st.t_sleep = sum[6] / frames;

    /* 统计处于接触中的刚体数 */
    int touched[PCORE_MAX_BODIES] = {0};
    int cnt = 0;
    for (int m = 0; m < w->contacts.count; ++m)
    {
        int a = w->contacts.manifolds[m].body_a, b = w->contacts.manifolds[m].body_b;
        if (a >= 0 && a < PCORE_MAX_BODIES && !touched[a])
        {
            touched[a] = 1;
            cnt++;
        }
        if (b >= 0 && b < PCORE_MAX_BODIES && !touched[b])
        {
            touched[b] = 1;
            cnt++;
        }
    }
    r.contact_bodies = cnt;
    r.manifolds = w->contacts.count;
    r.islands = w->islands.island_count;
    r.solve_count = w->islands.solve_count;
    r.skips = w->islands.skip_manifold_solves;
    pcore_sdk_destroy_world(w);
    return r;
}

int main(int argc, char **argv)
{
    int scales[16] = {100, 200, 500, 1000, 1500, 2000, 3000, 4000};
    int n_scales = 8;
    int FRAMES = 120;
    /* 可选参数：--n <规模列表...> --frames <帧数>
       大规模压测噪声很大（同源码 5 轮能差 20%），做 A/B 对比时
       最好固定少数几个规模多跑几轮取最小值。 */
    for (int a = 1; a < argc; ++a)
    {
        if (!strcmp(argv[a], "--frames") && a + 1 < argc)
        {
            FRAMES = atoi(argv[++a]);
            if (FRAMES < 1)
                FRAMES = 1;
        }
        else if (!strcmp(argv[a], "--n"))
        {
            n_scales = 0;
            while (a + 1 < argc && argv[a + 1][0] != '-' && n_scales < 16)
                scales[n_scales++] = atoi(argv[++a]);
            if (n_scales == 0)
            {
                scales[0] = 1000;
                n_scales = 1;
            }
        }
        else
        {
            printf("用法：%s [--n 1000 1500 ...] [--frames 120]\n", argv[0]);
            return 1;
        }
    }

    printf("==== pcore 极限吞吐量剖面（-O2, %d 帧/规模, 2048 三角形 BVH 地形 + 混装堆叠）====\n\n", FRAMES);
    printf("%6s %10s %9s %8s %12s %8s %7s %7s %8s\n", "N", "ms/frame", "FPS", "接触体", "活跃占比",
           "流形", "岛", "求解数", "早退%");
    Row rows[16];
    for (int i = 0; i < n_scales; ++i)
    {
        rows[i] = run_scale(scales[i], FRAMES);
        printf("%6d %10.3f %9.2f %8d %11.1f%% %8d %7d %7d %7.1f%%\n", rows[i].n, rows[i].avg_ms,
               rows[i].fps, rows[i].contact_bodies, 100.0 * rows[i].contact_bodies / rows[i].n,
               rows[i].manifolds, rows[i].islands, rows[i].solve_count,
               (rows[i].solve_count > 0) ? (100.0 * (double)rows[i].skips / (double)rows[i].solve_count) : 0.0);
    }

    printf("\n==== 7 个子阶段耗时分解（µs/帧）====\n\n");
    printf("%6s %9s %9s %10s %11s %10s %10s %8s\n", "N", "gravity", "integrate", "broadphase", "narrowphase",
           "vel_solver", "pos_solver", "sleep");
    for (int i = 0; i < n_scales; ++i)
    {
        printf("%6d %9.1f %9.1f %10.1f %11.1f %10.1f %10.1f %8.1f\n", rows[i].n, rows[i].st.t_gravity,
               rows[i].st.t_integrate, rows[i].st.t_broadphase, rows[i].st.t_narrowphase, rows[i].st.t_vel_solver,
               rows[i].st.t_pos_solver, rows[i].st.t_sleep);
    }

    /* 子阶段占比：逐个规模各打一段，不再硬编码 `rows[n_scales - 1]` 还挂着 N=1000 的标题。 */
    const char *stage_names[7] = {"gravity", "integrate", "broadphase", "narrowphase", "vel_solver", "pos_solver", "sleep"};
    for (int i = 0; i < n_scales; ++i)
    {
        Row *r = &rows[i];
        double vals[7] = {r->st.t_gravity,   r->st.t_integrate,  r->st.t_broadphase, r->st.t_narrowphase,
                          r->st.t_vel_solver, r->st.t_pos_solver, r->st.t_sleep};
        double tot = 0.0;
        for (int k = 0; k < 7; ++k)
            tot += vals[k];
        printf("\n==== 子阶段占比 N=%d（%d 条流形，%%）====\n", r->n, r->manifolds);
        for (int k = 0; k < 7; ++k)
            printf("  %-12s %9.1f µs  %5.1f%%\n", stage_names[k], vals[k], (tot > 0.0) ? (100.0 * vals[k] / tot) : 0.0);
        printf("  %-12s %9.1f µs\n", "合计(剖析)", tot);
        printf("  %-12s %9.1f µs（含检测/缓存等开销）\n", "整帧实测", r->avg_ms * 1000.0);
    }

    printf("\n==== FPS 临界点 ====\n");
    const double limits[3] = {16.67, 33.33, 66.67};
    const char *labels[3] = {"60 FPS", "30 FPS", "15 FPS"};
    for (int k = 0; k < 3; ++k)
    {
        int best = 0;
        for (int i = 0; i < n_scales; ++i)
            if (rows[i].avg_ms <= limits[k])
                best = rows[i].n;
        if (best == 0)
            printf("  %-7s ≤ %6.2f ms/帧：连 N=100 都超出（实测 %.2f ms）\n", labels[k], limits[k], rows[0].avg_ms);
        else if (best == n_scales - 1 && rows[n_scales - 1].avg_ms <= limits[k])
            printf("  %-7s ≤ %6.2f ms/帧：≥ N=%d（实测最大规模 %.2f ms，未触顶）\n", labels[k], limits[k], best,
                   rows[n_scales - 1].avg_ms);
        else
            printf("  %-7s ≤ %6.2f ms/帧：最大承载 N≈%d\n", labels[k], limits[k], best);
    }
    return 0;
}
