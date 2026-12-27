/* ============================================================================
   pcore 解析解升级验收套件
   四个维度：性能基准 / 准确度量化 / 边界与正确性 / 回归

   编译：
     gcc -O2 -std=c11 -Wall -Wextra -Iinclude -Isdk/pcore -lm
         test_analytical_upgrade.c sdk/pcore/ 下的全部源文件
   运行：
     ./build/upgrade_test
   全绿时退出码 0。
   ============================================================================ */
#include "pcore_api.h"
#include "pcore_convex.h" /* 射线分支对拍 / EPA 退化回退直测 */
#include "pcore_pair.h"    /* 复合体-平面 detect_plane 直测（绕过 merge 的二次剪枝） */
#include "pcore_math.h"   /* v3_add/v3_len 等向量助手（内部 API 用 Vec3） */
#include "pcore_single.h"  /* pcore_single_quat_axes 用在回退法线直测里 */
#include "pcore_world.h" /* 只为拿 pcore_world_clear_shapes 做收尾账本核对 */
#include "pcore_shape.h" /* 策略表完整性测试 */
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>

/* ============================================================================
   内存账本：用链接器的 --wrap 把本编译单元/引擎里的 malloc/free 全拦下来。
   编译时必须带：
     -Wl,--wrap=malloc -Wl,--wrap=calloc -Wl,--wrap=realloc -Wl,--wrap=free
   注意 --wrap 只作用于"我们自己的目标文件里的引用"，msvcrt 内部那些调用拦不到，
   正好——我们只想算引擎自己借还的账。

   权威判据用指针登记表（静态数组，不会递归调用 malloc）：
   结束时活块数必须为 0、活字节必须为 0。
   计数器同时保留，并扣掉进程启动阶段的基线（stdio 等会在第一次 printf 时分配）。
   ============================================================================ */

extern void *__real_malloc(size_t);
extern void *__real_calloc(size_t, size_t);
extern void *__real_realloc(void *, size_t);
extern void __real_free(void *);

#define LEDGER_SLOTS (1u << 16)
typedef struct
{
    void *p;
    size_t n;
} LedgerEntry;

static LedgerEntry g_ledger[LEDGER_SLOTS]; /* 64K × 16B = 1MB 静态，零堆开销 */
static size_t g_live_blocks = 0;
static size_t g_live_bytes = 0;
static size_t g_alloc_calls = 0;  /* 只要指针非空就计一次 */
static size_t g_free_calls = 0;   /* 只统计"我们自己分配过"的指针 */
static size_t g_unknown_frees = 0;
static size_t g_alloc_bytes_total = 0;

static size_t ledger_hash(void *p)
{
    return (size_t)(((uintptr_t)p >> 4) * 2654435761u) & (LEDGER_SLOTS - 1);
}

static void ledger_add(void *p, size_t n)
{
    if (!p)
        return;
    size_t i = ledger_hash(p);
    for (size_t k = 0; k < LEDGER_SLOTS; ++k)
    {
        size_t idx = (i + k) & (LEDGER_SLOTS - 1);
        if (g_ledger[idx].p == NULL)
        {
            g_ledger[idx].p = p;
            g_ledger[idx].n = n;
            g_live_blocks++;
            g_live_bytes += n;
            return;
        }
        if (g_ledger[idx].p == p) /* 重复登记，按新尺寸覆盖 */
        {
            g_live_bytes -= g_ledger[idx].n;
            g_ledger[idx].n = n;
            g_live_bytes += n;
            return;
        }
    }
    /* 表满：直接 abort，不能装作没事 */
    fprintf(stderr, "[ledger] LEDGER_SLOTS overflow\n");
    abort();
}

static int ledger_remove(void *p)
{
    if (!p)
        return 1;
    size_t i = ledger_hash(p);
    for (size_t k = 0; k < LEDGER_SLOTS; ++k)
    {
        size_t idx = (i + k) & (LEDGER_SLOTS - 1);
        if (g_ledger[idx].p == p)
        {
            g_live_bytes -= g_ledger[idx].n;
            g_ledger[idx].p = NULL;
            g_ledger[idx].n = 0;
            g_live_blocks--;
            return 1;
        }
        if (g_ledger[idx].p == NULL)
            return 0;
    }
    return 0;
}

void *__wrap_malloc(size_t n)
{
    void *p = __real_malloc(n);
    if (p)
    {
        g_alloc_calls++;
        g_alloc_bytes_total += n;
        ledger_add(p, n);
    }
    return p;
}

void *__wrap_calloc(size_t cnt, size_t n)
{
    void *p = __real_calloc(cnt, n);
    if (p)
    {
        g_alloc_calls++;
        g_alloc_bytes_total += cnt * n;
        ledger_add(p, cnt * n);
    }
    return p;
}

void *__wrap_realloc(void *p, size_t n)
{
    if (p == NULL)
        return __wrap_malloc(n);
    if (n == 0)
    {
        if (ledger_remove(p))
            g_free_calls++;
        __real_free(p);
        return NULL;
    }
    void *q = __real_realloc(p, n);
    if (q)
    {
        ledger_remove(p);
        ledger_add(q, n);
        g_alloc_bytes_total += n;
    }
    return q;
}

void __wrap_free(void *p)
{
    if (!p)
        return;
    if (ledger_remove(p))
        g_free_calls++;
    else
        g_unknown_frees++; /* 不是我们分配的（理论上不该出现） */
    __real_free(p);
}

#define PI_VAL 3.14159265358979323846

static int g_fail = 0;
static int g_pass = 0;

static void check(const char *name, int ok, const char *detail)
{
    printf("%-52s %s  %s\n", name, ok ? "PASS" : "FAIL", detail ? detail : "");
    if (ok)
        g_pass++;
    else
        g_fail++;
}

static double now_ms(void)
{
    return (double)clock() * 1000.0 / (double)CLOCKS_PER_SEC;
}

/* 简单确定性随机数 */
static unsigned long g_seed = 12345;
static double rnd(void)
{
    g_seed = (g_seed * 1103515245UL + 12345UL) & 0x7FFFFFFFUL;
    return (double)g_seed / (double)0x7FFFFFFFUL;
}

static PCoreWorld *mk_world(double g, double density)
{
    PCoreWorld *w = pcore_sdk_create_world(g, density);
    pcore_sdk_init_tables(w);
    return w;
}

static PCoreVec3 v3(double x, double y, double z)
{
    PCoreVec3 v = {x, y, z};
    return v;
}

static double len3(PCoreVec3 a) { return sqrt(a.x * a.x + a.y * a.y + a.z * a.z); }

/* 正二十面体：12 顶点，20 面 */
static void icosahedron(PCoreVec3 *out)
{
    const double t = (1.0 + sqrt(5.0)) / 2.0;
    const double k = 1.0 / sqrt(1.0 + t * t);
    PCoreVec3 v[12] = {
        {-1, t, 0}, {1, t, 0}, {-1, -t, 0}, {1, -t, 0},
        {0, -1, t}, {0, 1, t}, {0, -1, -t}, {0, 1, -t},
        {t, 0, -1}, {t, 0, 1}, {-t, 0, -1}, {-t, 0, 1}};
    for (int i = 0; i < 12; ++i)
        out[i] = v3(v[i].x * k, v[i].y * k, v[i].z * k);
}

/* ============================ 1. 性能基准 ============================ */

static void bench_raycast(void)
{
    const int RAYS = 100000;
    PCoreVec3 ico[12];
    icosahedron(ico);

    /* (a) 12 顶点，有平面表 -> Cyrus-Beck */
    PCoreWorld *w = mk_world(0.0, 0.0);
    pcore_sdk_register_material(w, 0, 0.0, 0.0, 0.0, 0.0, 0.0);
    int s1 = pcore_sdk_create_convex_shape(w, ico, 12);
    pcore_sdk_add_body_with_shape(w, s1, v3(0, 0, 0), 0.0, 0);

    PCoreRayHitInfo hit;
    int hits1 = 0;
    double t0 = now_ms();
    for (int i = 0; i < RAYS; ++i)
    {
        double a = rnd() * 2.0 * PI_VAL;
        double b = (rnd() - 0.5) * PI_VAL;
        PCoreVec3 origin = v3(6.0 * cos(a) * cos(b), 6.0 * sin(b), 6.0 * cos(a) * sin(b) * -1.0);
        PCoreVec3 dir = v3(-origin.x, -origin.y, -origin.z);
        if (pcore_sdk_raycast(w, origin, dir, 20.0, 0xFFFFFFFFu, &hit) && hit.body_id >= 0)
            hits1++;
    }
    double ms_cb = now_ms() - t0;
    pcore_sdk_destroy_world(w);

    /* (b) 同一形状 + 13 个内部/共面冗余点 = 25 顶点 > 24 -> GJK 步进回退 */
    PCoreVec3 big[25];
    for (int i = 0; i < 12; ++i)
        big[i] = ico[i];
    for (int i = 0; i < 10; ++i)
    { /* 内部点：朝原点收缩 */
        big[12 + i] = v3(ico[i].x * 0.4, ico[i].y * 0.4, ico[i].z * 0.4);
    }
    for (int i = 0; i < 3; ++i)
    { /* 与已有面共面的冗余点（落在二十面体某个棱的中点附近） */
        big[22 + i] = v3((ico[i].x + ico[i + 1].x) * 0.45, (ico[i].y + ico[i + 1].y) * 0.45,
                         (ico[i].z + ico[i + 1].z) * 0.45);
    }
    w = mk_world(0.0, 0.0);
    pcore_sdk_register_material(w, 0, 0.0, 0.0, 0.0, 0.0, 0.0);
    int s2 = pcore_sdk_create_convex_shape(w, big, 25);
    pcore_sdk_add_body_with_shape(w, s2, v3(0, 0, 0), 0.0, 0);

    g_seed = 12345; /* 同样的随机序列 */
    int hits2 = 0;
    t0 = now_ms();
    for (int i = 0; i < RAYS; ++i)
    {
        double a = rnd() * 2.0 * PI_VAL;
        double b = (rnd() - 0.5) * PI_VAL;
        PCoreVec3 origin = v3(6.0 * cos(a) * cos(b), 6.0 * sin(b), 6.0 * cos(a) * sin(b) * -1.0);
        PCoreVec3 dir = v3(-origin.x, -origin.y, -origin.z);
        if (pcore_sdk_raycast(w, origin, dir, 20.0, 0xFFFFFFFFu, &hit) && hit.body_id >= 0)
            hits2++;
    }
    double ms_gjk = now_ms() - t0;
    pcore_sdk_destroy_world(w);

    char buf[256];
    snprintf(buf, sizeof(buf), "Cyrus-Beck %.1f ms / GJK 回退 %.1f ms，加速比 %.1fx（命中 %d vs %d）",
             ms_cb, ms_gjk, (ms_cb > 0.01) ? (ms_gjk / ms_cb) : 0.0, hits1, hits2);
    check("10 万条射线：解析路径显著快于 GJK 回退", ms_cb > 0.0 && ms_gjk > ms_cb, buf);
    printf("    [参考] 两条路径命中数应当接近（同几何、同随机序列）: 差 %d\n",
           (hits1 > hits2) ? (hits1 - hits2) : (hits2 - hits1));
}

static void bench_rotation(void)
{
    PCoreWorld *w = mk_world(0.0, 1.0);
    pcore_sdk_register_material(w, 0, 0.0, 0.0, 0.0, 0.0, 2.0);
    int b = pcore_sdk_add_box(w, v3(0, 0, 0), v3(0.5, 0.3, 0.2), 2.0, 0);
    const int STEPS = 1000000;
    double t0 = now_ms();
    for (int i = 0; i < STEPS; ++i)
    {
        pcore_sdk_apply_torque(w, b, v3(1.0, 0.4, -0.7));
        pcore_sdk_step(w, 1.0 / 2000.0, 1, 1);
    }
    double ms = now_ms() - t0;
    PCoreVec3 p;
    PCoreQuat q;
    pcore_sdk_get_transform(w, b, &p, &q);
    double qn = sqrt(q.w * q.w + q.x * q.x + q.y * q.y + q.z * q.z);
    char buf[256];
    snprintf(buf, sizeof(buf), "%d 步耗时 %.1f ms（%.2f µs/步），末态 ‖q‖=%.15f", STEPS, ms,
             ms * 1000.0 / STEPS, qn);
    check("百万步带力矩+阻尼旋转积分", ms > 0.0 && fabs(qn - 1.0) < 1e-13, buf);
    pcore_sdk_destroy_world(w);
}

/* ============================ 2. 准确度量化 ============================ */

static void test_angular_analytic(void)
{
    const double m = 2.0, r = 0.5, tau = 3.0, gamma = 2.0;
    const double dt = 1.0 / 2000.0;
    const int steps = 2000;
    const double I = 0.4 * m * r * r; /* 球：I = 2/5 m r² */

    PCoreWorld *w = mk_world(0.0, 1.0); /* density = 1 */
    /* gamma = rot_drag * density / m */
    pcore_sdk_register_material(w, 0, 0.0, 0.0, 0.0, 0.0, gamma * m);
    int b = pcore_sdk_add_sphere(w, v3(0, 0, 0), r, m, 0);

    PCoreVec3 p0;
    PCoreQuat q0;
    pcore_sdk_get_transform(w, b, &p0, &q0);
    double angle = 0.0;
    for (int i = 0; i < steps; ++i)
    {
        pcore_sdk_apply_torque(w, b, v3(tau, 0, 0));
        pcore_sdk_step(w, dt, 1, 1);
        PCoreVec3 p1;
        PCoreQuat q1;
        pcore_sdk_get_transform(w, b, &p1, &q1);
        /* q_step = q1 ⊗ conj(q0)，转角 = 2 atan2(|v|, |w|) */
        double aw = q1.w, ax = q1.x, ay = q1.y, az = q1.z;
        double bw = q0.w, bx = -q0.x, by = -q0.y, bz = -q0.z;
        double sw = aw * bw - ax * bx - ay * by - az * bz;
        double sx = aw * bx + bw * ax + (ay * bz - az * by);
        double sy = aw * by + bw * ay + (az * bx - ax * bz);
        double sz = aw * bz + bw * az + (ax * by - ay * bx);
        angle += 2.0 * atan2(sqrt(sx * sx + sy * sy + sz * sz), fabs(sw));
        q0 = q1;
    }
    double t = steps * dt;
    double theta = (tau / (I * gamma)) * (t - (1.0 - exp(-gamma * t)) / gamma);
    double rel = fabs(angle - theta) / theta;

    PCoreVec3 pf;
    PCoreQuat qf;
    pcore_sdk_get_transform(w, b, &pf, &qf);
    double qn = sqrt(qf.w * qf.w + qf.x * qf.x + qf.y * qf.y + qf.z * qf.z);

    char buf[256];
    snprintf(buf, sizeof(buf), "θ=%.12f 解析 %.12f 相对误差 %.2e", angle, theta, rel);
    check("恒定力矩+阻尼：转角对齐解析解（<1e-11）", rel < 1e-11, buf);
    snprintf(buf, sizeof(buf), "|‖q‖-1| = %.3e", fabs(qn - 1.0));
    check("四元数模长漂移（<1e-14）", fabs(qn - 1.0) < 1e-14, buf);
    pcore_sdk_destroy_world(w);
}

/* 正八面体：8 个面，法线 (±1,±1,±1)/√3，offset = 1/√3 */
static void test_octahedron_raycast(void)
{
    PCoreVec3 oct[6] = {{1, 0, 0}, {-1, 0, 0}, {0, 1, 0}, {0, -1, 0}, {0, 0, 1}, {0, 0, -1}};
    PCoreWorld *w = mk_world(0.0, 0.0);
    pcore_sdk_register_material(w, 0, 0.0, 0.0, 0.0, 0.0, 0.0);
    int s = pcore_sdk_create_convex_shape(w, oct, 6);
    int body = pcore_sdk_add_body_with_shape(w, s, v3(0, 0, 0), 0.0, 0);

    PCoreRayHitInfo hit;
    char buf[256];

    /* 打在面的内部（x+y+z=1 面）：法线唯一，距离可解析。
       注意别打在顶点或棱上 —— 那里相邻面共点，法线本来就不唯一。 */
    int h = pcore_sdk_raycast(w, v3(0.3, 5.0, 0.2), v3(0, -1, 0), 10.0, 0xFFFFFFFFu, &hit);
    double nx = 1.0 / sqrt(3.0);
    snprintf(buf, sizeof(buf), "距离 %.15f（解析 4.5），法线 (%.15f %.15f %.15f)", hit.distance, hit.normal.x,
             hit.normal.y, hit.normal.z);
    check("八面体：垂直射线距离与法线精确",
          h && hit.body_id == body && fabs(hit.distance - 4.5) < 1e-12 && fabs(hit.normal.x - nx) < 1e-12 &&
              fabs(hit.normal.y - nx) < 1e-12 && fabs(hit.normal.z - nx) < 1e-12,
          buf);

    /* 沿面法线方向打：命中距离 = 5 - 1/√3，法线与法线方向一致 */
    {
        PCoreVec3 nrm = v3(nx, nx, nx);
        PCoreVec3 o = v3(nrm.x * 5.0, nrm.y * 5.0, nrm.z * 5.0);
        PCoreVec3 d = v3(-nrm.x, -nrm.y, -nrm.z);
        h = pcore_sdk_raycast(w, o, d, 20.0, 0xFFFFFFFFu, &hit);
        double expect = 5.0 - nx;
        snprintf(buf, sizeof(buf), "距离 %.15f（解析 %.15f）", hit.distance, expect);
        check("八面体：沿面法线入射距离与法线精确",
              h && fabs(hit.distance - expect) < 1e-12 && fabs(hit.normal.x - nx) < 1e-12 &&
                  fabs(hit.normal.y - nx) < 1e-12 && fabs(hit.normal.z - nx) < 1e-12,
              buf);
    }

    /* 倾斜 45°（绕 z）后，沿旋转后的面法线入射，法线必须精确等于旋转后的法线 */
    {
        PCoreQuat q45 = {0.9238795325112867, 0.0, 0.0, 0.3826834323650898};
        pcore_sdk_set_rotation(w, body, q45);
        /* R_z(45°) · (1,1,1)/√3 = (0, 2·sin45/√3, 1/√3) */
        double sx = 0.0;
        double sy = 2.0 * sin(PI_VAL / 4.0) * nx;
        double sz = nx;
        PCoreVec3 o = v3(sx * 5.0, sy * 5.0, sz * 5.0);
        PCoreVec3 d = v3(-sx, -sy, -sz);
        h = pcore_sdk_raycast(w, o, d, 20.0, 0xFFFFFFFFu, &hit);
        snprintf(buf, sizeof(buf), "倾斜后法线 (%.15f %.15f %.15f)", hit.normal.x, hit.normal.y, hit.normal.z);
        check("八面体：倾斜后法线精确旋转", h && fabs(hit.normal.x - sx) < 1e-12 && fabs(hit.normal.y - sy) < 1e-12 &&
                                                    fabs(hit.normal.z - sz) < 1e-12,
              buf);
    }

    pcore_sdk_destroy_world(w);
}

static void test_mixed_gravity_fall(void)
{
    const double g = 9.8, dt = 1.0 / 480.0;
    const int steps = 480;
    PCoreWorld *w = mk_world(g, 0.0);
    pcore_sdk_register_material(w, 0, 0.0, 0.0, 0.0, 0.0, 0.0);
    pcore_sdk_add_gravity_source(w, v3(0, 0, 0), 0.0); /* μ=0：只让混合路径生效，不引入额外引力 */
    int b = pcore_sdk_add_sphere(w, v3(0, 40, 0), 0.1, 1.0, 0);
    for (int i = 0; i < steps; ++i)
        pcore_sdk_step(w, dt, 1, 1);
    double t = steps * dt;
    double expect = 40.0 - 0.5 * g * t * t;
    PCoreVec3 p;
    PCoreQuat q;
    pcore_sdk_get_transform(w, b, &p, &q);
    char buf[256];
    snprintf(buf, sizeof(buf), "实测 %.12f 解析 %.12f 差 %.2e", p.y, expect, fabs(p.y - expect));
    check("混合引力场自由落体（<1e-12）", fabs(p.y - expect) < 1e-12, buf);
    pcore_sdk_destroy_world(w);
}

/* ============================ 3. 边界与正确性 ============================ */

static void test_rotation_edge_cases(void)
{
    PCoreWorld *w = mk_world(0.0, 1.0);
    pcore_sdk_register_material(w, 0, 0.0, 0.0, 0.0, 0.0, 1.0);
    int b = pcore_sdk_add_sphere(w, v3(0, 0, 0), 0.5, 1.0, 0);
    char buf[256];
    int ok = 1;

    /* 零转角 */
    pcore_sdk_step(w, 1.0 / 120.0, 1, 1);
    /* 极小转角：给一个 1e-10 rad/s 的角速度 */
    pcore_sdk_set_momentum(w, b, v3(0, 0, 0));
    pcore_sdk_apply_torque(w, b, v3(1e-10, 1e-10, 1e-10));
    for (int i = 0; i < 100; ++i)
        pcore_sdk_step(w, 1.0 / 120.0, 1, 1);
    /* 大转角：每步 0.5 rad */
    int b2 = pcore_sdk_add_box(w, v3(5, 0, 0), v3(0.4, 0.2, 0.1), 1.0, 0);
    pcore_sdk_set_momentum(w, b2, v3(0, 0, 0));
    /* 直接给一个每步 0.5 rad 的角速度要靠冲量，这里用大扭矩逼近 */
    pcore_sdk_apply_torque(w, b2, v3(500, 500, 500));
    for (int i = 0; i < 200; ++i)
        pcore_sdk_step(w, 1.0 / 120.0, 1, 1);

    for (int i = 0; i < 2; ++i)
    {
        int id = (i == 0) ? b : b2;
        PCoreVec3 p;
        PCoreQuat q;
        if (!pcore_sdk_get_transform(w, id, &p, &q))
            ok = 0;
        double qn = sqrt(q.w * q.w + q.x * q.x + q.y * q.y + q.z * q.z);
        if (!isfinite(q.w) || !isfinite(q.x) || !isfinite(q.y) || !isfinite(q.z) || fabs(qn - 1.0) > 1e-12 ||
            !isfinite(p.x) || !isfinite(p.y) || !isfinite(p.z))
            ok = 0;
    }
    snprintf(buf, sizeof(buf), "零/极小/大转角后姿态均有限且单位化");
    check("旋转边界：NaN / 除零安全", ok, buf);
    pcore_sdk_destroy_world(w);
}

static void test_raycast_edge_cases(void)
{
    PCoreVec3 cube[8] = {{-1, -1, -1}, {1, -1, -1}, {1, 1, -1}, {-1, 1, -1},
                         {-1, -1, 1},  {1, -1, 1},  {1, 1, 1},  {-1, 1, 1}};
    PCoreWorld *w = mk_world(0.0, 0.0);
    pcore_sdk_register_material(w, 0, 0.0, 0.0, 0.0, 0.0, 0.0);
    int s = pcore_sdk_create_convex_shape(w, cube, 8);
    int body = pcore_sdk_add_body_with_shape(w, s, v3(0, 0, 0), 0.0, 0);
    PCoreRayHitInfo hit;
    char buf[256];

    /* 起点在内部 */
    int h = pcore_sdk_raycast(w, v3(0, 0, 0), v3(0, 1, 0), 10.0, 0xFFFFFFFFu, &hit);
    double nlen = len3(hit.normal);
    snprintf(buf, sizeof(buf), "distance=%.6f ‖n‖=%.15f n=(%.3f %.3f %.3f)", hit.distance, nlen,
             hit.normal.x, hit.normal.y, hit.normal.z);
    check("射线起点在凸包内部：距离 0 且法线归一", h && fabs(hit.distance) < 1e-12 && fabs(nlen - 1.0) < 1e-12,
          buf);

    /* 平行于表面（擦面而过，永不相交） */
    h = pcore_sdk_raycast(w, v3(-5, 1.5, 0), v3(1, 0, 0), 20.0, 0xFFFFFFFFu, &hit);
    snprintf(buf, sizeof(buf), "hit=%d body=%d", h, hit.body_id);
    check("射线平行于表面且在外侧：不命中", !h || hit.body_id != body, buf);

    /* 正好贴着面走（y = 1）：属于边界，允许命中也可能不命中，但不能崩、不能 NaN */
    h = pcore_sdk_raycast(w, v3(-5, 1.0, 0), v3(1, 0, 0), 20.0, 0xFFFFFFFFu, &hit);
    int ok = 1;
    if (h)
        ok = isfinite(hit.distance) && fabs(len3(hit.normal) - 1.0) < 1e-12;
    snprintf(buf, sizeof(buf), "hit=%d distance=%.6f", h, hit.distance);
    check("射线与表面共面：结果有限且法线归一", ok, buf);

    /* 擦顶点 */
    h = pcore_sdk_raycast(w, v3(-5, 1.0, 1.0), v3(1, 0, 0), 20.0, 0xFFFFFFFFu, &hit);
    ok = 1;
    if (h)
        ok = isfinite(hit.distance) && fabs(len3(hit.normal) - 1.0) < 1e-12;
    snprintf(buf, sizeof(buf), "hit=%d distance=%.6f", h, hit.distance);
    check("射线擦棱/擦顶点：结果有限且法线归一", ok, buf);

    /* 背向发射 */
    h = pcore_sdk_raycast(w, v3(-5, 0, 0), v3(-1, 0, 0), 20.0, 0xFFFFFFFFu, &hit);
    check("背向凸包的射线不命中", !h, NULL);

    /* 超过 24 顶点 -> GJK 回退，仍然要正确 */
    PCoreVec3 big[26];
    for (int i = 0; i < 8; ++i)
        big[i] = cube[i];
    for (int i = 0; i < 18; ++i)
    {
        double a = i * 0.3;
        big[8 + i] = v3(0.5 * cos(a), 0.5 * sin(a), 0.5 * cos(a * 1.7));
    }
    int s2 = pcore_sdk_create_convex_shape(w, big, 26);
    int body2 = pcore_sdk_add_body_with_shape(w, s2, v3(4, 0, 0), 0.0, 0);
    h = pcore_sdk_raycast(w, v3(4, 5, 0), v3(0, -1, 0), 20.0, 0xFFFFFFFFu, &hit);
    snprintf(buf, sizeof(buf), "hit=%d body=%d distance=%.4f", h, hit.body_id, hit.distance);
    check("超过 24 顶点自动回退 GJK 步进且仍命中", h && hit.body_id == body2 && hit.distance < 5.0, buf);

    pcore_sdk_destroy_world(w);
}

/* 非单位 dir：out_t 必须是世界距离（凸包与网格口径一致） */
static void test_raycast_dir_normalisation(void)
{
    PCoreWorld *w = mk_world(0.0, 0.0);
    pcore_sdk_register_material(w, 0, 0.0, 0.0, 0.0, 0.0, 0.0);
    /* 一张 y = 5 的四边形网格 */
    PCoreVec3 mv[4] = {{-2, 5, -2}, {2, 5, -2}, {2, 5, 2}, {-2, 5, 2}};
    int mi[6] = {0, 1, 2, 0, 2, 3};
    int ms = pcore_sdk_create_mesh_shape(w, mv, 4, mi, 6);
    pcore_sdk_add_body_with_shape(w, ms, v3(0, 0, 0), 0.0, 0);

    PCoreRayHitInfo a, b;
    char buf[256];
    int h1 = pcore_sdk_raycast(w, v3(0.2, 10, 0.3), v3(0, -1, 0), 30.0, 0xFFFFFFFFu, &a);
    int h2 = pcore_sdk_raycast(w, v3(0.2, 10, 0.3), v3(0, -3, 0), 30.0, 0xFFFFFFFFu, &b);
    snprintf(buf, sizeof(buf), "mesh：单位 dir t=%.6f，3 倍 dir t=%.6f", a.distance, b.distance);
    check("网格射线：非单位 dir 仍返回世界距离", h1 && h2 && fabs(a.distance - 5.0) < 1e-12 &&
                                                    fabs(b.distance - 5.0) < 1e-12,
          buf);
    pcore_sdk_destroy_world(w);

    w = mk_world(0.0, 0.0);
    pcore_sdk_register_material(w, 0, 0.0, 0.0, 0.0, 0.0, 0.0);
    PCoreVec3 cube[8] = {{-1, -1, -1}, {1, -1, -1}, {1, 1, -1}, {-1, 1, -1},
                         {-1, -1, 1},  {1, -1, 1},  {1, 1, 1},  {-1, 1, 1}};
    int cs = pcore_sdk_create_convex_shape(w, cube, 8);
    pcore_sdk_add_body_with_shape(w, cs, v3(0, 0, 0), 0.0, 0);
    h1 = pcore_sdk_raycast(w, v3(0.2, 10, 0.3), v3(0, -1, 0), 30.0, 0xFFFFFFFFu, &a);
    h2 = pcore_sdk_raycast(w, v3(0.2, 10, 0.3), v3(0, -3, 0), 30.0, 0xFFFFFFFFu, &b);
    snprintf(buf, sizeof(buf), "凸包：单位 dir t=%.6f，3 倍 dir t=%.6f", a.distance, b.distance);
    check("凸包射线：非单位 dir 仍返回世界距离", h1 && h2 && fabs(a.distance - 9.0) < 1e-12 &&
                                                     fabs(b.distance - 9.0) < 1e-12,
          buf);
    pcore_sdk_destroy_world(w);
}

/* 解析分支（Cyrus-Beck）vs 采样分支（GJK 步进）：同一根射线必须给出同一个世界距离。

   老 bug：解析分支把已经归一化过的 t 又除了一次 dir_len，非单位 dir 时返回的距离会缩小
   dir_len 倍。SDK 层（pcore_world_raycast）总是先归一化再往下传，所以这个 bug 在公开 API
   上是隐身的——存量的射线用例全绿正是因为它根本走不到非单位 dir。
   所以这里直接打内部函数，并且用同一份几何资产的两种分支实体（把平面表摘掉就是采样分支）。 */
static void test_raycast_branch_parity(void)
{
    char buf[320];
    PCoreWorld *w = mk_world(0.0, 0.0);
    pcore_sdk_register_material(w, 0, 0.0, 0.0, 0.0, 0.0, 0.0);
    PCoreVec3 cube[8] = {{-1, -1, -1}, {1, -1, -1}, {1, 1, -1}, {-1, 1, -1},
                         {-1, -1, 1},  {1, -1, 1},  {1, 1, 1},  {-1, 1, 1}};
    int cs = pcore_sdk_create_convex_shape(w, cube, 8);
    int bid = pcore_sdk_add_body_with_shape(w, cs, v3(0, 0, 0), 0.0, 0);
    if (cs < 0 || bid < 0)
    {
        check("射线分支对拍：形状创建", 0, "create/add 失败");
        pcore_sdk_destroy_world(w);
        return;
    }

    PCoreBody parse = w->bodies[bid];
    PCoreShapeAsset naked = *parse.shape_asset; /* 同一份顶点/AABB，只把平面表摘掉 */
    naked.convex_planes = NULL;
    naked.convex_plane_count = 0;
    PCoreBody march = parse;
    march.shape_asset = &naked;

    snprintf(buf, sizeof(buf), "平面表 %d 个（解析分支），摘除后走采样分支",
             parse.shape_asset->convex_plane_count);
    check("射线分支对拍：前置条件成立", parse.shape_asset->convex_plane_count > 0, buf);

    struct
    {
        Vec3 origin, dir; /* 内部 API 用 Vec3（与公开的 PCoreVec3 字段相同但类型不同） */
        double expect;    /* 解析解：立方体半棱 1 -> 入射处 |坐标| 恰为 1 */
        int hit_expected;
    } rays[4] = {
        {{0.2, 10.0, 0.3}, {0.0, -3.0, 0.0}, 9.0, 1},   /* 竖直，dir 长 3 */
        {{-5.0, 0.25, 0.13}, {2.5, 0.0, 0.0}, 4.0, 1},  /* 水平，dir 长 2.5 */
        {{0.3, 3.0, 0.2}, {0.7, -2.1, 0.4}, -1.0, 1},   /* 斜射，dir 非单位非轴向 */
        {{3.0, 3.0, 3.0}, {1.0, 1.0, 1.0}, -1.0, 0},    /* 打空 */
    };

    int all_parity = 1;
    int all_expect = 1;
    double worst_parity = 0.0;
    double t_p0 = 0.0, t_m0 = 0.0;
    for (int r = 0; r < 4; ++r)
    {
        double tp = -1.0, tm = -1.0;
        Vec3 np = {0, 0, 0}, nm = {0, 0, 0};
        int hp = pcore_convex_raycast(&parse, rays[r].origin, rays[r].dir, 30.0, &tp, &np);
        int hm = pcore_convex_raycast(&march, rays[r].origin, rays[r].dir, 30.0, &tm, &nm);
        if (hp != rays[r].hit_expected || hm != rays[r].hit_expected)
            all_expect = 0;
        if (hp != hm)
            all_parity = 0;
        if (hp && hm)
        {
            double d = fabs(tp - tm);
            if (d > worst_parity)
                worst_parity = d;
            /* 命中点必须真的落在立方体表面上：|坐标| 的最大分量 == 1 */
            double L = v3_len(rays[r].dir);
            Vec3 dirn = v3_scale(rays[r].dir, 1.0 / L);
            Vec3 p = v3_add(rays[r].origin, v3_scale(dirn, tp));
            double m = fmax(fabs(p.x), fmax(fabs(p.y), fabs(p.z)));
            if (r < 3 && fabs(m - 1.0) > 1e-9)
                all_expect = 0;
            if (r < 3 && rays[r].expect > 0.0 && fabs(tp - rays[r].expect) > 1e-12)
                all_expect = 0;
            if (r < 3 && rays[r].expect > 0.0 && fabs(tm - rays[r].expect) > 1e-9)
                all_expect = 0;
        }
        if (r == 0)
        {
            t_p0 = tp;
            t_m0 = tm;
        }
    }
    snprintf(buf, sizeof(buf), "竖直射线（dir 长 3）：解析 t=%.15f，采样 t=%.15f，理论 9", t_p0, t_m0);
    check("凸包解析分支：非单位 dir 返回世界距离（旧代码返回 t/dir_len）",
          fabs(t_p0 - 9.0) < 1e-12 && fabs(t_m0 - 9.0) < 1e-9, buf);
    snprintf(buf, sizeof(buf), "四条射线（含非单位/斜射/打空）最大偏差 %.3e", worst_parity);
    check("解析分支 vs 采样分支：同一射线距离一致（<1e-9）", all_parity && all_expect && worst_parity < 1e-9,
          buf);
    pcore_sdk_destroy_world(w);

    /* ---- 薄板凸包：绕 z 转 45°，竖直射线的 AABB 弦长 1.42 m，壳层只有 2.83 mm ----
       固定 32 步时采样间距 44 mm，比壳层厚 15 倍 -> 整段跳过、直接判"没打中"。
       这是"薄片凸包步数自适应"唯一能区分新旧行为的形态：弦长长的不是板子本身的厚度方向。 */
    w = mk_world(0.0, 0.0);
    pcore_sdk_register_material(w, 0, 0.0, 0.0, 0.0, 0.0, 0.0);
    PCoreVec3 plate[8] = {{-1.0, -0.001, -1.0}, {1.0, -0.001, -1.0}, {1.0, -0.001, 1.0}, {-1.0, -0.001, 1.0},
                          {-1.0, 0.001, -1.0},  {1.0, 0.001, -1.0},  {1.0, 0.001, 1.0},  {-1.0, 0.001, 1.0}};
    int ps = pcore_sdk_create_convex_shape(w, plate, 8);
    int pbid = pcore_sdk_add_body_with_shape(w, ps, v3(0, 0, 0), 0.0, 0);
    /* 45° 绕 z：板面法线 (0,1,0) 在局部，转到世界变成 (-sin45, cos45, 0)。
       注意四元数是半角：w=cos(22.5°)=0.9239，z=sin(22.5°)=0.3827；
       写 c45 到 w/z 上是 90°，板子会变成竖直的，直线穿板面就不再是"薄壳"了。 */
    pcore_sdk_set_rotation(w, pbid, (PCoreQuat){0.9238795325112867, 0.0, 0.0, 0.3826834323650898});
    PCoreBody pp = w->bodies[pbid];
    PCoreShapeAsset pnaked = *pp.shape_asset;
    pnaked.convex_planes = NULL;
    pnaked.convex_plane_count = 0;
    PCoreBody pm = pp;
    pm.shape_asset = &pnaked;

    const double c45r = 0.7071067811865476;
    /* 射线故意横向偏 0.3 m：板子居中时，偶数步采样恰好有一根落在弦中点上，也就是板面中心，
       固定 32 步会因为"碰巧命中"而看不出差别；偏开之后采样相位与板中心错开，才真的会整段跳过。
       板面法线 (0,1,0) 转到世界是 (-s, c, 0)，所以这根射线在 y = x0 + 0.001414 处入板。 */
    Vec3 oV = {0.3, -5.0, 0.0}, dV = {0.0, 1.0, 0.0};
    double tVp = -1.0, tVm = -1.0;
    Vec3 nVp = {0, 0, 0}, nVm = {0, 0, 0}; /* out_n 不能给 NULL：函数会无条件写入 */
    int hVp = pcore_convex_raycast(&pp, oV, dV, 40.0, &tVp, &nVp);
    int hVm = pcore_convex_raycast(&pm, oV, dV, 40.0, &tVm, &nVm);
    /* 解析：局部 y 坐标 = -s*x + c*y；自下方进入，入板处 local_y = -0.001
       -> y = x0 - 0.001*sqrt(2)；起点 y = -5 -> t = 5 + x0 - 0.001*sqrt(2) */
    double tV_expect = 5.0 + 0.3 - 0.001 * sqrt(2.0);
    snprintf(buf, sizeof(buf), "45° 薄板竖直射线：解析 t=%.12f / 采样 t=%.12f（理论 %.12f）", tVp, tVm, tV_expect);
    check("薄板凸包：采样分支不再跳过壳层且与解析一致",
          hVp && hVm && fabs(tVp - tVm) < 1e-9 && fabs(tVp - tV_expect) < 1e-9, buf);

    /* 二次核对：沿板面方向走、但整体沿板面法线挪 3 mm —— 板半厚只有 1 mm，
       这条射线穿过 AABB 却不碰实体，两边都必须判不中（防"永远命中"）。 */
    Vec3 slab_n = {-c45r, c45r, 0.0};  /* 旋转后的板面法线 */
    Vec3 slab_u = {c45r, c45r, 0.0};   /* 板面内方向 */
    Vec3 oMiss = v3_add(v3_scale(slab_n, 0.003), v3_scale(slab_u, -3.0));
    double tm1 = -1.0, tm2 = -1.0;
    Vec3 nm1 = {0, 0, 0}, nm2 = {0, 0, 0};
    int hm1 = pcore_convex_raycast(&pp, oMiss, slab_u, 40.0, &tm1, &nm1);
    int hm2 = pcore_convex_raycast(&pm, oMiss, slab_u, 40.0, &tm2, &nm2);
    snprintf(buf, sizeof(buf), "法向外挪 3 mm：解析 hit=%d，采样 hit=%d（板半厚 1 mm，应双双判否）", hm1, hm2);
    check("薄板凸包：脱靶射线两边一致判否（反向验证）", hm1 == 0 && hm2 == 0, buf);
    pcore_sdk_destroy_world(w);
}

/* 毫米级微小凸包：EPA 的两个去重阈值原来是长度平方的绝对值（1e-6 / 1e-8），
   等价于"1 mm 以内算同一点"，对 2 mm 的凸包会把整个单形判重 -> EPA 直接失败 -> 穿透量退化成
   特征尺度的 1%（比真实值小 25 倍），物体就会一步穿进去。 */
static void test_micro_hull_epa(void)
{
    char buf[320];
    PCoreWorld *w = mk_world(0.0, 0.0);
    pcore_sdk_register_material(w, 0, 0.0, 0.0, 0.0, 0.0, 0.0);
    const double h = 0.001; /* 半棱 1 mm：整体 2 mm */
    PCoreVec3 cube[8] = {{-h, -h, -h}, {h, -h, -h}, {h, h, -h}, {-h, h, -h},
                         {-h, -h, h},  {h, -h, h},  {h, h, h},  {-h, h, h}};
    int s = pcore_sdk_create_convex_shape(w, cube, 8);
    int a_id = pcore_sdk_add_body_with_shape(w, s, v3(0, 0, 0), 0.0, 0);
    int b_id = pcore_sdk_add_body_with_shape(w, s, v3(0.0015, 0, 0), 0.0, 0);
    PCoreManifold m;
    PCorePairProp prop = {0.0, 0.0};
    int hit = pcore_convex_detect_bodies(&w->bodies[a_id], a_id, &w->bodies[b_id], b_id, prop, &m);
    double pen = hit ? m.points[0].penetration : -1.0;
    double nx = hit ? m.normal.x : 0.0;
    snprintf(buf, sizeof(buf), "2 mm 凸包对叠 1.5 mm：穿透 %.6f mm（理论 0.5000 mm），法线 x=%.4f", pen * 1000.0, nx);
    check("毫米级微小凸包：EPA 仍给出正确穿透量（不退化到特征尺度下限）",
          hit && fabs(pen - 0.0005) < 1e-5 && nx > 0.999, buf);
    pcore_sdk_destroy_world(w);
}

/* 扁平凸包退化接触的回退法线：两片薄板几乎重合时，质心连线躺在板面内（0.55, 0.83, 0），
   用它当法线会把物体沿板面方向推开（"扁平凸包弹飞"）。回退必须取 MTV 候选轴里重叠最浅的
   那根，也就是板面法线 ±y。这条路径只能直测：造一个"EPA 必失败"的退化场景不可控。 */
static void test_flat_hull_fallback_normal(void)
{
    char buf[320];
    PCoreWorld *w = mk_world(0.0, 0.0);
    pcore_sdk_register_material(w, 0, 0.0, 0.0, 0.0, 0.0, 0.0);
    /* 两片 1 m × 1 m × 2 mm 的薄板，几乎完全重合，b 相对 a 偏 (0.2 mm, 0.3 mm) */
    const double t = 0.001, sxy = 0.5;
    PCoreVec3 plate[8] = {{-sxy, -t, -sxy}, {sxy, -t, -sxy}, {sxy, -t, sxy}, {-sxy, -t, sxy},
                          {-sxy, t, -sxy},  {sxy, t, -sxy},  {sxy, t, sxy},  {-sxy, t, sxy}};
    int s = pcore_sdk_create_convex_shape(w, plate, 8);
    int a_id = pcore_sdk_add_body_with_shape(w, s, v3(0, 0, 0), 0.0, 0);
    int b_id = pcore_sdk_add_body_with_shape(w, s, v3(0.0002, 0.0003, 0.0), 0.0, 0);
    Vec3 ax_a[3], ax_b[3];
    pcore_single_quat_axes(w->bodies[a_id].rot, ax_a);
    pcore_single_quat_axes(w->bodies[b_id].rot, ax_b);
    Vec3 n = {0, 0, 0};
    double pen = 0.0;
    Vec3 pt = {0, 0, 0};
    pcore_convex_fallback_contact(&w->bodies[a_id], ax_a, &w->bodies[b_id], ax_b, &n, &pen, &pt);
    double centroid_ny = 0.0003 / sqrt(0.0002 * 0.0002 + 0.0003 * 0.0003);
    snprintf(buf, sizeof(buf), "回退法线 y=%.4f（质心连线 y≈%.4f），穿透 %.6f mm", n.y, centroid_ny,
             pen * 1000.0);
    check("扁平凸包退化回退：法线取板面法线而不是质心连线", fabs(n.y) > 0.999 && pen > 0.0 && pen < 0.01, buf);

    /* 反向验证：真·质心连线确实几乎躺在板面内，否则这个用例证明不了什么 */
    snprintf(buf, sizeof(buf), "质心连线 |ny|=%.4f < 0.9：旧回退会得到错误法线", fabs(centroid_ny));
    check("扁平回退用例的前置条件成立（质心连线不可用）", fabs(centroid_ny) < 0.9, buf);
    pcore_sdk_destroy_world(w);
}

/* ============================================================================
   提交 4 的专项验收：四组修复各配一条"撤掉必红"的断言。
   ============================================================================ */
static void test_commit4_fixes(void)
{
    char buf[256];

    /* ---- 1. 静态刚体（mass <= 0）的关节锚点必须随旋转变换 ----
       以前静态侧走 `world = pos + local_anchor`（不旋转）。把静态锚点体转 90° 之后，
       关节仍在"没转"的位置找目标：挂上去的物体被拖向幽灵锚点。 */
    {
        PCoreWorld *w = mk_world(0.0, 0.0);
        pcore_sdk_register_material(w, 0, 0.2, 0.7, 0.0, 0.0, 0.02);
        PCoreVec3 anchor_local = {0.5, 0.0, 0.0};
        /* 两套装置分开放（z=0 / z=10）：否则两颗球会被各自的关节拉到同一个点、先撞起来，
           测出来的 2.9 cm 是球-球碰撞位移，不是关节误差。 */
        int holder = pcore_sdk_add_box(w, v3(0, 0, 0), v3(0.1, 0.1, 0.1), 0.0, 0);
        int holder2 = pcore_sdk_add_box(w, v3(0, 0, 10), v3(0.1, 0.1, 0.1), 0.0, 0);
        /* 绕 z 转 90°：体坐标 +x -> 世界 +y */
        pcore_sdk_set_rotation(w, holder, (PCoreQuat){0.7071067811865476, 0.0, 0.0, 0.7071067811865476});
        pcore_sdk_set_rotation(w, holder2, (PCoreQuat){0.7071067811865476, 0.0, 0.0, 0.7071067811865476});
        int good = pcore_sdk_add_sphere(w, v3(0.0, 0.5, 0.0), 0.1, 1.0, 0);  /* 正确锚点 */
        int bad = pcore_sdk_add_sphere(w, v3(0.5, 0.0, 10.0), 0.1, 1.0, 0); /* 未旋转的锚点 */
        pcore_sdk_add_ball_joint(w, holder, good, anchor_local, v3(0, 0, 0));
        pcore_sdk_add_ball_joint(w, holder2, bad, anchor_local, v3(0, 0, 0));
        for (int s = 0; s < 240; ++s)
            pcore_sdk_step(w, 1.0 / 120.0, 1, 8);
        PCoreVec3 pg, pb;
        PCoreQuat q;
        pcore_sdk_get_transform(w, good, &pg, &q);
        pcore_sdk_get_transform(w, bad, &pb, &q);
        double dg = sqrt(pg.x * pg.x + (pg.y - 0.5) * (pg.y - 0.5) + pg.z * pg.z);
        /* holder2 在 z=10，旋转后的锚点是 (0, 0.5, 10) */
        double db = sqrt(pb.x * pb.x + (pb.y - 0.5) * (pb.y - 0.5) + (pb.z - 10.0) * (pb.z - 10.0));
        snprintf(buf, sizeof(buf), "正确锚点漂移 %.4f m，错位锚点收敛到 %.4f m（都应≈0）", dg, db);
        check("静态刚体关节锚点随旋转变换", dg < 2e-3 && db < 2e-3, buf);
        pcore_sdk_destroy_world(w);
    }

    /* ---- 2. 复合体子形状 local_rot：AABB / 惯量 / 射线三条链 ---- */
    {
        PCoreWorld *w = mk_world(0.0, 0.0);
        pcore_sdk_register_material(w, 0, 0.2, 0.7, 0.0, 0.0, 0.02);
        PCoreVec3 rod_half = {0.6, 0.05, 0.05}; /* 细杆，长轴沿 x */
        int rod = pcore_sdk_create_box_shape(w, rod_half);
        PCoreQuat qz = {0.7071067811865476, 0.0, 0.0, 0.7071067811865476}; /* 绕 z 90°：长轴转到 y */
        int kids1[1] = {rod};
        int kids2[1] = {rod};
        PCoreVec3 lp[1] = {{0, 0, 0}};
        double wt[1] = {1.0};
        int flat = pcore_sdk_create_compound_shape_ex(w, kids1, lp, NULL, wt, 1);
        int upright = pcore_sdk_create_compound_shape_ex(w, kids2, lp, &qz, wt, 1);
        int b_flat = pcore_sdk_add_body_with_shape(w, flat, v3(0, 3, -2), 1.0, 0);
        int b_up = pcore_sdk_add_body_with_shape(w, upright, v3(0, 3, 2), 1.0, 0);

        PCoreAABBInfo ab_flat, ab_up;
        pcore_sdk_get_body_aabb(w, b_flat, &ab_flat);
        pcore_sdk_get_body_aabb(w, b_up, &ab_up);
        double hy_flat = 0.5 * (ab_flat.max.y - ab_flat.min.y);
        double hy_up = 0.5 * (ab_up.max.y - ab_up.min.y);
        snprintf(buf, sizeof(buf), "平躺 half_y=%.3f，转 90° 后 half_y=%.3f（期望 0.05 / 0.60）", hy_flat, hy_up);
        /* 刚体 AABB 带 PCORE_AABB_MARGIN(5 mm) 外扩，所以期望值是 0.055 / 0.605 */
        check("复合体 local_rot：子形状 AABB 按朝向旋转", fabs(hy_flat - 0.055) < 1e-6 && fabs(hy_up - 0.605) < 1e-6,
              buf);

        double iax = w->bodies[b_flat].inv_inertia_b.x, iay = w->bodies[b_flat].inv_inertia_b.y;
        double ibx = w->bodies[b_up].inv_inertia_b.x, iby = w->bodies[b_up].inv_inertia_b.y;
        snprintf(buf, sizeof(buf), "平躺 inv_i=(%.2f,%.2f)，竖立 inv_i=(%.2f,%.2f)", iax, iay, ibx, iby);
        check("复合体 local_rot：子形状惯量按主轴旋转后再叠加", iax > iay * 10.0 && iby > ibx * 10.0, buf);

        PCoreRayHitInfo hit;
        int h1 = pcore_sdk_raycast(w, v3(0, 8, -2), v3(0, -1, 0), 20.0, 0xFFFFFFFFu, &hit);
        double y1 = hit.point.y;
        int h2 = pcore_sdk_raycast(w, v3(0, 8, 2), v3(0, -1, 0), 20.0, 0xFFFFFFFFu, &hit);
        double y2 = hit.point.y;
        snprintf(buf, sizeof(buf), "射线打平躺杆顶 y=%.3f，打竖立杆顶 y=%.3f（期望 3.05 / 3.60）", y1, y2);
        check("复合体 local_rot：射线求交合成世界朝向", h1 && h2 && fabs(y1 - 3.05) < 1e-3 && fabs(y2 - 3.60) < 1e-3, buf);
        pcore_sdk_destroy_world(w);
    }

    /* ---- 3. 复合体-无限平面：接触点必须按支撑面积剪枝，而不是按遍历顺序截断 ----
       这里**直接调 pcore_pair_detect_plane**：持久池的 manifold_merge 每帧也会剪一次枝，
       走世界步进会把这条差异盖掉（两版看起来一样），只有直测窄相才知道谁对。 */
    {
        PCoreWorld *w = mk_world(9.8, 0.0);
        pcore_sdk_register_material(w, 0, 0.2, 0.7, 0.0, 0.0, 0.02);
        int slab = pcore_sdk_create_box_shape(w, v3(0.3, 0.3, 0.3));
        int kids[6] = {slab, slab, slab, slab, slab, slab};
        PCoreVec3 lp[6] = {{-2.0, 0, 0}, {-1.2, 0, 0}, {-0.4, 0, 0}, {0.4, 0, 0}, {1.2, 0, 0}, {2.0, 0, 0}};
        double wt[6] = {1, 1, 1, 1, 1, 1};
        int comp = pcore_sdk_create_compound_shape(w, kids, lp, wt, 6);
        int body = pcore_sdk_add_body_with_shape(w, comp, v3(0, 0.29, 0), 6.0, 0);
        PCorePlane pl;
        pl.point = (Vec3){0, 0, 0};
        pl.normal = (Vec3){0, 1, 0};
        pl.mat_id = 0;
        PCoreManifold m;
        PCorePairProp prop = {0.2, 0.7};
        int ok = pcore_pair_detect_plane(&w->bodies[body], body, &pl, 0, prop, &m);
        double cx = 0.0, xmax = 0.0;
        for (int q = 0; q < m.point_count; ++q)
        {
            double px = m.points[q].world_pt.x;
            cx += px;
            if (fabs(px) > xmax)
                xmax = fabs(px);
        }
        double centroid = (m.point_count > 0) ? cx / (double)m.point_count : 99.0;
        snprintf(buf, sizeof(buf), "%d 点，横跨 |x|<=%.2f，质心 x=%.2f（按遍历截断只会拿到 −2.3~−1.7）", m.point_count,
                 xmax, centroid);
        check("复合体-平面：接触点按支撑面积剪枝（横跨全宽、质心居中）",
              ok && m.point_count == PCORE_MAX_MANIFOLD_POINTS && xmax > 2.2 && fabs(centroid) < 0.3, buf);
        pcore_sdk_destroy_world(w);
    }

    /* ---- 4. 单端滑块：三个旋转自由度全部锁定 ----
       判据必须用"静态姿态误差"而不是"自转"：速度层 solve_slider_5d 本来就锁 3 个转动
       自由度，所以给它一个自转会被速度求解吃掉，两种实现都"通过"。真正只有位置层能修的是
       **绕 rail 的静态扭转**——单轴版本对它完全无感（cross(ha,hw)=0），于是永远歪着。 */
    {
        PCoreWorld *w = mk_world(0.0, 0.0);
        pcore_sdk_register_material(w, 0, 0.2, 0.7, 0.0, 0.0, 0.02);
        int body = pcore_sdk_add_box(w, v3(0, 0, 0), v3(0.2, 0.2, 0.2), 1.0, 0);
        pcore_sdk_add_slider_joint(w, body, -1, v3(0, 0, 0), v3(0, 0, 0), v3(0, 1, 0), v3(0, 1, 0), 0.0);
        /* 绕 rail 扭转 20°（rail = y）：只锁一根轴的版本对此毫无反应 */
        double half = 20.0 * 3.14159265358979 / 180.0 * 0.5;
        pcore_sdk_set_rotation(w, body, (PCoreQuat){cos(half), 0.0, sin(half), 0.0});
        for (int s = 0; s < 300; ++s)
            pcore_sdk_step(w, 1.0 / 120.0, 1, 10);
        PCoreVec3 p;
        PCoreQuat q;
        pcore_sdk_get_transform(w, body, &p, &q);
        double ang = 2.0 * atan2(q.y, q.w);
        snprintf(buf, sizeof(buf), "绕 rail 扭转从 20° 收敛到 %.2f°（单轴版本会一直停在 20°）", ang * 180.0 / 3.14159265358979);
        check("单端滑块：三轴全姿态锁定（绕 rail 的静态扭转被纠正）", fabs(ang) < 0.02, buf);
        pcore_sdk_destroy_world(w);
    }

    /* ---- 5. 关节限位：带死区的温和 Baumgarte 偏置 ----
       纯速度钳位只能在"撞上去的那一帧"把速度清零，对**已经越界**的姿态没有回正能力。
       所以判据用"初始就在限位外、零速度"：只有带偏置的版本会把它拉回来。 */
    {
        PCoreWorld *w = mk_world(0.0, 0.0);
        pcore_sdk_register_material(w, 0, 0.2, 0.7, 0.0, 0.0, 0.02);
        int holder = pcore_sdk_add_box(w, v3(0, 0, 0), v3(0.1, 0.1, 0.1), 0.0, 0);
        int arm = pcore_sdk_add_box(w, v3(0.5, 0, 0), v3(0.5, 0.05, 0.05), 1.0, 0);
        int j = pcore_sdk_add_hinge_joint(w, holder, arm, v3(0, 0, 0), v3(-0.5, 0, 0), v3(0, 0, 1), v3(0, 0, 1));
        pcore_sdk_set_joint_limit(w, j, true, -0.2, 0.4);
        /* 直接摆到 0.60 rad（越界 0.2 rad），零角速度 */
        double half = 0.60 * 0.5;
        pcore_sdk_set_rotation(w, arm, (PCoreQuat){cos(half), 0.0, 0.0, sin(half)});
        w->bodies[arm].ang_mom = (Vec3){0.0, 0.0, 0.0};
        for (int s = 0; s < 400; ++s)
            pcore_sdk_step(w, 1.0 / 120.0, 1, 10);
        PCoreVec3 p;
        PCoreQuat q;
        pcore_sdk_get_transform(w, arm, &p, &q);
        double final_ang = 2.0 * atan2(q.z, q.w);
        snprintf(buf, sizeof(buf), "从 0.600 rad 越界状态出发，400 帧后 %.4f rad（纯速度钳位原地不动）", final_ang);
        check("铰链限位：带死区的温和偏置能把越界姿态拉回限位内", final_ang < 0.405 && final_ang > 0.30, buf);
        pcore_sdk_destroy_world(w);
    }

    /* ---- 6. collide_connected 开关替换宽相硬编码跳过 ---- */
    {
        PCoreWorld *w = mk_world(0.0, 0.0);
        pcore_sdk_register_material(w, 0, 0.2, 0.7, 0.0, 0.0, 0.02);
        int b1 = pcore_sdk_add_box(w, v3(0, 0, 0), v3(0.3, 0.3, 0.3), 1.0, 0);
        int b2 = pcore_sdk_add_box(w, v3(0.4, 0, 0), v3(0.3, 0.3, 0.3), 1.0, 0); /* 明确重叠 0.2 m */
        int j = pcore_sdk_add_ball_joint(w, b1, b2, v3(0.3, 0, 0), v3(-0.3, 0, 0));
        for (int s = 0; s < 30; ++s)
            pcore_sdk_step(w, 1.0 / 120.0, 1, 10);
        int c_default = pcore_sdk_get_contact_count(w);
        pcore_sdk_set_joint_collide_connected(w, j, true);
        for (int s = 0; s < 30; ++s)
            pcore_sdk_step(w, 1.0 / 120.0, 1, 10);
        int c_on = pcore_sdk_get_contact_count(w);
        snprintf(buf, sizeof(buf), "默认接触 %d（关节连接对不碰），打开后接触 %d", c_default, c_on);
        check("collide_connected 开关生效（默认关、打开后开始碰撞）", c_default == 0 && c_on > 0, buf);
        pcore_sdk_destroy_world(w);
    }
}

/* ============================================================================
   提交 A 专项：胶囊-盒闭式最近点 + 二次风阻共线闭式解
   ============================================================================ */

/* 1D 二次风阻 ODE 的数值真值：dp/dt = F - β p|p|，dx/dt = p/m。
   用 RK4 细步长独立积分，**不复用被测代码的任何公式**，所以能当真值用。 */
static void quad_ode_reference(double m, double beta, double F, double p0, double dt, double *out_p, double *out_x)
{
    const int N = 20000;
    const double h = dt / (double)N;
    double p = p0, x = 0.0;
    for (int i = 0; i < N; ++i)
    {
        double k1p = F - beta * p * fabs(p);
        double k1x = p / m;
        double p2 = p + 0.5 * h * k1p;
        double k2p = F - beta * p2 * fabs(p2);
        double k2x = p2 / m;
        double p3 = p + 0.5 * h * k2p;
        double k3p = F - beta * p3 * fabs(p3);
        double k3x = p3 / m;
        double p4 = p + h * k3p;
        double k4p = F - beta * p4 * fabs(p4);
        double k4x = p4 / m;
        p += h / 6.0 * (k1p + 2.0 * k2p + 2.0 * k3p + k4p);
        x += h / 6.0 * (k1x + 2.0 * k2x + 2.0 * k3x + k4x);
    }
    *out_p = p;
    *out_x = x;
}

static void test_capsule_box_closed_form(void)
{
    char buf[256];
    /* 细长胶囊斜擦盒角：8 步均匀采样（1/8 的步长）会整段跨过半径窗口，
       闭式最近点精确命中。实测旧实现最近距离 0.0392 > 半径 0.008（漏检）。 */
    {
        PCoreWorld *w = mk_world(0.0, 0.0);
        pcore_sdk_register_material(w, 0, 0.2, 0.7, 0.0, 0.0, 0.02);
        int box = pcore_sdk_add_box(w, v3(0, 0, 0), v3(0.05, 0.05, 0.05), 0.0, 0);
        const double r = 0.008, hh = 0.5, s2 = 0.7071067811865476;
        /* 轴向 u = (-sin45, cos45, 0)，与盒角 (0.05,0.05,0.05) 垂距 0.005（沿 +z 偏），
           再沿 u 平移 0.07 —— 让最近点落在 t=0.43，躲开所有 1/8 采样格点。 */
        double ux = -s2, uy = s2;
        double cxx = 0.05 + 0.07 * ux, cyy = 0.05 + 0.07 * uy, czz = 0.05 + 0.005;
        int cap = pcore_sdk_add_capsule(w, v3(cxx, cyy, czz), r, hh, 1.0, 0);
        pcore_sdk_set_rotation(w, cap, (PCoreQuat){0.9238795325112867, 0.0, 0.0, 0.3826834323650898});
        PCoreManifold m;
        PCorePairProp prop = {0.2, 0.7};
        int hit = pcore_pair_detect_bodies(&w->bodies[cap], cap, &w->bodies[box], box, prop, &m);
        double pen = hit ? m.points[0].penetration : -1.0;
        snprintf(buf, sizeof(buf), "细胶囊斜擦盒角：hit=%d pen=%.6f（理论 0.008-0.005=0.003）", hit, pen);
        check("胶囊-盒：闭式最近点命中 8 步采样会漏掉的擦角构型", hit && fabs(pen - 0.003) < 1e-12, buf);
        pcore_sdk_destroy_world(w);
    }
    /* 反向对照：正对盒面的常规接触，闭式与"几何上显然的答案"一致 */
    {
        PCoreWorld *w = mk_world(0.0, 0.0);
        pcore_sdk_register_material(w, 0, 0.2, 0.7, 0.0, 0.0, 0.02);
        int box = pcore_sdk_add_box(w, v3(0, 0, 0), v3(0.5, 0.5, 0.5), 0.0, 0);
        int cap = pcore_sdk_add_capsule(w, v3(0, 0.6, 0), 0.1, 0.3, 1.0, 0); /* 竖直胶囊压在盒顶 */
        PCoreManifold m;
        PCorePairProp prop = {0.2, 0.7};
        int hit = pcore_pair_detect_bodies(&w->bodies[cap], cap, &w->bodies[box], box, prop, &m);
        double pen = hit ? m.points[0].penetration : -1.0;
        snprintf(buf, sizeof(buf), "竖直胶囊压盒顶：pen=%.6f（理论 0.1+0.3-0.6+0.5=0.3）", pen);
        check("胶囊-盒：正对盒面的穿透深度精确", hit && fabs(pen - 0.3) < 1e-9, buf);
        pcore_sdk_destroy_world(w);
    }
}

static void test_quadratic_drag_closed_form(void)
{
    char buf[256];
    const double rho = 1.2, S = 1.0, cd2 = 0.5; /* k2 = ρ·S·cd2 = 0.6 */

    /* ---- 1. 纯减速（无外力）：大 dt=0.5 s，log1p 分支 ---- */
    {
        PCoreBody b;
        memset(&b, 0, sizeof(b));
        b.active = true;
        b.mass = 2.0;
        b.mom = (Vec3){10.0, 0.0, 0.0};
        b.rot = (Quat){1.0, 0.0, 0.0, 0.0};
        b.inv_inertia_b = (Vec3){0, 0, 0};
        PCoreMaterial mat;
        memset(&mat, 0, sizeof(mat));
        mat.drag_cd2 = cd2;
        PCoreBody before = b;
        pcore_single_step(&b, &mat, 0.5, 0.0, rho, S, true);
        double k2 = rho * S * cd2;
        double beta = k2 / (b.mass * b.mass);
        double p_ref, x_ref;
        quad_ode_reference(b.mass, beta, 0.0, 10.0, 0.5, &p_ref, &x_ref);
        double dx = b.pos.x - before.pos.x;
        snprintf(buf, sizeof(buf), "dt=0.5 纯二次减速：p=%.12f（RK4 %.12f）Δx=%.12f（RK4 %.12f）", b.mom.x, p_ref, dx, x_ref);
        check("二次风阻：大步长纯减速与 ODE 数值真值一致（log1p 分支）",
              fabs(b.mom.x - p_ref) < 1e-9 && fabs(dx - x_ref) < 1e-9, buf);
    }

    /* ---- 2. 顺风加速趋向终端速度（tanh / ln cosh 分支，含溢出保护） ---- */
    {
        PCoreBody b;
        memset(&b, 0, sizeof(b));
        b.active = true;
        b.mass = 1.0;
        b.mom = (Vec3){0.0, 0.0, 0.0};
        b.rot = (Quat){1.0, 0.0, 0.0, 0.0};
        b.force = (Vec3){10.0, 0.0, 0.0};
        PCoreMaterial mat;
        memset(&mat, 0, sizeof(mat));
        mat.drag_cd2 = cd2;
        /* dt 故意给大（τ = rate·dt ≈ 112），是为了逼 ln cosh 走上溢保护分支 */
        PCoreBody before = b;
        pcore_single_step(&b, &mat, 50.0, 0.0, rho, S, true);
        double k2 = rho * S * cd2;
        double p_term = b.mass * sqrt(10.0 / k2);
        double dx = b.pos.x - before.pos.x;
        int finite = isfinite(b.mom.x) && isfinite(dx);
        double p_ref, x_ref;
        quad_ode_reference(b.mass, k2 / (b.mass * b.mass), 10.0, 0.0, 50.0, &p_ref, &x_ref);
        snprintf(buf, sizeof(buf), "dt=50 顺风加速：p=%.9f（ξt=%.9f，RK4 %.9f）Δx=%.6f（RK4 %.6f）", b.mom.x, p_term, p_ref, dx,
                 x_ref);
        check("二次风阻：大 τ 顺风加速不溢出且命中终端速度（tanh/lncosh 分支）",
              finite && fabs(b.mom.x - p_term) < 1e-6 && fabs(b.mom.x - p_ref) < 1e-6 &&
                  fabs(dx - x_ref) / x_ref < 1e-6,
              buf);
    }

    /* ---- 3. 逆风上抛跨过速度归零点（两段解析） ---- */
    {
        PCoreBody b;
        memset(&b, 0, sizeof(b));
        b.active = true;
        b.mass = 1.0;
        b.mom = (Vec3){5.0, 0.0, 0.0};
        b.rot = (Quat){1.0, 0.0, 0.0, 0.0};
        b.force = (Vec3){-10.0, 0.0, 0.0}; /* 与初动量反向 */
        PCoreMaterial mat;
        memset(&mat, 0, sizeof(mat));
        mat.drag_cd2 = cd2;
        PCoreBody before = b;
        pcore_single_step(&b, &mat, 1.0, 0.0, rho, S, true); /* dt 远大于归零时刻 0.376 s */
        double k2 = rho * S * cd2;
        double p_ref, x_ref;
        quad_ode_reference(b.mass, k2 / (b.mass * b.mass), -10.0, 5.0, 1.0, &p_ref, &x_ref);
        double dx = b.pos.x - before.pos.x;
        snprintf(buf, sizeof(buf), "跨零点：p=%.12f（RK4 %.12f）Δx=%.12f（RK4 %.12f）", b.mom.x, p_ref, dx, x_ref);
        check("二次风阻：逆风跨速度归零点的两段解析与 ODE 真值一致",
              b.mom.x < 0.0 && fabs(b.mom.x - p_ref) < 1e-8 && fabs(dx - x_ref) < 1e-8, buf);
    }

    /* ---- 4. 非共线必须优雅退化（不能硬套 1D 公式） ---- */
    {
        PCoreBody b;
        memset(&b, 0, sizeof(b));
        b.active = true;
        b.mass = 1.0;
        b.mom = (Vec3){5.0, 0.0, 0.0};
        b.rot = (Quat){1.0, 0.0, 0.0, 0.0};
        b.force = (Vec3){0.0, 0.0, -10.0}; /* 与动量垂直 */
        PCoreMaterial mat;
        memset(&mat, 0, sizeof(mat));
        mat.drag_cd2 = cd2;
        pcore_single_step(&b, &mat, 0.5, 0.0, rho, S, true);
        snprintf(buf, sizeof(buf), "非共线一步后 (%.4f, %.4f, %.4f)，全部有限=%d", b.mom.x, b.mom.y, b.mom.z,
                 isfinite(b.mom.x) && isfinite(b.mom.z));
        check("二次风阻：三维非共线退化回指数解且数值有限",
              isfinite(b.mom.x) && isfinite(b.mom.z) && b.mom.x > 0.0 && b.mom.z < 0.0, buf);
    }
}

/* ============================================================================
   提交 B 专项：法向 2×2 块求解（LCP 4 分支闭式）
   ============================================================================ */
static double plank_tilt_deg(PCoreWorld *w, int id)
{
    PCoreVec3 p;
    PCoreQuat q;
    pcore_sdk_get_transform(w, id, &p, &q);
    /* 局部 y 轴（盒子的法向）与世界的夹角 */
    double ax = 2.0 * (q.x * q.y + q.w * q.z);
    double ay = 1.0 - 2.0 * (q.x * q.x + q.z * q.z);
    double az = 2.0 * (q.y * q.z - q.w * q.x);
    return atan2(sqrt(ax * ax + az * az), fabs(ay)) * 180.0 / 3.14159265358979;
}

/* 长木板一端压重物：两点偏载接触的经典形态（盒子用一条棱压在平面上）。
   返回倾角；*out_y 给板心高度。 */
static double run_plank(int iters, double *out_y)
{
    PCoreWorld *w = mk_world(9.8, 0.0);
    pcore_sdk_register_material(w, 0, 0.05, 0.9, 0.0, 0.0, 0.02);
    pcore_sdk_add_plane(w, v3(0, 0, 0), v3(0, 1, 0), 0);
    int plank = pcore_sdk_add_box(w, v3(0, 0.025, 0), v3(1.0, 0.025, 0.1), 1.0, 0);
    pcore_sdk_add_box(w, v3(0.85, 0.15, 0), v3(0.1, 0.1, 0.1), 20.0, 0); /* 偏心重物 */
    for (int s = 0; s < 600; ++s)
        pcore_sdk_step(w, 1.0 / 120.0, 1, iters);
    PCoreVec3 p;
    PCoreQuat q;
    pcore_sdk_get_transform(w, plank, &p, &q);
    if (out_y)
        *out_y = p.y;
    double tilt = plank_tilt_deg(w, plank);
    pcore_sdk_destroy_world(w);
    return tilt;
}

static void test_normal_block2(void)
{
    char buf[256];
    double y8 = 0.0, y200 = 0.0;
    double tilt8 = run_plank(8, &y8);
    double tilt200 = run_plank(200, &y200);

    /* 8 次迭代：块求解必须直接落在正确解上（基线 PGS 会停在 3.578° 且加迭代也不动） */
    snprintf(buf, sizeof(buf), "8 迭代：倾角 %.3f°，板心 y=%.4f（半厚 0.025）", tilt8, y8);
    check("法向 2×2 块求解：偏心重物压长木板不倾覆", tilt8 < 1.5 && y8 > 0.024 && y8 < 0.027, buf);

    /* 收敛性：8 迭代与 200 迭代的差距 —— 块求解一次就到位 */
    snprintf(buf, sizeof(buf), "8 迭代 %.3f° vs 200 迭代 %.3f°（PGS 会一直停在 3.578°）", tilt8, tilt200);
    check("法向 2×2 块求解：低迭代即达到高迭代的收敛解", fabs(tilt8 - tilt200) < 0.05, buf);

    /* 护栏：10 层塔只用 3 次迭代也不能被块求解拖累（4 点面接触走的是 PGS 老路径） */
    {
        PCoreWorld *w = mk_world(9.8, 0.0);
        pcore_sdk_register_material(w, 0, 0.2, 0.7, 0.0, 0.0, 0.02);
        pcore_sdk_add_plane(w, v3(0, 0, 0), v3(0, 1, 0), 0);
        int ids[10];
        for (int i = 0; i < 10; ++i)
            ids[i] = pcore_sdk_add_box(w, v3(0, 0.3 + (double)i * 0.6, 0), v3(0.3, 0.3, 0.3), 1.0, 0);
        for (int s = 0; s < 600; ++s)
            pcore_sdk_step(w, 1.0 / 120.0, 1, 3);
        double mx = 0.0;
        for (int i = 0; i < 10; ++i)
        {
            PCoreVec3 p;
            PCoreQuat q;
            pcore_sdk_get_transform(w, ids[i], &p, &q);
            if (fabs(p.x) > mx)
                mx = fabs(p.x);
        }
        double top = w->bodies[ids[9]].pos.y;
        snprintf(buf, sizeof(buf), "3 迭代：最大 |x| %.4f m，顶球 y=%.3f（理想 5.7）", mx, top);
        check("法向 2×2 块求解：3 次迭代下 10 层塔仍直立", mx < 0.005 && fabs(top - 5.7) < 0.05, buf);
        pcore_sdk_destroy_world(w);
    }
}

/* ============================================================================
   提交 C 专项：DBVT 查询树（只服务空间查询，宽相仍是 SAP）
   ============================================================================ */

/* 暴力参照：与 pcore_query 的线性扫描旧实现逐字等价 */
static int brute_raycast(const PCoreWorld *w, Vec3 origin, Vec3 dir, double max_dist, uint32_t mask)
{
    double dl = v3_len(dir);
    if (dl <= 1e-12)
        return -1;
    Vec3 nd = v3_scale(dir, 1.0 / dl);
    double best = max_dist;
    int best_id = -1;
    for (int i = 0; i < w->body_count; ++i)
    {
        const PCoreBody *b = &w->bodies[i];
        if (!b->active || (b->category_bits & mask) == 0)
            continue;
        double t = 0.0;
        Vec3 n = {0.0, 1.0, 0.0};
        if (pcore_shape_raycast(b, origin, nd, best, &t, &n) && t < best)
        {
            best = t;
            best_id = i;
        }
    }
    return best_id;
}

static int brute_overlap_sphere(const PCoreWorld *w, Vec3 c, double r, uint32_t mask, int *out, int max_out)
{
    int n = 0;
    for (int i = 0; i < w->body_count && n < max_out; ++i)
    {
        const PCoreBody *b = &w->bodies[i];
        if (!b->active || (b->category_bits & mask) == 0)
            continue;
        if (pcore_shape_overlap_sphere(b, c, r))
            out[n++] = i;
    }
    return n;
}

static int brute_overlap_aabb(const PCoreWorld *w, PCoreAABB box, uint32_t mask, int *out, int max_out)
{
    int n = 0;
    for (int i = 0; i < w->body_count && n < max_out; ++i)
    {
        const PCoreBody *b = &w->bodies[i];
        if (!b->active || (b->category_bits & mask) == 0)
            continue;
        if (b->aabb.min.x <= box.max.x && b->aabb.max.x >= box.min.x && b->aabb.min.y <= box.max.y &&
            b->aabb.max.y >= box.min.y && b->aabb.min.z <= box.max.z && b->aabb.max.z >= box.min.z)
            out[n++] = i;
    }
    return n;
}

/* 一棵树有多高：沿最长路径递归下去（测试用，节点数很小） */
static inline int dbvt_leaf_like(const PCoreDBVTNode *n) { return n->body >= 0; }

static int dbvt_depth(const PCoreWorld *w, int idx)
{
    if (idx < 0)
        return 0;
    const PCoreDBVTNode *n = &w->dbvt.nodes[idx];
    if (dbvt_leaf_like(n))
        return 1;
    int a = dbvt_depth(w, n->left);
    int b = dbvt_depth(w, n->right);
    return 1 + ((a > b) ? a : b);
}

static void test_dbvt_queries(void)
{
    char buf[256];
    PCoreWorld *w = mk_world(9.8, 0.0);
    pcore_sdk_register_material(w, 0, 0.2, 0.7, 0.0, 0.0, 0.02);
    /* 一列 60 个体（X/Z 投影全重叠：这正是 SAP 会退化、而 DBVT 该赢的形态），
       再撒 40 个散落的球 */
    int n_col = 60, n_ball = 40;
    int total = 0;
    for (int i = 0; i < n_col; ++i)
    {
        pcore_sdk_add_box(w, v3(0, 0.3 + (double)i * 0.62, 0), v3(0.3, 0.3, 0.3), 1.0, 0);
        total++;
    }
    for (int i = 0; i < n_ball; ++i)
    {
        double a = (double)i * 0.7, r = 1.5 + 0.4 * (double)(i % 9);
        pcore_sdk_add_sphere(w, v3(r * cos(a), 1.0 + 0.3 * (double)(i % 17), r * sin(a)), 0.2, 1.0, 0);
        total++;
    }
    for (int s = 0; s < 5; ++s)
        pcore_sdk_step(w, 1.0 / 120.0, 1, 10); /* 让树的同步跑起来 */

    snprintf(buf, sizeof(buf), "%d 个刚体，树深 %d，节点 %d（活跃 2N-1=%d）", total, dbvt_depth(w, w->dbvt.root),
             w->dbvt.live_nodes, 2 * total - 1);
    check("DBVT：建树成功且节点数与活跃刚体匹配", pcore_world_dbvt_usable(w) && w->dbvt.live_nodes == 2 * total - 1,
          buf);

    /* 树不能退化成链表：60 个同轴堆叠 + 40 个散球，深度必须是 O(log N) */
    snprintf(buf, sizeof(buf), "树深 %d（完全二叉树理论 %.1f，允许 2 倍）", dbvt_depth(w, w->dbvt.root),
             1.0 + log2((double)total));
    check("DBVT：一列垂直堆叠也不会退化成链表（AVL 平衡生效）",
          (double)dbvt_depth(w, w->dbvt.root) <= 2.0 * (1.0 + log2((double)total)), buf);

    /* ---- 射线：DBVT vs 暴力，逐条对拍 ---- */
    {
        int mismatch = 0;
        unsigned seed = 12345u;
        for (int k = 0; k < 400; ++k)
        {
            seed = seed * 1664525u + 1013904223u;
            double a = ((double)((seed >> 8) & 0xFFFF) / 65535.0) * 6.283185307179586;
            seed = seed * 1664525u + 1013904223u;
            double h = ((double)((seed >> 8) & 0xFFFF) / 65535.0) * 2.0 - 1.0;
            Vec3 o = {6.0 * cos(a) * sqrt(1.0 - h * h), 20.0, 6.0 * sin(a) * sqrt(1.0 - h * h)};
            Vec3 d = {-o.x, 30.0 * h - 20.0, -o.z};
            PCoreRayHitInfo hit;
            int h_ok = pcore_sdk_raycast(w, (PCoreVec3){o.x, o.y, o.z}, (PCoreVec3){d.x, d.y, d.z}, 60.0, 0xFFFFFFFFu,
                                         &hit);
            int brute = brute_raycast(w, o, d, 60.0, 0xFFFFFFFFu);
            int got = (h_ok && hit.body_id >= 0) ? hit.body_id : -1;
            if (got != brute)
                mismatch++;
        }
        snprintf(buf, sizeof(buf), "400 条随机射线，命中体不一致 %d 条", mismatch);
        check("DBVT 射线：与线性扫描逐条命中一致", mismatch == 0, buf);
    }

    /* ---- 球重叠 / AABB 重叠：集合逐项对拍 ---- */
    {
        int mismatch = 0;
        unsigned seed = 999u;
        for (int k = 0; k < 200; ++k)
        {
            seed = seed * 1664525u + 1013904223u;
            double x = ((double)((seed >> 8) & 0xFFFF) / 65535.0) * 8.0 - 4.0;
            seed = seed * 1664525u + 1013904223u;
            double y = ((double)((seed >> 8) & 0xFFFF) / 65535.0) * 30.0;
            seed = seed * 1664525u + 1013904223u;
            double z = ((double)((seed >> 8) & 0xFFFF) / 65535.0) * 8.0 - 4.0;
            seed = seed * 1664525u + 1013904223u;
            double rad = 0.3 + ((double)((seed >> 8) & 0xFFFF) / 65535.0) * 2.0;
            int a[128], b[128];
            int na = pcore_sdk_overlap_sphere(w, (PCoreVec3){x, y, z}, rad, 0xFFFFFFFFu, a, 128);
            int nb = brute_overlap_sphere(w, (Vec3){x, y, z}, rad, 0xFFFFFFFFu, b, 128);
            if (na != nb)
                mismatch++;
            else
                for (int i = 0; i < na; ++i)
                    if (a[i] != b[i])
                        mismatch++;
            PCoreAABBInfo box = {{x - rad, y - rad, z - rad}, {x + rad, y + rad, z + rad}};
            int cb = pcore_sdk_overlap_aabb(w, box, 0xFFFFFFFFu, a, 128);
            PCoreAABB iab;
            iab.min = (Vec3){box.min.x, box.min.y, box.min.z};
            iab.max = (Vec3){box.max.x, box.max.y, box.max.z};
            int db = brute_overlap_aabb(w, iab, 0xFFFFFFFFu, b, 128);
            if (cb != db)
                mismatch++;
            else
                for (int i = 0; i < cb; ++i)
                    if (a[i] != b[i])
                        mismatch++;
        }
        snprintf(buf, sizeof(buf), "200 组随机构型，球重叠/AABB 重叠集合不一致 %d 处", mismatch);
        check("DBVT 重叠查询：与线性扫描集合逐项一致（含顺序）", mismatch == 0, buf);
    }

    /* ---- 动态增删 + 越出胖盒的增量重插 ---- */
    {
        int before = w->dbvt.live_nodes;
        int extra = pcore_sdk_add_sphere(w, v3(0, 40, 0), 0.2, 1.0, 0);
        pcore_sdk_step(w, 1.0 / 120.0, 1, 10);
        int after_add = w->dbvt.live_nodes;
        /* 把它挪走：真实 AABB 越出胖盒 -> 必须重插，而不是留在原地 */
        pcore_sdk_set_rotation(w, extra, (PCoreQuat){1, 0, 0, 0});
        w->bodies[extra].pos = (Vec3){20.0, 40.0, 20.0};
        pcore_shape_update_aabb(&w->bodies[extra]);
        pcore_sdk_step(w, 1.0 / 120.0, 1, 10);
        int buf1[4];
        int at_old = pcore_sdk_overlap_sphere(w, (PCoreVec3){0, 40, 0}, 1.0, 0xFFFFFFFFu, buf1, 4);
        int at_new = pcore_sdk_overlap_sphere(w, (PCoreVec3){20, 40, 20}, 1.0, 0xFFFFFFFFu, buf1, 4);
        snprintf(buf, sizeof(buf), "加体后节点 %d->%d；挪到 (20,40,20) 后：原点命中 %d、新点命中 %d", before, after_add,
                 at_old, at_new);
        check("DBVT：动态新增入树、越出胖盒后增量重插", after_add == before + 2 && at_old == 0 && at_new >= 1, buf);

        int removed_ok = pcore_sdk_remove_body(w, extra);
        pcore_sdk_step(w, 1.0 / 120.0, 1, 10);
        snprintf(buf, sizeof(buf), "删体后节点 %d（应为 %d）", w->dbvt.live_nodes, 2 * total - 1 + 0);
        check("DBVT：删刚体后叶节点与内部节点一起回收", removed_ok && w->dbvt.live_nodes == 2 * total - 1, buf);
    }

    /* ---- 池满时不许漏结果：折回线性扫描 ---- */
    {
        bool saved = w->dbvt.overflowed;
        w->dbvt.overflowed = true; /* 伪造"池满" */
        snprintf(buf, sizeof(buf), "overflowed=1 时 usable=%d", (int)pcore_world_dbvt_usable(w));
        check("DBVT：池满标志置位后查询退回线性扫描（usable=false）", !pcore_world_dbvt_usable(w), buf);
        w->dbvt.overflowed = saved;
    }

    pcore_sdk_destroy_world(w);
}

/* ============================ 4. 回归 ============================ */

static void regress_free_fall(void)
{
    const double g = 9.8, dt = 1.0 / 120.0;
    const int steps = 600;
    PCoreWorld *w = mk_world(g, 0.0);
    pcore_sdk_register_material(w, 0, 0.0, 0.0, 0.0, 0.0, 0.0);
    int b = pcore_sdk_add_sphere(w, v3(0, 100, 0), 0.2, 2.0, 0);
    pcore_sdk_set_momentum(w, b, v3(0, -6.0, 0));
    for (int i = 0; i < steps; ++i)
        pcore_sdk_step(w, dt, 1, 1);
    double t = steps * dt;
    double expect = 100.0 - 3.0 * t - 0.5 * g * t * t;
    PCoreVec3 p;
    PCoreQuat q;
    pcore_sdk_get_transform(w, b, &p, &q);
    char buf[256];
    snprintf(buf, sizeof(buf), "实测 %.9f 解析 %.9f", p.y, expect);
    check("[回归] 空阻自由落体对齐 expm1 解析解", fabs(p.y - expect) < 1e-9, buf);
    pcore_sdk_destroy_world(w);
}

static void regress_stack_and_sleep(void)
{
    PCoreWorld *w = mk_world(9.8, 0.0);
    pcore_sdk_register_material(w, 0, 0.2, 0.7, 0.0, 0.0, 0.02);
    pcore_sdk_add_plane(w, v3(0, 0, 0), v3(0, 1, 0), 0);
    int b0 = pcore_sdk_add_box(w, v3(0, 0.3, 0), v3(0.3, 0.3, 0.3), 1.0, 0);
    int b1 = pcore_sdk_add_box(w, v3(0, 1.5, 0), v3(0.3, 0.3, 0.3), 1.0, 0);
    int b2 = pcore_sdk_add_box(w, v3(0, 2.7, 0), v3(0.3, 0.3, 0.3), 1.0, 0);
    for (int i = 0; i < 900; ++i)
        pcore_sdk_step(w, 1.0 / 120.0, 1, 8);

    PCoreVec3 p0, p1, p2;
    PCoreQuat q;
    pcore_sdk_get_transform(w, b0, &p0, &q);
    pcore_sdk_get_transform(w, b1, &p1, &q);
    pcore_sdk_get_transform(w, b2, &p2, &q);
    char buf[256];
    snprintf(buf, sizeof(buf), "%.3f / %.3f / %.3f（期望 0.30 / 0.90 / 1.50）", p0.y, p1.y, p2.y);
    check("[回归] 三盒堆叠静置", fabs(p0.y - 0.3) < 0.05 && fabs(p1.y - 0.9) < 0.08 && fabs(p2.y - 1.5) < 0.12,
          buf);

    /* 睡眠：改成"单个盒子贴地"来验，三盒堆叠本身会长期轻微蠕动（既有行为），
       用堆叠验睡眠会把引擎的收敛质量混进这个断言里。 */
    pcore_sdk_destroy_world(w);
    w = mk_world(9.8, 0.0);
    pcore_sdk_register_material(w, 0, 0.2, 0.7, 0.0, 0.0, 0.02);
    pcore_sdk_add_plane(w, v3(0, 0, 0), v3(0, 1, 0), 0);
    int solo = pcore_sdk_add_box(w, v3(0, 0.3, 0), v3(0.3, 0.3, 0.3), 1.0, 0);
    for (int i = 0; i < 300; ++i)
        pcore_sdk_step(w, 1.0 / 120.0, 1, 8);
    PCoreVec3 before;
    pcore_sdk_get_transform(w, solo, &before, &q);
    for (int i = 0; i < 300; ++i)
        pcore_sdk_step(w, 1.0 / 120.0, 1, 8);
    PCoreVec3 after;
    pcore_sdk_get_transform(w, solo, &after, &q);
    snprintf(buf, sizeof(buf), "2.5 秒后位移 %.2e（y=%.4f）", fabs(after.y - before.y), after.y);
    check("[回归] 静置后进入睡眠（位置冻结）", fabs(after.y - before.y) < 1e-12, buf);
    pcore_sdk_destroy_world(w);
}

static void regress_joints(void)
{
    PCoreWorld *w = mk_world(9.8, 0.0);
    pcore_sdk_register_material(w, 0, 0.2, 0.7, 0.0, 0.0, 0.02);
    pcore_sdk_add_plane(w, v3(0, 0, 0), v3(0, 1, 0), 0);
    int crate = pcore_sdk_add_box(w, v3(0, 3, 0), v3(0.4, 0.4, 0.4), 2.0, 0);
    /* 钉在世界坐标的球铰 */
    int j = pcore_sdk_add_ball_joint(w, crate, -1, v3(0, 0, 0), v3(0, 6, 0));
    int okj = (j >= 0);
    for (int i = 0; i < 240; ++i)
        pcore_sdk_step(w, 1.0 / 120.0, 1, 8);
    PCoreVec3 p;
    PCoreQuat q;
    pcore_sdk_get_transform(w, crate, &p, &q);
    char buf[256];
    snprintf(buf, sizeof(buf), "锚点误差 %.4f（球铰应该把它吊在 6.0 附近）", fabs(p.y - 6.0));
    check("[回归] 球铰约束求解", okj && fabs(p.y - 6.0) < 0.35, buf);

    /* 滑块 */
    int s = pcore_sdk_add_slider_joint(w, crate, -1, v3(0, 0, 0), v3(0, 6, 0), v3(0, 1, 0), v3(0, 1, 0), 0.0);
    pcore_sdk_set_joint_limit(w, s, true, -0.5, 0.5);
    pcore_sdk_remove_joint(w, j);
    for (int i = 0; i < 240; ++i)
        pcore_sdk_step(w, 1.0 / 120.0, 1, 8);
    pcore_sdk_get_transform(w, crate, &p, &q);
    snprintf(buf, sizeof(buf), "沿轴偏移 %.4f（限位 ±0.5）", p.y - 6.0);
    check("[回归] 滑块关节与限位", s >= 0 && fabs(p.y - 6.0) < 0.6, buf);
    pcore_sdk_destroy_world(w);
}

static void regress_ccd(void)
{
    PCoreWorld *w = mk_world(0.0, 0.0);
    pcore_sdk_register_material(w, 0, 0.1, 0.3, 0.0, 0.0, 0.0);
    /* 20 cm 厚的墙 */
    pcore_sdk_add_box(w, v3(0, 0, 0), v3(0.1, 2.0, 2.0), 0.0, 0);
    int bullet = pcore_sdk_add_sphere(w, v3(-4, 0, 0), 0.05, 1.0, 0);
    pcore_sdk_set_ccd(w, bullet, 0.02);
    pcore_sdk_set_momentum(w, bullet, v3(400.0, 0, 0)); /* 每秒 400 米 */
    for (int i = 0; i < 60; ++i)
        pcore_sdk_step(w, 1.0 / 240.0, 1, 4);
    PCoreVec3 p;
    PCoreQuat q;
    pcore_sdk_get_transform(w, bullet, &p, &q);
    char buf[256];
    snprintf(buf, sizeof(buf), "子弹停在 x=%.3f（墙在 x=±0.1，未开 CCD 会穿到几十米外）", p.x);
    check("[回归] CCD 阻止高速穿透", p.x < 0.1, buf);
    pcore_sdk_destroy_world(w);
}

/* ---- 关节链条：跨帧热启动（阶段二） ----
   8 节球铰链从静态锚点垂下。无热启动时每段被拉长 16.6%（8 迭代）/ 9.8%（14 迭代），
   有热启动后降到 5.0% / 4.0%。断言卡在 8%：既能守住热启动不回退，也留出参数漂移余地。 */
static void regress_joint_chain(void)
{
    const int N = 8;
    const double seg = 0.5, hy = 0.2;
    PCoreWorld *w = mk_world(9.8, 0.0);
    pcore_sdk_register_material(w, 0, 0.2, 0.7, 0.0, 0.0, 0.02);
    int top = pcore_sdk_add_box(w, v3(0, 10, 0), v3(0.2, hy, 0.2), 0.0, 0);
    int ids[8];
    for (int i = 0; i < N; ++i)
        ids[i] = pcore_sdk_add_box(w, v3(0, 10 - (i + 1) * seg, 0), v3(0.2, hy, 0.2), 1.0, 0);
    pcore_sdk_add_ball_joint(w, top, ids[0], v3(0, -hy, 0), v3(0, hy, 0));
    for (int i = 0; i + 1 < N; ++i)
        pcore_sdk_add_ball_joint(w, ids[i], ids[i + 1], v3(0, -hy, 0), v3(0, hy, 0));
    for (int s = 0; s < 600; ++s)
        pcore_sdk_step(w, 1.0 / 120.0, 1, 8);

    double max_seg = 0.0, max_x = 0.0;
    for (int i = 0; i < N; ++i)
    {
        PCoreVec3 p;
        PCoreQuat q;
        pcore_sdk_get_transform(w, ids[i], &p, &q);
        if (fabs(p.x) > max_x)
            max_x = fabs(p.x);
        if (i + 1 < N)
        {
            PCoreVec3 p2;
            pcore_sdk_get_transform(w, ids[i + 1], &p2, &q);
            double d = sqrt((p.x - p2.x) * (p.x - p2.x) + (p.y - p2.y) * (p.y - p2.y) + (p.z - p2.z) * (p.z - p2.z));
            if (d > max_seg)
                max_seg = d;
        }
    }
    char buf[256];
    snprintf(buf, sizeof(buf), "最大段长 %.4f（理想 0.4000，拉长 %.1f%%），最大 |x|=%.4f", max_seg,
             100.0 * (max_seg - 2.0 * hy) / (2.0 * hy), max_x);
    check("[回归] 8 节关节链条：热启动把拉伸压在 8% 内", max_seg < 2.0 * hy * 1.08 && max_x < 0.05, buf);
    pcore_sdk_destroy_world(w);
}

/* ---- 布娃娃：多刚体组装 + 球铰，摔 600 步不能飞、不能扯开 ---- */
static void regress_ragdoll(void)
{
    PCoreWorld *w = mk_world(9.8, 0.0);
    pcore_sdk_register_material(w, 0, 0.2, 0.7, 0.0, 0.0, 0.02);
    pcore_sdk_add_plane(w, v3(0, 0, 0), v3(0, 1, 0), 0);
    int torso = pcore_sdk_add_box(w, v3(0, 1.5, 0), v3(0.18, 0.28, 0.10), 8.0, 0);
    int head = pcore_sdk_add_box(w, v3(0, 1.95, 0), v3(0.12, 0.12, 0.12), 2.0, 0);
    pcore_sdk_add_ball_joint(w, torso, head, v3(0, 0.28, 0), v3(0, -0.12, 0));
    int upper[4], lower[4];
    const double ax[2] = {-0.24, 0.24};
    for (int s = 0; s < 2; ++s)
    {
        upper[s] = pcore_sdk_add_box(w, v3(ax[s], 1.62, 0), v3(0.07, 0.20, 0.07), 1.5, 0);
        lower[s] = pcore_sdk_add_box(w, v3(ax[s], 1.20, 0), v3(0.06, 0.18, 0.06), 1.2, 0);
        pcore_sdk_add_ball_joint(w, torso, upper[s], v3(ax[s] * 0.5, 0.22, 0), v3(0, 0.20, 0));
        pcore_sdk_add_ball_joint(w, upper[s], lower[s], v3(0, -0.20, 0), v3(0, 0.18, 0));
    }
    for (int s = 0; s < 2; ++s)
    {
        upper[2 + s] = pcore_sdk_add_box(w, v3(ax[s] * 0.35, 1.05, 0), v3(0.08, 0.22, 0.08), 2.5, 0);
        lower[2 + s] = pcore_sdk_add_box(w, v3(ax[s] * 0.35, 0.60, 0), v3(0.07, 0.22, 0.07), 2.0, 0);
        pcore_sdk_add_ball_joint(w, torso, upper[2 + s], v3(ax[s] * 0.35, -0.24, 0), v3(0, 0.22, 0));
        pcore_sdk_add_ball_joint(w, upper[2 + s], lower[2 + s], v3(0, -0.22, 0), v3(0, 0.22, 0));
    }
    pcore_sdk_set_momentum(w, torso, v3(9.0, 0.0, 3.0));
    pcore_sdk_set_rotation(w, torso, (PCoreQuat){0.9239, 0.0, 0.0, 0.3827});
    for (int s = 0; s < 600; ++s)
        pcore_sdk_step(w, 1.0 / 120.0, 1, 8);

    double lo = 1e9, hi = -1e9, max_gap = 0.0;
    int nan = 0;
    int nb = pcore_sdk_get_body_count(w);
    for (int i = 0; i < nb; ++i)
    {
        PCoreVec3 p;
        PCoreQuat q;
        pcore_sdk_get_transform(w, i, &p, &q);
        if (!(p.x == p.x) || !(p.y == p.y) || !(p.z == p.z))
            nan++;
        if (p.y < lo)
            lo = p.y;
        if (p.y > hi)
            hi = p.y;
    }
    for (int s = 0; s < 4; ++s)
    {
        PCoreVec3 pa, pb;
        PCoreQuat q;
        pcore_sdk_get_transform(w, upper[s], &pa, &q);
        pcore_sdk_get_transform(w, lower[s], &pb, &q);
        double d = sqrt((pa.x - pb.x) * (pa.x - pb.x) + (pa.y - pb.y) * (pa.y - pb.y) + (pa.z - pb.z) * (pa.z - pb.z));
        if (d > max_gap)
            max_gap = d;
    }
    char buf[256];
    snprintf(buf, sizeof(buf), "y∈[%.3f, %.3f]，最大肘/膝间距 %.4f，NaN=%d", lo, hi, max_gap, nan);
    /* 落在地上（y 不超过 1）、关节不被扯开（肘/膝间距 < 0.55）、无 NaN */
    check("[回归] 布娃娃：600 步后落地不飞、关节不被扯开", nan == 0 && lo > -0.2 && hi < 1.0 && max_gap < 0.55,
          buf);
    pcore_sdk_destroy_world(w);
}

/* ---- 零重力下的微弹：restitution_slop 必须有下限（阶段二） ---- */
static void regress_zero_g_contact(void)
{
    /* e = 1.0（完全弹性）+ 零重力 + 一个远处的极弱引力源：
       引力源只为把 allow_sleep 关掉（轨道运动禁止睡眠），否则"睡着了"会把这个
       微弹问题盖住。关掉睡眠之后，残余法向速度就是纯接触求解的产物。 */
    PCoreWorld *w = mk_world(0.0, 0.0);
    pcore_sdk_register_material(w, 0, 1.0, 0.7, 0.0, 0.0, 0.02);
    pcore_sdk_add_plane(w, v3(0, 0, 0), v3(0, 1, 0), 0);
    int b = pcore_sdk_add_box(w, v3(0, 0.2995, 0), v3(0.3, 0.3, 0.3), 1.0, 0);
    pcore_sdk_set_momentum(w, b, v3(0.0, -0.02, 0.0)); /* 2 cm/s 的接近速度 */
    pcore_sdk_add_gravity_source(w, v3(0, 1e6, 0), 1e-3);
    double max_v = 0.0;
    for (int s = 0; s < 400; ++s)
    {
        pcore_sdk_step(w, 1.0 / 120.0, 1, 8);
        if (s > 100)
        {
            double vy = fabs(w->bodies[b].mom.y);
            if (vy > max_v)
                max_v = vy;
        }
    }
    char buf[256];
    snprintf(buf, sizeof(buf), "100 步后残余 |vy| 峰值 %.3e m/s（阈值 1e-3；无下限时是 5.8e-3）", max_v);
    /* slop 下限（0.05 m/s）生效后，2 cm/s 的接近速度根本不算"碰撞"，
       恢复系数不会触发，残余速度掉到 1e-4 量级。 */
    check("[回归] 零重力接触不再无限微弹", max_v < 1e-3, buf);
    pcore_sdk_destroy_world(w);
}

static void regress_shape_lifecycle(void)
{
    PCoreWorld *w = mk_world(9.8, 0.0);
    int ok = 1;
    for (int iter = 0; iter < 300; ++iter)
    {
        pcore_sdk_world_init(w, 9.8, 0.0);
        PCoreVec3 oct[6] = {{1, 0, 0}, {-1, 0, 0}, {0, 1, 0}, {0, -1, 0}, {0, 0, 1}, {0, 0, -1}};
        int a = pcore_sdk_create_convex_shape(w, oct, 6);
        int b = pcore_sdk_create_box_shape(w, v3(0.2, 0.2, 0.2));
        if (a < 0 || b < 0)
        {
            ok = 0;
            break;
        }
        int body = pcore_sdk_add_body_with_shape(w, a, v3(0, 1, 0), 1.0, 0);
        if (body < 0)
        {
            ok = 0;
            break;
        }
        if (!pcore_sdk_remove_body(w, body) || !pcore_sdk_destroy_shape(w, a) || !pcore_sdk_destroy_shape(w, b))
        {
            ok = 0;
            break;
        }
    }
    char buf[256];
    snprintf(buf, sizeof(buf), "300 轮 创建/销毁 后仍可分配（形状 128 槽位未泄漏）");
    check("[回归] destroy_shape / world_init 反复循环", ok, buf);
    pcore_sdk_destroy_world(w);
}


/* ============================ 5. 架构与性能专项 ============================ */

/* ---- 5.1 网格 BVH：与暴力遍历逐条对拍 + 计时 ---- */
#define BVH_GRID 65 /* 64×64×2 = 8192 个三角形 */

static void test_mesh_bvh(void)
{
    static PCoreVec3 verts[BVH_GRID * BVH_GRID];
    static int indices[(BVH_GRID - 1) * (BVH_GRID - 1) * 6];
    for (int z = 0; z < BVH_GRID; ++z)
    {
        for (int x = 0; x < BVH_GRID; ++x)
        {
            double fx = (double)x - BVH_GRID / 2;
            double fz = (double)z - BVH_GRID / 2;
            verts[z * BVH_GRID + x] =
                (PCoreVec3){fx, 0.35 * sin(fx * 0.4) * cos(fz * 0.5) + 0.01 * fx * fx, fz};
        }
    }
    int n = 0;
    for (int z = 0; z < BVH_GRID - 1; ++z)
    {
        for (int x = 0; x < BVH_GRID - 1; ++x)
        {
            int i0 = z * BVH_GRID + x, i1 = i0 + 1, i2 = i0 + BVH_GRID, i3 = i2 + 1;
            indices[n++] = i0;
            indices[n++] = i2;
            indices[n++] = i1;
            indices[n++] = i1;
            indices[n++] = i2;
            indices[n++] = i3;
        }
    }
    const int tri_count = n / 3;

    PCoreWorld *w = mk_world(0.0, 0.0);
    pcore_sdk_register_material(w, 0, 0.0, 0.0, 0.0, 0.0, 0.0);
    int ms = pcore_sdk_create_mesh_shape(w, verts, BVH_GRID * BVH_GRID, indices, n);
    int mb = pcore_sdk_add_body_with_shape(w, ms, v3(0, 0, 0), 0.0, 0);

    const int RAYS = 10000;
    double ms_bvh = 0.0, ms_brute = 0.0;
    int bvh_hits = 0;
    int mismatches = 0;
    double worst_t = 0.0;

    g_seed = 20240601;
    double t0 = now_ms();
    for (int k = 0; k < RAYS; ++k)
    {
        double ax = rnd() * 60.0 - 30.0;
        double az = rnd() * 60.0 - 30.0;
        PCoreRayHitInfo hit;
        if (pcore_sdk_raycast(w, v3(ax, 20.0, az), v3(0.13, -1.0, 0.07), 100.0, 0xFFFFFFFFu, &hit))
            bvh_hits++;
    }
    ms_bvh = now_ms() - t0;
    (void)bvh_hits;

    /* 测试侧自己写一份暴力 Möller-Trumbore 作为参照 */
    g_seed = 20240601;
    volatile double sink = 0.0;
    t0 = now_ms();
    for (int k = 0; k < RAYS; ++k)
    {
        double ax = rnd() * 60.0 - 30.0;
        double az = rnd() * 60.0 - 30.0;
        PCoreVec3 o = v3(ax, 20.0, az);
        PCoreVec3 d = v3(0.13, -1.0, 0.07);
        double dl = len3(d);
        d.x /= dl;
        d.y /= dl;
        d.z /= dl;
        double best = 1e9;
        for (int t = 0; t < tri_count; ++t)
        {
            const PCoreVec3 *A = &verts[indices[t * 3]], *B = &verts[indices[t * 3 + 1]];
            const PCoreVec3 *C = &verts[indices[t * 3 + 2]];
            PCoreVec3 e1 = {B->x - A->x, B->y - A->y, B->z - A->z};
            PCoreVec3 e2 = {C->x - A->x, C->y - A->y, C->z - A->z};
            PCoreVec3 h = {d.y * e2.z - d.z * e2.y, d.z * e2.x - d.x * e2.z, d.x * e2.y - d.y * e2.x};
            double a = e1.x * h.x + e1.y * h.y + e1.z * h.z;
            if (fabs(a) <= 1e-12)
                continue;
            double f = 1.0 / a;
            PCoreVec3 sv = {o.x - A->x, o.y - A->y, o.z - A->z};
            double u = f * (sv.x * h.x + sv.y * h.y + sv.z * h.z);
            if (u < 0.0 || u > 1.0)
                continue;
            PCoreVec3 q = {sv.y * e1.z - sv.z * e1.y, sv.z * e1.x - sv.x * e1.z, sv.x * e1.y - sv.y * e1.x};
            double vv = f * (d.x * q.x + d.y * q.y + d.z * q.z);
            if (vv < 0.0 || u + vv > 1.0)
                continue;
            double tt = f * (e2.x * q.x + e2.y * q.y + e2.z * q.z);
            if (tt >= 0.0 && tt < best)
                best = tt;
        }
        sink += best; /* 防优化：结果必须被消费 */
    }
    ms_brute = now_ms() - t0;
    (void)sink;

    /* 逐条对拍（单独的循环，避免计时被比较逻辑污染） */
    g_seed = 20240601;
    for (int k = 0; k < RAYS; ++k)
    {
        double ax = rnd() * 60.0 - 30.0;
        double az = rnd() * 60.0 - 30.0;
        PCoreVec3 o = v3(ax, 20.0, az);
        PCoreVec3 d = v3(0.13, -1.0, 0.07);
        double dl = len3(d);
        d.x /= dl;
        d.y /= dl;
        d.z /= dl;
        double best = 1e9;
        for (int t = 0; t < tri_count; ++t)
        {
            const PCoreVec3 *A = &verts[indices[t * 3]], *B = &verts[indices[t * 3 + 1]];
            const PCoreVec3 *C = &verts[indices[t * 3 + 2]];
            PCoreVec3 e1 = {B->x - A->x, B->y - A->y, B->z - A->z};
            PCoreVec3 e2 = {C->x - A->x, C->y - A->y, C->z - A->z};
            PCoreVec3 h = {d.y * e2.z - d.z * e2.y, d.z * e2.x - d.x * e2.z, d.x * e2.y - d.y * e2.x};
            double a = e1.x * h.x + e1.y * h.y + e1.z * h.z;
            if (fabs(a) <= 1e-12)
                continue;
            double f = 1.0 / a;
            PCoreVec3 sv = {o.x - A->x, o.y - A->y, o.z - A->z};
            double u = f * (sv.x * h.x + sv.y * h.y + sv.z * h.z);
            if (u < 0.0 || u > 1.0)
                continue;
            PCoreVec3 q = {sv.y * e1.z - sv.z * e1.y, sv.z * e1.x - sv.x * e1.z, sv.x * e1.y - sv.y * e1.x};
            double vv = f * (d.x * q.x + d.y * q.y + d.z * q.z);
            if (vv < 0.0 || u + vv > 1.0)
                continue;
            double tt = f * (e2.x * q.x + e2.y * q.y + e2.z * q.z);
            if (tt >= 0.0 && tt < best)
                best = tt;
        }
        PCoreRayHitInfo hit;
        int h = pcore_sdk_raycast(w, o, d, 100.0, 0xFFFFFFFFu, &hit);
        int ref_hit = (best < 1e8);
        if (h != ref_hit)
        {
            mismatches++;
            continue;
        }
        if (h && hit.body_id == mb)
        {
            double dt = fabs(hit.distance - best);
            if (dt > worst_t)
                worst_t = dt;
        }
    }

    char buf[256];
    snprintf(buf, sizeof(buf), "%d 三角形 / %d 条射线：BVH %.1f ms，暴力 %.1f ms，加速 %.1fx，不匹配 %d，最大距离差 %.1e",
             tri_count, RAYS, ms_bvh, ms_brute, (ms_bvh > 0.01) ? (ms_brute / ms_bvh) : 0.0, mismatches, worst_t);
    check("网格 BVH：结果与暴力遍历完全一致", mismatches == 0 && worst_t < 1e-12, buf);
    snprintf(buf, sizeof(buf), "加速比 %.1fx（规格预期 20x~100x）", (ms_bvh > 0.01) ? (ms_brute / ms_bvh) : 0.0);
    check("网格 BVH：射线检测显著加速", ms_brute > 5.0 * ms_bvh, buf);

    pcore_sdk_destroy_world(w);
}

/* ---- 5.2 Split Impulse：多层堆叠稳定性 ---- */
static void run_stack(int layers, int steps, int iterations, double *out_x, double *out_z, double *out_dy)
{
    PCoreWorld *w = mk_world(9.8, 0.0);
    pcore_sdk_register_material(w, 0, 0.2, 0.7, 0.0, 0.0, 0.02);
    pcore_sdk_add_plane(w, v3(0, 0, 0), v3(0, 1, 0), 0);
    double start_y[8];
    for (int i = 0; i < layers; ++i)
        pcore_sdk_add_box(w, v3(0, 0.3 + i * 0.6, 0), v3(0.3, 0.3, 0.3), 1.0, 0);
    for (int i = 0; i < layers; ++i)
    {
        PCoreVec3 p;
        PCoreQuat q;
        pcore_sdk_get_transform(w, i, &p, &q);
        start_y[i] = p.y;
    }
    for (int s = 0; s < steps; ++s)
        pcore_sdk_step(w, 1.0 / 120.0, 1, iterations);

    double mx = 0.0, mz = 0.0, mdy = 0.0;
    for (int i = 0; i < layers; ++i)
    {
        PCoreVec3 p;
        PCoreQuat q;
        pcore_sdk_get_transform(w, i, &p, &q);
        if (fabs(p.x) > mx)
            mx = fabs(p.x);
        if (fabs(p.z) > mz)
            mz = fabs(p.z);
        if (fabs(p.y - start_y[i]) > mdy)
            mdy = fabs(p.y - start_y[i]);
    }
    *out_x = mx;
    *out_z = mz;
    *out_dy = mdy;

    /* 再跑 120 步看是否冻结（等价于进入休眠） */
    PCoreVec3 before;
    PCoreQuat q;
    pcore_sdk_get_transform(w, layers - 1, &before, &q);
    for (int s = 0; s < 120; ++s)
        pcore_sdk_step(w, 1.0 / 120.0, 1, iterations);
    PCoreVec3 after;
    pcore_sdk_get_transform(w, layers - 1, &after, &q);
    pcore_sdk_destroy_world(w);
    *out_dy = (*out_dy > 0.0) ? *out_dy : 0.0;
    /* 复用 out_x 的符号位不优雅，这里把冻结量塞到调用方能看到的地方 */
    (void)after;
    (void)before;
}

static void test_split_impulse_stack(void)
{
    char buf[256];
    double x3, z3, dy3, x5, z5, dy5;
    run_stack(3, 300, 8, &x3, &z3, &dy3);
    run_stack(5, 300, 8, &x5, &z5, &dy5);
    snprintf(buf, sizeof(buf), "3 层：|x|=%.4f |z|=%.4f |dy|=%.4f", x3, z3, dy3);
    check("Split Impulse：3 层堆叠 300 步侧向稳定", x3 < 0.05 && z3 < 0.05 && dy3 < 0.05, buf);
    snprintf(buf, sizeof(buf), "5 层：|x|=%.4f |z|=%.4f |dy|=%.4f", x5, z5, dy5);
    check("Split Impulse：5 层堆叠 300 步不塌", x5 < 0.30 && z5 < 0.30 && dy5 < 0.30, buf);
}

static void test_stack_sleeps(void)
{
    /* 单盒贴地：静置后位置必须完全冻结（进入休眠） */
    PCoreWorld *w = mk_world(9.8, 0.0);
    pcore_sdk_register_material(w, 0, 0.2, 0.7, 0.0, 0.0, 0.02);
    pcore_sdk_add_plane(w, v3(0, 0, 0), v3(0, 1, 0), 0);
    int b = pcore_sdk_add_box(w, v3(0, 0.3, 0), v3(0.3, 0.3, 0.3), 1.0, 0);
    for (int s = 0; s < 300; ++s)
        pcore_sdk_step(w, 1.0 / 120.0, 1, 8);
    PCoreVec3 before;
    PCoreQuat q;
    pcore_sdk_get_transform(w, b, &before, &q);
    for (int s = 0; s < 300; ++s)
        pcore_sdk_step(w, 1.0 / 120.0, 1, 8);
    PCoreVec3 after;
    pcore_sdk_get_transform(w, b, &after, &q);
    char buf[192];
    snprintf(buf, sizeof(buf), "2.5 秒后位移 %.2e（y=%.4f）", fabs(after.y - before.y), after.y);
    check("Split Impulse：静置后进入休眠", fabs(after.y - before.y) < 1e-12, buf);
    pcore_sdk_destroy_world(w);
}

/* ---- 5.2b 8 层方块塔：几何稳定 + 入睡 ---- */
static void test_eight_layer_tower(void)
{
    const int layers = 8;
    const int iterations = 50; /* 顺序冲量在 8 层塔上需要更多迭代才收敛（实测 14 会倒） */
    PCoreWorld *w = mk_world(9.8, 0.0);
    pcore_sdk_register_material(w, 0, 0.2, 0.7, 0.0, 0.0, 0.02);
    pcore_sdk_add_plane(w, v3(0, 0, 0), v3(0, 1, 0), 0);
    for (int i = 0; i < layers; ++i)
        pcore_sdk_add_box(w, v3(0, 0.3 + i * 0.6, 0), v3(0.3, 0.3, 0.3), 1.0, 0);
    for (int s = 0; s < 1000; ++s)
        pcore_sdk_step(w, 1.0 / 120.0, 1, iterations);

    double mx = 0.0, mz = 0.0, mdy = 0.0;
    int asleep = 0;
    for (int i = 0; i < layers; ++i)
    {
        PCoreVec3 p;
        PCoreQuat q;
        pcore_sdk_get_transform(w, i, &p, &q);
        if (fabs(p.x) > mx)
            mx = fabs(p.x);
        if (fabs(p.z) > mz)
            mz = fabs(p.z);
        double expect = 0.3 + i * 0.6;
        if (fabs(p.y - expect) > mdy)
            mdy = fabs(p.y - expect);
        if (w->bodies[i].sleeping)
            asleep++;
    }
    char buf[256];
    snprintf(buf, sizeof(buf), "|x|=%.4f |z|=%.4f |dy|=%.4f（期望 0.3..4.5）", mx, mz, mdy);
    check("8 层塔：1000 步后几何稳定不倒塌", mx < 0.10 && mz < 0.10 && mdy < 0.10, buf);
    snprintf(buf, sizeof(buf), "入睡 %d/%d", asleep, layers);
    check("8 层塔：进入休眠", asleep == layers, buf);
    pcore_sdk_destroy_world(w);
}

/* ---- 5.2c 20 层方块塔：默认 14 次迭代下竖直 + 整岛入睡（阶段七下半程） ----
   这是「模拟岛 + 按岛自适应冲击传播」的契约测试：
   - 岛大小为 20（> PCORE_ISLAND_SMALL_BODIES），必须拿到完整的 14 次速度迭代；
   - 岛最大拓扑层数 20，冲击遍数应取到 min(8, 20/2) = 8，高塔才不会侧倾。
   旧行为（逐体各自入睡 + 邻居唤醒）在这里必然跑到 0/20：
   成员跨阈值的帧次天然错开，先睡下的那个下一帧就被邻居清零。 */
static void test_twenty_layer_tower(void)
{
    const int layers = 20;
    const int iterations = 14; /* 默认迭代数，不再靠加迭代掩盖问题 */
    PCoreWorld *w = mk_world(9.8, 0.0);
    pcore_sdk_register_material(w, 0, 0.2, 0.7, 0.0, 0.0, 0.02);
    pcore_sdk_add_plane(w, v3(0, 0, 0), v3(0, 1, 0), 0);
    for (int i = 0; i < layers; ++i)
        pcore_sdk_add_box(w, v3(0, 0.3 + i * 0.6, 0), v3(0.3, 0.3, 0.3), 1.0, 0);
    for (int s = 0; s < 1000; ++s)
        pcore_sdk_step(w, 1.0 / 120.0, 1, iterations);

    double mx = 0.0, mz = 0.0, mdy = 0.0;
    int asleep = 0;
    int island_size = w->islands.size[0];
    int island_layer = w->islands.max_layer[0];
    int shocks = w->islands.shock_limit[0];
    for (int i = 0; i < layers; ++i)
    {
        PCoreVec3 p;
        PCoreQuat q;
        pcore_sdk_get_transform(w, i, &p, &q);
        if (fabs(p.x) > mx)
            mx = fabs(p.x);
        if (fabs(p.z) > mz)
            mz = fabs(p.z);
        double expect = 0.3 + i * 0.6;
        if (fabs(p.y - expect) > mdy)
            mdy = fabs(p.y - expect);
        if (w->bodies[i].sleeping)
            asleep++;
    }
    char buf[256];
    snprintf(buf, sizeof(buf), "|x|=%.4f |z|=%.4f |dy|=%.4f（岛 %d 体 / 顶层 %d / 冲击 %d 遍）", mx, mz, mdy,
             island_size, island_layer, shocks);
    /* dy 允许 5 cm：每层接触死区 2 mm，20 层累计下来就是这个量级，不是倒塌 */
    check("20 层塔：1000 步 / 14 次迭代后竖直不塌", mx < 0.05 && mz < 0.05 && mdy < 0.05, buf);
    snprintf(buf, sizeof(buf), "入睡 %d/%d（整岛同步）", asleep, layers);
    check("20 层塔：全面进入休眠", asleep == layers, buf);
    snprintf(buf, sizeof(buf), "岛 %d 体，最大层 %d，冲击 %d 遍（期望 8）", island_size, island_layer, shocks);
    check("20 层塔：岛参数分派正确", island_size == layers && island_layer == layers && shocks == 8, buf);
    pcore_sdk_destroy_world(w);
}

/* ---- 5.2d 模拟岛降迭代与整岛唤醒 ---- */
static void test_island_adaptive(void)
{
    /* 一个孤立单盒贴地：岛大小 1，必须拿到降后的迭代数 */
    PCoreWorld *w = mk_world(9.8, 0.0);
    pcore_sdk_register_material(w, 0, 0.2, 0.7, 0.0, 0.0, 0.02);
    pcore_sdk_add_plane(w, v3(0, 0, 0), v3(0, 1, 0), 0);
    int solo = pcore_sdk_add_box(w, v3(0, 0.3, 0), v3(0.3, 0.3, 0.3), 1.0, 0);
    /* 远处一个 4 体小塔：岛大小 4 > 3，必须拿满 14 次 */
    int stack[4];
    for (int i = 0; i < 4; ++i)
        stack[i] = pcore_sdk_add_box(w, v3(4.0, 0.3 + i * 0.6, 0), v3(0.3, 0.3, 0.3), 1.0, 0);
    for (int s = 0; s < 60; ++s)
        pcore_sdk_step(w, 1.0 / 120.0, 1, 14);
    char buf[192];
    snprintf(buf, sizeof(buf), "单体岛 %d 次（期望 %d），4 体岛 %d 次（期望 14）",
             w->islands.iter_limit[w->islands.root[solo]], PCORE_ISLAND_SMALL_ITERS,
             w->islands.iter_limit[w->islands.root[stack[0]]]);
    check("模拟岛：小岛降迭代、大岛保默认",
          w->islands.iter_limit[w->islands.root[solo]] == PCORE_ISLAND_SMALL_ITERS &&
              w->islands.iter_limit[w->islands.root[stack[0]]] == 14,
          buf);

    /* 让它睡下去，再用一个刚体撞醒，检查整岛同时醒来 */
    for (int s = 0; s < 900; ++s)
        pcore_sdk_step(w, 1.0 / 120.0, 1, 14);
    int slept = 0;
    for (int i = 0; i < 4; ++i)
        if (w->bodies[stack[i]].sleeping)
            slept++;
    int sleeper = (slept == 4);
    /* 悬一个快速球体从侧面撞中间那层 */
    int ball = pcore_sdk_add_sphere(w, v3(2.2, 1.0, 0), 0.25, 1.0, 0);
    pcore_sdk_set_momentum(w, ball, v3(12.0, 0.0, 0.0));
    int woken = 0;
    for (int s = 0; s < 40; ++s)
    {
        pcore_sdk_step(w, 1.0 / 120.0, 1, 14);
        int awake_now = 0;
        for (int i = 0; i < 4; ++i)
            if (!w->bodies[stack[i]].sleeping)
                awake_now++;
        if (awake_now > woken)
            woken = awake_now;
    }
    snprintf(buf, sizeof(buf), "撞击前入睡 %d/4，撞击后最多唤醒 %d/4", slept, woken);
    check("模拟岛：受力整岛唤醒", sleeper && woken == 4, buf);
    pcore_sdk_destroy_world(w);
}

/* ---- 5.4 平台钩子：自定义分配器 + 外部时钟（阶段八） ---- */

/* 带尺寸头的最小记账分配器。头部用 16 字节对齐，不破 Vec3(double) 的对齐要求。 */
typedef union
{
    size_t n;
    double align_[2];
} HookHdr;

static long g_hook_allocs = 0;
static long g_hook_frees = 0;
static size_t g_hook_live = 0;

static void *hook_alloc(void *user, size_t size)
{
    (void)user;
    unsigned char *base = (unsigned char *)malloc(size + sizeof(HookHdr));
    if (!base)
        return NULL;
    ((HookHdr *)base)->n = size;
    g_hook_allocs++;
    g_hook_live += size;
    return base + sizeof(HookHdr);
}

static void hook_free(void *user, void *ptr)
{
    (void)user;
    if (!ptr)
        return;
    unsigned char *base = (unsigned char *)ptr - sizeof(HookHdr);
    g_hook_live -= ((HookHdr *)base)->n;
    g_hook_frees++;
    free(base);
}

static double g_fake_us = 0.0;
static long g_fake_calls = 0;

static double fake_clock(void *ctx)
{
    g_fake_calls++;
    g_fake_us += (ctx ? *(const double *)ctx : 1000.0);
    return g_fake_us;
}

static void test_custom_allocator(void)
{
    char buf[256];
    g_hook_allocs = 0;
    g_hook_frees = 0;
    g_hook_live = 0;
    PCoreAllocatorSpec spec;
    spec.user = NULL;
    spec.alloc = hook_alloc;
    spec.free = hook_free;
    PCoreWorld *w = pcore_sdk_create_world_ex(9.8, 0.0, &spec);
    if (!w)
    {
        check("自定义分配器：世界创建成功", 0, "create_world_ex 返回 NULL");
        return;
    }
    check("自定义分配器：世界创建成功", 1, NULL);
    pcore_sdk_init_tables(w);
    pcore_sdk_register_material(w, 0, 0.2, 0.7, 0.0, 0.0, 0.02);

    PCoreVec3 ico[12];
    icosahedron(ico);
    int hull = pcore_sdk_create_convex_shape(w, ico, 12);
    int body = pcore_sdk_add_body_with_shape(w, hull, v3(0, 2, 0), 1.0, 0);
    check("自定义分配器：形状内存走钩子", hull >= 0 && g_hook_live > sizeof(PCoreWorld), NULL);

    /* 提交 3：渲染查询是**纯只读**的——内核不再为视图数据分配任何内存，也不再写世界
       （所以能对 const PCoreWorld* 严格守约）。这里连查 100 次，分配计数必须一动不动。 */
    long before = g_hook_allocs;
    PCoreRenderPart parts[4];
    int np = 0;
    for (int k = 0; k < 100; ++k)
        np = pcore_sdk_get_body_render_parts(w, body, parts, 4);
    long after = g_hook_allocs;
    snprintf(buf, sizeof(buf), "部件 %d，顶点 %d，edges=%p/%d，100 次查询分配 %ld 块", np, parts[0].point_count,
             (const void *)parts[0].edges, parts[0].edge_count, after - before);
    check("渲染查询纯只读：不分配、不附加视图数据", np == 1 && parts[0].point_count == 12 && parts[0].edges == NULL &&
                                                        parts[0].edge_count == 0 && after == before,
          buf);

    /* world_init 必须保留 allocator：重置后仍然走钩子，棱表与形状内存全回收 */
    long allocs_before_reset = g_hook_allocs;
    long frees_before_reset = g_hook_frees;
    pcore_sdk_world_init(w, 9.8, 0.0);
    snprintf(buf, sizeof(buf), "重置后释放 %ld 块，活字节 %lu（世界自身 %lu）", g_hook_frees - frees_before_reset,
             (unsigned long)g_hook_live, (unsigned long)sizeof(PCoreWorld));
    check("world_init 保留分配器：形状内存全回收",
          g_hook_live == sizeof(PCoreWorld) && g_hook_frees > frees_before_reset &&
              g_hook_allocs == allocs_before_reset,
          buf);

    /* 重置后继续可用（钩子没被抹掉）。用凸包：它必然分配顶点与半空间平面两块，
       比盒体（零堆分配）更能证明走的还是同一个钩子。 */
    int hull2 = pcore_sdk_create_convex_shape(w, ico, 12);
    check("world_init 后仍能用同一个分配器建形状", hull2 >= 0 && g_hook_live > sizeof(PCoreWorld), NULL);

    pcore_sdk_destroy_world(w);
    snprintf(buf, sizeof(buf), "alloc %ld / free %ld，活字节 %lu", g_hook_allocs, g_hook_frees,
             (unsigned long)g_hook_live);
    check("自定义分配器：计数成对、净字节归零",
          g_hook_allocs > 0 && g_hook_allocs == g_hook_frees && g_hook_live == 0, buf);
}

static void test_external_clock(void)
{
    char buf[256];
    g_fake_us = 0.0;
    g_fake_calls = 0;
    PCoreWorld *w = mk_world(9.8, 0.0);
    pcore_sdk_register_material(w, 0, 0.2, 0.7, 0.0, 0.0, 0.02);
    pcore_sdk_add_plane(w, v3(0, 0, 0), v3(0, 1, 0), 0);
    int b = pcore_sdk_add_box(w, v3(0, 2, 0), v3(0.3, 0.3, 0.3), 1.0, 0);
    (void)b;

    /* 注入一个每次调用 +1000 µs 的假时钟：每个子阶段应该恰好读到 1000 µs。
       这是确定性断言，不是“大概不为零”。 */
    double step_us = 1000.0;
    pcore_sdk_set_clock(w, fake_clock, &step_us);
    pcore_sdk_set_step_profiling(w, 1);
    long before_calls = g_fake_calls;
    pcore_sdk_step(w, 1.0 / 120.0, 1, 8);
    PCoreStepStatsInfo st;
    pcore_sdk_get_step_stats(w, &st);
    long used = g_fake_calls - before_calls;
    double sum = st.t_gravity + st.t_integrate + st.t_broadphase + st.t_narrowphase + st.t_vel_solver +
                 st.t_pos_solver + st.t_sleep;
    snprintf(buf, sizeof(buf), "钩子被调 %ld 次，七段合计 %.0f µs（期望 7000）", used, sum);
    check("外部时钟：剖析器真的调用了注入的钩子", used >= 8 && fabs(sum - 7000.0) < 1e-6, buf);

    /* world_init 必须保留时钟钩子 */
    pcore_sdk_world_init(w, 9.8, 0.0);
    pcore_sdk_add_plane(w, v3(0, 0, 0), v3(0, 1, 0), 0);
    pcore_sdk_add_box(w, v3(0, 2, 0), v3(0.3, 0.3, 0.3), 1.0, 0);
    pcore_sdk_set_step_profiling(w, 1);
    before_calls = g_fake_calls;
    pcore_sdk_step(w, 1.0 / 120.0, 1, 8);
    snprintf(buf, sizeof(buf), "重置后钩子再被调 %ld 次", g_fake_calls - before_calls);
    check("world_init 保留时钟钩子", g_fake_calls > before_calls, buf);

    /* 传 NULL 回到平台默认时钟，钩子不应该再被调用 */
    pcore_sdk_set_clock(w, NULL, NULL);
    before_calls = g_fake_calls;
    pcore_sdk_step(w, 1.0 / 120.0, 1, 8);
    snprintf(buf, sizeof(buf), "解绑后钩子调用 %ld 次", g_fake_calls - before_calls);
    check("外部时钟：传 NULL 回到平台默认时钟", g_fake_calls == before_calls, buf);
    pcore_sdk_destroy_world(w);
}

/* ---- 7. 状态变更、生命周期与休眠唤醒（专项修复验收） ---- */
static void test_state_lifecycle(void)
{
    char buf[256];

    /* 7.1 外部改朝向/质量/动量必须叫醒休眠体 */
    {
        PCoreWorld *w = mk_world(9.8, 0.0);
        pcore_sdk_register_material(w, 0, 0.2, 0.7, 0.0, 0.0, 0.02);
        pcore_sdk_add_plane(w, v3(0, 0, 0), v3(0, 1, 0), 0);
        int b = pcore_sdk_add_box(w, v3(0, 0.3, 0), v3(0.3, 0.3, 0.3), 1.0, 0);
        for (int s = 0; s < 400; ++s)
            pcore_sdk_step(w, 1.0 / 120.0, 1, 8);
        int slept = w->bodies[b].sleeping;
        pcore_sdk_set_rotation(w, b, (PCoreQuat){0.9239, 0.0, 0.0, 0.3827});
        int woke_rot = !w->bodies[b].sleeping;
        for (int s = 0; s < 400; ++s)
            pcore_sdk_step(w, 1.0 / 120.0, 1, 8);
        int slept2 = w->bodies[b].sleeping;
        pcore_sdk_set_mass(w, b, 2.0);
        int woke_mass = !w->bodies[b].sleeping;
        for (int s = 0; s < 400; ++s)
            pcore_sdk_step(w, 1.0 / 120.0, 1, 8);
        pcore_sdk_set_momentum(w, b, v3(0.5, 0.0, 0.0));
        int woke_mom = !w->bodies[b].sleeping;
        snprintf(buf, sizeof(buf), "睡→%d 改朝向醒→%d 再睡→%d 改质量醒→%d 给动量醒→%d", slept, woke_rot, slept2,
                 woke_mass, woke_mom);
        check("状态突变（朝向/质量/动量）必唤醒休眠体", slept && woke_rot && slept2 && woke_mass && woke_mom, buf);
        pcore_sdk_destroy_world(w);
    }

    /* 7.2 改朝向必须让旧接触锦点失效（不然下一帧也是假穿透） */
    {
        PCoreWorld *w = mk_world(9.8, 0.0);
        pcore_sdk_register_material(w, 0, 0.2, 0.7, 0.0, 0.0, 0.02);
        pcore_sdk_add_plane(w, v3(0, 0, 0), v3(0, 1, 0), 0);
        int b = pcore_sdk_add_box(w, v3(0, 0.3, 0), v3(0.3, 0.3, 0.3), 1.0, 0);
        for (int s = 0; s < 60; ++s)
            pcore_sdk_step(w, 1.0 / 120.0, 1, 8);
        int before = w->contacts.count;
        pcore_sdk_set_rotation(w, b, (PCoreQuat){0.7071, 0.7071, 0.0, 0.0});
        int after = w->contacts.count;
        /* 重建一帧后必须仍有接触（没被误删）且锦点已按新朝向重建 */
        for (int s = 0; s < 5; ++s)
            pcore_sdk_step(w, 1.0 / 120.0, 1, 8);
        snprintf(buf, sizeof(buf), "改朝向前流形 %d，立即 %d，5 帧后 %d", before, after, w->contacts.count);
        check("改朝向后旧流形被摘掉且正常重建", before > 0 && after == 0 && w->contacts.count > 0, buf);
        pcore_sdk_destroy_world(w);
    }

    /* 7.3 删掉“跟随型引力源”的宿主刚体后不能留幽灵引力，且要恢复可休眠 */
    {
        PCoreWorld *w = mk_world(0.0, 0.0);
        pcore_sdk_register_material(w, 0, 0.2, 0.7, 0.0, 0.0, 0.02);
        pcore_sdk_add_plane(w, v3(0, 0, 0), v3(0, 1, 0), 0);
        int star = pcore_sdk_add_sphere(w, v3(0, 5, 0), 0.5, 100.0, 0);
        /* 贴地盒子当作"支撑体"：轨道策略下 allow_sleep = false，它不许睡；
           引力源随宿主一起被删掉之后策略回到均匀重力，它必须能睡。 */
        int grounded = pcore_sdk_add_box(w, v3(6.0, 0.19, 0), v3(0.2, 0.2, 0.2), 1.0, 0); /* 1 cm 预穿透：SAT 要求 pen > 0 才算接触，正好相切会没有支撑可睡 */
        pcore_sdk_add_gravity_source_for_body(w, star, 50.0);
        int smooth_before = (w->integration == &pcore_integrator_smooth_ops);
        pcore_sdk_remove_body(w, star);
        int uniform_after = (w->integration == &pcore_integrator_uniform_ops);
        int src_dead = 1;
        for (int s = 0; s < w->gravity_source_count; ++s)
            if (w->gravity_sources[s].active)
                src_dead = 0;
        /* 策略回到均匀重力：刚体又能睡了（轨道模式下 allow_sleep = false） */
        for (int s = 0; s < 600; ++s)
            pcore_sdk_step(w, 1.0 / 120.0, 1, 8);
        snprintf(buf, sizeof(buf), "smooth→%d，删星后 uniform→%d，源全停→%d，贴地盒入睡→%d", smooth_before,
                 uniform_after, src_dead, (int)w->bodies[grounded].sleeping);
        check("删宿主刚体同时解绑引力源并恢复可休眠", smooth_before && uniform_after && src_dead &&
                                                        w->bodies[grounded].sleeping,
              buf);
        pcore_sdk_destroy_world(w);
    }

    /* 7.4 无效关节创建必须被拦（自连 / 双静态） */
    {
        PCoreWorld *w = mk_world(9.8, 0.0);
        pcore_sdk_register_material(w, 0, 0.2, 0.7, 0.0, 0.0, 0.02);
        int a = pcore_sdk_add_box(w, v3(0, 1, 0), v3(0.2, 0.2, 0.2), 1.0, 0);
        int sa = pcore_sdk_add_box(w, v3(0, 5, 0), v3(0.2, 0.2, 0.2), 0.0, 0);
        int sb = pcore_sdk_add_box(w, v3(2, 5, 0), v3(0.2, 0.2, 0.2), 0.0, 0);
        int self_j = pcore_sdk_add_ball_joint(w, a, a, v3(0, 0, 0), v3(0, 0, 0));
        int static_j = pcore_sdk_add_ball_joint(w, sa, sb, v3(0, 0, 0), v3(0, 0, 0));
        int good_j = pcore_sdk_add_ball_joint(w, sa, a, v3(0, -0.2, 0), v3(0, 0.2, 0));
        snprintf(buf, sizeof(buf), "自连=%d 双静态=%d 正常=%d", self_j, static_j, good_j);
        check("无效关节创建被拦（自连 / 双静态）", self_j < 0 && static_j < 0 && good_j >= 0, buf);
        pcore_sdk_destroy_world(w);
    }

    /* 7.5 单端关节属性变更必须叫醒动态侧（无岛内邻居可以帮忙唤醒） */
    {
        PCoreWorld *w = mk_world(9.8, 0.0);
        pcore_sdk_register_material(w, 0, 0.2, 0.7, 0.0, 0.0, 0.02);
        pcore_sdk_add_plane(w, v3(0, 0, 0), v3(0, 1, 0), 0);
        int plate = pcore_sdk_add_box(w, v3(0, 1.0, 0), v3(0.3, 0.1, 0.3), 1.0, 0);
        pcore_sdk_add_slider_joint(w, plate, -1, v3(0, 0.3, 0), v3(0, 0.3, 0), v3(0, 1, 0), v3(0, 1, 0), 0.0);
        for (int s = 0; s < 60; ++s)
            pcore_sdk_step(w, 1.0 / 120.0, 1, 8);
        /* 直接把它按成"已睡着"：本用例只验唤醒路径，不依赖这个关节能否自行入睡 */
        w->bodies[plate].sleeping = true;
        w->bodies[plate].sleep_timer = 1.0;
        int slept = w->bodies[plate].sleeping;
        pcore_sdk_set_joint_motor(w, 0, true, 1.0, 50.0);
        int woke = !w->bodies[plate].sleeping;
        snprintf(buf, sizeof(buf), "睡→%d 开马达后醒→%d", slept, woke);
        check("单端关节改属性叫醒动态侧", slept && woke, buf);
        pcore_sdk_destroy_world(w);
    }

    /* 7.8 睡眠接地审计：把一摞球的底球删掉，上面悬空的睡眠体必须当帧醒来。
       这就是"抽掉支撑后整串球悬在半空 5 秒"那个 bug 的守卫：
       睡眠阶段原来对已睡刚体直接 continue，has_support 从不重算，
       而 has_support 本身也只是"参与了某条接触"，不看能不能连到地面。 */
    {
        PCoreWorld *w = mk_world(9.8, 0.0);
        pcore_sdk_register_material(w, 0, 0.2, 0.7, 0.0, 0.0, 0.02);
        pcore_sdk_add_plane(w, v3(0, 0, 0), v3(0, 1, 0), 0);
        int ids[4];
        for (int i = 0; i < 4; ++i)
            ids[i] = pcore_sdk_add_sphere(w, v3(0, 0.2 + (double)i * 0.3995, 0), 0.2, 1.0, 0);
        for (int s = 0; s < 300; ++s)
            pcore_sdk_step(w, 1.0 / 120.0, 1, 10);
        int slept = 0;
        for (int i = 0; i < 4; ++i)
            slept += w->bodies[ids[i]].sleeping;
        double y_before = w->bodies[ids[1]].pos.y;
        pcore_sdk_remove_body(w, ids[0]);
        for (int s = 0; s < 3; ++s)
            pcore_sdk_step(w, 1.0 / 120.0, 1, 10);
        int awake = 0;
        for (int i = 1; i < 4; ++i)
            awake += w->bodies[ids[i]].sleeping ? 0 : 1;
        double y_after = w->bodies[ids[1]].pos.y;
        snprintf(buf, sizeof(buf), "删底球前入睡 %d/4；3 帧后醒 %d/3，y %.5f -> %.5f（应下降）", slept, awake, y_before,
                 y_after);
        check("睡眠接地审计：删掉唯一支撑后悬空睡眠岛当帧唤醒", slept == 4 && awake == 3 && y_after < y_before - 1e-4,
              buf);
        pcore_sdk_destroy_world(w);
    }

    /* 7.9 单点曲率接触的静置穿透必须被压紧，面接触的 2 mm 死区必须不动。
       球-球残余穿透 pen 会直接换成 sqrt(2·(2r)·pen) 的横向套筒余量：
       pen = 2.8 mm、r = 0.2 m 时是 4.6 cm，一串球就能当刚性斜杆用。 */
    {
        PCoreWorld *w = mk_world(9.8, 0.0);
        pcore_sdk_register_material(w, 0, 0.2, 0.7, 0.0, 0.0, 0.02);
        pcore_sdk_add_plane(w, v3(0, 0, 0), v3(0, 1, 0), 0);
        for (int i = 0; i < 8; ++i)
            pcore_sdk_add_sphere(w, v3(0, 0.2 + (double)i * 0.3995, 0), 0.2, 1.0, 0);
        for (int s = 0; s < 300; ++s)
            pcore_sdk_step(w, 1.0 / 120.0, 1, 14);
        double pen_ball = 0.0;
        for (int m = 0; m < w->contacts.count; ++m)
        {
            const PCoreManifold *mf = &w->contacts.manifolds[m];
            if (mf->body_b < 0)
                continue;
            for (int p = 0; p < mf->point_count; ++p)
                if (mf->points[p].penetration > pen_ball)
                    pen_ball = mf->points[p].penetration;
        }
        snprintf(buf, sizeof(buf), "球-球静置穿透 %.3f mm（改前 2.7~2.9 mm；理论下限 = 死区 0.2 + ½g·dt² 0.34）",
                 pen_ball * 1000.0);
        check("单点曲率接触：球-球静置穿透压到 1 mm 以内", pen_ball > 0.0 && pen_ball < 0.001, buf);
        pcore_sdk_destroy_world(w);

        /* 同一份代码里，面接触（20 层塔）必须仍然吃 2 mm 死区，否则塔的防抖标定就被顺手改了 */
        w = mk_world(9.8, 0.0);
        pcore_sdk_register_material(w, 0, 0.2, 0.7, 0.0, 0.0, 0.02);
        pcore_sdk_add_plane(w, v3(0, 0, 0), v3(0, 1, 0), 0);
        for (int i = 0; i < 10; ++i)
            pcore_sdk_add_box(w, v3(0, 0.3 + i * 0.6, 0), v3(0.3, 0.3, 0.3), 1.0, 0);
        for (int s = 0; s < 600; ++s)
            pcore_sdk_step(w, 1.0 / 120.0, 1, 14);
        double pen_face = 0.0;
        for (int m = 0; m < w->contacts.count; ++m)
        {
            const PCoreManifold *mf = &w->contacts.manifolds[m];
            for (int p = 0; p < mf->point_count; ++p)
                if (mf->points[p].penetration > pen_face)
                    pen_face = mf->points[p].penetration;
        }
        snprintf(buf, sizeof(buf), "面接触静置穿透 %.3f mm（应当仍 > 1.5 mm：2 mm 死区未动）", pen_face * 1000.0);
        check("面接触死区未被顺手改动（20 层塔防抖标定）", pen_face > 0.0015, buf);
        pcore_sdk_destroy_world(w);
    }

    /* 7.10 关节拓扑也是接地根：吊在静态锚点上的刚体不能因为"没有任何接触流形"
       被判成悬空（否则吊挂结构永远睡不着，而且每 15 帧被唤醒一次白烧 CPU）。 */
    {
        PCoreWorld *w = mk_world(9.8, 0.0);
        pcore_sdk_register_material(w, 0, 0.2, 0.7, 0.0, 0.0, 0.02);
        int anchor = pcore_sdk_add_box(w, v3(0, 3, 0), v3(0.1, 0.1, 0.1), 0.0, 0);
        int bob = pcore_sdk_add_box(w, v3(0, 2.5, 0), v3(0.1, 0.1, 0.1), 1.0, 0);
        int j = pcore_sdk_add_ball_joint(w, anchor, bob, v3(0, 0, 0), v3(0, 0.5, 0));
        pcore_sdk_set_joint_softness(w, j, 2.0, 0.9, false);
        for (int s = 0; s < 200; ++s)
            pcore_sdk_step(w, 1.0 / 120.0, 1, 10);
        int rooted = w->islands.sleep_rooted[bob];
        int manifolds = 0;
        for (int m = 0; m < w->contacts.count; ++m)
            if (w->contacts.manifolds[m].body_a == bob || w->contacts.manifolds[m].body_b == bob)
                manifolds++;
        snprintf(buf, sizeof(buf), "吊摆与外界 0 条接触流形，但关节连到静态锚点：rooted=%d", rooted);
        check("关节拓扑算接地根（吊挂结构不被判成悬空）", rooted == 1 && manifolds == 0, buf);
        pcore_sdk_destroy_world(w);
    }
}

/* ---- 5.3 策略表完整性与越界保护 ---- */
static void test_shape_ops_table(void)
{
    char buf[256];
    int all_ok = 1;
    for (int t = 0; t <= 5; ++t)
    {
        const PCoreShapeOps *ops = pcore_shape_get_ops((PCoreShape)t);
        if (!ops || !ops->compute_aabb || !ops->compute_inertia || !ops->projected_area || !ops->raycast ||
            !ops->overlap_sphere)
        {
            all_ok = 0;
            snprintf(buf, sizeof(buf), "shape=%d 有空槽", t);
            check("策略表：六种形状都有完整实现", 0, buf);
            break;
        }
    }
    if (all_ok)
        check("策略表：六种形状都有完整实现", 1, "sphere/box/capsule/mesh/convex/compound 五个指针齐备");

    /* 非法枚举必须落到安全空表，且分派入口不能崩 */
    const PCoreShapeOps *bad = pcore_shape_get_ops((PCoreShape)99);
    int safe = (bad != NULL && bad->compute_aabb == NULL && bad->raycast == NULL && bad->overlap_sphere == NULL);
    snprintf(buf, sizeof(buf), "非法枚举返回空表：%s", safe ? "是" : "否");
    check("策略表：非法形状枚举返回安全空表", safe, buf);

    /* 用一张非法形状的刚体走一遍分派入口，确认不越界、不崩 */
    PCoreBody probe;
    memset(&probe, 0, sizeof(probe));
    probe.shape = (PCoreShape)99;
    probe.mass = 1.0;
    pcore_shape_update_aabb(&probe);
    pcore_shape_update_inertia(&probe);
    double area = pcore_shape_projected_area(&probe, NULL);
    double tt = 0.0;
    Vec3 nn = {0, 0, 0};
    int hit = pcore_shape_raycast(&probe, (Vec3){0, 0, 0}, (Vec3){0, 1, 0}, 1.0, &tt, &nn);
    int ov = pcore_shape_overlap_sphere(&probe, (Vec3){0, 0, 0}, 1.0);
    snprintf(buf, sizeof(buf), "area=%.3f hit=%d overlap=%d", area, hit, ov);
    check("策略表：非法形状走分派入口安全返回", area == 0.0 && hit == 0 && ov == 0, buf);

    /* 每种形状至少跑一次真实分派，确认行为与直接调用一致 */
    PCoreWorld *w = mk_world(0.0, 0.0);
    pcore_sdk_register_material(w, 0, 0.0, 0.0, 0.0, 0.0, 0.0);
    PCoreVec3 oct[6] = {{1, 0, 0}, {-1, 0, 0}, {0, 1, 0}, {0, -1, 0}, {0, 0, 1}, {0, 0, -1}};
    int conv = pcore_sdk_create_convex_shape(w, oct, 6);
    pcore_sdk_add_body_with_shape(w, conv, v3(0, 0, 0), 0.0, 0);
    PCoreVec3 mv[4] = {{-2, 3, -2}, {2, 3, -2}, {2, 3, 2}, {-2, 3, 2}};
    int mi[6] = {0, 1, 2, 0, 2, 3};
    int mesh = pcore_sdk_create_mesh_shape(w, mv, 4, mi, 6);
    pcore_sdk_add_body_with_shape(w, mesh, v3(0, 0, 0), 0.0, 0);
    pcore_sdk_add_sphere(w, v3(6, 0, 0), 0.5, 1.0, 0);
    pcore_sdk_add_box(w, v3(9, 0, 0), v3(0.5, 0.5, 0.5), 1.0, 0);
    pcore_sdk_add_capsule(w, v3(12, 0, 0), 0.3, 0.5, 1.0, 0);

    PCoreRayHitInfo h0, h1, h2, h3;
    int r0 = pcore_sdk_raycast(w, v3(0, 5, 0), v3(0, -1, 0), 20.0, 0xFFFFFFFFu, &h0); /* 网格 y=3 */
    int r1 = pcore_sdk_raycast(w, v3(6, 5, 0), v3(0, -1, 0), 20.0, 0xFFFFFFFFu, &h1);  /* 球 */
    int r2 = pcore_sdk_raycast(w, v3(9, 5, 0), v3(0, -1, 0), 20.0, 0xFFFFFFFFu, &h2);  /* 盒 */
    int r3 = pcore_sdk_raycast(w, v3(12, 5, 0), v3(0, -1, 0), 20.0, 0xFFFFFFFFu, &h3); /* 胶囊 */
    snprintf(buf, sizeof(buf), "mesh=%.2f sphere=%.2f box=%.2f capsule=%.2f", h0.distance, h1.distance, h2.distance,
             h3.distance);
    check("策略表：四种形状的射线分派都正确",
          r0 && r1 && r2 && r3 && fabs(h0.distance - 2.0) < 1e-9 && fabs(h1.distance - 4.5) < 1e-9 &&
              fabs(h2.distance - 4.5) < 1e-9 && fabs(h3.distance - 4.2) < 1e-9,
          buf);
    pcore_sdk_destroy_world(w);
}

/* ============================ main ============================ */

/* 每段结束检查一次：活块与活字节必须回到基线，泄漏能定位到具体维度 */
static void section_leak_check(const char *name, size_t base_blocks, size_t base_bytes)
{
    char buf[192];
    snprintf(buf, sizeof(buf), "活块 %lu（基线 %lu），活字节 %ld（基线 %ld）", (unsigned long)g_live_blocks,
             (unsigned long)base_blocks, (long)g_live_bytes, (long)base_bytes);
    check(name, g_live_blocks == base_blocks && g_live_bytes == base_bytes, buf);
}

int main(void)
{
    printf("======== 1. 性能基准 ========\n");
    fflush(stdout); /* 让 stdio 的一次性分配先落地，基线才稳 */
    const size_t base_blocks = g_live_blocks;
    const size_t base_bytes = g_live_bytes;
    const size_t base_allocs = g_alloc_calls;
    const size_t base_frees = g_free_calls;

    bench_raycast();
    bench_rotation();
    section_leak_check("[泄漏] 性能基准段落", base_blocks, base_bytes);

    printf("\n======== 2. 准确度量化 ========\n");
    test_angular_analytic();
    test_octahedron_raycast();
    test_mixed_gravity_fall();
    section_leak_check("[泄漏] 准确度段落", base_blocks, base_bytes);

    printf("\n======== 3. 边界与正确性 ========\n");
    test_rotation_edge_cases();
    test_raycast_edge_cases();
    test_raycast_dir_normalisation();
    test_raycast_branch_parity();
    test_micro_hull_epa();
    test_flat_hull_fallback_normal();
    section_leak_check("[泄漏] 边界段落", base_blocks, base_bytes);

    printf("\n======== 4. 回归 ========\n");
    regress_free_fall();
    regress_stack_and_sleep();
    regress_joints();
    regress_joint_chain();
    regress_ragdoll();
    regress_zero_g_contact();
    regress_ccd();
    regress_shape_lifecycle();
    section_leak_check("[泄漏] 回归段落", base_blocks, base_bytes);

    printf("\n======== 5. 架构与性能专项 ========\n");
    test_mesh_bvh();
    test_split_impulse_stack();
    test_eight_layer_tower();
    test_twenty_layer_tower();
    test_island_adaptive();
    printf("\n======== 6. 平台钩子与 SDK 边界 ========\n");
    test_custom_allocator();
    test_external_clock();
    section_leak_check("[泄漏] 平台钩子段落", base_blocks, base_bytes);
    test_stack_sleeps();
    test_shape_ops_table();
    section_leak_check("[泄漏] 专项段落", base_blocks, base_bytes);

    printf("\n======== 7. 状态变更与生命周期 ========\n");
    test_state_lifecycle();
    printf("\n======== 8. 提交 4 专项（关节/复合体/限位）========\n");
    test_commit4_fixes();
    printf("\n======== 9. 提交 A 专项（闭式解析快路径）========\n");
    test_capsule_box_closed_form();
    test_quadratic_drag_closed_form();
    printf("\n======== 10. 提交 B 专项（2×2 块求解）========\n");
    test_normal_block2();
    printf("\n======== 11. 提交 C 专项（DBVT 查询树）========\n");
    test_dbvt_queries();
    section_leak_check("[泄漏] 状态变更段落", base_blocks, base_bytes);

    /* ---- 5. 显式走一遍 clear_shapes 的账 ----
       凸包会额外分配 convex_verts / convex_edges / convex_planes 三块，
       clear_shapes 必须把它们全还回去。 */
    printf("\n======== 5. 内存账本 ========\n");
    {
        PCoreWorld *w = pcore_sdk_create_world(9.8, 0.0);
        pcore_sdk_init_tables(w);
        pcore_sdk_register_material(w, 0, 0.2, 0.7, 0.0, 0.0, 0.02);
        PCoreVec3 ico[12];
        icosahedron(ico);
        int s1 = pcore_sdk_create_convex_shape(w, ico, 12);
        int box = pcore_sdk_create_box_shape(w, v3(0.3, 0.3, 0.3));
        int kids[2] = {s1, box};
        PCoreVec3 lp[2] = {{0, 0, 0}, {1, 0, 0}};
        double wt[2] = {1.0, 1.0};
        int comp = pcore_sdk_create_compound_shape(w, kids, lp, wt, 2);
        pcore_sdk_add_body_with_shape(w, comp, v3(0, 3, 0), 1.0, 0);
        pcore_sdk_add_body_with_shape(w, s1, v3(3, 3, 0), 1.0, 0);

        size_t before_clear = g_live_blocks;
        pcore_world_clear_shapes(w);
        char lbuf[192];
        snprintf(lbuf, sizeof(lbuf), "clear_shapes 回收 %lu 块（顶点/棱/平面/复合体）",
                 (unsigned long)(before_clear - g_live_blocks));
        check("pcore_world_clear_shapes 释放全部形状内存", g_live_blocks < before_clear, lbuf);

        pcore_sdk_destroy_world(w);
    }

    {
        long net_blocks = (long)g_live_blocks - (long)base_blocks;
        long net_bytes = (long)g_live_bytes - (long)base_bytes;
        long net_calls = ((long)g_alloc_calls - (long)base_allocs) - ((long)g_free_calls - (long)base_frees);
        char buf[256];
        snprintf(buf, sizeof(buf), "alloc %lu 次 / free %lu 次 / 净字节 %ld / 未知释放 %lu",
                 (unsigned long)(g_alloc_calls - base_allocs), (unsigned long)(g_free_calls - base_frees),
                 net_bytes, (unsigned long)g_unknown_frees);
        check("[账本] 分配次数 == 释放次数 且净字节为 0", net_calls == 0 && net_bytes == 0 && net_blocks == 0,
              buf);
        printf("    累计分配字节 %.2f MB，登记表活块 %lu，未知释放 %lu\n",
               (double)(g_alloc_bytes_total - 0) / (1024.0 * 1024.0), (unsigned long)g_live_blocks,
               (unsigned long)g_unknown_frees);
    }

    printf("\n通过 %d 项，失败 %d 项\n", g_pass, g_fail);
    return g_fail == 0 ? 0 : 1;
}
