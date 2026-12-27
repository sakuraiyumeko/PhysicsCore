/* §5.4 物理轨迹自检探针（零漂移标尺）
 *
 * 为什么要有它：耗时 / 流形数 / 入睡数只能证明"没崩"，证明不了"物理是对的"。
 * 纯重构（拆函数、挪结构体、去重）的验收标准是"逐位一致"，而逐位一致必须
 * 拿**刚体状态本身**比，不能拿帧时比。
 *
 * 三个场景（覆盖 §5.4 要求的三组）：
 *   1) tower   20 层方块塔（0.3 + i*0.6，half 0.3），1000 步 / 14 迭代，
 *              抽第 1 / 60 / 300 / 600 / 1000 帧；
 *   2) spheres 15 球金字塔从 6 m 高处落下堆叠倾倒（顶层给 2 kg·m/s 横向动量），
 *              600 步，每 30 帧抽一帧；
 *   3) chain   8 节球铰链（顶部静态盒 + 8 个动态盒），600 步 / 14 迭代，
 *              每 50 帧抽一帧。
 *
 * 输出两种视图：
 *   --dump            机器可读行（%.17g，double 往返无损）→ 存成基线文件
 *   --check <file>    逐行逐 token 比对基线，报告首个不一致 + 全量最大偏差
 *   （无参数）        人眼视图：pos / |mom| / mom 方向 / |ω| / manifold / sleeping
 *
 * 编译（仓库根目录）：
 *   gcc -O2 -std=c11 -Wall -Wextra tests/pcore_trajectory.c sdk/pcore/<全部>.c \
 *       -Iinclude -Isdk/pcore -lm -o build/traj.exe
 *
 * 用法：
 *   ./build/traj.exe                                  # 人眼审一遍
 *   ./build/traj.exe --dump > /tmp/t.txt              # 全精度快照
 *   ./build/traj.exe --check tests/baselines/trajectory_baseline.txt
 */
#include "pcore_api.h"
#include "pcore_math.h"
#include "pcore_single.h"
#include "pcore_world.h"

#include <math.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

typedef enum
{
    VIEW_HUMAN = 0,
    VIEW_DUMP = 1,
    VIEW_CHECK = 2
} ViewMode;

static ViewMode g_mode = VIEW_HUMAN;

/* ---------- 基线比对状态 ---------- */
static FILE *g_base = NULL;
static long g_base_line = 0;
static long g_mismatch_lines = 0;
static long g_compared_lines = 0;
static long g_first_bad_line = -1;
static char g_first_bad_detail[1024];
static double g_max_dev = 0.0;

static PCoreVec3 v3(double x, double y, double z)
{
    PCoreVec3 v = {x, y, z};
    return v;
}

static PCoreWorld *mk_world(double g)
{
    PCoreWorld *w = pcore_sdk_create_world(g, 0.0);
    pcore_sdk_init_tables(w);
    return w;
}

static int body_manifold_count(const PCoreWorld *w, int id)
{
    int c = 0;
    for (int m = 0; m < w->contacts.count; ++m)
    {
        const PCoreManifold *mf = &w->contacts.manifolds[m];
        if (mf->body_a == id || mf->body_b == id)
            c++;
    }
    return c;
}

/* ---------- 逐 token 比对一行 ---------- */
static void compare_line(const char *got)
{
    char base[1024];
    if (!g_base || !fgets(base, (int)sizeof(base), g_base))
    {
        if (g_first_bad_line < 0)
        {
            g_first_bad_line = g_base_line + 1;
            snprintf(g_first_bad_detail, sizeof(g_first_bad_detail), "基线提前结束（缺这一行）");
        }
        g_mismatch_lines++;
        g_base_line++;
        return;
    }
    g_base_line++;
    g_compared_lines++;

    size_t blen = strlen(base);
    while (blen > 0 && (base[blen - 1] == '\n' || base[blen - 1] == '\r'))
        base[--blen] = '\0';

    const char *p = base;
    const char *q = got;
    for (;;)
    {
        while (*p == ' ')
            p++;
        while (*q == ' ')
            q++;
        if (*p == '\0' || *q == '\0')
        {
            if (*p != *q)
            {
                g_mismatch_lines++;
                if (g_first_bad_line < 0)
                {
                    g_first_bad_line = g_base_line;
                    snprintf(g_first_bad_detail, sizeof(g_first_bad_detail),
                             "token 个数不同\n  基线: %.300s\n  当前: %.300s", base, got);
                }
            }
            return;
        }
        const char *pe = p;
        while (*pe && *pe != ' ')
            pe++;
        const char *qe = q;
        while (*qe && *qe != ' ')
            qe++;
        size_t plen = (size_t)(pe - p), qlen = (size_t)(qe - q);
        if (plen != qlen || memcmp(p, q, plen) != 0)
        {
            /* 数值 token：算出偏差；文法 token 不一致就直接记 */
            char pb[64], qb[64];
            if (plen < sizeof(pb) && qlen < sizeof(qb))
            {
                memcpy(pb, p, plen);
                pb[plen] = '\0';
                memcpy(qb, q, qlen);
                qb[qlen] = '\0';
                double x = strtod(pb, NULL), y = strtod(qb, NULL);
                double dev = fabs(x - y);
                if (dev > g_max_dev)
                    g_max_dev = dev;
            }
            g_mismatch_lines++;
            if (g_first_bad_line < 0)
            {
                g_first_bad_line = g_base_line;
                snprintf(g_first_bad_detail, sizeof(g_first_bad_detail),
                         "token '%.*s' != '%.*s'\n  基线: %.300s\n  当前: %.300s", (int)plen, p, (int)qlen, q, base, got);
            }
        }
        p = pe;
        q = qe;
    }
}

static void emit(const char *fmt, ...)
{
    char line[1024];
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(line, sizeof(line), fmt, ap);
    va_end(ap);
    if (g_mode == VIEW_DUMP)
        printf("%s\n", line);
    else if (g_mode == VIEW_CHECK)
        compare_line(line);
}

/* ---------- 能量：用来区分"能量注入"与"堆在塌" ---------- */
static double total_kinetic(const PCoreWorld *w, const int *ids, int n)
{
    double ke = 0.0;
    for (int k = 0; k < n; ++k)
    {
        const PCoreBody *b = &w->bodies[ids[k]];
        if (b->mass <= 0.0)
            continue;
        ke += 0.5 * v3_dot(b->mom, b->mom) / b->mass;
        Vec3 axes[3];
        pcore_single_quat_axes(b->rot, axes);
        Vec3 om = pcore_single_ang_vel(b, axes);
        ke += 0.5 * v3_dot(om, b->ang_mom);
    }
    return ke;
}

/* 重力势能（参考面 y = 0）。绝对大小没意义，只看 KE 上升时 PE 是否同步下降。 */
static double total_potential(const PCoreWorld *w, const int *ids, int n)
{
    double pe = 0.0;
    for (int k = 0; k < n; ++k)
    {
        const PCoreBody *b = &w->bodies[ids[k]];
        if (b->mass <= 0.0)
            continue;
        pe += b->mass * w->gravity * b->pos.y;
    }
    return pe;
}

/* ---------- 人眼视图 ---------- */
/* 列场景专用：多打两列"接触冲量"。为什么要它——
   光看 pos 只能说"它没倒"，看不出是"在算"还是"被冻住"，也看不出谁在扛谁的重量。 */
static int g_show_impulse = 0;

/* 该刚体本步收到的接触冲量与折算竖向力。
   约定：manifold.normal 严格从 body_a 指向 body_b，所以作用在 A 上的法向冲量沿 -normal。
   把一步内的冲量除以 dt 就是平均力（N），直接和 m·g 比就知道它扛了几层。 */
static void body_impulse(const PCoreWorld *w, int id, double dt, double *out_jn, double *out_jt, double *out_fy,
                         int *out_pts)
{
    double jn = 0.0, jt = 0.0, fy = 0.0;
    int pts = 0;
    for (int m = 0; m < w->contacts.count; ++m)
    {
        const PCoreManifold *mf = &w->contacts.manifolds[m];
        double sign;
        if (mf->body_a == id)
            sign = -1.0;
        else if (mf->body_b == id)
            sign = +1.0;
        else
            continue;
        for (int p = 0; p < mf->point_count; ++p)
        {
            const PCoreContactPoint *cp = &mf->points[p];
            jn += fabs(cp->acc_jn);
            jt += sqrt(cp->acc_jt1 * cp->acc_jt1 + cp->acc_jt2 * cp->acc_jt2);
            fy += sign * (cp->acc_jn * mf->normal.y + cp->acc_jt1 * mf->tangent1.y +
                          cp->acc_jt2 * mf->tangent2.y);
            pts++;
        }
    }
    *out_jn = jn;
    *out_jt = jt;
    *out_fy = (dt > 0.0) ? fy / dt : 0.0;
    *out_pts = pts;
}

static void human_header(const char *scene, int frame, const PCoreWorld *w, const int *ids, int n)
{
    if (g_mode != VIEW_HUMAN)
        return;
    double ke = total_kinetic(w, ids, n), pe = total_potential(w, ids, n);
    printf("\n=== %s | frame %d | manifolds %d | bodies %d | KE %.6f PE %.3f E %.6f ===\n", scene, frame,
           w->contacts.count, n, ke, pe, ke + pe);
    if (g_show_impulse)
        printf("  id  slp man        pos(x,y,z)                  |mom|    |w|    mom_hat(u)      Fy(N)  m*g    Jn    |Jt|  pts\n");
    else
        printf("  id  slp man        pos(x,y,z)                  |mom|    |w|    mom_hat(u)\n");
}

static void human_body(const PCoreWorld *w, int id)
{
    if (g_mode != VIEW_HUMAN)
        return;
    const PCoreBody *b = &w->bodies[id];
    Vec3 axes[3];
    pcore_single_quat_axes(b->rot, axes);
    Vec3 om = pcore_single_ang_vel(b, axes);
    double pm = v3_len(b->mom), om_mag = v3_len(om);
    double ux = 0, uy = 0, uz = 0;
    if (pm > 1e-12)
    {
        ux = b->mom.x / pm;
        uy = b->mom.y / pm;
        uz = b->mom.z / pm;
    }
    if (g_show_impulse)
    {
        double jn, jt, fy;
        int pts;
        body_impulse(w, id, 1.0 / 120.0, &jn, &jt, &fy, &pts);
        printf("  %2d   %c   %2d  %10.5f %10.5f %10.5f   %8.4f %7.4f   %6.3f %6.3f %6.3f  %7.2f %5.1f  %6.4f %6.4f  %d\n",
               id, b->sleeping ? 'S' : '.', body_manifold_count(w, id), b->pos.x, b->pos.y, b->pos.z, pm, om_mag, ux,
               uy, uz, fy, b->mass * w->gravity, jn, jt, pts);
        return;
    }
    printf("  %2d   %c   %2d  %10.5f %10.5f %10.5f   %8.4f %7.4f   %6.3f %6.3f %6.3f\n", id,
           b->sleeping ? 'S' : '.', body_manifold_count(w, id), b->pos.x, b->pos.y, b->pos.z, pm, om_mag, ux, uy, uz);
}

/* ---------- 单帧采样：人眼视图 + 机器行 ----------
   ids 必须显式给：场景里可能有静态墙/静态锚点排在前面的刚体槽位上，
   按 bodies[0..n-1] 采样会把墙当成被审计的刚体，还会漏掉真正的球。 */
static void sample(const char *scene, int frame, PCoreWorld *w, const int *ids, int n)
{
    human_header(scene, frame, w, ids, n);
    emit("S %s F %d MAN %d N %d", scene, frame, w->contacts.count, n);
    for (int k = 0; k < n; ++k)
    {
        int id = ids[k];
        const PCoreBody *b = &w->bodies[id];
        human_body(w, id);
        emit("B %d P %.17g %.17g %.17g Q %.17g %.17g %.17g %.17g M %.17g %.17g %.17g L %.17g %.17g %.17g S %d C %d", id,
             b->pos.x, b->pos.y, b->pos.z, b->rot.w, b->rot.x, b->rot.y, b->rot.z, b->mom.x, b->mom.y, b->mom.z,
             b->ang_mom.x, b->ang_mom.y, b->ang_mom.z, b->sleeping ? 1 : 0, body_manifold_count(w, id));
    }
}

static void summary(const char *scene, const PCoreWorld *w, const int *ids, int n)
{
    if (g_mode != VIEW_HUMAN)
        return;
    double max_xz = 0.0, max_pm = 0.0;
    int asleep = 0;
    for (int k = 0; k < n; ++k)
    {
        const PCoreBody *b = &w->bodies[ids[k]];
        double xz = sqrt(b->pos.x * b->pos.x + b->pos.z * b->pos.z);
        if (xz > max_xz)
            max_xz = xz;
        double pm = v3_len(b->mom);
        if (pm > max_pm)
            max_pm = pm;
        if (b->sleeping)
            asleep++;
    }
    printf("  >> %s 汇总：入睡 %d/%d  max|xz| %.5f  max|mom| %.5f  KE %.6g  skip_solves %d\n", scene, asleep, n,
           max_xz, max_pm, total_kinetic(w, ids, n), w->islands.skip_manifold_solves);
}

/* ---------- 场景 1：20 层塔 ---------- */
static void scene_tower(void)
{
    const int layers = 20, iters = 14, steps = 1000;
    const int marks[5] = {1, 60, 300, 600, 1000};
    PCoreWorld *w = mk_world(9.8);
    pcore_sdk_register_material(w, 0, 0.2, 0.7, 0.0, 0.0, 0.02);
    pcore_sdk_add_plane(w, v3(0, 0, 0), v3(0, 1, 0), 0);
    int ids[20];
    for (int i = 0; i < layers; ++i)
        ids[i] = pcore_sdk_add_box(w, v3(0, 0.3 + i * 0.6, 0), v3(0.3, 0.3, 0.3), 1.0, 0);

    int mk = 0;
    for (int s = 1; s <= steps; ++s)
    {
        pcore_sdk_step(w, 1.0 / 120.0, 1, iters);
        if (mk < 5 && s == marks[mk])
        {
            sample("tower", s, w, ids, layers);
            mk++;
        }
    }
    summary("tower", w, ids, layers);
    pcore_sdk_destroy_world(w);
}

/* ---------- 场景 2：15 球金字塔从高处落下堆叠倾倒（四壁兜住，才会真的静止入睡） ----------
   为什么不给平地：medium_density = 0 且没有滚动阻力，球在平面上是纯滚动——摩擦不耗能，
   物理上它们会永远滚下去，永远不得睡。要想验"逐个入睡"就必须用墙把水平动量消耗掉。 */
static void scene_spheres(void)
{
    const int rows = 5, steps = 900, stride = 30;
    const double r = 0.2, drop_y = 5.0;
    PCoreWorld *w = mk_world(9.8);
    pcore_sdk_register_material(w, 0, 0.3, 0.5, 0.0, 0.0, 0.02);
    pcore_sdk_add_plane(w, v3(0, 0, 0), v3(0, 1, 0), 0);
    /* 四壁：静态盒，把堆限制在 |x| < 2.0 / |z| < 1.0 里 */
    pcore_sdk_add_box(w, v3(-2.2, 1.5, 0), v3(0.2, 1.5, 1.2), 0.0, 0);
    pcore_sdk_add_box(w, v3(2.2, 1.5, 0), v3(0.2, 1.5, 1.2), 0.0, 0);
    pcore_sdk_add_box(w, v3(0, 1.5, -1.2), v3(2.0, 1.5, 0.2), 0.0, 0);
    pcore_sdk_add_box(w, v3(0, 1.5, 1.2), v3(2.0, 1.5, 0.2), 0.0, 0);

    int ids[16], n = 0;
    for (int row = 0; row < rows; ++row)
    {
        int cnt = rows - row;
        for (int k = 0; k < cnt; ++k)
        {
            double x = ((double)k - 0.5 * (double)(cnt - 1)) * 0.42;
            double y = drop_y + (double)row * 0.40;
            ids[n++] = pcore_sdk_add_sphere(w, v3(x, y, 0.0), r, 1.0, 0);
        }
    }
    /* 顶层给一个横向动量：对称落体只会轻轻散开，倾倒才看得出"碰撞后朝分离方向" */
    pcore_sdk_set_momentum(w, ids[n - 1], v3(2.0, 0.0, 0.0));

    for (int s = 1; s <= steps; ++s)
    {
        pcore_sdk_step(w, 1.0 / 120.0, 1, 8);
        if (s == 1 || s % stride == 0)
            sample("spheres", s, w, ids, n);
    }
    summary("spheres", w, ids, n);
    pcore_sdk_destroy_world(w);
}

/* ---------- 场景 3：8 节球铰链 ---------- */
static void scene_chain(void)
{
    const int N = 8, steps = 600, stride = 50, iters = 14;
    const double hy = 0.2;
    /* 段长 = 2*hy：关节初始就是满足的。写成 0.5 会让第一帧就带着 25% 的约束违反，
       那一帧的"拉长"量测的是初始摆位，不是求解器。 */
    const double seg = 2.0 * hy;
    PCoreWorld *w = mk_world(9.8);
    pcore_sdk_register_material(w, 0, 0.2, 0.7, 0.0, 0.0, 0.02);

    int top = pcore_sdk_add_box(w, v3(0, 10, 0), v3(0.2, hy, 0.2), 0.0, 0);
    int ids[16], aud[16];
    for (int i = 0; i < N; ++i)
        ids[i] = pcore_sdk_add_box(w, v3(0, 10 - (i + 1) * seg, 0), v3(0.2, hy, 0.2), 1.0, 0);
    pcore_sdk_add_ball_joint(w, top, ids[0], v3(0, -hy, 0), v3(0, hy, 0));
    for (int i = 0; i + 1 < N; ++i)
        pcore_sdk_add_ball_joint(w, ids[i], ids[i + 1], v3(0, -hy, 0), v3(0, hy, 0));
    aud[0] = top; /* 静态锚点也入审计表：它的 pos/rot 被改了就说明关节把静态端也动了 */
    for (int i = 0; i < N; ++i)
        aud[1 + i] = ids[i];

    for (int s = 1; s <= steps; ++s)
    {
        pcore_sdk_step(w, 1.0 / 120.0, 1, iters);
        if (s == 1 || s % stride == 0)
            sample("chain", s, w, aud, 1 + N);
    }
    /* 段长拉伸是链条唯一可靠的定量判据：理想锚点间距 = 2*hy */
    double max_seg = 0.0;
    for (int i = 0; i + 1 < N; ++i)
    {
        const PCoreBody *a = &w->bodies[ids[i]];
        const PCoreBody *b = &w->bodies[ids[i + 1]];
        double dx = a->pos.x - b->pos.x, dy = a->pos.y - b->pos.y, dz = a->pos.z - b->pos.z;
        double d = sqrt(dx * dx + dy * dy + dz * dz);
        if (d > max_seg)
            max_seg = d;
    }
    if (g_mode == VIEW_HUMAN)
        printf("  >> chain 最大段长 %.5f（理想 %.4f，拉长 %.2f%%）\n", max_seg, 2 * hy,
               100.0 * (max_seg - 2 * hy) / (2 * hy));
    summary("chain", w, aud, 1 + N);
    pcore_sdk_destroy_world(w);
}

/* 接触法线与竖直方向的夹角（度），取该刚体冲量最大的那条接触。
   为什么要它：球堆"糖葫芦"的关键是——两个球心横向错位几厘米，接触法线却仍只歪几度，
   于是摩擦力轻松扛住切向载荷，整列看起来像一根刚性斜杆。 */
static double body_worst_tilt_deg(const PCoreWorld *w, int id)
{
    double best_jn = -1.0, tilt = 0.0;
    for (int m = 0; m < w->contacts.count; ++m)
    {
        const PCoreManifold *mf = &w->contacts.manifolds[m];
        if (mf->body_a != id && mf->body_b != id)
            continue;
        double jn = 0.0;
        for (int p = 0; p < mf->point_count; ++p)
            jn += fabs(mf->points[p].acc_jn);
        if (jn > best_jn)
        {
            best_jn = jn;
            double h = sqrt(mf->normal.x * mf->normal.x + mf->normal.z * mf->normal.z);
            tilt = atan2(h, fabs(mf->normal.y)) * 180.0 / PCORE_PI;
        }
    }
    return tilt;
}

/* ---------- 场景 4a：地面垂直单列 8 球 + 顶部微小扰动（"糖葫芦"的切变形态） ----------
   为什么必需：前面的 15 球金字塔是"从高处砸下来"，搭完就散；实机里出现的是一根垂直球柱，
   底下已经滚散、上面一整串却像刚性斜杆一样挂着。这种"亚稳楔紧态"只有从"静止叠好 + 极小扰动"
   才能复现，而且必须打印接触冲量与法线倾角才看得出来它到底是在算还是被冻住。 */
static void print_contacts(const PCoreWorld *w)
{
    if (g_mode != VIEW_HUMAN)
        return;
    printf("    contacts(bodies: a-b) jn / jt / pen(mm):");
    for (int m = 0; m < w->contacts.count; ++m)
    {
        const PCoreManifold *mf = &w->contacts.manifolds[m];
        double jn = 0.0, jt = 0.0, pen = 0.0;
        for (int p = 0; p < mf->point_count; ++p)
        {
            jn += fabs(mf->points[p].acc_jn);
            jt += sqrt(mf->points[p].acc_jt1 * mf->points[p].acc_jt1 +
                       mf->points[p].acc_jt2 * mf->points[p].acc_jt2);
            if (mf->points[p].penetration > pen)
                pen = mf->points[p].penetration;
        }
        printf(" %d-%d %.4f/%.4f/%.1f", mf->body_a, mf->body_b, jn, jt, pen * 1000.0);
    }
    printf("\n");
}

static PCoreWorld *mk_column(int ids[8], double lateral_step)
{
    const double r = 0.2, gap = 0.3995; /* 间距比 2r 小 0.5 mm：上来就有接触 */
    PCoreWorld *w = mk_world(9.8);
    pcore_sdk_register_material(w, 0, 0.2, 0.7, 0.0, 0.0, 0.02);
    pcore_sdk_add_plane(w, v3(0, 0, 0), v3(0, 1, 0), 0);
    /* lateral_step：每层一个极小的横向台阶。真实球不会完美对中，
       而完美对中的列在触地后也会完美重列——看不出"散开"，所以只给
       col_knock 加 0.4 mm 台阶（远小于半径 r=0.2 m，仍是"几乎对中"）。 */
    for (int i = 0; i < 8; ++i)
        ids[i] = pcore_sdk_add_sphere(w, v3((double)i * lateral_step, r + (double)i * gap, 0), r, 1.0, 0);
    return w;
}

static int count_asleep(const PCoreWorld *w, const int *ids, int n)
{
    int c = 0;
    for (int i = 0; i < n; ++i)
        c += w->bodies[ids[i]].sleeping ? 1 : 0;
    return c;
}

static void column_sample(const char *tag, int s, PCoreWorld *w, const int *ids, int n)
{
    sample(tag, s, w, ids, n);
    if (g_mode == VIEW_HUMAN)
    {
        printf("    tilt(deg):");
        for (int i = 0; i < n; ++i)
            printf(" %4.1f", body_worst_tilt_deg(w, ids[i]));
        printf("\n    island: size=%d layer=%d shock=%d iter=%d  asleep=%d/%d\n", w->islands.size[0], w->islands.max_layer[0],
               w->islands.shock_limit[0], w->islands.iter_limit[0], count_asleep(w, ids, n), n);
        print_contacts(w);
    }
}

/* ---------- 场景 4b：静置入睡之后把底球摘掉（"悬在半空"的形态） ---------- */
static void scene_column_knock(void)
{
    const int N = 8, settle = 600, after = 600;
    int ids[8];
    PCoreWorld *w = mk_column(ids, 0.0004);

    g_show_impulse = 1;
    for (int s = 1; s <= settle + after; ++s)
    {
        if (s == settle + 1)
        {
            bool ok = pcore_sdk_remove_body(w, ids[0]);
            if (g_mode == VIEW_HUMAN)
                printf("\n\n### 第 %d 帧：remove_body(底球 %d) -> %s；上面 7 个都在睡，看会不会醒 ###\n", s, ids[0],
                       ok ? "成功" : "失败");
        }
        pcore_sdk_step(w, 1.0 / 120.0, 1, 14);
        if (s % 60 == 0 || (s >= settle && s % 10 == 0))
            column_sample("col_knock", s, w, ids + 1, N - 1);
    }
    g_show_impulse = 0;
    summary("col_knock", w, ids + 1, N - 1);
    pcore_sdk_destroy_world(w);
}

/* ---------- 场景 4a 主体：顶部 0.15 kg·m/s 横向扰动（观察"切变但不散架"） ---------- */
static void scene_column(void)
{
    const int N = 8, steps = 300, iter = 14;
    int ids[8];
    PCoreWorld *w = mk_column(ids, 0.0);
    pcore_sdk_set_momentum(w, ids[N - 1], v3(0.15, 0.0, 0.0));

    g_show_impulse = 1;
    for (int s = 1; s <= steps; ++s)
    {
        pcore_sdk_step(w, 1.0 / 120.0, 1, iter);
        if (s % 10 == 0)
            column_sample("column", s, w, ids, N);
    }
    g_show_impulse = 0;
    summary("column", w, ids, N);
    pcore_sdk_destroy_world(w);
}

/* ---------- 场景 5：带 local_rot 的复合体砸地 ----------
   提交 4 的四组修复里有两组（子形状朝向、复合体-平面剪枝）在原来的五个场景里
   一条都碰不到，所以专门加一组：三个复合体，每个由两根 45° 斜装的长条组成。
   AABB / 惯量 / 射线 / 平面剪枝任何一条退化，这里的位置与姿态都会变。 */
static void scene_compound(void)
{
    const int steps = 600, stride = 60;
    PCoreWorld *w = mk_world(9.8);
    pcore_sdk_register_material(w, 0, 0.2, 0.7, 0.0, 0.0, 0.02);
    pcore_sdk_add_plane(w, v3(0, 0, 0), v3(0, 1, 0), 0);
    int rod = pcore_sdk_create_box_shape(w, v3(0.45, 0.05, 0.05));
    /* 四元数是半角：45° 绕 z 是 w=cos(22.5°)=0.92388, z=sin(22.5°)=0.38268。
       写成 0.7071/0.7071 是 90°——那样杆子会立起来，AABB 退化成不旋转的样子，测不出东西。 */
    const double qc = 0.9238795325112867, qs = 0.3826834323650898;
    PCoreQuat rot[2] = {{qc, 0.0, 0.0, qs}, {qc, 0.0, 0.0, -qs}}; /* +45° / -45° 绕 z */
    PCoreVec3 lp[2] = {{-0.12, 0.0, 0.0}, {0.12, 0.0, 0.0}};
    double wt[2] = {1.0, 1.0};
    int kids[2] = {rod, rod};
    int comp = pcore_sdk_create_compound_shape_ex(w, kids, lp, rot, wt, 2);
    int ids[3];
    for (int i = 0; i < 3; ++i)
        ids[i] = pcore_sdk_add_body_with_shape(w, comp, v3(1.5 * (double)(i - 1), 2.0 + 0.5 * (double)i, 0), 1.0, 0);

    for (int s = 1; s <= steps; ++s)
    {
        pcore_sdk_step(w, 1.0 / 120.0, 1, 12);
        if (s % stride == 0)
            sample("compound", s, w, ids, 3);
    }
    summary("compound", w, ids, 3);
    pcore_sdk_destroy_world(w);
}

int main(int argc, char **argv)
{
    if (argc > 1 && strcmp(argv[1], "--dump") == 0)
        g_mode = VIEW_DUMP;
    else if (argc > 2 && strcmp(argv[1], "--check") == 0)
    {
        g_mode = VIEW_CHECK;
        g_base = fopen(argv[2], "r");
        if (!g_base)
        {
            fprintf(stderr, "打不开基线文件：%s\n", argv[2]);
            return 2;
        }
    }

    scene_tower();
    scene_spheres();
    scene_chain();
    scene_column();
    scene_column_knock();
    scene_compound();

    if (g_mode == VIEW_CHECK)
    {
        char extra[256];
        int tail = 0;
        while (fgets(extra, sizeof(extra), g_base))
        {
            size_t l = strlen(extra);
            while (l > 0 && (extra[l - 1] == '\n' || extra[l - 1] == '\r'))
                extra[--l] = '\0';
            if (l == 0)
                continue;
            tail++;
        }
        fclose(g_base);
        if (tail > 0)
        {
            g_mismatch_lines += tail;
            if (g_first_bad_line < 0)
            {
                g_first_bad_line = g_base_line + 1;
                snprintf(g_first_bad_detail, sizeof(g_first_bad_detail), "基线还有 %d 行多余内容", tail);
            }
        }
        printf("轨迹比对：%ld 行，不一致 %ld 行，最大数值偏差 %.3g\n", g_compared_lines, g_mismatch_lines, g_max_dev);
        if (g_mismatch_lines == 0)
        {
            printf("ZERO-DRIFT PASS（逐位一致）\n");
            return 0;
        }
        printf("ZERO-DRIFT FAIL：首个不一致在第 %ld 行\n  %s\n", g_first_bad_line, g_first_bad_detail);
        return 1;
    }
    return 0;
}
