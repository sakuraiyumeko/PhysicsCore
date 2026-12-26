#include "pcore_gravity.h"

#include <math.h>
#include <string.h>

#include "pcore_integrator.h"
#include "pcore_math.h"
#include "pcore_world.h"

/* ---- 平方反比引力子系统：引力源管理 + Yoshida 四阶辛积分 ------------------
   一阶版把引力当外力累加进 b->force，再由半隐式欧拉推进，积分器只有一阶，
   长轨道会明显甩出去。这里改成算子分裂：先单独把光滑引力场用四阶辛格式推 dt，
   再交给 pcore_single_step 处理匀强重力 / 外部持续力 / 阻尼 / 碰撞约束。

   对称组合（Forest-Ruth / Yoshida）：
       D(c1) K(d1) D(c2) K(d2) D(c3) K(d3) D(c4)
   c = { w1/2, (w1+w0)/2, (w1+w0)/2, w1/2 }
   d = { w1, w0, w1 }
   w1 = 1/(2 - 2^(1/3)),  w0 = -2^(1/3) / (2 - 2^(1/3))
   两组常数各自求和都是 1，整体时间步长守恒；d 中出现负系数是四阶格式的固有代价。 */

/* 在当前位置重新评估所有激活引力源的平方反比加速度（不含自作用） */
static void gravity_accel(const PCoreWorld *w, int body_idx, const PCoreBody *b, Vec3 *out_acc)
{
    out_acc->x = 0.0;
    out_acc->y = 0.0;
    out_acc->z = 0.0;
    if (w->gravity_source_count <= 0)
        return;
    /* 匀强重力也一起进四阶辛格式：这样"中心天体 + 地面重力"的混合场里
       自由落体不会有每步 ½gΔt² 的位置截断误差 */
    double eps2 = w->gravity_softening * w->gravity_softening;
    out_acc->y -= w->gravity;
    for (int s = 0; s < w->gravity_source_count; ++s)
    {
        const PCoreGravitySource *g = &w->gravity_sources[s];
        if (!g->active || g->mu == 0.0)
            continue;
        if (g->body_id == body_idx)
            continue; /* 不自己吸自己 */
        Vec3 src = g->pos;
        if (g->body_id >= 0 && g->body_id < w->body_count && w->bodies[g->body_id].active)
            src = w->bodies[g->body_id].pos; /* 跟随刚体的源 */
        Vec3 d = v3_sub(src, b->pos);
        double r2 = v3_dot(d, d) + eps2;
        if (r2 < 1e-12)
            continue;
        double k = g->mu / (r2 * sqrt(r2)); /* mu / r^3 */
        out_acc->x += d.x * k;
        out_acc->y += d.y * k;
        out_acc->z += d.z * k;
    }
}

/* 位置漂移：x += p/m * h */
static void gravity_drift(PCoreWorld *w, double h)
{
    for (int i = 0; i < w->body_count; ++i)
    {
        PCoreBody *b = &w->bodies[i];
        if (!b->active || b->sleeping || b->mass <= 0.0)
            continue;
        double h_over_m = h / b->mass;
        b->pos.x += b->mom.x * h_over_m;
        b->pos.y += b->mom.y * h_over_m;
        b->pos.z += b->mom.z * h_over_m;
    }
}

/* 速度踢动：p += F(x) * h，先把所有加速度算完再统一更新，
   这样 N 体模式下每个刚体看到的都是同一时刻的邻居位置（不是 Gauss-Seidel 顺序） */
static void gravity_kick(PCoreWorld *w, double h)
{
    Vec3 acc[PCORE_MAX_BODIES];
    for (int i = 0; i < w->body_count; ++i)
    {
        PCoreBody *b = &w->bodies[i];
        if (!b->active || b->sleeping || b->mass <= 0.0)
            continue;
        gravity_accel(w, i, b, &acc[i]);
    }
    for (int i = 0; i < w->body_count; ++i)
    {
        PCoreBody *b = &w->bodies[i];
        if (!b->active || b->sleeping || b->mass <= 0.0)
            continue;
        double hm = b->mass * h;
        b->mom.x += acc[i].x * hm;
        b->mom.y += acc[i].y * hm;
        b->mom.z += acc[i].z * hm;
    }
}

/* 对一个子步 dt 施加四阶辛引力推进（没有引力源时直接返回） */
void pcore_gravity_yoshida_step(PCoreWorld *w, double dt)
{
    if (!w || w->gravity_source_count <= 0 || dt <= 0.0)
        return;
    static const double c[4] = {0.6756035959798288, -0.1756035959798288,
                                -0.1756035959798288, 0.6756035959798288};
    static const double d[3] = {1.3512071919596578, -1.7024143839193154,
                                1.3512071919596578};
    for (int stage = 0; stage < 3; ++stage)
    {
        gravity_drift(w, c[stage] * dt);
        gravity_kick(w, d[stage] * dt);
    }
    gravity_drift(w, c[3] * dt);
}

int pcore_world_add_gravity_source(PCoreWorld *w, Vec3 pos, double mu)
{
    if (!w || w->gravity_source_count >= PCORE_MAX_GRAVITY_SOURCES)
        return PCORE_INVALID_INDEX;
    int id = w->gravity_source_count++;
    w->gravity_sources[id].active = true;
    w->gravity_sources[id].pos = pos;
    w->gravity_sources[id].mu = mu;
    w->gravity_sources[id].body_id = -1;
    /* 有引力源就不该让刚体“睡着”，否则轨道会突然冻住 */
    for (int i = 0; i < w->body_count; ++i)
    {
        w->bodies[i].sleeping = false;
        w->bodies[i].sleep_timer = 0.0;
    }
    /* 引力子系统负责切换积分器策略：主循环不再特判 gravity_source_count */
    pcore_integrator_select(w);
    return id;
}

int pcore_world_add_gravity_source_for_body(PCoreWorld *w, int body_id, double mu)
{
    if (!w || body_id < 0 || body_id >= w->body_count || !w->bodies[body_id].active)
        return PCORE_INVALID_INDEX;
    if (w->gravity_source_count >= PCORE_MAX_GRAVITY_SOURCES)
        return PCORE_INVALID_INDEX;
    int id = w->gravity_source_count++;
    w->gravity_sources[id].active = true;
    w->gravity_sources[id].pos = w->bodies[body_id].pos;
    w->gravity_sources[id].mu = mu;
    w->gravity_sources[id].body_id = body_id;
    for (int i = 0; i < w->body_count; ++i)
    {
        w->bodies[i].sleeping = false;
        w->bodies[i].sleep_timer = 0.0;
    }
    pcore_integrator_select(w);
    return id;
}

void pcore_world_clear_gravity_sources(PCoreWorld *w)
{
    if (!w)
        return;
    memset(w->gravity_sources, 0, sizeof(w->gravity_sources));
    w->gravity_source_count = 0;
    pcore_integrator_select(w);
}

void pcore_world_set_gravity_source_pos(PCoreWorld *w, int idx, Vec3 pos)
{
    if (!w || idx < 0 || idx >= w->gravity_source_count)
        return;
    w->gravity_sources[idx].pos = pos;
}

void pcore_world_set_gravity_source_mu(PCoreWorld *w, int idx, double mu)
{
    if (!w || idx < 0 || idx >= w->gravity_source_count)
        return;
    w->gravity_sources[idx].mu = mu;
}

void pcore_world_set_gravity_softening(PCoreWorld *w, double softening)
{
    if (!w)
        return;
    w->gravity_softening = (softening > 0.0) ? softening : 0.0;
}

/* 把刚体摆成以某个源为中心的圆轨道：v = sqrt(mu / r)，方向沿切向 */
void pcore_world_set_circular_orbit(PCoreWorld *w, int body_id, int source_idx)
{
    if (!w || body_id < 0 || body_id >= w->body_count || !w->bodies[body_id].active)
        return;
    if (source_idx < 0 || source_idx >= w->gravity_source_count)
        return;
    const PCoreGravitySource *g = &w->gravity_sources[source_idx];
    Vec3 src = g->pos;
    if (g->body_id >= 0 && g->body_id < w->body_count && w->bodies[g->body_id].active)
        src = w->bodies[g->body_id].pos;
    PCoreBody *b = &w->bodies[body_id];
    Vec3 r = v3_sub(b->pos, src);
    double dist = v3_len(r);
    if (dist < 1e-9 || g->mu <= 0.0)
        return;
    Vec3 up = {0.0, 1.0, 0.0};
    Vec3 tangent = v3_cross(r, up);
    if (v3_len_sq(tangent) < 1e-12)
    {
        /* 半径和 Y 轴共线时换一个参考轴 */
        Vec3 fallback = {1.0, 0.0, 0.0};
        tangent = v3_cross(r, fallback);
    }
    double tl = v3_len(tangent);
    if (tl < 1e-12)
        return;
    tangent = v3_scale(tangent, 1.0 / tl);
    double speed = sqrt(g->mu / dist);
    b->mom = v3_scale(tangent, speed * b->mass);
    b->sleeping = false;
    b->sleep_timer = 0.0;
}

/* 世界重置时把引力子系统也清空（world_init 调用） */
void pcore_gravity_reset(PCoreWorld *w)
{
    if (!w)
        return;
    memset(w->gravity_sources, 0, sizeof(w->gravity_sources));
    w->gravity_source_count = 0;
    w->gravity_softening = 0.0;
    pcore_integrator_select(w);
}
