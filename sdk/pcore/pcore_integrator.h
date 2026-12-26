#ifndef PCORE_INTEGRATOR_H
#define PCORE_INTEGRATOR_H

/* 积分器策略：把"保守力场 + 单刚体闭式解"的组合从主步进管线里抽出来。

   背景：主循环里原先有三处硬编码的 `w->gravity_source_count > 0` 特判
   （匀强重力要不要置 0、闭式解要不要推进位置、刚体允许不允许睡眠）。
   现在改成两张静态策略表 + 一个 allow_sleep 标记，引力子系统增删源时
   自动调用 pcore_integrator_select() 切换，主循环只查表。 */

#include <stdbool.h>

struct PCoreWorld;

typedef struct PCoreIntegratorOps
{
    const char *name; /* 只给人看（调试器里认表用），引擎逻辑不读它 */
    /* 阶段 A：先把光滑保守力场推进 dt（匀强重力表里是空实现） */
    void (*field_step)(struct PCoreWorld *w, double dt);
    /* 单刚体闭式解里还要再叠加的匀强重力（已由 field_step 处理过的表返回 0） */
    double (*uniform_g)(const struct PCoreWorld *w);
    /* 闭式解是否负责推进位置 */
    bool (*advance_position)(const struct PCoreWorld *w);
    /* 这套积分器允许刚体睡眠吗（轨道运动不允许：远地点一睡轨道就冻死了） */
    bool allow_sleep;
} PCoreIntegratorOps;

/* 匀强重力（默认策略）：重力进单刚体闭式解，无阶段 A，允许睡眠 */
extern const PCoreIntegratorOps pcore_integrator_uniform_ops;
/* 平滑保守力场（平方反比引力源）：Yoshida 四阶辛积分单独推 dt，禁止睡眠 */
extern const PCoreIntegratorOps pcore_integrator_smooth_ops;

/* 按引子系统的当前状态选表（有源 -> smooth，无源 -> uniform） */
void pcore_integrator_select(struct PCoreWorld *w);

#endif
