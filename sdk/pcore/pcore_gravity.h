#ifndef PCORE_GRAVITY_H
#define PCORE_GRAVITY_H

/* 平方反比引力子系统。
   对外的引力源配置 API 仍以 pcore_world_* 的形式声明在 pcore_world.h 里
   （保持既有公开签名不变），这里只额外暴露世界步进与重置需要的两个入口。 */

#include "pcore_types.h"

struct PCoreWorld;

/* 阶段 A：把光滑引力场用 Yoshida 四阶辛格式推进 dt（无引力源时立即返回） */
void pcore_gravity_yoshida_step(struct PCoreWorld *w, double dt);

/* 世界重置：清空引力源与 softening */
void pcore_gravity_reset(struct PCoreWorld *w);

#endif
