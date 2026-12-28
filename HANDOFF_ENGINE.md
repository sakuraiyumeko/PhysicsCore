# 从 pcore 到引擎：交接文档

> **基线段**：`644eb2d`（pcore 一核 + 三翼 + demo 实验室，四轮修正收口）。
> **本文件只管一件事**：pcore 已经是一块能用的积木，**离"真正的引擎"还差什么、下一步做什么**。
> pcore 自身的历史、性能账本、负面经验、验收规范在 `HANDOFF_PCORE.md`，本文件不重复。
> 格式沿用 HO 四段：**现状 / 未做 / 验收 / 红线**，外加一节负面经验。

---

## 0. 一句话现状

**物理内核已经能交付，引擎本体基本不存在。**
今天仓库能跑出一屋子会撞会旋的物理演示，但那些场景是**硬编码的 C 函数**——改一个球的位置要重编 DLL。
"引擎加载场景，库被场景调用"，我们停在前半句的左半边。

---

## 1. 现状（全部有实测数字）

### 1.1 有什么

```
core/                 11096 行  微内核：刚体/形状/解析地形/关节/查询/通用力场钩子 + pcore_api.h
addons/gravity/        ┐
addons/em/             ├ 1678 行  三翼：四阶辛引力 / 准静态电磁+一阶感应 / 3D 光学
addons/optics/         ┘
base/ + plugins/        6 个目标  宿主 shell + 渲染桥 + 相机 + demo（1684 行，10 个场景）
tests/                8159 行   10 套验收
```

| 项 | 数字 | 证据 |
|---|---|---|
| 主套件 | 102 项 | `tests/test_analytical_upgrade.c`（含内存账本） |
| 解析地形 + 力场 | 56 项 | `tests/pcore_surface_field.c` |
| 三翼 | 26 项 | `tests/pcore_wings.c` |
| demo 无头冒烟 | 33 项 | `tests/pcore_demo_smoke.c` |
| 物理轨迹零漂移 | **1601 行，0 行不同** | `tests/baselines/trajectory_baseline.txt` |
| UBSan trap | 10/10 exit=0 | `cmake --build build --target ubsan_check` |
| 编译 | 两档 `-Wpedantic` 0 告警 | `build/verify_wings.sh` 第 4 段 |

### 1.2 分层与依赖（必须保持）

```
core/            ← 不认识任何 addon，只经 -Iinclude 拿公开头
  ↑ 只允许 include "pcore_api.h"
addons/{em,optics}
  ↑ 允许看内核内部头（"皮拆骨不拆"）
addons/gravity
plugins/*        ← 只允许 include base_api.h + pcore_api.h + 三翼公开头
```

`build/verify_wings.sh` 第 1 段用四条机器检查钉住它：core 里零 `#include "addons/..."`、
零 `../addons` 硬路径、翼只给 `-Icore` 就能编译、`nm -u` 只剩 `pcore_sdk_*` 与 libc。

### 1.3 引擎骨架（有半个，别重新发明）

- `base/base_main.c`：扫描 `bin/plugins/*.dll` → 按 `parent_name` 拓扑激活 → 每帧 `on_update(dt)` → 渲染循环。
- `include/base_api.h`：`BaseHost`（`pcore` / `renderer` / `player` 三个服务 + `world_ctx` + `log_info` + `on_reset_scene`）。
- **步进归属**：`pcore_plugin` 拥有 `host->pcore->step`，demo 可以接管（`pcore_em_step` 就是靠这个对齐子步的）。
- **渲染桥**：`RendererService` 只有 `begin_frame / draw_grid / draw_body / end_frame / is_key_pressed`。
  **没有画线、没有三角形、没有鼠标、没有颜色通路**——颜色由形状决定。

### 1.4 手感现状（demo 里能量到的）

```bash
PCORE_DEMO_SCENE=0..9 ./bin/base.exe     # 直接进场景，不用按键
```

每个场景每秒自己打印一行「解析值 vs 实测值」：`EMCHK` `ROCKET` `MIRRORCHK` `PRISMCHK`
`BOWLCHK` `EIGHTCHK`。**对错不用问人，看控制台。**

---

## 2. 未做（按"必须先有"排序，附最小可用版的工作量）

| # | 缺什么 | 为什么它是地基 | 最小可用版 |
|---|---|---|---|
| 1 | **场景是数据** | 这条线划开了"库"和"引擎"：现在 10 个场景是 C 函数 | 文本 `.scene` 格式 + `save/load` + 10 个场景搬成文件 |
| 2 | **层级变换** | 没有父子就没有场景图；现在 compound 只能碰形状，不传变换 | 节点树 + 局部变换 + 世界矩阵传播（约 300 行） |
| 3 | **资源句柄** | 形状现在是裸 `int id` 跨 DLL 传，删了不知道 | 带引用计数的 handle + 生命周期 |
| 4 | **固定 tick + 可回放** | 内核已确定性，调度层还不是（`dt` 来自墙钟） | 固定步长累加器 + 输入录制 → 回放逐位一致 |
| 5 | 资源管线 / 序列化格式版本化 | 资产一多就乱 | 版本号 + 迁移函数 |
| 6 | 输入 / UI / 文字 / 音频 | 渲染桥连画线都没有 | 各自单独一轮 |
| 7 | 编辑器 | 它是"场景编辑器的副产品"，不是起点 | 等 1、2、3 落地 |
| 8 | 网络 / 主机移植 | 单人项目别碰 | — |

**明确不建议现在做**：编辑器、网络、跨平台、脚本语言绑定。它们的共同点是"在场景还不是数据的时候做等于白做"。

---

## 3. 【待定】卡在这一步：先做什么内容

这不是技术问题，是产品问题，**必须由你定**，我不替你假设：

> 你最终想让屏幕上的什么东西先跑起来？

- (a) 一个能走能跳的 3D 关卡（→ 第 2 项层级变换优先，第 1 项随后）
- (b) 一堆会撞、会堆、会塌的物理玩具（→ 第 1 项场景数据优先，第 2 项可以缓）
- (c) 一个能给别人看的 shader / 视觉展厅（→ 先补渲染桥，物理只要第 1 项）

**没定之前不要开工。** 目标不同，第 1 和第 2 的先后就不同，先做错的那一项等于返工。
定了之后把答案写回本节，并且**把验收标准写在第 4 节里再动手**。

---

## 4. 验收规范（下一步开工前必须先写成谓词）

引擎层的东西没有轨迹基线可比，所以验收要**事前**写成直接量。建议格式（照抄 pcore 的口径）：

| 任务 | 正向 | 反向（撤掉实现必须变红） | 回归 |
|---|---|---|---|
| 场景数据化 | `load → save → load` 两次结果逐字节一致 | 故意改一个字段，序列化必须报 diff | 10 个 demo 场景冒烟全绿 |
| 层级变换 | 父子链 `A→B→C` 的 C 世界位置 = 解析手算值（1e-12） | 去掉矩阵传播 → 上述断言红 | 1601 行轨迹零漂移 |
| 资源句柄 | 引用计数归零后槽位可复用、账本归零 | 漏一次释放 → 账本红 | 现有 217 项全绿 |
| 固定 tick | 同输入两次回放逐位一致（`memcmp` 轨迹） | 用墙钟 dt → 回放红 | 主套件 102 项 |

**通用四项仍旧每轮必跑**：`build/verify_wings.sh` + `traj --check` 1601 行 + UBSan 10/10 + 两档 `-Wpedantic`。
`dt` 一旦变成固定步长，**轨迹基线必须重新生成并单独提交一次**（那是改物理表现，不是重构）。

---

## 5. 红线（违反任意一条就要停下来说）

1. **零漂移**：纯重构/新增可选模块，1601 行轨迹必须 0 行不同。要改就单开一个提交并点名。
2. **单向依赖**：core 不认识 addon；翼只认公开 API；插件只认 `base_api.h` + 公开头。
3. **热路径零分配**：新增子系统用 `--wrap` 账本证明"0 块 / 0 次"，不要把大数组放线程栈。
4. **验收先写后做**：做不到就停下说，不许硬凑——"看起来对"不算通过。
5. **假验证禁令**：`sleep 36 && echo ok` 那种不算测过；必须打印实测数字（通过数 / 偏差 / 耗时）。
6. **魔法数字要说出处**：`sub_steps = 4`、`iterations = 14` 是从 `pcore_plugin` 继承的既有值；
   新加的任何常数都要在注释里写清"为什么是这个数"。

---

## 6. 负面经验（本轮踩过，别重复）

| 坑 | 表现 | 正确做法 |
|---|---|---|
| `pcore_sdk_get_transform` 当存活判定 | 回收槽位也返回 `true`，关节一直指着死体 | 用 `get_body_render_data(...,NULL,...)`（它查 `active`） |
| 数组用 0 当空槽 | 0 是合法 body id，`viz_clear` 第一次就把地形删了 | 哨兵用 `-1`；`world_init` 后整表重置 |
| 密度当质量 | 0.2 m 球 = 40~263 kg → 拉莫尔半径 87 m；0.6 m³ 钢壳 = 4710 kg → 火箭推重比 0.0087 | 演示场景显式 `set_mass`，并把解析值打进日志 |
| 力与场不同势 | 偶极力用 `r⁻⁴`、场用 `r⁻³` → 子系统不保守，自己给自己加热 | 力必须是**同一个**势的梯度；守恒要写成断言 |
| 一次测量当成结论 | 把 `1.123e-01` 读成 1.12，谎报了"能量涨 8 倍" | 打印带量纲/指数的原始值，别用眼睛做单位换算 |
| HUD 分母拍脑袋 | "60 帧 = 1 秒"，实际 64 FPS → 角速度低 7% | 用**实测时间窗**，不假设帧率 |
| CMake 字符串拼 `-I` | 带前导空格被整体加引号，include 静默失效 | `list(APPEND)`，永不拼接 |
| `-fsyntax-only` 查告警 | 不报 `-Wunused-function`，条件编译关闭时的死函数漏网 | 两档零告警必须真 `-c` |
| FMA 合并 | `-std=gnu11` 默认 `-ffp-contract=fast`，1 ulp 就能打翻 ulp 敏感验收项 | 审计目标显式 `-ffp-contract=off` |

---

## 7. 常用命令（照抄即可）

```bash
# 全量验收（架构隔离 + 158 项原测试 + 轨迹 + 三翼 + 两档告警）
bash build/verify_wings.sh

# 单独跑三翼 / demo 冒烟
./build/wings_test.exe
./build/demo_smoke_test.exe
DEMO_VERBOSE=2 ./build/demo_smoke_test.exe      # 打开场景自检行

# UBSan 全套（10 套）
cmake --build build --target ubsan_check

# 真机跑某个场景
PCORE_DEMO_SCENE=7 ./bin/base.exe

# 三个基准
./build/bench.exe --ext  --n 2000 --frames 60 --rays 20000
./build/bench.exe --wings --n 500 --frames 20 --beams 200
```

---

## 8. 交接给谁都得先读的三行

1. `HANDOFF_PCORE.md` §1 是 pcore 的完整演进账，§3 是**已经证伪、不许重试**的假设清单。
2. 本文件 §3 是**未决策**，不要替我拍板。
3. 任何"看起来能跑"的结论都要落到 §4 的谓词上，否则不算完成。
