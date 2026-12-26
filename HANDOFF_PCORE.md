# PCORE 交接文档（Handoff）

> 基线提交：**`47008d0`**（BFS 分层 + 8 遍冲击传播 + 半步长单向位置修正）
> 状态：阶段一~六已完成并全部提交；**阶段七上半程完成（BFS 分层 + 冲击传播调通 + 20 层塔站稳），下半程未做**；阶段八未开始。
> 本文件只描述现状与约束，不含未验证结论。

---

## 1. 已落地机制与提交脉络

### 1.1 提交链（近期，自下而上）

| Commit | 内容 |
|---|---|
| `ec9ff5d` | 从 demo 里抽出独立 C11 物理 SDK（SAP / CCD / 共享形状 / 三角网格） |
| `6567732` | 凸包 + 复合体形状；GJK/EPA；`pcore_convex.c` |
| `fd66a07` | SDK 改 DLL；插件 ABI 精简到 3 个函数指针 |
| `2487355` | 凸包线框渲染、复合体按部件分色、demo 场景 6/7、SDK 手册 |
| `b66fe8c` | 修 demo 场景切换（`scenes[i];` 少了括号，是空语句） |
| `afcbfc3` | 平方反比引力源（固定源 / 跟随刚体源 / softening / 圆轨道辅助） |
| `3168c60` | 引力改 Yoshida 四阶辛积分；恒力并入 `expm1` 闭式解（三轴统一） |
| `bf30dfd` | `pcore_config.h` 全局常量收口；手写矩阵清零；射线 dir 归一化口径统一 |
| `489429e` | 角动量闭式解（力矩+阻尼+指数映射姿态）；关节纠偏改 exp map；混合重力进辛积分；Cyrus-Beck 凸包射线 |
| `b20e9b5` | `--wrap` 内存账本 + UBSan trap 全套审计 |
| `18d6b6b` | 配置头收口、矩阵清理、射线口径修复（阶段一） |
| `9d5e39d` | 拆 `pcore_gravity.c` / `pcore_shape.c`；`PCoreShapeOps` 静态策略表（阶段二） |
| `9bb9a53` | Mesh 扁平 BVH、持久 SAP、流形双缓冲、Split Impulse（阶段三/四） |
| `2cdf94c` | 跨帧持久接触流形池 + 哈希 + 4 点面积剪枝；七阶段剖析器（阶段五） |
| `e168c6d` | 分层 + 冲击传播（阶段六，20 层塔从倒塌变站立） |
| `47008d0` | BFS 分层 + `PCORE_SHOCK_PASSES=8` + 半步长单向位置修正 |
| `ba40ccf` | 阶段七下半程：并查集模拟岛 + 整岛同睡同醒 + 按岛层数分配冲击遍数 + `sep_cache` 分离轴早退 |
| **阶段八终章** | **调试棱表剥离 + 平台层（时钟/分配器）+ `PCoreIntegratorOps` 策略化 + 死代码清理** |

### 1.2 核心机制清单（都已提交并验收）

**积分与动力学**
- 单刚体闭式指数解：`dp/dt = F − p/τ`，`k_impulse = τ(1−e)`、`k_lag_scaled = τ·exp_lag_factor(y)`；`exp_lag_factor` 小 `y` 走四阶泰勒防相消。无阻力时走精确匀加速分支。
- 角动量闭式解 + `pcore_quat_from_rotvec` / `pcore_quat_mul` 指数映射姿态。
- 引力场：算子分裂 + Yoshida 四阶辛（`D(c1)K(d1)…K(d3)D(c4)`），匀强重力也进同一格式。

**几何**
- 6 种形状静态策略表 `PCoreShapeOps { compute_aabb, compute_inertia, projected_area, raycast, overlap_sphere }`，非法枚举返回全 NULL 安全表。
- 凸包：GJK + EPA（容差按特征尺度缩放）；半空间平面表 + **Cyrus-Beck 解析射线**（≤24 顶点）；>24 顶点回退采样+二分。
- Mesh：扁平 BVH（中点分割、叶子 ≤4、三角形按 idx 重排），三个查询走 `int stack[64]` 定栈遍历。**8192 三角形 / 10000 射线：6 ms vs 暴力 817 ms（136x），结果逐位一致。**

**世界与求解**
- 持久化 SAP（`sap_indices` / `sap_member` 常驻，跨帧插入排序）。
- **跨帧持久接触流形池**：`manifold_pool` + 开放寻址哈希（键 `(body_a, body_b, plane_idx)`），取代 O(M²) 距离匹配；接触点存 `local_pt_a/b` 锚点，`PCORE_PERSIST_BREAK_DIST = 0.04 m` 失效；>4 点按「最深 + 两点最远 + 最大四边形面积」贪心剪枝。
- **Split Impulse**：伪速度法，`acc_push` 非负钳位，`PCORE_POSITION_ITERATIONS = 8`，`POSITION_BETA = 0.25`，单步上限 2 cm。**角向伪速度默认关闭**（`PCORE_SPLIT_IMPULSE_ANGULAR`，打开会让 5 层塔 300 步内倒）。
- **分层 + 冲击传播**：`build_layers()` 是 CSR 邻接 + 队列 BFS（`layer_head` / `layer_next` / `layer_queue` 全预分配），O(V+E)；流形按 `min(layer[a],layer[b])` 升序求解；速度迭代后追加若干遍自底向上单向扫掠（沿用累加 `acc_jn/jt1/jt2`）。
- **模拟岛（阶段七下半程）**：`build_islands()` 在 `manifold_compact` 之后用并查集（`isl_parent/isl_rank` 预分配，热路径零 malloc）把活跃接触与关节连成岛；**静态刚体不当桥**（各自压在同一块地面上的两个动态体属于不同的岛）。
  - `isl_size <= 3` 的小岛速度迭代降到 `PCORE_ISLAND_SMALL_ITERS = 6`，大岛保持调用方传入的迭代数（实测 5 会让 7 号复合体场景把哑铃弹到 5.67 m，6 起与基线一致）。
  - `isl_max_layer <= 4` 的浅岛冲击传播 2 遍，高层堆叠岛取 `min(8, max_layer/2)` 遍；第 `pass` 遍只求解 `pass < solve_shock` 的流形，扫掠顺序仍是全局低层优先。
  - **整岛同睡同醒**：全部动态成员达标的岛一起入睡；求解器之前 `island_wake_pass()` 把岛内有一个清醒成员的休眠岛整体唤醒。休眠帧的流形不重算，但会 `manifold_mark_seen()` 保住（否则会被 `manifold_compact` 压实掉，醒来时热启动冲量与锚点全丢）。
- **`sep_cache` 分离轴缓存**：`PCoreWorld` 内独立开放寻址表（`PCORE_SEP_CACHE_BUCKETS = 1<<14`，不占 `manifold_pool` 计数），只缓存 BOX/BOX 与含 CONVEX 的刚体对的最小穿透轴；本帧先沿该轴做一次支撑函数投影，区间不相交就直接跳过 15 轴 SAT / GJK+EPA。判定是**精确分离谓词**（缓存过期只多算一次，不会算错）；`remove_body` / `world_init` 失效相关条目。
- **七阶段剖析**：`pcore_sdk_set_step_profiling` / `pcore_sdk_get_step_stats`，QPC 计时，关闭时只有一个 `if`。

### 1.3 当前审计状态

```
六套测试 -O2：      test_analytical_upgrade 57 项全绿；其余五套 0 失败
内存账本：          alloc 658 == free 658，净字节 0，未知释放 0
UBSan trap 全套：   六套全部 exit=0（objdump 3696 条 ud2，检查确实编进去了）
全量 CMake 构建：   无错误无警告（-Wall -Wextra），SDK + base + 5 个插件全过
引擎内 printf：     0（无残留诊断输出）
```

测试文件：`tests/` 下 `test_analytical_upgrade.c`（42 项四维度）、`pcore_shape_probe.c`、`pcore_gjk_sat_fuzz.c`（SAT 对拍 4000 例）、`pcore_scene_smoke.c`、`pcore_gravity.c`、`pcore_integrator.c`、`pcore_bench.c`（压测）。

---

## 2. 阶段七下半程：已闭环（20 层塔入睡根因已定位并修掉）

### 2.1 真实根因：不是冲击遍数，是逐体入睡的唤醒回环

`47008d0` 的睡眠段有两处写 `sleep_timer`，其中一处是「邻居清醒则把睡着的那个唤醒并清零」。
逐个刚体各自入睡时，**成员跨 0.5 s 阈值的帧次天然错开**（实测结束时 20 个计时器散布在
0.20~0.475 s），先睡下的那个下一帧必然被还醒着的邻居唤醒、计时器清零 —— 整座塔永远凑不齐
同步入睡的一帧。只读探针（`build/probe20.c`，不改引擎、不插 printf，靠「计时器变化形态 +
外部重算 has_support/lin/ang」归因）在 500~1000 步窗口的实测：

```
失支撑清零      0 次
线速度超标清零 13 次      角速度超标 2 次   两者都超 1 次   （低速抖动擦线，非主因）
邻居唤醒      158 次   ← 与"入睡成功 158 次"一一配对：睡下就被叫醒
入睡           0/20    结束时 max_lin_v = 0.0106、max_ang_v = 0.0026，全都远低于阈值
```

上一版文档把 300~600 步窗口里「邻居唤醒 0 次」当成排除了唤醒规则，其实那个窗口里根本还没有
任何刚体达到过入睡条件 —— **0 次是因为没人睡着过，不是因为规则没问题**。

### 2.2 修法：整岛同睡同醒

并查集建岛后，睡眠判定从「逐体达标即睡」改成「**岛内全体动态成员都达标才一起睡**」，
唤醒则统一由 `island_wake_pass()` 在求解器之前处理（岛内有一个清醒成员就整体唤醒）。
计时器仍然逐体累加（保留惯性/受力局部唤醒的粒度），但入睡是岛级决策。

同一个探针在修完后：

```
入睡 20/20    几何 |x|=0.0047 |z|=0.0012 |dy|=0.0447（20 层接触死区累计）
邻居唤醒 0 次  线速度超标清零 全程 10 次（全部发生在落塔初期）
```

`dy = 4.5 cm` 是 20 层各 2 mm 接触死区的累计，不是倾斜。

### 2.3 冲击遍数的实测曲线（同一份代码只改 `PCORE_SHOCK_PASSES_MAX`）

20 层塔（14 次迭代、1000 步）：

| 遍数上限 | 入睡 | 顶层几何 |
|---|---|---|
| 2 | 20/20 | \|x\|=0.0117 \|z\|=0.0547（5.5 cm 侧倾） |
| 3 | 20/20 | \|x\|=0.0119 \|z\|=0.0165 |
| 4 | 20/20 | \|x\|=0.0255 \|z\|=0.0142 |
| 8 | 20/20 | \|x\|=0.0047 \|z\|=0.0012 |

也就是说**岛级同步入睡之后，2 遍也能睡着**，「必须 8 遍」是旧模型下逐体唤醒回环造成的假象；
8 遍真正的价值是让 20 层塔只侧倾 1.2 mm 而不是 5.5 cm。所以仍按规划取 `min(8, max_layer/2)`。

### 2.4 吞吐量：拿到了 11%，但没拿到 5.6 ms 的原因

`N=1000` 时各遍数上限的实测（同源码，`--n 1000 --frames 100`，6 轮取最小值）：

| 配置 | ms/frame | FPS |
|---|---|---|
| 全部 2 遍（= `e168c6d`） | **5.50** | 182 |
| 全部 4 遍 | 5.86 | 171 |
| 按岛自适应（上限 8） | 6.13 | 163 |
| 全部 8 遍（= `47008d0`） | 6.89 | 145 |

**为什么没到 5.65 ms**：上一版文档假设「压测场景里绝大多数岛只有几层深」，实测不成立。
该场景每层 10×10、层高 0.62 m，N=1000 就是 10 层高的堆（四周有墙、中间成丘），
BFS 层号直方图（按流形数）为 `L0=92 L1=180 L2=134 L3=112 L4=82 L5=67 L6=61 L7=59
L8=52 L9=32 L10=5 L11=3 L12=1`，`island_max_layer` 在 N=1000/1500/2000 分别是
**13 / 19 / 20**。按 `min(8, max_layer/2)` 取到 6~8 遍是"名副其实"的，
所以这个场景最多只能省掉 11%（14080 → 12032 次流形求解）。
想拿回 5.5 ms 只有一条路：把 `PCORE_SHOCK_PASSES_MAX` 调到 2~4（一个宏），
代价是 20 层塔侧倾 1.4~5.5 cm（仍然站着、仍然入睡）。

### 2.5 `sep_cache` 的实测命中率

交叉计数（`build/sdkcnt` 带计数器的副本，未提交）：

| N | 查表 | 命中早退 | 命中率 |
|---|---|---|---|
| 1000 | 36058 | 4028 | 11.2% |
| 1500 | 69341 | 12142 | 17.5% |
| 4000 | 204064 | 39009 | 19.1% |

只在「检测到碰撞」时记轴（因此配对刚分开的那一帧查不到轴），命中率就到这个量级；
投影早退省下的 SAT/GJK 与查表开销基本打平，`narrowphase` 微秒数与 `47008d0` 持平（±2%）。
它是**行为无损**的正确性优化，但不是这个场景的性能来源。

---

## 3. 剩余清单（边界明确）

### 3.1 阶段七下半程（已完成）

| # | 任务 | 状态 |
|---|---|---|
| 7.1 | 诊断并修通 20 层塔 14 次迭代入睡 | 完成，根因见 §2.1；`test_analytical_upgrade.c` 新增「20 层塔 1000 步竖直 + 20/20 入睡 + 岛参数分派」3 项 |
| 7.2 | 并查集模拟岛 + 整岛同睡同醒 | 完成；小岛迭代实测取 6（5 会让 7 号复合体场景把哑铃弹到 5.67 m）；新增「小岛降迭代 / 受力整岛唤醒」2 项 |
| 7.3 | `shock_passes` 按岛最大层数自适应 | 完成，`min(8, max_layer/2)`，浅岛 2 遍 |
| 7.4 | `sep_cache` 分离轴缓存早退 | 完成，`PCORE_SEP_CACHE_BUCKETS = 1<<14` 开放寻址；`remove_body`/`world_init` 失效 |
| 7.5 | 重跑七阶段压测对比 | 完成，见 §2.4 |

### 3.2 阶段八终章（已完成）

| # | 任务 | 状态 |
|---|---|---|
| 8.1 | 剥离 `pcore_debug_draw.h/.c` | 完成。`PCoreShapeAsset` 不再有 `convex_edges/convex_edge_count`；棱表由 `pcore_debug_draw_convex_edges(w, shape_id, ...)` 按 shape_id 惰性生成并缓存在 `w->debug_edges[]`，内存走世界分配器，`destroy_shape`/`clear_shapes` 回收；`get_body_render_parts` 里对 `const PCoreWorld*` 显式去 const 写缓存，**不再返回任何裸 malloc 指针** |
| 8.2 | `pcore_platform.h` 零 OS 依赖 | 完成。新建 `pcore_platform.h/.c`：Windows QPC / POSIX `clock_gettime(CLOCK_MONOTONIC)` / C11 `timespec_get` 三级回退；`pcore_world.c` 里的 `<windows.h>` 与 `clock_gettime` 已删净（`grep` 只剩 platform 模块自己）。CMake 非 Windows 补 `-D_POSIX_C_SOURCE=199309L`（UBSan 目标也补了）|
| 8.3 | `PCoreAllocatorSpec` 内存钩子 | 完成。`pcore_sdk_create_world_ex()` / `pcore_sdk_set_clock()` 已导出；`pcore_world_init` 保留 `allocator`/`clock_hook`/`clock_ctx`；`pcore_sdk_destroy_world` 先把 `w->allocator` 拷到栈上再依次放形状与调试缓存，最后用局部分配器还 `PCoreWorld` 自身（无 UAF）|
| 8.4 | `PCoreIntegratorOps` 策略解耦 | 完成。两张静态策略表（`uniform` / `smooth`）+ `allow_sleep` 标记；引力子系统增删源时自动 `pcore_integrator_select()`，主循环/睡眠判定里三处 `gravity_source_count` 特判全部消失；`pcore_world_init` 重置为默认策略 |
| 8.5 | 清理与收官 | 完成。删 `#ifdef PCORE_SPLIT_IMPULSE_ANGULAR` 全部实验分支与 `PCoreBody.pseudo_ang_vel` 死状态；删 CONVEX/COMPOUND 上的 `build_mesh_bvh` 空转调用（**网格工厂那次必须保留**，第一遍改错过了地方，被 `网格 BVH：射线检测显著加速` 用例逮到）；引擎内无 `isnan/isinf`（`-ffast-math` 下只用阈值比较） |

新增验收（`test_analytical_upgrade.c` 第 6 段，9 项）：
自定义分配器计数成对且**含惰性调试棱表释放后净字节归零**、世界重置保留分配器/时钟、
`world_init` 后仍能建形状；外部时钟注入后七段耗时**恰好**等于注入的 1000 µs × 7
（确定性断言，不是"不为零"）。另在 `pcore_scene_smoke.c` 补了一条「复合体里的凸包部件带棱表」，
防的就是复合体路径忘了传 `child_shape_id`。

### 3.3 阶段八之后还能怎么走（未做，仅记录）

- 阶段八的分配器改造让 `PCoreWorld` 从 ~3.7 MB（`PCORE_MAX_BODIES = 4096` 时 ~15 MB）的
  大块结构变成"可以自己管内存"的形态，但**池容量仍是编译期常量**；做运行时容量需要把
  `manifold_pool` / `sap_indices` / 岛数组改成指针 + 分配器分配，工作量集中在 `pcore_world.c`。
- `sep_cache` 只在"检测到碰撞"时记轴，命中率 11~19%（§2.5）。若在 `detect_*` 返回 false 时
  也把分离轴带出来，命中率能再上一档；代价是给 5 个窄相函数加一个 out 参数。

## 4. 关键防呆红线

1. **流形法线方向**：`m->normal` 严格从 `body_a` 指向 `body_b`；平面流形 `body_b == -1`，法线朝平面内部（向下）。单向冲量/位置修正时加减号极易搞反，改完必须跑 3/5/8 层塔回归。
2. **`-ffast-math`**：Release 构建开了 `-ffast-math`，**禁止依赖 `isnan()` / `isinf()`**，统一用阈值比较（`> PCORE_EPSILON`）。
3. **公开头文件自包含**：`include/pcore_api.h` **不得** `#include` 任何 `sdk/pcore/` 下的内部头；新增导出必须带 `PCORE_API`；公开类型（`PCoreVec3` / `PCoreAllocatorSpec` / `PCoreClockFn`）与内部类型（`Vec3` / `PCoreAllocator`）**不可同名**，在 `pcore_sdk.c` 内部转换。
4. **诊断代码不许留**：性能压测的微秒数据会被控制台 I/O 污染，任何临时 printf / 计数器在提交前必须删干净（`grep -c printf sdk/pcore/*.c` 应为 0）。
5. **销毁顺序防 UAF**：`pcore_sdk_destroy_world` 必须先把 `w->allocator` 拷到栈上局部变量，释放完所有形状与调试缓存后再用**局部分配器**释放 `PCoreWorld` 自身。
6. **`--wrap` 账本只认我们自己的目标文件**：验证泄漏必须把 SDK 源码直接编进可执行文件（`upgrade_test` target），链 DLL 拦不到。
7. **UBSan 用 trap 模式**：本机 MinGW 无 `libubsan`，统一 `-fsanitize=undefined -fsanitize-undefined-trap-on-error`，退出码 0 即零 UB；`objdump | grep -c ud2` 可验证检查真的编进去了。
8. **断言不许静默放宽**：若某条断言因算法改进而失效，必须在提交信息与汇报里点名（例：`pcore_scene_smoke` 复合体场景上界从 1.5 改 2.5，因为有个 T 型块现在合法地停在斜坡上）。
9. **求解顺序依赖层号**：`solve_order` 必须按 `min(layer[a], layer[b])` 升序；改分层算法后要确认 25 层塔仍能站（`build/t_tower.c` 那种塔测）。
10. **持久流形锚点**：平面流形的 `local_pt_b` 存的是**世界坐标**，刚体对存的是**体坐标**；复合体子形状的锚点必须相对父刚体，否则坐标错位。
11. **`build_mesh_bvh` 只属于网格**：`pcore_shape.c` 里三个形状工厂长得像，改签名时极易把调用留在
    CONVEX 上而把 MESH 的删掉 —— 后者会让 `网格 BVH：射线检测显著加速` 从 86x 掉到 1.7x。
12. **分配器/时钟钩子不是世界内容**：`pcore_world_init` 只重置世界内容，平台字段必须保留；
    顺序上永远先用栈上的局部分配器、后碰（或再也不碰）`w` 本身。

---

## 5. 常用命令

```bash
# 六套回归（-O2）
for t in test_analytical_upgrade pcore_shape_probe pcore_gjk_sat_fuzz \
         pcore_scene_smoke pcore_gravity pcore_integrator; do
  gcc -O2 -std=c11 tests/$t.c sdk/pcore/*.c -Iinclude -Isdk/pcore -lm \
      -o build/$t.exe && ./build/$t.exe
done
# 验收套件要额外带账本
gcc -O2 -std=c11 tests/test_analytical_upgrade.c sdk/pcore/*.c -Iinclude -Isdk/pcore -lm \
    -Wl,--wrap=malloc -Wl,--wrap=calloc -Wl,--wrap=realloc -Wl,--wrap=free \
    -o build/upgrade_test && ./build/upgrade_test

# UBSan 全套
cmake --build build --target ubsan_check

# 极限吞吐量压测（需要放大容量）
gcc -O2 -std=c11 -DPCORE_MAX_BODIES=4096 tests/pcore_bench.c sdk/pcore/*.c \
    -Iinclude -Isdk/pcore -lm -o build/bench && ./build/bench
```

环境：MinGW-w64 GCC 15.2（`/d/Support Library/MinGW/MinGW/ucrt64/bin`），CMake 用 VS 自带那份。
注意本机 **Git Bash 的 `sed` 会静默吞 `\r`**、**长 heredoc 会被截断**（大段代码先 `write` 成 .py 再跑）、**Python 在 Windows 默认 GBK 输出**（加 `PYTHONIOENCODING=utf-8`）。
