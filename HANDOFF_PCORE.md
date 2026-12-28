# PCORE 交接文档（Handoff）

> **最终基线：本轮「demo 插件模块化物理实验室」**（一核四翼全特效 + 3D 抓取）。再往前：`6fc8f35` 三连发收尾
> （`80e2698` 提交5 收口 → `39fd5f3` 收官纯化 → `06b7d99` 提交A 闭式解析快路径 →
> `a1968a6` 提交B 2×2 块求解 → `6fc8f35` 提交C DBVT）→
> `6b5729a` 轨迹探针 → `6132f27` 提交1 射线语义 → `5a74af7` 列场景 →
> `9b5078d` 提交2' 睡眠审计 → `0d89d37` 提交2 七阶段拆分 → `6694b23` 提交3 剥渲染 →
> `b745a47` 提交4 物理/几何 bug → `80e2698` 提交5 收口 + `-Wpedantic` →
> 末尾一笔「收官纯化」（视图尾巴移出内核 + `mass_weight` 笔误）。
> **状态**：单核性能攻坚四阶段全部完成；真实 bug 组、提交 1~5 全部完成；
> 本轮落地两个**可选扩展**（未启用时零开销、零漂移）；
> 主套件 **102 项 + 专项 56 项**、轨迹基线 **1601 行逐位零漂移**、全库 `-Wpedantic` 两档零告警。
> **下一轮从 §4「仍未做的」开始**（都是已评估、非阻塞项，没有排期中的必修 bug）。
> 完整演进账见 `CHANGELOG.md`；模块与接入说明见 `core/README.md`。
> **下一步（引擎层）见 `HANDOFF_ENGINE.md`**：本文件只写 pcore 内核本身。

> 本文件只描述**已实测**的现状、负面经验与剩余工作，不含未验证结论。

---

## 0. 新对话开工前必读（3 条）

1. **先跑 §5.1 的六套回归 + §5.4 物理轨迹自检**，确认基线绿且轨迹符合物理直觉，再动手改。
   `test_analytical_upgrade` 现在是 **102 项**（不是 42/57/60/66/74/78/86/95）。
   轨迹自检一条命令：`./build/traj.exe --check tests/baselines/trajectory_baseline.txt`，
   期望 `ZERO-DRIFT PASS（逐位一致）`，基线 **1601 行 / 6 个场景**。
2. **本机噪声很大**：同一二进制同一场景，5 轮之间整帧耗时能差 20%。做 A/B 必须
   **同一 `--frames`、≥4 轮交叉跑、取中位数**，并且用 `git archive <commit>` 建对照树。
3. **`-ffast-math` 是禁用项**（破坏 `isnan` 语义与泰勒极小量保护）；但
   `-O3 -march=native` 可以，且必须顺手跑一遍确认护栏仍绿。

---

## 1. 提交链与本轮已落地内容

### 1.1 提交链（自下而上，只列与本轮相关的部分）

| Commit | 内容 |
|---|---|
| `e168c6d` | 分层 + 冲击传播（阶段六） |
| `47008d0` | BFS 分层 + `PCORE_SHOCK_PASSES=8` + 半步长单向位置修正 |
| `ba40ccf` | 阶段七下半程：并查集模拟岛 + 整岛同睡同醒 + 按岛层数分配冲击遍数 + `sep_cache` 早退 |
| `48b0a92` | 阶段八：调试棱表剥离 + `pcore_platform`（时钟/分配器）+ `PCoreIntegratorOps` + 死代码清理 |
| `12b0a22` | **性能基准线锁定**：修 bench 占比标签 bug（`rows[n_scales-1]`）+ `--frames 200` 窗口 |
| `efb5cbf` | 阶段二：关节跨帧热启动 + 接触热启动衰减 + restitution 下限 + 支撑面积剪枝 + 配置收口 |
| `8b1551c` | 阶段三：`PCoreManifold` 冷热分离（592→368 B）+ SAP 不变量外提 |
| `4d1a1d6` | 阶段四.1：64 B 世界逆惯量缓存 `PCoreSolverInertia`（动量空间，零状态改写） |
| `65426eb` | 阶段四.2：`PCoreContactCache` 力臂+分母预计算（96 B/点） |
| `995b48a` | 阶段 A：关节→岛归属 `joint_isl_root[]` + 全约束残差管线 |
| `8420bd9` | 阶段 B：按岛残差早退（三重门禁） |
| **`7e0856f`** | **真实 bug 组 9 项**（详见 §2.1） |
| **`5708b4f`** | **流形压实短路**（无槽位前移时跳过 `manifold_rebuild_hash`） |

### 1.2 `7e0856f` 的具体改动与验证（六套回归 60 → 66 项）

| 修复点 | 位置 | 验证方式（都在 `tests/test_analytical_upgrade.c` §7） |
|---|---|---|
| `set_rotation` / `set_mass` 生效后唤醒刚体 | `pcore_world.c` | 睡→改朝向→醒；再睡→改质量→醒 |
| `set_rotation` 让旧流形锚点失效（改朝向当帧流形 1→0，5 帧后重建为 1） | `pcore_world.c` | 断言 `before>0 && after==0 && 5帧后>0` |
| `pcore_sdk_set_momentum` 非零动量唤醒 | `pcore_sdk.c` | 睡→给动量→醒 |
| `remove_body` 遍历 `gravity_sources` 停用跟随源 + 重选策略 | `pcore_world.c` | smooth→删星→uniform，源全停，贴地盒恢复入睡 |
| `pcore_integrator_select` 只认 `active && mu != 0` 的源（源全灭回均匀重力） | `pcore_world.c` | 同上（幽灵引力根治） |
| `set_joint_softness/limit/motor` 唤醒动态侧 | `pcore_world.c` | 单端滑块：按睡→开马达→醒 |
| `validate_joint_bodies` 拦自连接 / 双静态 | `pcore_world.c` | 自连 `-1`、双静态 `-1`、正常 `>=0` |
| `sep_cache_clear_body` 改写墓碑 `-2`（`PCORE_SEP_CACHE_TOMBSTONE`） | `pcore_world.c` | lookup 遇墓碑继续探测、store 复用墓碑槽 |
| `PCoreWorld.manifold_overflow_count` | `pcore_world.h/.c` | 池满不再静默丢弃 |

**两个容易漏的坑（写测试时踩过）**：
- `SAT` 要求 `pen > 0` 才算接触，**正好相切（y = 0.2 / half 0.2）没有支撑**，
  那种刚体永远不会睡——测「恢复可休眠」必须给 1 cm 预穿透。
- 浮空刚体（无接触）按设计**不许睡**（`has_support == 0` → 计时器每帧清零），
  所以「删引力源后能否睡」必须用一个**贴地**的刚体来验。

### 1.3 `5708b4f` 的具体改动与验证

`manifold_compact` 增加 `before` 计数：本帧没有流形被丢弃 ⇒ 没有任何槽位前移 ⇒
`manifold_hash` 里的下标全部有效 ⇒ 跳过 `manifold_rebuild_hash`（N=4000 单帧约 12 万 cycles），
只清 `manifold_seen`。**逐位一致**（20 层塔几何与改动前完全相同：
`|x|=0.0027 |z|=0.0010 |dy|=0.0430`）。

A/B：N=1000 −2.5%，N=2000 −3.9%，N=4000 +4.0% —— 在本密集场景里属于噪声区间
（N=4000 每帧仍有过期流形，短路很少触发）。保留理由：纯「跳过冗余工作」，
不新增内存、不改变运算顺序，稀疏/已静止场景（drop == 0）会真正生效。

### 1.4 当前审计状态

```
九套测试 -O2：      test_analytical_upgrade 102、pcore_surface_field 56、pcore_wings 25；其余六套 0 失败
-O3 -march=native： 七套同样全绿、零告警（审计目标显式 -fno-fast-math -ffp-contract=off）
两档条件编译：      PCORE_ENABLE_SURFACE/FIELD 全开 / 全关，均零告警（真编译 -c，不是 -fsyntax-only）
内存账本（--wrap）：alloc == free，净字节 0，未知释放 0；扩展热路径增量 0 块 / 0 次
UBSan trap 全套：   8/8 exit=0（**命令必须带 -Wl,--wrap=...**，见 §5.2 的坑）
全量 CMake 构建：   零错误零告警（-Wall -Wextra -Wpedantic），SDK + base + 5 插件全过
引擎内 printf：     0
20 层塔：           1000 步 / 14 迭代 / 20-20 入睡（轨迹与 6132f27 逐位一致）
物理轨迹：          1601 行逐位零漂移（本轮新增两个模块后仍然 0 行不同）
```

### 1.10 第三轮追问：最右那块磁铁一直在转

量化后一句话：**不是磁铁在互相作用，是上方 6 个电荷的旋转毕奥-萨伐尔场在带它——一个感应电机。**

```
只有 4 块磁铁：      |w| = 0.0000 0.0000 0.0000 0.0000     （磁铁之间没有任何力矩）
磁铁 + 6 个绕轴电荷： |w| = 0.0075 0.0021 0.0325 50.5812     ← 最右那块被甩到 50 rad/s
```

为什么单单是最右那块：它的磁矩是反的（`-M`），位置又最靠外（正在外层电荷轨道正下方），
所以旋转场与它磁矩的夹角最大、力臂最长。

**为什么磁铁之间一定是零力矩**：4 块全在 x 轴上、磁矩全沿 y → 任意一对的场都沿 ±y →
`τ = m × B ≡ 0`。所以只要没有外部场，它们一秒都不会转。

**修法**：两半各用一个 em 上下文（`ctx->em` 放电荷，`ctx->em2` 放磁铁），互不相见。
这是**诚实的近似**：demo 的 `μ0/4π = 0.02`（真实 1e-7）把跨半区耦合放大了 2×10⁵ 倍，
按真实常数那个力矩是 2.5e-4 rad/s 量级，几秒钟看不出来。

修后真机读数（`L` 和 `E` 现在有意义了，恢复打印）：

```
EMCHK charge: r=1.5000 vs mv/qB=1.5000 | omega=1.591 vs 1.600
      magnets (own em context): sep 1.51 (parallel, repel) 0.42 (antiparallel, attract)
      |sum m v|=2.5e-17 |L_cm|=0.0e+00 E=0.00130 (恒定)
```

并把它变成硬断言：冒烟新增「4 块磁铁的 |ω| 必须 < 1e-9」——上一版这里是 50 rad/s。

---

### 1.9 第二轮追问：偶极力不保守 / 度量的两处自欺

用户三点质疑（磁铁角动量不守恒、磁铁都跑了、电荷是不是硬编码）都成立到点，其中一条是真 bug。

**真 bug：偶极力与偶极场不是同一个势的导数。** 力用 `1/(r²+ε²)²`，场用 `1/(r²+ε²)^{3/2}`，
所以这个子系统**不保守**。改成同一个势的精确解析梯度（ε→0 时退化成教科书的
`3μr⁻⁴[(m₁·m₂)r̂+…]`），并导出 `pcore_em_dipole_energy` 让"守恒"可以被断言：
两磁铁 600 步 `|KE+U|` 漂移 **4.3e-6**（`tests/pcore_wings.c` 里的硬断言）。

**我自己量错的两处**：

| 我之前的说法 | 实际 |
|---|---|
| "能量 10 秒涨 8 倍" | 我把 `1.123e-01` 读成了 1.12。`KE+U` 其实一直守恒在 `-2.0160` |
| HUD 里 `ω=1.485` vs 理论 1.600 | 分母用了"60 帧 = 1 秒"，实际窗口 0.93 s；`1.485/0.93 = 1.60` |

现在 HUD 用**实测时间窗**，真机读数 `ω=1.594 vs 1.600`。

**顺带抓到两个真 bug**：

1. **`viz_ids[]` 用 0 当空槽，而 0 是合法刚体 id** → 直接进场景时 `demo_viz_clear()` 第一次执行
   就把地形刚体删了（真机 1/9 束光有反射、无头跑 9/9——差别就在场景是不是从 0 号体开始）。
   哨兵改 -1，`world_init` 之后整表重置。
2. **"60° 棱镜"其实是 81.8°**：高度写成 `2·tan30° = 1.1547`，正确的是 `1/tan30° = √3`。
   场景和参考共用同一个常量后，`PRISMCHK` 读数 `measured 14.941 / Snell 14.941 / delta 0.000`。

**磁铁场景现在的实测**（真机，`PCORE_DEMO_SCENE=7` 可直接进）：

```
EMCHK charge: r=1.5000 measured vs mv/qB=1.5000 | omega=1.594 vs qB/m=1.600
      magnets: sep 1.02 (parallel, repel) 0.98 (antiparallel, attract) | |sum m v| = 4.4e-17
```

- ε 从 0.25 提到 **2.0**（与磁铁尺度同量级）：接触对不再被自己压得发抖，自旋 **0.000**，
  `|L_cm|` 从 5e-3 掉到 1e-6。
- 磁铁间距 5 秒内 1.00 → 1.50 m（排斥）与 1.00 → 0.80 m（吸引），慢到看得清；
  零重力里同极磁铁**会一直分开**，那是物理不是 bug。
- `L` 和 `E` 不再在合并场景里打印：6 个绕轴旋转的电荷确实会在磁铁处产生 `τ = m×B ~ 1e-3 N·m`，
  只打印磁铁部分的 L 会像"不守恒"。隔离版的守恒断言在 `pcore_wings` 里。

电荷不是硬编码：6 个普通动态球（`add_sphere` + `set_mass(1.0)`），受力来自 `pcore_em` 的
Boris 回调；日志里 `r=1.5000 measured vs mv/qB=1.5000` 是拿**实测轨道半径**和**独立算出来的
`mv/(qB)`** 对比。另外两个电荷带了沿 B 的初速度（螺旋），拿 `G` 抓一下轨道立刻变。

---

### 1.8 修正：两个"看起来像引擎 bug、其实是我给错参数"的场景

用户在真机上看出来的两条，逐条都能量化复核：

| 现象 | 真实原因 | 数字 |
|---|---|---|
| `[8]` 电荷不回旋、飞散 | 电荷球用"按密度生成"→ 0.2 m 球是 40 kg（胶）/ 263 kg（钢），B 只有 1.1 | 拉莫尔半径 `mv/qB` = **87.7 m / 573.9 m**，场景尺度才 3 m → 直线飞出；另外 6 个里 3 个 `q<0` 却按 `q>0` 给初速度，力朝外 |
| `[5]` 火箭不升空 | 同上，钢密度给这个 0.6 m³ 壳体 **4710 kg** | 推力 400 N → **推重比 0.0087**，就坐在地上 |

**修法（都写在代码注释里，免得下次又踩）**：

- `[8]`：显式 `set_mass(1.0)`；`q<0` 的初速度取反（`F = q v×B` 要指 inward 必须让 `v` 随 `q` 翻）；
  `B = 1.6` → `r = mv/qB = 1.5 m`、`ω = qB/m = 1.6 rad/s`；`μ0/4π` 从 1 降到 **0.02**，
  否则电荷之间互相的毕奥-萨伐尔场能到 B0 的一半；磁铁 `M = 3.0`、质量 0.4 kg → `F = 3μM²/r⁴ = 0.54 N`。
- `[5]`：显式 `set_mass(10.0)`（T/W = 4.1），并且把推力从"每帧一次"改成 **每子步一次**
  （内核在每个子步末尾清空 force，每帧只加一次等于只喂了 1/4 的子步）——新增 `substep` 钩子。

**更要紧的是让它自己证明**：场景表新增 `hud` 钩子，每秒打一条"解析预期 vs 实测"：

| tag | 打印内容 |
|---|---|
| `EMCHK` | `\|v\|` 是否守恒（Boris 该守恒）、实测 ω vs `qB/m`、两对磁铁间距（该排斥的变大/该吸引的变小） |
| `ROCKET` | 高度 / 速度 / 质量 / 燃料 / **T/W** |
| `BOWLCHK` | 还有多少刚体留在 `{x²+z²<36}` 内、最低点 y |
| `EIGHTCHK` | 三体最大 \|r\| 是否有界、KE 区间（辛积分该有界不衰减） |
| `MIRRORCHK` | 9 束光反射后**到焦点的最大距离**（解析值 0） |
| `PRISMCHK` | 红/蓝出射角差 vs 独立 Snell 推导值 |

实测（本机）：火箭 3 s 爬升 **341.6 m**（质量从 10 kg 烧到 2.46 kg，加速度随之涨，所以远超匀加速）；
电荷 `\|v\| 2.4000 → 2.4000`、实测转角 **1.556 rad/s** vs `qB/m = 1.600`
（差 2.75%，来自另外 5 个电荷的互相感应场，是真实物理不是误差）。
两条现在都进了无头冒烟，**断言不通过就红**。

---

### 1.7 本轮（demo 实验室）：单文件插件拆成 4 个模块 + 四翼炫技场景

**先读接口再动手（三条结论，都是实测出来的）**：

| 接口 | 结论 |
|---|---|
| `include/base_api.h` | `RendererService` 只有 `begin_frame / draw_grid / draw_body / end_frame / is_key_pressed`——**没有画线、没有鼠标**。`PlayerService::update_player(0,&cam)` 能给当前 `CameraView` |
| `plugins/pcore/pcore_plugin.c` | 世界步进在这里：`srv_step` → `pcore_sdk_step(w, dt, 4, 14)`，由 `on_update` 调用。demo 的 `on_update` 在它之后跑，**不步进** |
| `bin/assets/materials.mat` | 10 个具名材质（id 0..9）：default / oak_wood / pine_wood / wet_wood / steel / oiled_steel / rubber / ice / concrete / feather_foam。密度 ×1000 当 kg |

**拆分**（`CMakeLists.txt` 的 `file(GLOB .../*.c)` 自动收编，无需列文件）：

| 文件 | 行数 | 职责 |
|---|---|---|
| `demo_main.c` | 138 | 生命周期、步进接缝、数字键 1..0 / R / G / T / V / B、HUD |
| `demo_common.h/.c` | 184 + 690 | `DemoContext`、材质加载、按密度生成、3D 抓取器、标记池、曲面/光束可视化、步进包装 |
| `demo_scenes_core.c` | 316 | `[1]`~`[5]` 经典刚体场景（状态全部进 `DemoContext`，文件级 static 清零） |
| `demo_scenes_wings.c` | 364 | `[6]`~`[0]` 四翼炫技场景 |

**`pcore_em_step` 与子步怎么对齐**（这是本轮唯一的库侧改动，3 行）：

`pcore_plugin` 原来在 `on_update` 里直接调用**静态** `srv_step`，别的插件无法插手。现在改成
通过已发布的服务指针转发：

```c
static void on_update(BaseHost *host, double dt) {
    if (host && host->pcore && host->pcore->step) host->pcore->step(dt);   /* 唯一的正式接缝 */
    else srv_step(dt);                                                    /* 没人接管时行为不变 */
}
```

demo 在 `on_load` 里把 `host->pcore->step` 换成 `demo_step`（`on_unload` 恢复）：

```c
const int SUB = 4;                       /* 与 pcore_plugin 原样的子步数 */
for (i < SUB) { em_step(h); pcore_sdk_step(w, h, 1, 14); }   /* h = dt/SUB，迭代数仍 14 */
```

于是 `pcore_em_step` 看到的 `sub_dt` 就是它即将积分的那个子步，Boris 半步不再和积分器错位。
实测：demo 冒烟里世界确实在走（抓取器把刚体拖了 13.6 m），卸载后指针还原。

**可视化怎么做的**（渲染器没有线图元，用刚体当像素）：

- **线** = 一根**静态胶囊**（本地轴 +Y，`half_height = 段长/2`，按方向转向，`category/mask = 0`
  所以永不碰撞）；**点/短段** = 小球 / 小方块 / 小八面体。
- **颜色**用**形状**编码（渲染桥按形状上色）：球红 `(0.95,0.30,0.30)`、胶囊绿 `(0.40,0.90,0.65)`、
  凸包蓝 `(0.35,0.85,0.95)`、方块橙 `(0.90,0.70,0.25)`。棱镜的红/绿/蓝三束正好各用一种形状。
- **解析曲面线框**：`demo_viz_surface_grid` 在 (x,z) 上采 5×5，沿等 x / 等 z 连成胶囊折线。
- **激光路径**：`pcore_optics_trace_beam` 的每段 `PCoreOpticsRaySeg` → 一根胶囊。
  抛物面场景每 20 帧 `demo_viz_clear()` + 重描（胶囊不能改长度，只能重建），其余场景描一次。
- **隐形锚点**：抓取器需要一个看不见的静态刚体 → 用**网格形状**（`shape == 3`，渲染桥直接跳过），
  mass 强制 0，`category/mask = 0`。

**3D 抓取器**（没有鼠标，用相机轴向射线）：

- `G`：`demo_camera()` 取 `CameraView` → 从 `eye` 沿 `normalize(target-eye)` 打 `pcore_sdk_raycast`；
  命中动态刚体就在命中点建隐形锚点 + `pcore_sdk_add_distance_joint`（`frequency 4.0, damping 1.5`，
  rest 0）。中心射线打空就退化成"抓当前 tracked 刚体"，保证没有鼠标也能用。
- 按住期间每帧 `pcore_sdk_set_position(anchor, eye + forward·hold)`，**靠弹簧拖**，不瞬移，
  所以一路上还能撞东西；`Z/X` 调持握距离；`G` 再按一次拆关节 + 删锚点。

**踩到并修掉的四个坑**：

1. **`pcore_sdk_get_transform` 不是存活判定**：它只做 id 范围检查，**回收槽位也返回 true**。
   于是"抓着的刚体被 V 删掉后立刻松开"这条永远不触发，关节会一直指着死槽位。改用
   `pcore_sdk_get_body_render_data(w,id,NULL,NULL,NULL,NULL)`（它检查 active）。
2. **标记池第一版每帧新建刚体**：`viz_add` 无脑建，镜面场景每帧 80 个 → 240 帧撞到 1024 上限。
   现在改成"静态图一次描完 + 需要刷新时先 `demo_viz_clear` 重建"，并把每束光线的弹射上限降到 3。
3. **CMake 字符串拼接的引号陷阱**：`set(SUITE_INCLUDES "${X} -I/path")` 会被当成**一个**带前导空格
   的参数传给 gcc（`" -I/path"`），于是 include 静默失效、UBSan 目标编不过。改用 `list(APPEND)`。
4. **翼的公开函数忘加 `PCORE_API`**：DLL 只导出带 `dllexport` 的符号，结果 `pcore_em_*` /
   `pcore_optics_*` 在 `demo.dll` 里全部 undefined reference。已给两个翼头补上。

**验收**：

| 项 | 结果 |
|---|---|
| 库侧 158 项 + 轨迹 | 102 / 56 全绿、**1601 行 ZERO-DRIFT** |
| 四翼专项 | 25 项全绿 |
| demo 无头冒烟 `pcore_demo_smoke` | **30 项全绿**（10 个场景各跑 240 帧、位置全有限、em/optics 上下文按场景创建、切场景后销毁、抓取-拖动-释放、B/V/T/R、卸载后账本归零） |
| UBSan trap | **10/10 exit=0** |
| 编译 | `-Wall -Wextra -Wpedantic` 全库零告警（含两档条件编译） |
| 真机 | `bin/base.exe` 起得来，`[demo]` 正常激活，场景 [1] 跑 64 FPS |
| 隔离 | demo 只 include `base_api.h` + 4 个公开 pcore 头，零 `PCoreBody`/内核内部头引用 |

---

### 1.6 本轮（一核四翼）：目录归位 + em 翼 + optics 翼

**布局**（源码树只搬不改，物理管线一字未动）：

```
core/                 微内核：刚体/形状/解析地形/关节/查询/通用力场钩子 + pcore_api.h
addons/gravity/       引力翼：Yoshida 四阶辛 + 7 个公开接口（pcore_gravity_api.h）
addons/em/            电磁翼：准静态电磁 + 一阶感应（纯 pcore_api.h）
addons/optics/        光学翼：3D 几何/波动光学（纯 pcore_api.h）
base/ plugins/        宿主 shell 与渲染插件（不属于物理库）
```

**单向依赖怎么证明**（不是靠自觉，靠机器）：

| 检查 | 命令 | 结果 |
|---|---|---|
| core 不含 addons 头 | `grep -rn '#include.*addons' core/` | 空 |
| core 无 `../addons` 硬路径 | `grep -rn '\.\./addons' core/` | 空 |
| core 只经搜索路径拿引力头 | `grep -c '#include "pcore_gravity.h"' core/pcore_world.c` | 1（`-Iaddons/gravity`） |
| 翼只认公开 API | `gcc -fsyntax-only -Icore addons/em/*.c` | 通过（不给 `-Iaddons/gravity` 也行） |
| 翼不引用内核符号 | `nm -u em.o \| grep -v '^pcore_sdk_'` | 只剩 libc |

**为什么 em/optics 能只靠 7 个公开函数干活**：`add_force_field`（平动）、`apply_torque`（磁矩）、
`apply_impulse`（光压）、`get_transform` / `get_velocity`（快照）、`get_body_count`、
`raycast` + 新增的 `get_body_material` / `get_plane_material`（光学材质查询）。内核不认识电磁或光学。

**新增内核接口（2 个，纯只读，不进步进管线）**：
`pcore_sdk_get_body_material` / `pcore_sdk_get_plane_material`，无效 id 返回 -1。

**无双重叠加**：平动**只**由力场回调返回的等效力产生，转动**只**由 `pcore_em_step` 里的
`apply_torque` 产生。`pcore_em_step(em, sub_dt)` 必须在每个物理子步前调用一次——测过：一步匀强
电场下 `dv = qE dt/m` 精确成立（若重复施力会翻倍）。

**Boris 作为等效力**：回调内部做标准 Boris（半步 E → 磁场旋转 → 半步 E）得到步末动量，
返回 `F_eff = (p_Boris - p_0)/dt`，内核闭式积分器再把它当恒力推进——动量恰好等于 Boris 结果，
所以纯磁场 2000 步动能相对漂移 **2.4e-15**，回旋半径 **< 1e-12**（梯形位置律在该场景下只到 O(θ⁴)），
转角精确等于 `2·atan(θ/2)`。

**踩到并修掉的三件事**：

1. **内核闭合形状从内部打射线返回 `t = 0`**（凸包用质心外推法线，盒用类似回退）。这条语义被现有
   验收项「ray origin inside the hull: distance 0」钉死，不能改（改了就是漂移）。所以折射光线进
   介质后拿不到出射面。光学翼用公开 API 自己解：取命中刚体的 AABB，解析求出射线离开该 AABB 的
   `t_box`，从 `p + d·(t_box+margin)` 反向打一条射线——第一个命中就是远面，法线正好是出射面外法线。
   早期版本用「2 倍对角线」当探测距离，**被第二块偏振片挡住**（反向射线先撞到它），
   改成紧贴自身 AABB 后解决。
2. **`max_bounces` 没接线**：`bounces` 算出来却只用于 `if (bounces < 0)`，递归上限一直是
   `PCORE_OPTICS_MAX_BOUNCES(32)`。TIR 测试因此跑满了 16 段才发现。已把它放进 trace state。
3. **只挂电荷源、自身无电荷的刚体不快照**：`em_step` 只快照「有属性」的刚体，于是宿主速度为 0，
   毕奥-萨伐尔项恒为 0（测试显示 `dv_z = 0`）。加了 `tracked` 标志（有属性**或**被源绑定）。
   同时 FMA 抽风也提醒了：`-Wunused-but-set-variable` 抓不到「被读但没用于正事」的变量。

**实测（本机 MinGW gcc 15.2，`-O2`，5 轮交叉中位数）**：

| 项 | 数字 |
|---|---|
| 主套件 / 地形力场 / 四翼专项 | **102 / 56 / 25** 全绿 |
| 轨迹基线 | **1601 行，ZERO-DRIFT（0 行不同）** |
| UBSan trap | **9/9 exit=0**（含轨迹 `--check`） |
| 两档 `-Wpedantic`（开关全开 / 全关） | **0 告警** |
| 翼热路径分配 | `pcore_em_step` + 2000 束光线 **0 块 / 0 次** |
| `bench --wings`（500 带电/磁矩刚体 + 200 束多弹射激光） | em 1.95 ms + kernel 6.40 ms + optics 3.25 ms = **11.75 ms/帧**（840 流形，5.79 段/束）；kernel 内 `integrate` 占 57%（电磁 N² 回调就在里面），`narrowphase` 14% |

**已知模型边界（别当 bug 修）**：

- 电磁是**准静态一阶**：没有推迟、没有自旋磁矩的进动方程、磁偶极子互作用用力学点偶极子公式
  （`3μ/4πr⁴[...]`），没有 `∇(m·B)` 的高阶项。
- 光学把偏振片当**面**处理：体状滤光片会被「穿透到远面」再衰减一次，不会在内部来回衰减。
- 光压用 `I·Δt/c`，`Δt` 由调用方给（默认关）。

---

### 1.5 本轮（扩展轮）：解析地形 + 自定义力场 + 状态接口

| 文件 | 内容 |
|---|---|
| `sdk/pcore/pcore_surface.h/.c` | `y = f(x, z)` 解析高度场地形：定义域谓词、`aabb_func_surface`、球/胶囊/盒/凸包窄相、 march+bisect 射线、`overlap_sphere` |
| `sdk/pcore/pcore_field.h/.c` | 自定义三维力场池（值内嵌 `PCoreWorld`，`PCORE_MAX_CUSTOM_FIELDS=16`）+ 逐步应用 |
| `tests/pcore_surface_field.c` | 56 项专项验收（含零分配账本） |
| `tests/pcore_bench.c` | 新增 `--ext` A/B + 七阶段占比报表 |

**零漂移怎么保住的**：三处都做成"未启用时一行 return / 一个未被走到的分支"——
`step_integrate` 里的 `pcore_field_apply_all()` 首行是 `active_count == 0 -> return`；
窄相里地形分支排在 COMPOUND/MESH 之后、CONVEX 之前，世界里没有该形状就永远不会命中；
`w->sim_time += dt` 不参与任何物理量。实测 1601 行 0 行不同。

**坐标口径（写错会算歪包围盒）**：`func_height/func_grad/func_domain` 收**世界** x,z，返回**世界** y；
`local_aabb` 是**相对刚体位置**的裁剪矩形（x/z 为水平矩形，y 为可接受高度带）。
地形刚体放在原点时两者重合。这就是为什么不能复用对称的 `aabb_oriented`。

**踩到并修掉的两件事**：

1. **FMA 合并会打翻 ulp 敏感的验收项。** CMake 的 Release 档是 `-O3 -march=native -ffast-math`，
   而 `-std=gnu11` 默认 `-ffp-contract=fast`。实测：同一个二进制，只把 `-ffp-contract=fast` 换成 `off`，
   「长板偏心载荷不翻倒（8 迭代）」就从 FAIL 变 PASS。已给审计目标显式加 `-O2 -fno-fast-math -ffp-contract=off`
   （这是本轮之前就存在的构建配置问题，不是扩展引入的）。
2. **`-fsyntax-only` 不会报 `-Wunused-function`。** 用它检查"两档零告警"会漏掉
   条件编译关掉后闲置的静态函数（`area_surface` 就是这么漏过去的）。检查告警必须真 `-c`。

**发现的一个模型边界（不是 bug，别去"修"）**：球体以静止姿态落在斜坡上时，冲量式摩擦会把它
锁成静平衡（无相对滑移 → 无摩擦冲量 → 无滚动力矩），于是它既不下滑也不入睡，直到速度阈值满足后睡死。
`mu > tanθ` 时这是**正确的静摩擦行为**；「球在斜面上会滚下去」需要滚动约束，不在当前模型里。
测试里用 `mu = 0` + 线性阻力来验"沿曲面滑到波谷"，并在代码里写明了原因。

**扩展的 A/B 与热点（2000 体，60 帧，dt=1/120，8 迭代，5 轮交叉中位数）**：

| 场景 | ms/帧 | FPS | 相对 (A) |
|---|---|---|---|
| (A) 原纯刚体场景（2048 三角网格地形 + 混合堆） | 12.70 | 78.7 | — |
| (B) 解析波形地形（`domain_fn` 菱形裁剪）+ 4 个三维力场，只算步进 | 26.38 | 37.9 | +13.68 ms / **2.08×** |
| (A) 20000 条射线（同一批射线） | 19.50 | 51.3 | 0.98 µs/ray，20000/20000 命中 |
| (B) 20000 条射线 | 89.08 | 11.2 | 4.46 µs/ray，1169083/1200000 命中（2.6% 打成裁剪空洞） |
| (B) 合计 | 114.2 | 8.8 | +105.1 ms / **9.0×** |

七阶段占比（(B)）：`vel_solver 45.7%` ← **热点**、`narrowphase 38.8%`、`pos_solver 13.6%`、
`integrate 1.5%`、`sleep 0.3%`、`broadphase 0.14%`、`gravity 0.00%`。
(A) 对照：`vel_solver 46.3%`、`narrowphase 27.2%`、`pos_solver 23.8%`。
**结论**：扩展把成本主要压在窄相（27.2% → 38.8%，因为同规模下流形从 1633 涨到 4206：
地形让 1979 个刚体各自多一条接触，而原场景的墙把 1528 个体压成更少的接触对），
但**最高热点仍然是速度求解器**，与扩展无关。
射线批次在 `pcore_world_step` 之外，所以七阶段表里看不到它——报表里单独列 µs/ray，不合并进占比。

---

## 2. 性能账本（`--frames 200`，3~4 轮交叉中位数，ms/帧）

| N | `12b0a22` 基准 | `65426eb` (4.2) | `8420bd9` (A+B) | 累计 |
|---|---|---|---|---|
| 1000 | 7.02 | 4.54 | **4.74**（223 FPS） | **−32.5%** |
| 1500 | 13.70 | 8.90 | **9.07**（110 FPS） | −33.8% |
| 2000 | 21.12 | 14.17 | **14.76**（67 FPS） | −30.1% |
| 3000 | 44.38 | 27.89 | **27.42**（37 FPS） | −38.2% |
| 4000 | 64.06 | 42.44 | **41.54**（23 FPS） | **−35.2%** |

分段干净 A/B（同场景、流形数逐规模一致才算数）：
- 阶段三（冷热分离）：**−19%**（每流形 narrowphase 1.67→1.39 µs，vel_solver 6.19→5.03 µs）
- 阶段四.1（逆惯量缓存）：**−33%**（vel_solver/流形 6.19→3.79 µs）
- 阶段四.2（分母预计算）：总帧 −13.6%…−6.6%，vel_solver −21.7%…−12.1%
- 阶段 A：**0%**（纯管线）；阶段 B：**≈0%**（见 §3.2）

---

## 3. 已验证的负面经验（**禁止重复尝试**）

### 3.1 宽相 SAP 紧凑区间数组 `sap_min_x/max_x` —— 实测零收益，已完整回滚

微剖析显示 SAP 内层试对占窄相 **65~71%**（N=4000：1,350,916 次试对/帧，仅 1.0% 通过
x 区间），我把它归因为「99% 的试对各付一次 `PCoreBody`（344 B）random access 的 cache miss」。
**实测 A/B：+0.3% / −0.2% / −0.4% / +1.7% / +0.0% = 零收益。**

真实原因：4000 个 AABB 只占 **~256 KB，本来就常驻 L2**，根本没有 miss 可消；
瓶颈是「取索引 → 取结构体 → 比较」这条**依赖加载链的延迟**，换成紧凑数组只是把
2 条依赖加载变成 1 条，而乱序流水线本来就能重叠。
→ **不要再往这个方向试**；要动 SAP 就得动算法（网格分桶 / 批量 prune），不是搬家。

### 3.2 按岛残差早退（`8420bd9`）—— 机制正确但几乎不省

| N | 早退命中占流形数 | **折算到全部流形求解次数** |
|---|---|---|
| 1000 | 12.3% | 0.82% |
| 1500 | 20.6% | 1.37% |
| 2000 | 18.3% | 1.22% |
| 3000 | 5.4% | 0.36% |
| 4000 | 4.5% | 0.30% |

根因：**承重接触每轮都在做真实修正**（1 kg 支撑接触每步传 ≈0.082 kg·m/s，摊到 8 轮
是每轮 ≈0.01，比合法阈值 3e-3 还大）。能安静的岛早在阶段七下半程就被「整岛睡眠 +
小岛降迭代（`solve_iter = 6`）」处理掉了——剩下的清醒岛按定义都是活跃岛。
阈值标定（五场景联合）：`1e-5/1e-4` 护栏全绿但几乎不触发；**`3e-3` 是合法上限**
（链条 5.0%、塔 20/20）；`1e-2` 链条 5.1%（触 5.0% 红线）；`3e-2` 链条 8.6%。
保留价值：稀疏/半睡场景的现成安全护栏。

### 3.3 `sep_cache` 命中率很低

只在「检测到碰撞」时记轴，命中率 **11.2% / 17.5% / 19.1%**（N=1000/1500/4000，早期）
→ 后期实测 **6.0%**（N=4000：7,409 查 / 441 命中）。宽相假阳性率 44.7%→67.2%→73.1%，
而「刚分开」的假阳性对永远查不到轴。
→ 想提命中率只有一招：**在 `detect_*` 返回 false 时也把分离轴带出来**（box-box 已知分离轴，
GJK 失败时 `dir` 就是分离见证）。预估窄相 −8%，是**下一步已批准的方向（提交 1 之后）**。

### 3.4 其它已否掉的假设

- **「20 层塔必须 8 遍冲击传播」是假象**：岛级同步入睡之后 2 遍也能睡着，
  8 遍真正的价值是让塔顶侧倾 1.2 mm 而不是 5.5 cm。
- **`5.6 ms @ N=1000` 目标不可达**：压测场景 N=1000 的 `island_max_layer` 实测是 **13**
  （N=1500 是 19、N=2000 是 20），不是「绝大多数岛只有几层深」；
  按 `min(8, layer/2)` 拿到 6~8 遍是名副其实的。想拿 5.5 ms 只能把
  `PCORE_SHOCK_PASSES_MAX` 调到 2~4（塔侧倾 1.4~5.5 cm，仍站立仍入睡）。
- **小岛迭代 5 次会炸**：7 号复合体场景（三个旋转哑铃互撞）把哑铃弹到 5.67 m，
  6 次起与基线一致 → `PCORE_ISLAND_SMALL_ITERS = 6`。
- **多线程并行（原步骤 C）暂缓**：`vel_solver` 约占帧时 50%，Amdahl 上限 −27%；
  岛大小分布长尾（N=1000 的 319 个岛里 263 个是单刚体岛），且并行会破坏
  「逐位可复现」这条已被守了 10 个提交的红线。

### 3.5 微剖析方法（可复用）

`build/prof_sdk/` 里放一份 SDK 副本加埋点（**不进仓库**），计时器必须用
`__rdtsc()`（QPC 单次 ~60 ns，会把 0.4 µs 的检测活埋），按块累加后除以
「块内总 cycles」出占比。N=4000 实测结论（cycles/帧）：

```
SAP 配对枚举 65~71% | 几何检测 21% | 流形合并/刷新 4~10% | sep_cache 2.5% | 压实 1.2%
检测细分：凸包 7,855,577/7,277 次（1,080 cycles/次，占检测 72%）
          box-box 756,219/949 次（797/次，只占窄相 1.4% ← 优化它没意义）
          胶囊 328/次、球 142/次、网格 3,153/次
```

---

## 4. 本轮五个提交的完成状态（**全部已落地，附实测**）

| 提交 | 内容 | 哈希 | 关键验收 |
|---|---|---|---|
| 1 | 凸包射线 Cyrus-Beck 世界距离语义 + 自适应步进 + EPA 尺度/MTV 回退 | `6132f27` | 66→74 项；REV 3/4 条变红（1 条如实标注未变红） |
| 2' | 睡眠接地审计（有根 BFS）+ 单点曲率接触紧死区 | `9b5078d` | 74→78 项；球-球静置穿透 2.8→0.67 mm；tower/chain 轨迹逐位不变 |
| 2 | `pcore_world_step` 拆 7 个 static 阶段 + 世界状态三分组 | `0d89d37` | 轨迹 1561 行 0 漂移；bench +0.5/−1.8/−2.2% |
| 3 | 内核剥离视图数据 + 渲染查询纯只读 | `6694b23` | `sizeof(PCoreWorld)` −2048 B；`(PCoreWorld *)w` 清零 |
| 4 | 静态锚点旋转 / 复合体 `local_rot` / 平面 4 点剪枝 / 滑块与限位 / `collide_connected` | `b745a47` | 78→86 项；轨迹 1561→1601 行 |
| 5 | 公共数学收口 + 依赖切割 + 检测去重 + `-Wpedantic` | `80e2698` | 全库两档零告警；bench −2.8/−1.5/−0.3% |
| 收官 | `pcore_debug_draw` 迁进 `plugins/pcore/`（去 `PCORE_API`、去内核头依赖）；`mass_weight` 笔误 | `39fd5f3` | `libpcore_sdk.dll.a` 里该符号数 → 0，插件 DLL 里 → 1 |
| A | 胶囊-盒分段凸二次精确最近点；二次风阻共线闭式解（log1p / tanh+lncosh / 逆风两段） | `06b7d99` | 86→92 项；REV 采样→漏检、关分支→3 红 |
| B | 法向 2×2 块求解（LCP 4 分支），**只在 point_count==2** 启用 | `a1968a6` | 92→95 项；木板倾角 3.578°→0.884°（PGS 加 200 轮也到不了） |
| C | 零分配 DBVT 查询树（宽相仍 SAP） | `6fc8f35` | 95→102 项；查询 28~33×；轨迹逐位零漂移 |

每个提交的详细改动、REV 数据与踩坑理由见 `CHANGELOG.md` 对应小节。

### 仍未做的（已评估，非阻塞，没有排期中的必修 bug）

| 项 | 现状与代价 |
|---|---|
| `sep_cache` 在"检测判否"时也记分离轴 | 预估窄相 −8%，逐位一致；命中率目前 6.0% |
| 凸包邻接表爬山 | 本场景 6 顶点凸包只值 −1.5%，**建议不做** |
| box-box `R_ab/AbsR` 重写 | 实测只值 −0.7% 窄相，**建议不做** |
| `convex/mesh` AABB 紧致化 | 会改宽相顺序 = 破逐位一致，需单独 A/B 决策 |
| 多线程并行求解 | Amdahl 上限 −27%，且破坏"逐位可复现"；岛大小长尾（N=1000 时 263/319 是单刚体岛） |
| 球-球滚阻 / 摩擦标定 | "一串球站着"是 μ 与接触点几何的共同结果，属材质口径而非解算错误；任何改动都要重标定五个场景，**当前不列为计划** |
| 关节限位速度层 Baumgarte | 已实现但**冗余**（位置层本来就有回正），保留为高冲击加固，无独立收益 |

## 5. 验收规范（每次开工前 + 收尾后都必须跑）

### 5.1 七套回归
```bash
export PATH="/d/Support Library/MinGW/MinGW/ucrt64/bin:$PATH"
for t in test_analytical_upgrade pcore_surface_field pcore_shape_probe pcore_gjk_sat_fuzz \
         pcore_scene_smoke pcore_gravity pcore_integrator; do
  W=""; case "$t" in test_analytical_upgrade|pcore_surface_field)
    W="-Wl,--wrap=malloc -Wl,--wrap=calloc -Wl,--wrap=realloc -Wl,--wrap=free";; esac
  I=""; [ "$t" = "pcore_scene_smoke" ] && I="-Iplugins/pcore plugins/pcore/pcore_debug_draw.c"
  gcc -O2 -std=c11 -Wall -Wextra -Wpedantic tests/$t.c sdk/pcore/*.c $I -Iinclude -Isdk/pcore -lm $W \
      -o build/$t.exe && ./build/$t.exe | tail -2
done
# 期望：102 项 / 56 项 / 五套 failures: 0
```

### 5.2 UBSan trap 全套
```bash
mkdir -p build/ubsan
for t in test_analytical_upgrade pcore_surface_field pcore_shape_probe pcore_gjk_sat_fuzz \
         pcore_scene_smoke pcore_gravity pcore_integrator pcore_trajectory; do
  # 两个账本套件自己定义 __wrap_malloc/calloc/realloc/free，
  # 漏传 --wrap 会 undefined reference to __real_malloc（exit=127），别当成 UBSan 挂了
  W=""; case "$t" in test_analytical_upgrade|pcore_surface_field)
    W="-Wl,--wrap=malloc -Wl,--wrap=calloc -Wl,--wrap=realloc -Wl,--wrap=free";; esac
  I=""; [ "$t" = "pcore_scene_smoke" ] && I="-Iplugins/pcore plugins/pcore/pcore_debug_draw.c"
  A=""; [ "$t" = "pcore_trajectory" ] && A="--check tests/baselines/trajectory_baseline.txt"
  gcc -O1 -g -std=c11 -fsanitize=undefined -fsanitize-undefined-trap-on-error \
      -Iinclude -Isdk/pcore tests/$t.c sdk/pcore/*.c $I -lm $W -o build/ubsan/$t.exe && ./build/ubsan/$t.exe $A
  echo "$t exit=$?"
done
# 一条命令的全套：cmake --build build --target ubsan_check（已包含上述 8 套 + 轨迹 --check）
```

### 5.3 基准（**必须同 `--frames`、≥4 轮交叉取中位数**）
```bash
gcc -O2 -std=c11 -DPCORE_MAX_BODIES=4096 tests/pcore_bench.c sdk/pcore/*.c \
    -Iinclude -Isdk/pcore -lm -o build/bench.exe
./build/bench.exe --n 1000 1500 2000 3000 4000 --frames 200
# 扩展 A/B + 七阶段占比（解析地形 + 4 个力场 + 20000 射线/帧）
./build/bench.exe --ext --n 2000 --frames 60 --rays 20000
# 对照树（干净 A/B，流形数必须逐规模一致才说明场景没变）
rm -rf build/wt_base && mkdir -p build/wt_base && git archive <commit> | tar -x -C build/wt_base
```

### 5.4 【硬性规范】物理轨迹全量自检（**已自动化，`tests/pcore_trajectory.c`**）
> 数字指标（耗时/流形数/入睡数）能证明"没崩"，**不能证明"物理是对的"**。
> 每轮开工前与收尾后必须跑；三个场景已固化成探针，基线是**逐位**的。

```bash
gcc -O2 -std=c11 -Wall -Wextra tests/pcore_trajectory.c sdk/pcore/*.c     -Iinclude -Isdk/pcore -lm -o build/traj.exe
./build/traj.exe                                                    # 人眼视图（含 KE/PE/E）
./build/traj.exe --check tests/baselines/trajectory_baseline.txt    # 零漂移闸门
# 期望：ZERO-DRIFT PASS（逐位一致）；FAIL 会给首个不一致的行号 + 全量最大偏差
```

基线 = `tests/baselines/trajectory_baseline.txt`（731 行 / 104 KB，%.17g 往返无损）。
**刻意改物理的提交必须先重生成基线，并在提交信息里点名**；纯重构提交必须保持逐位一致。

实测基线值（`6132f27` 时）：

| 场景 | 步数 / 迭代 | 采样帧 | 结果 |
|---|---|---|---|
| `tower` | 1000 / 14 | 1/60/300/600/1000 | 20/20 入睡，`max|xz|` 2.71 mm，KE → 0 |
| `spheres` | 900 / 8 | 每 30 帧 | 15/15 入睡（第 840 帧），E 单调降 815.4 → 52.66，`miny` 0.197（半径 0.2） |
| `chain` | 600 / 14 | 每 50 帧 | 最大段长 0.41493（拉伸 3.73%，理想 0.4），`max|xz|` 0 |

两个坑（写进 `tests/README.md` 了）：采样必须按 id 表（球堆的四壁占 body 0..3）；
球堆必须给四壁（`medium_density = 0` 且无滚动阻力时球是纯滚动，永远不得睡）。

<details><summary>原始要求（保留备查）</summary>

逐帧用运动学与动力学规律审一遍：

**必打印字段**：`pos(x,y,z)` / `|mom|` 与 `mom` 方向 / 角速度 `|ω|`（由
`ang_mom` 经体轴系惯量逆映射得到）/ `manifold_count` / `sleeping`。

**必跑场景（至少三组）**：
1. **多层堆叠**：20 层塔（0.3+i·0.6，half 0.3），抽第 1/60/300/600/1000 帧。
   应看到：y 单调趋近目标、`|x|,|z|` < 1 cm、`|mom|` 单调衰减、20/20 入睡。
2. **球体堆叠倾倒**：一堆球从高处落下形成堆，抽每 30 帧。
   应看到：碰撞后速度方向朝分离方向、无能量自发增长、静止后逐个入睡。
3. **链条 + 关节联动**：8 节球铰链 + 布娃娃（见 `build/probe_joints.c` 写法）。
   应看到：段长拉伸 < 8%、无横向甩摆（`|x|` < 0.05）、关节间距不随时间增长。

**判据（发现任一即视为异常，必须查清再提交）**：
- 静止段 `|mom|` 不再下降而是抖动/上升 → 能量注入
- 某刚体 `y` 持续上升且无外力 → 弹飞（EPA 回退法线 / 冲量符号）
- `manifold_count` 在接触应当稳定的帧里剧烈跳动 → 锚点失效或压实误删
- 角速度与线速度量级不符（如 0.1 m/s 配 30 rad/s）→ 惯量/力臂错误
- 本应入睡的堆叠迟迟不睡 → 检查 §3.2 的阈值门禁与 `has_support`

</details>

### 5.5 收尾
```bash
cmake --build build            # 期望零 error / 零 warning
grep -c printf sdk/pcore/*.c   # 期望全 0（无残留诊断输出）
git status --short             # 期望干净；build/ 已被 .gitignore 排除
```
提交信息里必须写明：改了什么、**A/B 数据**、审计结果、以及**如果改动了物理轨迹就点名声明**。

---

## 6. 关键防呆红线（完整保留 + 本轮新增）

1. **流形法线方向**：`m->normal` 严格从 `body_a` 指向 `body_b`；平面流形 `body_b == -1`，
   法线朝平面内部。改完必须跑 3/5/8 层塔回归。
2. **`-ffast-math` 禁用**：靠阈值比较（`> PCORE_EPSILON`），不用 `isnan/isinf`。
3. **公开头文件自包含**：`include/pcore_api.h` 不得 include 任何 `sdk/pcore/` 内部头；
   公开类型（`PCoreVec3`/`PCoreAllocatorSpec`/`PCoreClockFn`）与内部类型
   （`Vec3`/`PCoreAllocator`/`PCoreClockHook`）不可同名。
4. **诊断代码不许留**：临时 printf/计数器提交前删干净。
5. **销毁顺序防 UAF**：`pcore_sdk_destroy_world` 先把 `w->allocator` 拷栈上，最后用它还世界。
6. **`--wrap` 账本只认我们自己的目标文件**：必须把 SDK 源码直接编进可执行文件。
7. **UBSan 用 trap 模式**（本机 MinGW 无 libubsan）。
8. **断言不许静默放宽**：因算法改进而失效的断言，必须在提交信息与汇报里点名。
9. **求解顺序依赖层号**：`solve_order` 按 `min(layer[a],layer[b])` 升序。
10. **持久流形锚点**：平面流形 `local_pt_b` 存**世界坐标**，刚体对存**体坐标**；
    复合体子形状锚点相对父刚体。
11. **`build_mesh_bvh` 只属于网格**：三个形状工厂长得像，改签名时极易把调用留在 CONVEX
    上而把 MESH 的删掉 → 网格 BVH 加速会从 86x 掉到 1.7x。
12. **分配器/时钟钩子不是世界内容**：`pcore_world_init` 只重置世界内容，平台字段必须保留。
13. **【新】物理数量纲先对齐再改代码**：任何"这个阈值太小/太大"的判断都要先算出
    该量的物理尺度（如承重接触每轮 `m·g·dt / iterations`），否则会像 §3.1 那样
    把延迟问题误判成带宽问题。
14. **【新】`pcore_convex_raycast` 的 `out_n` 与 `out_t` 都是无条件写出**：给 NULL 直接段错误，
    而且 stdio 缓冲一丢，崩溃现场跟真实位置完全对不上（排查时先 `setvbuf(_IONBF)` 或 gdb）。
15. **【新】射线/查询类改动的反向验证要直接打内部函数**：公开层 `pcore_world_raycast` 会先
    归一化 `dir`、先做 AABB 粗筛，很多内部语义 bug 在公开 API 上永远隐身。
16. **【新】"机制正确"≠"值得保留"**：§3.2 的早退、§3.1 的紧凑数组都是正确实现，
    但前者收益 0.3%、后者 0%。收益必须按**真实分母**算（流形数 × 迭代+冲击遍数，
    不是流形数），并且**净收益微弱就回滚**。
