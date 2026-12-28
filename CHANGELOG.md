# CHANGELOG

按真实 git 时间线记录**本轮**（从 `b45893f` 交接文档基线起）的全部提交。
更早的性能攻坚记录（`12b0a22` 基准线、`efb5cbf` 阶段二、`8b1551c` 阶段三、
`4d1a1d6` 阶段四.1、`65426eb` 阶段四.2、`995b48a` 阶段 A、`8420bd9` 阶段 B、
`7e0856f` 真实 bug 组、`5708b4f` 流形压实短路）见 `HANDOFF_PCORE.md` 的提交链表。

分类口径：

- **新增特性**：以前没有的能力
- **Bug 修复**：以前算错 / 行为错误
- **架构重构**：物理轨迹必须逐位一致
- **性能优化**：有 A/B 数据支撑
- **已证伪并回滚**：做过、测过、净收益不够或有更好方案，已撤销

每轮验收的固定四项：七套回归（含内存账本）、UBSan trap、
`traj --check` 逐位零漂移、`-Wall -Wextra -Wpedantic` 零告警。

---

## demo 实验室轮 · 插件模块化 + 四翼炫技场景 —— **新增特性 / 架构重构**

`plugins/demo/demo_plugin.c`（908 行单体）拆成四个模块，`CMakeLists.txt` 的 glob 自动收编：

| 文件 | 行数 | 职责 |
|---|---|---|
| `demo_main.c` | 138 | 生命周期 + 步进接缝 + 键位分发 + HUD |
| `demo_common.h/.c` | 184 + 690 | `DemoContext`、材质、按密度生成、3D 抓取器、标记池、曲面/光束可视化 |
| `demo_scenes_core.c` | 316 | `[1]`~`[5]`：CCD / 四驱越野车 / 三金字塔压测 / 贾尼别科夫 / 变质量火箭 |
| `demo_scenes_wings.c` | 364 | `[6]`~`[0]`：Desmos 碗+涡旋 / 三体八字 / 洛伦兹+磁铁 / 抛物面镜+光帆 / 三棱镜色散 |

**库侧唯一改动（3 行）**：`pcore_plugin` 的 `on_update` 由"直接调静态 `srv_step`"改成
"转发 `host->pcore->step`"。这让 demo 能在**每个物理子步前**插入 `pcore_em_step(h)`，
同时保持原有子步数 4 与迭代数 14 不变（没人接管时行为逐字不变）。

**可视化**：渲染器没有线图元也没有鼠标，于是
线 = 静态胶囊（轴 +Y，half_height = 段长/2，category/mask=0 不碰撞），点 = 小球/小方块/小八面体；
颜色靠**形状**编码（球红/胶囊绿/凸包蓝/方块橙），棱镜的红绿蓝三束正好各占一种。
解析曲面线框 = (x,z) 5×5 采样连成胶囊折线；激光 = `PCoreOpticsRaySeg` 逐段胶囊。
抓取器用 `CameraView` 轴向射线 + 隐形**网格**锚点（`shape==3`，渲染桥直接跳过）+ 软弹簧距离关节
（freq 4.0 / damping 1.5），拖动靠 `set_position` 移锚点而不是瞬移刚体。

**修掉的四个坑**：
`pcore_sdk_get_transform` 只查 id 范围，**回收槽位也返回 true**，不能当存活判定（改用
`get_body_render_data`）；标记池第一版每帧新建刚体，镜面场景 240 帧撞满 1024 上限（改静态图 +
按需 clear 重建，弹射上限降到 3）；CMake 用字符串拼 `-I` 会带前导空格被整体加引号，include
静默失效（改 `list(APPEND)`）；两个翼的公开函数忘了 `PCORE_API`，DLL 里全部 undefined reference。

**验收**：库侧 102 + 56 全绿、轨迹 1601 行零漂移；四翼 25 项；新增 demo 无头冒烟 30 项
（10 场景各 240 帧、位置有限、上下文按场景建销、抓取拖动释放、B/V/T/R、卸载后账本归零）；
UBSan 10/10；`-Wpedantic` 两档零告警；`bin/base.exe` 真机激活 demo 并跑 64 FPS。

## 一核四翼轮 · 目录归位 + 准静态电磁翼 + 光学翼 —— **新增特性 / 架构重构**

**目录**：`core/`（微内核）+ `addons/{gravity,em,optics}`（三翼）+ `base/` `plugins/`（宿主 shell）。
源码只是搬家，物理管线一字未动：**1601 行轨迹 0 行不同，102 + 56 项原测试全绿**。

**单向依赖用机器验证**（`build/verify_wings.sh`）：core 里没有 `#include "addons/..."`、没有
`../addons` 硬路径；`addons/em|optics` 只给 `-Icore` 就能编译，`nm -u` 只剩 `pcore_sdk_*` 与 libc。

**`addons/gravity`（皮拆骨不拆）**：`pcore_gravity.c/.h` 整体迁入，新增公开头
`pcore_gravity_api.h` 导出原来那 7 个 `pcore_sdk_*gravity*` 接口（实现搬到
`pcore_gravity_api.c`）；`pcore_world.h` / `pcore_api.h` 里的引力声明全部删除。核对逻辑
（`remove_body` 停用跟随源 + 重选积分器策略）抽成 `pcore_gravity_on_remove_body()`，语句顺序不变。

**`addons/em`**：`PCoreEMContext` 一次分配（1024 刚体表 + 64 点电荷源，全部定长），热路径零分配。
E = E0 + 库仑 + 法拉第（`-½ Ḃ×(x-r0)`）；B = B0 + 毕奥-萨伐尔（运动电荷 + 电流元）+ 软化的点偶极子场。
带电体的洛伦兹力用**标准 Boris**（保体积）算到步末动量，再以等效力交还内核，故纯磁场回旋
2000 步动能相对漂移 2.4e-15；偶极力用点偶极子解析式，力矩在 `pcore_em_step` 里用 `apply_torque`。

**`addons/optics`**：按 `mat_id` 索引 32 个光学材质（不透明/镜面/介质 Cauchy/偏振片）。
`trace_beam` 递归追踪折反射，内外介质由 `d·n` 符号判定，TIR 判定 + Schlick 菲涅尔劈开两支，
每次出射沿新方向偏移 1e-6 m 防自交；马吕斯定律更新偏振；可选光压 `Δp = IΔt/c (d_in - R d_out)`。

**两处必须绕开的既有语义**（都在翼内解决，不碰内核）：
内核闭合形状「从内部打射线」返回 `t=0`（被现有测试钉死），光学翼用「命中体 AABB 解析出射 +
紧贴 AABB 反向探测」找回远面；`max_bounces` 之前没真正接进递归，已修。

**验收**：102 + 56 + 25 全绿；轨迹零漂移；UBSan 9/9；两档 `-Wpedantic` 零告警；
热路径 0 分配。`bench --wings`（500 电磁刚体 + 200 束激光）11.75 ms/帧。

## 扩展轮 · 解析函数地形 + 自定义三维力场 + 状态接口 —— **新增特性**

### `pcore_surface.h/.c`：`y = f(x, z)` 解析高度场地形

**问题**：想要"用一条数学公式定义地形"（Desmos 风格），现在只能先把公式烘成三角网格
（2048 三角 = 一次 100 KB 级分配 + BVH 构建），而且改一个系数就要重建。

**内容**：新增形状 `PCORE_SHAPE_FUNC_SURFACE = 6`，资产里只存三个回调 + 一个局部矩形：

```c
typedef double (*PCoreSurfaceHeightFn)(double x, double z, void* ctx);
typedef void   (*PCoreSurfaceGradFn)(double x, double z, double* dhdx, double* dhdz, void* ctx);
typedef bool   (*PCoreSurfaceDomainFn)(double x, double z, void* ctx); /* 不等式裁剪，NULL = 整矩形 */
```

- **零分配**：没有顶点/三角形/BVH，建一块地形 = 占用一个 shape 槽位。
- **定义域是谓词**：`{0<x<1, 0<z<1}` 或 `{x²+z²<4}` 都能直接写，不是包围盒近似。
- **专用 AABB op** `aabb_func_surface`：非对称 `local_aabb + pos + PCORE_AABB_MARGIN`；
  复用对称的 `aabb_oriented` 会把 `{0<x<1}` 这类定义域算歪。
- **窄相优先级**：排在 COMPOUND/MESH 之后、**CONVEX 之前**，否则凸包×地形会被 GJK/EPA 吃掉
  （对着一个无内部的高度场做 EPA 没有意义）。法线一律 `body_a -> body_b`。
- **球/胶囊**用水平投影 + 法向距离，带崖边夹紧兜底（球心刚越过矩形但还探出去时不至于一下失去支撑）；
  **盒/凸包**逐顶点测局部切平面穿透，再 `pcore_pair_prune_points` 剪到 4 点；
  **复合体**走现有子形状递归。
- **射线**：AABB slab 得 `[t0,t1]` → 自适应步长（间距 = 1/4 局部特征尺寸，32~1024 采样）
  找 `y(t) - f(x,z)` 的 **+ → −** 翻转（两端点都必须在域内）→ 二分至 1e-10 m → 二次校验域 + 解析法线。
  单面语义：从下方往上不命中。
- 地形不可旋转（`set_rotation` 直接忽略）、不可改质量（`set_mass` 拒绝）、挂上刚体时 mass 强制 0。

### `pcore_field.h/.c`：用户自定义三维空间力场

`F = f(body_id, pos, vel, mass, sim_time, ctx)`，最多 16 个槽位，**值内嵌 `PCoreWorld`**：

- 惰性跳过：`pcore_field_apply_all()` 首行 `active_count == 0 -> return`，没注册力场时热路径代价是一次比较。
- `layer_mask` 与刚体 `category_bits` 相与：同一世界里可以只推一部分刚体。
- 休眠体按 `vel = 0` 求值，力超过 `PCORE_FORCE_WAKE_EPS_SQ` 就自动唤醒（否则"力加了但不动"）。
- `w->sim_time` 每（子）步 `+= dt`，`world_init` 清零；传给回调的是**仿真时间**，与墙钟无关，可重现。

### 状态读写接口

| 接口 | 语义 |
|---|---|
| `pcore_sdk_set_position` | 四件事一起做：pos + AABB + **DBVT 叶节点**（下一帧才同步等于查询命中旧位置）、唤醒、删旧流形 + 清分离轴缓存 + `sleep_audit_dirty` |
| `pcore_sdk_get_velocity` | 线速度 `mom/mass` + 世界系角速度 `I⁻¹L`；静态/休眠体返回零，`NULL` 输出合法 |
| `pcore_sdk_set_angular_momentum` | 写角动量，非零时唤醒 |

### 验收与实测

- 专项套件 `tests/pcore_surface_field.c` **56 项**全绿（UC: 波谷静止高度误差 2e-4 m、
  射线对齐解析高度 4.4e-11 m、力场对齐**离散映射精确闭式解** 5.8e-12、热路径堆分配增量 **0**）。
- **零漂移**：1601 行轨迹 **0 行不同**（两个开关全关时也逐位一致）。
- 两档条件编译（全开 / 全关）`-Wpedantic` 零告警；UBSan trap 8/8 绿。
- `bench --ext`：2000 体 5 轮中位数——(A) 12.70 ms/帧 ;(B) 步进 26.38 ms（**2.08×**）;
  (B)+(2万射线) 114.2 ms（9.0×）；七阶段热点仍是 `vel_solver` 45.7%（窄相 27.2%→38.8%）。

### 修正的构建配置（本轮之前就存在）

审计目标跑在 `-O3 -march=native -ffast-math` 下本来就有一项失败：「长板偏心载荷不翻倒」
（8 迭代）载到边缘。定位到罪魁是 `-std=gnu11` 默认的 **FMA 合并**（`-ffp-contract=fast`），
单个 ulp 的重结合就够翻盘；已给审计目标显式加 `-O2 -fno-fast-math -ffp-contract=off`。
另：`-fsyntax-only` **不会**报 `-Wunused-function`，用它查"两档零告警"会漏（`area_surface` 就是这么漏的）。

---

## 2026-12 · 重构与 Bug 清零（10 个提交）

### `6b5729a` test(traj): 轨迹自检探针 + 逐位基线 —— **新增特性**

**问题**：耗时 / 流形数 / 入睡数只能证明"没崩"，证明不了"物理是对的"。
纯重构的验收标准是逐位一致，但没有标尺。

**内容**：`tests/pcore_trajectory.c`，三场景（20 层塔 / 15 球金字塔倾倒 / 8 节球铰链），
人眼视图（`pos / |mom| / |ω| / manifold / sleeping` + 每帧 `KE/PE/E`）与
`--dump`（`%.17g` 全精度）/ `--check`（逐行逐 token 比对）三模式。
基线 731 行入库。

**踩坑**：采样必须按 id 表（球堆的四壁占 body 0..3，按槽位采样会把墙当刚体）；
球堆必须给四壁（`medium_density = 0` 且无滚阻时球是纯滚动，永远不得睡）。

顺手修 `HANDOFF` §5.2 漏掉的 `-Wl,--wrap=`：不带它会 `undefined reference to __real_malloc`（exit=127），
会被误当成"UBSan 挂了"。

### `6132f27` fix: 凸包射线语义 / 自适应步进 / EPA 尺度自适应 —— **Bug 修复**

| 修复 | 反向验证 |
|---|---|
| `pcore_convex_raycast` 解析分支多除了一次 `dir_len`（非单位 `dir` 返回的距离缩小 `dir_len` 倍） | 恢复 `/dir_len` → 2 项红（解析 t 从 9 变 3） |
| 采样步数按"弦长 / 局部最小半尺寸"自适应（32…1024）+ 二分按 1e-10 容差退出 | 恢复固定 32 步 → 薄板采样 `t=-1`（完全打不中）；恢复固定 20 次二分 → 偏差 1.58e-08 |
| EPA 去重阈值 1e-6/1e-8（长度平方的绝对值）→ `1e-3/1e-4 × char_scale` | **REV 未变红**（见下） |
| EPA 退化回退法线：质心连线 → 候选轴取最浅重叠（MTV） | 恢复质心连线 → 法线 y=0.8321 而非 1.0 |

测试 66 → 74 项。**如实记录**：EPA 去重那条 REV 不变红——它修的是"EPA 会失败"的情形，
而新的 MTV 回退已经把失败兜住，两种阈值下可观测结果相同。属于"修正容差语义"，
不宣称独立实测收益。

坑：这个 bug 在公开 API 上**隐身**（`pcore_world_raycast` 总是先归一化 `dir`）；
薄板用例要注意采样相位（板子居中时偶数步采样恰好落在板面中心，"碰巧命中"）。

### `174dc0b` docs(handoff)

基线推进到 `6132f27`，记录提交 1 的实测与三个坑。

### `5a74af7` test(traj): 垂直 8 球单列场景 —— **新增特性**

**问题**：实机截图里"底下散了、上面一整串球悬在半空"在原三场景里复现不了。

**内容**：`column`（8 球垂直单列 + 顶球扰动）与 `col_knock`（静置入睡后删底球）两个场景，
每帧额外打印接触冲量折算的竖向力 `Fy`、接触法线倾角、逐流形 `jn/jt/pen`、岛规模与入睡计数。

**发现（本轮最重要的两个 bug 来源）**：

1. 抽掉底球后，上面 7 颗球**悬空 600 帧（5 秒）**，PE 恒定、KE 恒 0、`pos` 逐位不变。
   根因：睡眠阶段对已睡刚体直接 `continue`，`has_support` 从不重算。
2. 球-球静置穿透 2.7~2.8 mm，经球面几何放大成每对球 **4.6 cm** 的横向"套筒"余量
   （`sqrt(2·d·pen)`），一串球能当刚性斜杆用。

### `9b5078d` fix: 睡眠接地审计 + 单点曲率接触紧死区 —— **Bug 修复**

| 修复 | 反向验证 |
|---|---|
| `build_sleep_support()`：从静态刚体/平面出发沿**流形 + 关节**做有根 BFS；不接地不许睡；睡着的悬空分量当帧唤醒并清零冻结热启动冲量 | 关掉唤醒 → 唤醒断言红（0/3 醒、y 不变） |
| 单点流形（`point_count == 1`）位置死区 0.2 mm / 增益 0.45；多点面接触仍 2 mm / 0.25 | 撤掉单点死区 → 穿透 2.474 mm 红；只撤 β → 1.053 mm 红 |
| 关节拓扑算接地根（否则吊挂结构被判悬空） | 撤掉关节 BFS → 吊摆 `rooted` 1→0 红 |

量化：球-球静置穿透 2.68~2.82 mm → **0.65~0.67 mm**；
`tower` 105 行 / `chain` 130 行轨迹 **逐位一致**；测试 74 → 78 项。

**结构性地板**："球-球静置穿透 < 0.3 mm"做不到——稳态穿透 ≈ 死区 + ½g·dt²，
dt=1/120 时 ½g·dt² = 0.34 mm 已经是地板。

**踩坑（死锁）**：睡眠门禁第一版写成"本帧没审计过就不放行入睡"，结果
审计不跑 → 标志陈旧 → 复位计时器 → 永远等不到入睡 → 审计永不跑。
20 层塔从 20/20 入睡掉到 0/20。正确写法是**只在本次审计过时采信 `sleep_rooted`**。

### `2bb7d37` docs(handoff)

记录提交 2' 与三个坑。

### `0d89d37` refactor: 七阶段拆分 + 世界状态分组 —— **架构重构**

460 行的 `pcore_world_step` 拆成 `step_integrate / step_broadphase / step_narrowphase /
step_build_islands / step_solve_velocity / step_solve_position / step_update_sleep`；
`PCoreWorld` 内部状态按职责分成三个**值内嵌**子结构体
（`PCoreContactPool` / `PCoreIslandSolver` / `PCoreBroadphaseSAP`，单次整块分配、零额外访存）。
剖析器七段标记改成 `PCoreProfCtx + prof_mark()`，分段账目口径不变。

验收：轨迹 1561 行 **0 行不同**；78 项全绿；bench N=1000/2000/4000 = +0.5% / −1.8% / −2.2%。

**被解析解套件当场抓住的错**：函数尾 `pcore_world_clear_forces(w);` 原来写在
`#undef PCORE_PROF_MARK` 之后，按段切分时落进了丢弃的尾巴 → 外力每步累加 →
"恒定力矩+阻尼：转角" 从 4.2575 rad 变成 2851.5 rad（670 倍）。
**轨迹逐位一致并不能兜住这类漏语句**，只有解析解能。

### `6694b23` refactor: 内核剥离视图数据 —— **架构重构**

- 删 `PCoreWorld.debug_edges[PCORE_MAX_SHAPES]`（`sizeof(PCoreWorld)` −2048 B）与
  `PCoreDebugEdgeCache` 类型；内核不再 include `pcore_debug_draw.h`。
- `pcore_debug_draw` 降级为**纯函数** `pcore_debug_build_convex_edges(顶点流, 缓冲区, 容量)`，
  不 malloc、不读不写世界，可并发调用。线框缓存改由渲染桥插件按顶点指针自持。
- 消除 `pcore_sdk_get_body_render_parts` 里的 `(PCoreWorld *)w` 去 const 强转
  （渲染查询改成纯只读）；`PCoreRenderPart` 字段与签名不变，`edges` 恒为 NULL/0。

验收：轨迹 1561 行 0 行不同；78 项全绿；CMake 全量零告警；bench +0.8% / +0.1% / +0.2%。
测试改写："惰性棱表按需分配" → "**渲染查询纯只读**：连查 100 次分配计数一动不动"。

### `b745a47` fix: 静态锚点 / 复合体 local_rot / 平面剪枝 / 滑块与限位 —— **Bug 修复**

| 修复 | 反向验证 |
|---|---|
| 静态刚体（`mass <= 0`）的世界锚点永远过旋转变换（力臂仍为 0） | 撤掉 → 正确锚点漂移 **0.7071 m** |
| 复合体 `local_rot`：旋转后的局部 AABB、`R_child = R_parent ⊗ R_local`、主轴惯量旋转 | 撤掉 → AABB 0.055 vs 0.605、惯量不翻转、射线 3.05 vs 3.60（3 条红） |
| 复合体-平面接触点：先收全部候选再按支撑面积剪 4 个 | 撤回遍历截断 → 质心 **−2.00**（新版 0.00） |
| 单端滑块锁全部 3 个旋转自由度（创建时记正交参考基） | 退回单轴 → 绕 rail 扭转停在 **20.00°** |
| `collide_connected`（默认 false）+ 配置接口，替换宽相硬编码跳过 | 开关失效 → 打开后接触数仍 0 |
| 铰链/滑块限位：死区 + 温和 Baumgarte 单向回推 | **REV 未变红**（见下） |

测试 78 → 86 项。轨迹：原 1561 行**逐位不变**，新增 `compound` 场景
（三个"两根 45° 斜装长条"的复合体落地翻倒平躺，y≈0.05 = 半厚）→ 基线 1561 → **1601 行**。

**如实记录**：限位偏置 REV 不变红——`pcore_joint_solve_position` 里本来就有限位误差项，
纯速度钳位也能把越界姿态拉回。速度层偏置属于**冗余加固**，不宣称独立收益。

**踩坑**：45° 绕 z 的四元数是 `(cos22.5°, 0, 0, sin22.5°)`；写成 `0.7071/0.7071` 是 **90°**，
杆子立起来、AABB 恰好退化成"看起来没旋转"，测试会假通过。

### `80e2698` refactor: 公共数学收口 + 依赖切割 + 检测去重 + `-Wpedantic` —— **架构重构**

| 改动 | 效果 |
|---|---|
| `quat_axes` / `ang_vel` / `rot_inv_inertia` 上提 `pcore_math.h`（`static inline`），`AX_X..AX_DIM` 只定义一次 | 5 个文件不再 include `pcore_single.h` |
| `select_points` / `prune_points` 下沉 `pcore_math.h` | `pcore_convex.c` 不再 include `pcore_pair.h` |
| 迎风面积 `s_proj` 改成 `pcore_single_step` 入参 | `pcore_single.c` 不再 include `pcore_shape.h` |
| `pcore_mesh.c` 单三角形辅助（`ray_triangle_local` / `sphere_triangle_overlap`） | BVH 与暴力两条路径共用一份，不再"改一处忘一处" |
| `eval_joint_frame()` 统一关节框架（刚体/动态性/世界锚点/力臂） | warm_start / velocity / position 三处不再各抄一份；两种动态性口径显式化 |
| 删僵尸字段 `hinge.acc_ang_j[2]` / `slider.acc_ang_j[3]` | 从来没有代码写入过 |
| 裸字面量收口 `PCORE_JOINT_INV_MASS_EPS` / `PCORE_JOINT_AXIS_EPS` | 带单位注释 |

**收官验收**：`-Wall -Wextra -Wpedantic` 两套档位（`-O2` 与 `-O3 -fno-math-errno`）
逐文件过 SDK(14) + base + 5 插件 + 6 测试：**零错误零告警**。
为此修掉三处历史遗留：demo 的 `strncpy` 截断、base 的函数指针↔对象指针强转（改 union）、
两处路径 `snprintf` 的 `-Wformat-truncation`（缓冲开到 `2*MAX_PATH+32` 并检查返回值）。

轨迹 1601 行 0 行不同；86 项全绿；UBSan 6/6；账本 687/687 净字节 0；
bench 中位数 4.635 / 13.288 / 40.035 ms（N=1000/2000/4000，−2.8% / −1.5% / −0.3%）。

### 收官纯化：视图尾巴移出内核 + 一处权重笔误 —— **架构重构**

**`pcore_debug_draw` 迁出 `sdk/pcore/`**
它原本挂在 `sdk/pcore` 下当"外置辅助"，但唯一的调用方就是渲染桥插件。
收官把它变成**插件内部几何辅助**（`plugins/pcore/pcore_debug_draw.{c,h}`）：

- 去掉 `PCORE_API` 导出标记，不再编进 pcore 核心库
  （实证：`nm bin/sdk/lib/libpcore_sdk.dll.a | grep pcore_debug_build` → **0**；
  `nm bin/plugins/pcore.dll` → **1**）。
- 头文件不再 include 任何 pcore 头；`.c` 里的 `Vec3` / 面表容量就地定义成
  `DdVec3` / `DD_*` 枚举，只用标准 `math.h` + `stdbool.h`。
- 内核目录里"视图"只剩三处**注释**，没有任何代码依赖。
- CMake：去掉为它专门加的 `sdk/pcore` include 路径；`plugins/*/` 的 glob 自动收编。
- 测试：`pcore_scene_smoke` 的编译行多带 `-Iplugins/pcore plugins/pcore/pcore_debug_draw.c`
  （它验的是"内核只给顶点流、棱表由渲染侧现算"这条契约，生成器自然要跟着插件走）。

**`mass_weight` 笔误**
`pcore_world_create_compound_shape_ex` 里原来是
`mass_weight += weights ? weights[i] : 1.0;`——靠形状槽位刚被 memset 过才没出事。
改成直接赋值并保留正数兜底：
`mass_weight = (weights && weights[i] > 0.0) ? weights[i] : 1.0;`。
权重 ≤ 0 会让 `sum_w` 退化，整组子形状的质量分配就失去意义。

验收：全库 `-Wall -Wextra -Wpedantic` 两档（`-O2` / `-O3 -fno-math-errno`）零错误零告警；
86 项全绿；UBSan 6/6；账本 687:687 净字节 0；轨迹 1601 行 ZERO-DRIFT PASS；CMake 全量零告警。

## 2026-12 · 性能与解析精度三连发（Commit A / B / C）

### `06b7d99` perf: 胶囊-盒闭式最近点 + 二次风阻共线闭式解 —— **性能优化**

- 胶囊-盒从"8 步采样 + 4 轮交替投影"换成**分段凸二次精确极小化**：
  每轴越界距离在 `s_i = -h_i/0/+h_i` 各折一次，枚举折点（≤9 个）逐段解二次。
  O(1)、零迭代，与 Voronoi 区域分类给出同一个精确解。
  实测：细胶囊斜擦盒角，旧采样最近距离 0.0392 > 半径 → 漏检；闭式命中 pen=0.003。
- 二次风阻三条闭式分支：纯减速 `log1p`、顺风 `tanh` + 溢出安全的 `ln cosh`、
  逆风跨零点两段解析。非共线/混合阻力优雅退回瞬时 `k_eff` 指数解。
- **被 RK4 真值抓到的两个错**：① 分支门槛写成 `!no_drag`（速度为 0 时 k_eff 恒为 0，
  把"静止顺风起步"当无阻力，dt=50 后动量 500 而不是终端速度 4.08）；
  ② 逆风位移符号反了（∫tan 的上下限顺序）。
- 测试 86→92 项，全部用 RK4 数值积分当独立真值。

### `a1968a6` perf: 接触法向 2×2 块求解（LCP 4 分支闭式） —— **性能优化**

- 符号口径：`eval_prel` 靠近为正 → 目标 b = (1+e)·prel + K·j_old，解互补问题
  `w = K j_new - b ≥ 0`。K 与 `build_contact_cache` 的分母逐字对齐。
- **偏离规格的一处**：规格写"点数 ≥2 时取前两点"，实测在 4 点面接触里块解与后两点
  PGS 抢冲量，反而把零重力微弹从 9.23e-4 推到 1.04e-3（越标定线）、塔 |x| 0.0013→0.0026。
  改成 `point_count == 2` 后：零重力与塔**逐位不动**，木板倾角 3.578°→**0.884°**。
- 关键发现：不是"收敛更快"，而是 **PGS 收敛到错误的定点**（加热到 200 轮仍 3.578°）。
- 测试 92→95 项。

### `COMMIT_C` perf: 零分配 DBVT 查询树 —— **性能优化**

- 宽相**仍是 SAP**（不动枚举顺序 = 守住逐位基线），DBVT 只服务射线/球/AABB 三种查询。
- 2N 节点值内嵌 + 空闲链表 + AVL 式旋转平衡；胖盒 `PCORE_DBVT_FAT_MARGIN` 外扩，
  真实 AABB 不越界就不重插。
- **踩到的坑**：第一版把"叶的刚体号"塞进 `right_or_body` 复用，旋转时把体号当子节点下标
  重排，多个叶指向同一个刚体（DBVT 报 body=0 但距离来自别的体）。改成显式 `body` 字段，
  并把"重的一侧是叶就不旋"写成硬约束。
- 另一个坑：bench 的暴力参照用 `d/dl` 归一化，引擎用 `d*(1/dl)`，射线正好穿过网格三角形棱时
  1 ulp 就让命中翻转 → 参照必须用与引擎**同一种**归一化。
- 测试 95→102 项；查询实测 **28~33× 加速**（2000 体 / 2 万条射线），命中数与全表扫描一致。

---

## 已证伪并回滚的实验

以下每一项都实现过、测过，结论是**净收益不够或有结构性更好的方案**，
代码已完整回滚。重开之前先看这一节。

| 实验 | 实测结论 | 为什么失败 |
|---|---|---|
| **SAP 紧凑区间数组** `sap_min_x/max_x` | A/B：+0.3% / −0.2% / −0.4% / +1.7% / +0.0% = **零收益** | 4000 个 AABB 只占 ~256 KB，本来就常驻 L2；瓶颈是"取索引→取结构体→比较"的**依赖加载链延迟**，换紧凑数组只是把 2 条依赖加载变成 1 条，乱序流水线本来就能重叠 |
| **角向伪速度**（Split Impulse 带转动） | — | 四角接触会解出非零净角速度，盒子被推歪，5 层塔 300 步内就倒；只走平动时同一座塔 1500 步竖向变化仅 0.04 |
| **逐体各自入睡 + 邻居唤醒** | 20 层塔 0/20 入睡 | 成员跨阈值的帧次天然错开，先睡下的下一帧就被邻居清零 → 改成**整岛同步入睡** |
| **冲击传播固定 8 遍** | — | 岛级同步入睡后 2 遍也能睡着；8 遍真正的价值是让塔顶侧倾 1.2 mm 而不是 5.5 cm → 改成按岛最大层数自适应 2..8 |
| **小岛迭代 5 次** | 7 号复合体场景哑铃被弹到 5.67 m | 6 次起与基线一致，故 `PCORE_ISLAND_SMALL_ITERS = 6` |
| **多线程并行求解**（原步骤 C） | 未实现 | `vel_solver` 约占帧时 50%，Amdahl 上限 −27%；岛大小长尾（N=1000 的 319 个岛里 263 个是单刚体岛），且并行会破坏已守 10 个提交的"逐位可复现"红线 |
| **凸包邻接表爬山** | 本场景 6 顶点凸包只值 −1.5% | 建议不做 |
| **box-box `R_ab/AbsR` 重写** | 实测只值 −0.7% 窄相 | 建议不做 |
| **按岛残差早退（保留但收益极低）** | 命中占流形数 4.5~20.6%，折算到**全部求解次数**只有 0.3~1.4% | 承重接触每轮都在做真实修正（1 kg 支撑接触每步传 ≈0.082 kg·m/s，摊到 8 轮是 ≈0.01，比阈值 3e-3 还大）。保留作为稀疏/半睡场景的现成安全护栏 |
| **球-球硬降摩擦系数**（一次"糖葫芦"调查中提出） | 未采纳 | 弯成香蕉的球串不是摩擦系数大小的问题，而是接触点几何与位置的耦合；降 μ 属于打补丁，会把已标定材质表整体污染 |

---

## 本轮总账

| 指标 | 起点 `b45893f` | 终点 `80e2698` |
|---|---|---|
| 提交数 | — | 10（含 4 个 docs/test） |
| 主套件断言 | 66 项 | **86 项** |
| 轨迹基线 | 无 | **1601 行**，逐位零漂移口径 |
| 轨迹场景 | 0 | **6** |
| 内核 alloc | — | 渲染查询**零分配**，世界单块分配 |
| `sizeof(PCoreWorld)` | 5477856 | 5552624（+74768 B） |
| 编译告警 | `-Wall -Wextra` 零 | `-Wall -Wextra -Wpedantic` 零（SDK+base+5 插件+6 测试） |
| UBSan | 6/6 exit=0（`7e0856f` 时） | **6/6 exit=0**（每轮复跑） |
| 内存账本 | alloc==free | alloc==free，净字节 0 |
| bench（N=2000，中位） | 14.1 ms | **13.29 ms**（−6%） |
| bench（N=4000，中位） | 41.4 ms | **40.04 ms**（−3%） |

物理换算（-O2，本机 MinGW，`--frames 200`，≥4 轮交叉中位数）：

| N | 本轮起点 | 本轮终点 | 备注 |
|---|---|---|---|
| 1000 | 4.82 ms（203 FPS） | 4.64 ms（216 FPS） | |
| 2000 | 14.10 ms（71 FPS） | 13.29 ms（75 FPS） | |
| 4000 | 41.56 ms（24 FPS） | 40.04 ms（25 FPS） | |

**本机噪声可达 20%**，上表全部是交叉中位数；单轮数字不作数。

### 关于 `sizeof(PCoreWorld)` 的增长（+74768 B）

世界结构体变大不是退步，两笔都有明确出处：

| 改动 | 字节 | 说明 |
|---|---|---|
| 提交 3 删 `debug_edges[128]` | **−2048** | 视图数据搬出内核 |
| 提交 2' 加睡眠接地审计状态（`sleep_rooted` / `sleep_queue` / 关节邻接表） | +6144 | 有根 BFS 的全部工作内存，预分配、零动态分配 |
| 提交 4 加 `PCoreCompoundChild.local_rot` | **+65536** | 128 个形状槽 × 16 个子形状 × 32 B（一个 `Quat`）。复合体子形状朝向是**特性**，不是开销泄漏 |

净增 74768 B ≈ 73 KB，相对 ~5.5 MB 的世界结构体是 1.3%；换来的是"内核零视图数据" +
"悬空岛当帧唤醒" + "复合体子形状可旋转"三件事。
