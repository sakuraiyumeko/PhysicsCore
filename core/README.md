# pcore · 纯物理内核

一个**单头文件接入、零外部依赖**的 3D 刚体物理库。C11 实现，只依赖 `libm`。
核心目录就是 `core/`（一核四翼里的「核」），公开 ABI 是 `core/pcore_api.h`。引力源已迁到 `addons/gravity`（`pcore_gravity_api.h`），电磁与光学是两个纯公开 API 的翼。

这份文档写**已经实现并在回归里测过**的东西。没有的特性不写。

---

## 1. 定位

| 属性 | 值 |
|---|---|
| 语言 / 标准 | C11（`-std=c11`，不用 GNU 扩展；`-Wpedantic` 零告警） |
| 公开头 | `include/pcore_api.h`（自包含，不 include 任何内部头） |
| 依赖 | `libm`。没有 STL、没有平台库、没有动态分配热点 |
| 世界状态 | 单块分配（`PCoreWorld` 一次 `alloc`），热路径**零 malloc** |
| 渲染耦合 | **零**。内核不认识 GPU、线段、材质颜色；线框棱表是外置纯函数（§4.9） |
| 状态表示 | 动量空间：`mom` / `ang_mom`（不是速度），求解器直接吃动量 |

三条设计红线（改动时不要破）：

1. **`-ffast-math` 是禁用项**。内核靠阈值比较（`> PCORE_EPSILON`）做保护，
   也依赖 `isnan` 语义；`-ffast-math` 会同时破坏这两点。推荐 `-O3 -fno-math-errno`。
2. **`mom` 与 `ang_mom` 是唯一状态**。任何"先转成速度再转回去"的写法都会引入
   1 ulp 漂移，而这个库的验收标准是**逐位一致**（§6.2）。
3. **公开类型与内部类型不同名**（`PCoreVec3` vs `Vec3`，`PCoreAllocatorSpec` vs
   `PCoreAllocator`），避免把内部结构泄漏进 ABI。

---

## 2. 七阶段单步管线

`pcore_sdk_step(world, dt, sub_steps, iterations)` 内部是 `pcore_world_step()`，
按职责拆成 7 个 `static` 子函数（`core/pcore_world.c`）：

```
step_integrate       阶段 A 光滑保守力场（Yoshida 四阶辛，算子分裂）
                     阶段 B 单刚体闭式积分 / CCD 扫掠钳位 / AABB 刷新
step_broadphase      持久化 SAP：剔除失效 -> 尾部追加 -> 插入排序（吃帧间连贯性）
step_narrowphase     窄相检测 + 持久流形刷新/剪枝/压实（流形跨帧存活，热启动靠它）
step_build_islands   睡眠接地审计 -> 建层(BFS) -> 并查集建岛 -> 整岛唤醒 -> 求解顺序
step_solve_velocity  逆惯量/接触分母缓存 -> 步首穿透统计 -> 热启动 -> 迭代 -> 冲击传播
step_solve_position  Split Impulse 位置迭代（仅平动）+ 关节位置 + 伪速度积分
step_update_sleep    支撑图 -> 睡眠门禁 -> 整岛入睡 -> 清外力
```

**空间查询**走独立的动态包围盒树（`PCoreWorldDBVT`，2N 节点值内嵌、空闲链表、
零 malloc）：射线/球重叠/AABB 重叠从 O(N) 降到 O(log N)，宽相仍是持久化 SAP。
胖包围盒外扩 `PCORE_DBVT_FAT_MARGIN`，真实 AABB 不越界就不动树——静止刚体零重构。
树在节点池溢出（刚体数超过 2N 约束）时置 `overflowed`，所有查询自动退回线性扫描，
宁可慢也**绝不漏结果**。实测 2000 刚体 2 万条射线：**28~33× 加速**，命中数与全表扫描逐条一致。

每段的耗时可以通过 `pcore_sdk_set_step_profiling()` + `pcore_sdk_get_step_stats()`
单独取（七个字段，微秒）。默认关闭，关闭时代价只有一个 `if`。

**求解主线**（`step_solve_velocity`）：

1. `build_solver_inertia()`：把每个动态刚体的**世界系逆惯量张量**压成 6 个分量
   （`PCoreSolverInertia`，64 B = 1 cache line），迭代内层不再做体轴系往返投影。
2. `build_contact_cache()`：每个接触点预算两个力臂 + 两套分母
   （`PCoreContactCache`，96 B/点；自由模式与单向锁定模式分母不同，见源码注释）。
3. 热启动：`acc_jn / acc_jt1 / acc_jt2` 乘 `PCORE_WARM_START_FACTOR` 施回。
4. 迭代：按岛分配轮数（小岛降轮），按 `min(layer[a], layer[b])` 升序求解。
5. 按岛残差早退（三重门禁：最低轮数 / 连续安静轮数 / 无显著残留穿透）。
6. 冲击传播：自底向上单向扫掠，遍数按岛的最大拓扑层数自适应（2..8 遍）。

**位置层**是 Split Impulse：伪速度只作用于**平动**，步末积分一次位姿再清零；
角向伪速度那条实验分支在 5 层塔上 300 步内就倒，已经删除，不要重开。

---

## 3. 模块分层与依赖方向

依赖严格单向，下层不知道上层的存在（`#include` 实证图）：

```
                 include/pcore_api.h          ← 唯一公开 C ABI 门面
                        ▲
                  pcore_sdk.c                 （SDK 门面：句柄、分配器/时钟钩子、ABI 适配）
                        ▲
    ┌───────────────────┼────────────────────┐
 pcore_world.c      pcore_query.c        pcore_shape.c
（世界/岛屿/睡眠）  （射线/重叠分派）    （形状资产 + 策略表 + 凸包拓扑）
    ▲    ▲    ▲
    │    │    └── pcore_joint.c     关节（球窝/距离/铰链/滑块）
    │    └─────── pcore_pair.c      窄相窄分发 + 流形求解器 + 位置求解
    │                 ▲   ▲
    │        pcore_convex.c   pcore_mesh.c     （凸包 GJK+EPA+Cyrus-Beck / 三角网格 BVH）
    └──────── pcore_gravity.c  pcore_single.c  pcore_platform.c
                        ▲
                  pcore_math.h   ← 纯数学：向量/四元数/坐标变换/体轴系/接触点剪枝
                        ▲
                  pcore_types.h  ← 全部内部 POD 结构 + 常量来自 pcore_config.h
```

各模块职责（都是 `core/` 下的文件）：

| 模块 | 职责 |
|---|---|
| `pcore_config.h` | 全部物理阈值与魔法数字，**带物理单位注释**。调参只改这里 |
| `pcore_types.h` | 内部 POD：`PCoreBody` / `PCoreManifold` / `PCoreContactPoint` / `PCoreJoint` / 求解缓存块 |
| `pcore_math.h` | 只放 `static inline`：向量、四元数、`dir_local_to_world`、体轴系、角速度还原、4 点剪枝 |
| `pcore_single.*` | 单刚体闭式积分（含解析空气阻力）与外力施加 |
| `pcore_shape.*` | 形状资产生命周期 + 每种形状一张 `const PCoreShapeOps` 策略表（AABB/惯量/迎风面积/射线/球重叠） |
| `pcore_convex.*` | 凸包：GJK 相交、EPA 穿透、半空间平面表 + Cyrus-Beck 解析射线 |
| `pcore_mesh.*` | 三角网格：扁平 BVH、三角形求交（单三角形辅助函数被 BVH/暴力两条路径共用） |
| `pcore_pair.*` | 窄相分发、持久流形合并、动量空间速度求解、Split Impulse 位置求解 |
| `pcore_joint.*` | 四种关节求解（`eval_joint_frame` 统一框架：刚体指针/动态性/世界锚点/力臂） |
| `pcore_gravity.*` | 平方反比引力源 + 积分器策略切换（匀强重力 ⇄ Yoshida 四阶辛） |
| `pcore_world.*` | 世界状态、七阶段管线、SAP、岛屿、睡眠接地审计、形状工厂入口 |
| `pcore_dbvt.c` | 查询加速树（DBVT）：**只服务**射线/球重叠/AABB 重叠，不参与宽相配对；胖盒 + 定长池 + AVL 平衡，零 malloc |
| `pcore_query.*` | 射线 / 球重叠 / AABB 重叠的世界级分发 |
| `pcore_surface.*` | 解析高度场地形 `y = f(x, z)`：定义域谓词、非对称 AABB、球/胶囊/盒/凸包窄相、march+bisect 射线、`overlap_sphere`（`PCORE_ENABLE_SURFACE`） |
| `pcore_field.*` | 自定义三维力场池（值内嵌 `PCoreWorld`，惰性跳过，`PCORE_ENABLE_FIELD`） |
| `pcore_sdk.*` | 公开 ABI：句柄构造销毁、分配器与时钟钩子、`PCoreVec3` ↔ `Vec3` 适配 |
| `pcore_platform.*` | 可插拔分配器 + 单调时钟；不是世界内容，`world_init` 不重置 |


**视图数据完全不在这个目录里**。凸包线框棱表生成器
（`pcore_debug_build_convex_edges`）已经迁到 `plugins/pcore/pcore_debug_draw.c`，
作为渲染桥插件的内部辅助：没有 `PCORE_API`、不编进核心库、不 include 任何内核头。
内核这边 `PCoreWorld` 不持有任何视图数据，`PCoreRenderPart.edges` 恒为 `NULL` / `0`。

---

## 4. 核心特性与物理口径

### 4.1 原子刚体

球 / 盒 / 胶囊。质量 `mass <= 0` 视为静态（无限大质量）；三角网格强制静态。
每个刚体有 `category_bits / mask_bits` 碰撞过滤，可单独开关 CCD（扫掠钳位）。

### 4.2 共享形状资产

球、盒、胶囊、三角网格、凸包、复合体都可以只建一次、多个刚体共享，引用计数管生命周期。
`pcore_sdk_destroy_shape()` 会拒绝销毁仍被引用的资产。

### 4.3 凸包

- 相交用 GJK，穿透用 EPA。EPA 的容差与退化穿透下限按**特征尺度**自适应
  （`PCORE_EPA_TOLERANCE_REL` / `PCORE_EPA_PEN_FLOOR_REL`），毫米级几何和十米级几何都站得住。
- EPA 在退化几何上失败时不谎报"没碰撞"，而是走 `pcore_convex_fallback_contact()`：
  在世界六轴 + 刚体三轴 + 质心连线 + 两侧面法线里取**重叠最浅**的那根（MTV 近似）。
  两片薄板面对面重合时质心连线躺在板面内，用它当法线会把物体沿错误方向推开。
- 有半空间平面表的凸包（顶点数 ≤ 24）射线走 **Cyrus-Beck 解析裁剪**，精确；
  否则走采样 + 二分（步数按"弦长 / 局部最小半尺寸"自适应，薄板不会被跳过）。

### 4.4 复合体（含子形状朝向）

`pcore_sdk_create_compound_shape_ex(..., const PCoreQuat *local_rotations, ...)`
支持每个子形状自己的朝向 `local_rot`（零四元数内部退化为单位四元数）。
旧入口 `pcore_sdk_create_compound_shape()` 签名不变，等价于全部单位四元数。

- **AABB**：子形状 AABB 的 8 个角按 `local_rot` 旋转后再并，否则斜装的子形状会被宽相按
  过小的盒子剔除 = 漏检。
- **朝向合成**：`R_child = R_parent ⊗ R_local`，碰撞、射线、球重叠三条路径一致。
- **惯量**：先 `I_parent = R·diag(Ix,Iy,Iz)·Rᵀ` 取对角，再叠加平行轴定理。
  `PCoreBody.inv_inertia_b` 固定是三分量对角布局，没有非对角项可放——这是明确的近似口径。
- **无限平面**：所有子形状的接触点先收进候选缓冲区，最后统一按支撑面积剪 4 个
  （不是"凑够 4 个就停"，那等于按遍历顺序截断，重心偏一侧时四点会整体偏）。

### 4.5 关节

| 类型 | 说明 |
|---|---|
| `PCORE_JOINT_BALL` | 球窝，3 个平动自由度 |
| `PCORE_JOINT_DISTANCE` | 距离约束，可设软弹簧与单向（只拉不推） |
| `PCORE_JOINT_HINGE` | 铰链，锁 2 个转动 + 3 个平动，剩 1 个绕轴自由度 |
| `PCORE_JOINT_SLIDER` | 滑块，锁 3 个转动，沿轴自由 |

共同的：软弹簧（`frequency_hz` / `damping`）、马达（速度 + 最大力）、
限位（线性或角度，带死区与温和 Baumgarte 单向回推）、`collide_connected` 开关。

**单端关节**：`body_b == -1` 表示另一端是世界系固定点，此时
`anchor_b / axis_b` 直接就是世界坐标。静态刚体锚点同样**过旋转变换**
（只有力臂保持 0）。

### 4.6 引力

- 默认：匀强重力（在单刚体闭式解里处理）。
- 加平方反比引力源后自动切到 **Yoshida 四阶辛** 算子分裂积分；
  此时 `pcore_single_step` 必须传 `advance_position = false`，否则自由飞行会被算两遍。
- 引力源可以跟随刚体（N 体模式）或固定在空间（中心星体模式），支持 softening 防 NaN。
- 轨道运动不允许睡眠（`allow_sleep` 策略），否则远地点一睡轨道就冻死。

### 4.7 睡眠

- 判据：线速度 < `PCORE_SLEEP_LIN_VEL_THRESH`、角速度 < `PCORE_SLEEP_ANG_VEL_THRESH`、
  且**有支撑**，持续 `PCORE_SLEEP_TIME_THRESH` 才允许。
- **整岛同步入睡**（并查集岛），不是逐个睡：逐个睡再被邻居唤醒是 20 层塔睡不着的原因。
- **有根支撑审计**：只有沿接触 / 关节能连到接地点（静态刚体或无限平面）的岛才允许睡；
  睡着的岛一旦失去接地通路（底球被删、支撑面被转走、关节被拆）**当帧唤醒**，
  并清零悬空期间冻住的热启动冲量（否则醒来第一帧会吃到假载荷向上弹）。
  常态零开销：只在外部变更置脏、有岛临近入睡、或每 15 帧兜底巡检时跑一次 O(V+E) BFS。
- 已知取舍：一串球"上下同轴顶着"是刀锋平衡，对这种形态数值上能站住（μ 高时甚至站很久）；
  这是模型口径，不是解算错误，详见 `HANDOFF_PCORE.md` 的实测数据。

### 4.8 求解器缓存布局

| 结构 | 大小 | 为什么 |
|---|---|---|
| `PCoreSolverInertia` | **64 B** | 世界逆惯量 6 分量 + 逆质量，正好一条 cache line |
| `PCoreContactCache` | **96 B** | 两点力臂 + 自由/锁定两套分母；存分母不存倒数（1 ulp 会改流形数） |
| `PCoreContactPoint` | 48 B | 只放每个速度/位置迭代轮都要读写的东西 |
| `PCoreManifoldMeta` | 冷数据 | 跨帧锚点，求解器热循环完全不碰 |

`_Static_assert` 把前两个的尺寸钉死在编译期。

### 4.9 解析函数地形（`PCORE_SHAPE_FUNC_SURFACE`，可选扩展）

用一条数学公式代替网格：`y = f(x, z)`，Y 轴朝上。资产里只有三个回调 + 一个局部矩形，**零堆分配**。

```c
static double ground(double x, double z, void* ctx) { return 0.4 * sin(x) * cos(z); }
/* Desmos 风格的定义域：{x² + z² < 4}；传 NULL = 整个矩形都有效 */
static bool   disk (double x, double z, void* ctx) { return x * x + z * z < 4.0; }

int shape = pcore_sdk_create_func_surface_shape(w, ground, NULL, disk, NULL,
        /* bounds_min */ (PCoreVec3){-3, -0.4, -3}, /* bounds_max */ (PCoreVec3){3, 0.4, 3});
pcore_sdk_add_body_with_shape(w, shape, (PCoreVec3){0, 0, 0}, 0.0 /* 强制静态 */, mat);
```

坐标口径（写错会算歪包围盒）：

- `ground / grad / domain` 收**世界** `x, z`，`ground` 返回**世界** `y`；
- `bounds` 是**相对刚体位置**的矩形：`x/z` 为水平裁剪矩形，`y` 为可接受高度带；
- 地形刚体放原点时两者重合。地形不可旋转（`set_rotation` 忽略）、不可改质量。

能力：球/胶囊/盒/凸包/复合体窄相、射线（自适应 march + 二分至 1e-10 m，带解析法线）、
`overlap_sphere`、CCD 扫掠（走同一射线）。同一世界可放任意多块不同定义的解析地形。

### 4.10 自定义三维力场（可选扩展）

```c
static PCoreVec3 drag(int id, PCoreVec3 p, PCoreVec3 v, double m, double t, void* ctx)
{ return (PCoreVec3){-2.0 * v.x, -2.0 * v.y, -2.0 * v.z}; }

int fid = pcore_sdk_add_force_field(w, drag, NULL, 0xFFFFFFFFu /* layer_mask */);
```

- 最多 `PCORE_MAX_CUSTOM_FIELDS`（16）个；`layer_mask` 与刚体 `category_bits` 相与；
- 回调收 `sim_time`（仿真时间，每子步 `+dt`，`world_init` 清零），与墙钟无关；
- 力超过阈值会唤醒休眠体；没注册任何力场时热路径只有一次比较（惰性跳过）。

---

## 5. 快速接入

```c
#include "pcore_api.h"

PCoreWorld* w = pcore_sdk_create_world(9.8, 0.0);   /* 重力, 介质密度 */
pcore_sdk_init_tables(w);
pcore_sdk_register_material(w, 0, /*e*/0.2, /*mu*/0.7, /*cd1*/0.0, /*cd2*/0.0, /*rot_drag*/0.02);
pcore_sdk_add_plane(w, (PCoreVec3){0,0,0}, (PCoreVec3){0,1,0}, 0);

int b = pcore_sdk_add_box(w, (PCoreVec3){0, 3, 0}, (PCoreVec3){0.3,0.3,0.3}, 1.0, 0);

for (int i = 0; i < 600; ++i) {
    pcore_sdk_step(w, 1.0/120.0, /*sub_steps*/1, /*iterations*/14);
    PCoreVec3 p; PCoreQuat q;
    pcore_sdk_get_transform(w, b, &p, &q);
}

pcore_sdk_destroy_world(w);
```

### 5.1 自定义分配器与时钟（可选）

```c
PCoreAllocatorSpec spec = { my_ctx, my_alloc, my_free };
PCoreWorld* w = pcore_sdk_create_world_ex(9.8, 0.0, &spec);   /* alloc/free 必须成对给 */
pcore_sdk_set_clock(w, my_now_us, my_ctx);                    /* 剖析器用，单位为微秒 */
```

分配器与时钟**不是世界内容**：`pcore_sdk_world_init()` 只重置世界，这两个字段保留。
所有堆分配都走钩子（`PCoreWorld` 自身 + 形状顶点/BVH/凸包平面表），销毁时整块还回去。

### 5.2 编译

```bash
# 推荐
gcc -O3 -fno-math-errno -std=c11 -Wall -Wextra -Wpedantic \
    -Iinclude -Icore -Iaddons/gravity  your_game.c  core/*.c addons/gravity/*.c  -lm
```

**红线**：`-ffast-math` **禁用**（破坏 `isnan` 语义与泰勒极小量保护）。
`-O2` 与 `-O3 -fno-math-errno` 两套档位都实测零告警（`-Wpedantic`）。

### 5.3 只想要 DLL

`CMakeLists.txt` 默认把内核编成 `pcore_sdk` 共享库（`PCORE_BUILD_DLL` / `PCORE_USE_DLL`）。
`base/` 是宿主可执行，`plugins/` 是五个可选插件（renderer / world_camera / object_camera /
pcore 渲染桥 / demo 场景），**都不属于内核**。

---

## 5.4 能力边界（能做什么 / 不能做什么）

这一节回答"它能不能和商业引擎掰手腕"——分轴说，并且严格区分**本仓库实测**与**结构性推断**。

### 实测数字（本机 MinGW gcc 15.2，-O2，单线程，float64）

| 指标 | 数值 |
|---|---|
| 整帧耗时（`--frames 200`，中位数） | N=1000 **4.64 ms** · N=2000 **13.3 ms** · N=4000 **40.0 ms** |
| 分段占比（N=2000，14.55 ms 整帧） | vel_solver **57.0%** · narrowphase **36.7%** · pos_solver 4.2% · integrate 1.5% · broadphase 0.3% · sleep 0.2% |
| 射线查询（2000 刚体，2 万条） | **2.6 µs/条**（DBVT） vs 75 µs/条（全表扫描）= **28×** |
| 射线查询（500 刚体验直柱，5 万条） | **0.56 µs/条** vs 18.3 µs/条 = **33×** |

### 优势（都有断言或基线兜着）

- **逐位可复现**：1601 行轨迹基线，同一二进制同输入 bit 级一致；102 项断言里有一批专抓 1 ulp 偏差。
  这一条很多商业引擎不保证（跨平台 SIMD/多线程通常会打散它）。
- **热路径零分配**：世界单块分配；"渲染查询 100 次分配 0 块"是断言，不是承诺。
- **小体积**：一个公开头 + `core/` 约 1.1 万行 + `libm`，无第三方依赖。
- **可审计性**：每个修复都有"撤掉必须变红"的反向验证；两处 REV 未变红的改动在 CHANGELOG 里如实标注。

### 结构性限制（是设计取舍，不是没做完）

- **float64 + 标量 + 单线程**：这三条正是"逐位可复现"的前提，也正是吞吐落后于商业引擎的主因。
  把它们换掉能快数倍，但 1601 行基线全部作废、跨平台 bit 级一致失效。
- **宽相仍是持久化 SAP**：一列垂直堆叠（X/Z 投影全重叠）会退化到接近 O(N²)。
  DBVT 只救了三种查询，没救宽相配对。
- **未做**：heightfield（用三角网格代替）、软体/布料、无 6DOF/cone-twist/wheel 关节、
  character controller、保守推进式 CCD（现在只是扫掠钳位）、复合体嵌套、动态三角网格。

### 未验证（不知道，不要假设）

- 跨平台：只在 MinGW x86-64 验过；ARM64 / WASM / MSVC / Clang 未测。
- 极限鲁棒性：验到 20 层塔、4000 刚体；没有千层塔或万级三角形的实证。
- 与商业引擎的横向对比：**本仓库没有跑过任何第三方 benchmark**，
  所以"慢几倍"属于结构性推断，不是实测结论。

### 结论

- 小体量、要确定性回放、要塞进小体积的模拟：**够用，且逐位可复现是别人给不了的**。
- AAA 生产级（万级刚体、软体布料、完整工具链、跨平台保证）：**差得很远**，不是补几个特性的距离。

## 6. 验收与回归

### 6.1 七套回归（`tests/`）

```bash
export PATH="/d/Support Library/MinGW/MinGW/ucrt64/bin:$PATH"
for t in test_analytical_upgrade pcore_surface_field pcore_shape_probe pcore_gjk_sat_fuzz \
         pcore_scene_smoke pcore_gravity pcore_integrator; do
  W=""; case "$t" in test_analytical_upgrade|pcore_surface_field)
    W="-Wl,--wrap=malloc -Wl,--wrap=calloc -Wl,--wrap=realloc -Wl,--wrap=free";; esac
  I=""; [ "$t" = "pcore_scene_smoke" ] && I="-Iplugins/pcore plugins/pcore/pcore_debug_draw.c"
  gcc -O2 -std=c11 -Wall -Wextra -Wpedantic tests/$t.c core/*.c addons/gravity/*.c $I -Iinclude -Icore -Iaddons/gravity -lm $W \
      -o build/$t.exe && ./build/$t.exe | tail -2
done
```

- `test_analytical_upgrade`：主套件，**86 项**断言 + 内存账本（`--wrap` 拦 malloc/free，
  要求 alloc==free 且净字节 0）。
- `pcore_shape_probe` / `pcore_gjk_sat_fuzz`：形状策略表、凸包与 OBB-SAT 对拍（漏报/误报/深度/法线角）。
- `pcore_scene_smoke` / `pcore_gravity` / `pcore_integrator`：渲染部件契约、平方反比引力解析解、积分器解析解。

### 6.2 轨迹零漂移（`tests/pcore_trajectory.c`）

纯重构的验收标准是**逐位一致**，不是"看起来没变"。探针跑 6 个场景
（20 层塔 / 15 球金字塔倾倒 / 8 节链条 / 8 球垂直单列 / 抽底球唤醒 / 45° 复合体落地），
每帧打印 `pos / 四元数 / mom / ang_mom / 睡眠 / 流形数`，全精度 `%.17g` 存成基线：

```bash
gcc -O2 -std=c11 -Wall -Wextra tests/pcore_trajectory.c core/*.c addons/gravity/*.c \
    -Iinclude -Icore -Iaddons/gravity -lm -o build/traj.exe
./build/traj.exe                                   # 人眼视图（含 KE/PE/E 与接触冲量）
./build/traj.exe --check tests/baselines/trajectory_baseline.txt
# 期望：ZERO-DRIFT PASS（逐位一致），基线 1601 行
```

### 6.3 UBSan

本机 MinGW 没有 libubsan，用 trap 模式（命中直接 `ud2`，退出码非 0 = 有 UB）：

```bash
gcc -O1 -g -std=c11 -fsanitize=undefined -fsanitize-undefined-trap-on-error \
    -Iinclude -Icore -Iaddons/gravity tests/<suite>.c core/*.c addons/gravity/*.c -lm $W -o build/ub.exe && ./build/ub.exe
```

### 6.4 性能

```bash
gcc -O2 -std=c11 -DPCORE_MAX_BODIES=4096 tests/pcore_bench.c core/*.c addons/gravity/*.c \
    -Iinclude -Icore -Iaddons/gravity -lm -o build/bench.exe
./build/bench.exe --n 1000 1500 2000 3000 4000 --frames 200
```

本机（MinGW gcc 15.2，-O2）实测中位数：N=1000 ≈ 4.6 ms、N=2000 ≈ 13.3 ms、N=4000 ≈ 40 ms/帧。
**本机噪声可达 20%**，做 A/B 必须同 `--frames`、≥4 轮交叉取中位数，并用
`git archive <commit>` 建对照树。
