# PhysicsCore

> 一个 C11、零依赖、**逐位可复现**的 3D 刚体物理内核，外加三块可选的物理翼，和一层能跑起来的插件宿主。
> 核心是一个 DLL（`pcore_sdk`），公开 ABI 一共四个头文件，只依赖 `libm`。

*PhysicsCore is a single-file-per-module C11 rigid-body physics kernel with three optional
extensions (gravity / electromagnetism / optics). Zero third-party dependencies, no rendering
inside the kernel, and bit-identical replay on the same binary — that last property is the design
constraint everything else is traded against.*

| 项 | 状态 |
|---|---|
| 语言 / 标准 | C11，`-Wall -Wextra -Wpedantic` 零告警（`-O2` 与 `-O3` 两档） |
| 依赖 | `libm`。没有 STL、没有平台库、没有动态分配热点 |
| 内核规模 | `core/` 11096 行；三翼 1678 行；插件与宿主 3063 行 |
| 验收 | 8 套断言共 **284 项** + 3959 组随机对拍 + **1601 行**轨迹基线逐位零漂移 |
| 确定性 | 同一二进制、同一输入 → 物理状态 **bit-identical**（Float64、标量、单线程） |
| 平台 | 只在 MinGW x86-64 / gcc 15.2 实测过。Linux / MSVC / ARM64 / WASM **未验证** |
| 许可 | GPL-3.0（见 `LICENSE`） |

---

## 0. 这个仓库是什么，不是什么

**是**：一块能直接拿走的物理积木。

- `pcore` 内核：刚体、7 种形状、4 种关节、SAP 宽相 + 扫掠 CCD、几何查询、解析地形、通用力场钩子。
- 三块翼，都**只用内核的公开 API**实现，不碰内部结构：四阶辛引力、准静态电磁、3D 光学。
- 一个能真的开窗口跑起来的宿主（`base`）+ 五个插件 + 十个可以按数字键切换的场景。

**不是**：

- 不是引擎。**场景是 C 函数，不是数据**——改一个球的位置要重编 DLL。这是它离"引擎"最远的一步，
  也是下一步该做的事。
- 不负责渲染、窗口、输入、音频、资源加载、场景图、多线程。这些都在调用方。
  渲染桥一共只有 `begin_frame / draw_grid / draw_body / end_frame / is_key_pressed`，
  连"画一条线"都没有——颜色由形状决定。
- 不打算和商业引擎比吞吐。理由写在 [§4.17](#417-能力边界与性能)。

---

## 1. 目录

```
core/          pcore 微内核（11096 行）。公开头 core/pcore_api.h，其余全是内部实现
addons/
  gravity/     平方反比引力 + Yoshida 四阶辛积分。公开头 pcore_gravity_api.h
  em/          准静态电磁 + 一阶感应（Boris 推进）。公开头 pcore_em_api.h
  optics/      3D 几何/波动光学。公开头 pcore_optics_api.h
base/          宿主可执行（179 行）：扫描插件目录 → 按 parent_name 拓扑激活 → 主循环
plugins/
  renderer/    OpenGL 窗口与绘制，父插件 = base
  pcore/       物理桥：持有世界与 step 指针；线框棱表生成器也在这里
  world_camera/ 第一人称相机，父插件 = renderer
  object_camera/ 环绕相机，父插件 = renderer
  demo/        十个场景的物理实验室，父插件 = pcore
include/       base_api.h —— **宿主与插件之间的唯一契约**（80 行）
tests/         十套验收 + 轨迹基线（8159 行）
```

依赖方向是硬的，改动时不要破：

```
core/                 ← 不认识任何 addon，只经 -Iinclude 拿公开头
  ↑ 只允许 include "pcore_api.h"
addons/{em,optics}    ← 允许看内核内部头（"皮拆骨不拆"）
addons/gravity
plugins/*             ← 只允许 include base_api.h + pcore_api.h + 三翼公开头
```

`core/` 里没有一条 `#include "addons/..."`，也没有 `../addons` 硬路径；把翼源码单独配 `-Icore`
就能编译，`nm -u` 只剩 `pcore_sdk_*` 与 libc。

---

## 2. 30 秒上手

```c
#include "pcore_api.h"

PCoreWorld* w = pcore_sdk_create_world(9.8, 0.0);   /* 重力, 介质密度 */
pcore_sdk_init_tables(w);
pcore_sdk_register_material(w, 0, /*e*/0.2, /*mu*/0.7, /*cd1*/0.0, /*cd2*/0.0, /*rot_drag*/0.02);

pcore_sdk_add_plane(w, (PCoreVec3){0,0,0}, (PCoreVec3){0,1,0}, 0);
int ball = pcore_sdk_add_sphere(w, (PCoreVec3){0, 3, 0}, 0.25, 1.0, 0);

for (int i = 0; i < 300; ++i) {
    pcore_sdk_step(w, 1.0 / 60.0, /*sub_steps*/4, /*iterations*/14);
    PCoreVec3 p; PCoreQuat q;
    pcore_sdk_get_transform(w, ball, &p, &q);
    /* p.y 从 3.0 落到 ≈0.25 */
}
pcore_sdk_destroy_world(w);
```

顺序上只有一条硬规矩：**先 `init_tables` / 注册材质，再建物体**。物体的 `mat_id` 只是索引，
建的时候不做校验。

---

## 3. 构建

### 3.1 要一个 DLL（CMake，推荐给外部使用者）

```bash
cmake -B build -S . -G "MinGW Makefiles"
cmake --build build --parallel
```

产物：

| 产物 | 路径 |
|---|---|
| `libpcore_sdk.dll` | `bin/` |
| `libpcore_sdk.dll.a`（导入库） | `bin/sdk/lib/` |
| 四个公开头（内核 + 三翼） | `bin/sdk/include/`（构建后自动拷） |
| `base.exe` 宿主 | `bin/` |
| 五个插件 `renderer/world_camera/object_camera/pcore/demo.dll` | `bin/plugins/` |

`pcore_sdk` 把内核与三翼**静态编进同一个 DLL**：没有跨库开销，同时翼源码仍然只能碰公开 API。
`plugins/*` 下每个子文件夹会被自动发现并编成同名 DLL，新增插件不需要改 CMakeLists。

跑演示（需要 OpenGL）：

```bash
./bin/base.exe                       # 数字键 1..9,0 切场景
PCORE_DEMO_SCENE=2 ./bin/base.exe    # 直接进场景，不用按键
```

### 3.2 不要 CMake，直接把源码编进你的程序

```bash
gcc -O3 -fno-math-errno -std=c11 -Wall -Wextra -Wpedantic \
    -Icore -Iaddons/gravity -Iaddons/em -Iaddons/optics \
    your_game.c core/*.c addons/*/*.c -lm
```

只用内核就砍掉 `addons/*` 和对应 `-I`。所有头都是 `#include "pcore_api.h"` 这种不带路径的形式，
**源码里不要写相对路径**，搜索路径由构建系统给。

### 3.3 编译口径（踩过的两个坑）

1. **`-ffast-math` 与验收口径冲突。** 内核靠 `> PCORE_EPSILON` 这类阈值比较和 `isnan` 语义做保护，
   `-ffast-math` 会把这两点一起破坏；`-std=gnu11` 默认还开着 FMA 合并，单个 ulp 的重结合就足以
   让主套件里「长板偏心载荷不翻倒」那项越界。所以**所有审计目标显式用 `-O2 -fno-fast-math
   -ffp-contract=off`**，而 `CMakeLists.txt` 的 Release 档目前是 `-O3 -march=native -ffast-math`。
   这两者不一致，属于**已知待决项**（见 [§4.18](#418-已知限制) 第 11 条）：
   想让"验收的那份二进制"和"发布的那份二进制"行为一致，就把 Release 的 `-ffast-math` 换成
   `-fno-math-errno`。
2. **`-march=native` 会进 DLL。** 换机器可能直接 illegal instruction。给别人的二进制要手动去掉。

推荐档位：**发布** `-O3 -fno-math-errno`；**验收** `-O2 -fno-fast-math -ffp-contract=off`。

---

## 4. pcore 内核详解

这是整个仓库的主体。下面写的每一条都是**已经实现并在回归里测过**的东西；没有的特性不写。

### 4.0 先看这十条约定（都是踩过才知道的）

| 项目 | 约定 |
|---|---|
| 坐标系 | 右手系，**+Y 向上**。`gravity` 是标量，只沿 −Y |
| 单位 | 长度米 / 质量千克 / 时间秒。密度按 `kg/m³` |
| 角度 | 全部弧度。`set_joint_motor` 的 `motor_speed` 是**每秒的角速度或线速度**，不是角度 |
| 四元数 | `(w, x, y, z)`，单位长度；传进来会归一化 |
| **动量不是速度** | `mom` 是 `m*v`。`set_momentum(mom=60)` 对 1 kg 的球是 60 m/s，对 100 kg 的楔块是 0.6 m/s |
| 角动量 | 同样是 `I·ω`，读写它比读写角速度省事 |
| **冲量偏移是世界坐标** | `apply_impulse(..., world_offset)` 的偏移是**从质心出发的世界坐标**向量，不是体坐标 |
| 法线方向 | 接触流形法线由 `body_a` 指向 `body_b`；**对平面而言 `body_b == -1`，所以法线朝下**（指向平面内部） |
| 关节锚点 | `body_b >= 0` 时 `anchor_b` 是**体坐标**；`body_b == -1` 时 `anchor_b` 是**世界坐标** |
| 静态体 | `mass == 0` 即静态：不受力、不积分、不参与 SAP 配对，但照样参与碰撞和查询 |

**质量为零就永远不动。** `mass <= 0` 的物体完全跳过积分。想临时冻住一个物体用
`set_mass(w, id, 0)`，想放开再设回正常值（惯量跟着重算）。

### 4.1 三条设计红线

改动时不要破：

1. **`-ffast-math` 是禁用项。** 内核靠阈值比较（`> PCORE_EPSILON`）做保护，也依赖 `isnan` 语义，
   `-ffast-math` 会同时破坏这两点。
2. **`mom` 与 `ang_mom` 是唯一状态。** 任何"先转成速度再转回去"的写法都会引入 1 ulp 漂移，
   而这个库的验收标准是**逐位一致**。
3. **公开类型与内部类型不同名**（`PCoreVec3` vs `Vec3`，`PCoreAllocatorSpec` vs `PCoreAllocator`），
   避免把内部结构泄漏进 ABI。

### 4.2 七阶段单步管线

`pcore_sdk_step(w, dt, sub_steps, iterations)` 内部按 `dt / sub_steps` 跑 `sub_steps` 次，
每次是一个 `pcore_world_step()`，按职责拆成 7 个 `static` 子函数（`core/pcore_world.c`）：

```
step_integrate       阶段 A 光滑保守力场（Yoshida 四阶辛，算子分裂）
                     阶段 B 单刚体闭式积分 / CCD 扫掠钳位 / AABB 刷新
step_broadphase      持久化 SAP：剔除失效 → 尾部追加 → 插入排序（吃帧间连贯性）
step_narrowphase     窄相检测 + 持久流形刷新/剪枝/压实（流形跨帧存活，热启动靠它）
step_build_islands   睡眠接地审计 → 建层(BFS) → 并查集建岛 → 整岛唤醒 → 求解顺序
step_solve_velocity  逆惯量/接触分母缓存 → 步首穿透统计 → 热启动 → 迭代 → 冲击传播
step_solve_position  Split Impulse 位置迭代（仅平动）+ 关节位置 + 伪速度积分
step_update_sleep    支撑图 → 睡眠门禁 → 整岛入睡 → 清外力
```

每段耗时可以单独取（七个字段，微秒）：

```c
pcore_sdk_set_step_profiling(w, true);
pcore_sdk_step(w, 1.0/120.0, 1, 14);
PCoreStepStatsInfo s; pcore_sdk_get_step_stats(w, &s);   /* gravity/integrate/broadphase/... */
```

默认关闭，关闭时代价只有一个 `if`。时钟可注入（见 §4.4），所以剖析数字可以复现。

### 4.3 模块分层

依赖严格单向，下层不知道上层的存在：

```
              core/pcore_api.h          ← 唯一公开 C ABI 门面
                     ▲
               pcore_sdk.c              （门面：句柄、分配器/时钟钩子、ABI 适配）
                     ▲
  ┌──────────────────┼───────────────────┐
pcore_world.c   pcore_query.c      pcore_shape.c
（世界/岛屿/睡眠） （射线/重叠分派）  （形状资产 + 策略表 + 凸包拓扑）
  ▲    ▲    ▲
  │    │    └── pcore_joint.c       关节（球窝/距离/铰链/滑块）
  │    └─────── pcore_pair.c        窄相分发 + 流形求解器 + 位置求解
  │                 ▲   ▲
  │        pcore_convex.c  pcore_mesh.c   （GJK+EPA+Cyrus-Beck / 三角网格 BVH）
  └──────── pcore_single.c  pcore_platform.c  pcore_gravity*.c
                          ▲
                    pcore_math.h        ← 纯数学（static inline）
                          ▲
                    pcore_types.h       ← 内部 POD + 常量来自 pcore_config.h
```

| 模块 | 职责 |
|---|---|
| `pcore_config.h` | **全部**物理阈值与魔法数字，按量纲分组、**带物理单位注释**。调参只改这里 |
| `pcore_types.h` | 内部 POD：`PCoreBody` / `PCoreManifold` / `PCoreContactPoint` / `PCoreJoint` / 求解缓存块 |
| `pcore_math.h` | 只放 `static inline`：向量、四元数、`dir_local_to_world`、体轴系、角速度还原、4 点剪枝 |
| `pcore_single.*` | 单刚体闭式积分（含解析空气阻力）与外力求和 |
| `pcore_shape.*` | 形状资产 + 每种形状一张 `const PCoreShapeOps` 策略表（AABB / 惯量 / 迎风面积 / 射线 / 球重叠）。`world / single / query` 不再按 `b->shape` 写 if-else，统一走 `pcore_shape_get_ops()`；非法枚举返回全 NULL 安全空表 |
| `pcore_convex.*` | 凸包：GJK 相交、EPA 穿透、半空间平面表 + Cyrus-Beck 解析射线 |
| `pcore_mesh.*` | 三角网格：扁平 BVH（中点分割，叶子 ≤4 三角），64 深定栈遍历，零动态分配；无 BVH 时回退全量扫描 |
| `pcore_pair.*` | 窄相分发、持久流形合并、动量空间速度求解、Split Impulse 位置求解 |
| `pcore_joint.*` | 四种关节，统一 `eval_joint_frame` 框架（刚体指针/动态性/世界锚点/力臂） |
| `pcore_gravity.*` | 平方反比引力源 + 积分器策略切换（匀强重力 ⇄ Yoshida 四阶辛） |
| `pcore_world.*` | 世界状态、七阶段管线、SAP、岛屿、接地审计、形状工厂入口 |
| `pcore_dbvt.c` | 查询加速树：**只服务**射线/球重叠/AABB 重叠，不参与宽相配对。胖盒 + 定长池 + AVL 平衡，零 malloc |
| `pcore_query.*` | 射线 / 球重叠 / AABB 重叠的世界级分发 |
| `pcore_surface.*` | 解析高度场地形 `y = f(x, z)` 与球/胶囊/盒/凸包窄相、march+bisect 射线（`PCORE_ENABLE_SURFACE`） |
| `pcore_field.*` | 自定义三维力场池（值内嵌世界，惰性跳过，`PCORE_ENABLE_FIELD`） |
| `pcore_sdk.*` | 公开 ABI：句柄、钩子、`PCoreVec3` ↔ `Vec3` 适配 |
| `pcore_platform.*` | 可插拔分配器 + 单调时钟；**不是世界内容**，`world_init` 不重置 |

**视图数据完全不在内核里**。凸包线框棱表生成器住在 `plugins/pcore/pcore_debug_draw.c`：
没有 `PCORE_API`、不编进内核库、不 include 任何内核头。内核的 `PCoreRenderPart.edges`
恒为 `NULL / 0`。

### 4.4 世界、分配器、时钟、阻力

```c
PCoreWorld* pcore_sdk_create_world   (double gravity, double medium_density);
PCoreWorld* pcore_sdk_create_world_ex(double gravity, double medium_density,
                                      const PCoreAllocatorSpec* allocator);
void pcore_sdk_world_init   (PCoreWorld* w, double gravity, double medium_density);
void pcore_sdk_destroy_world(PCoreWorld* w);
void pcore_sdk_step(PCoreWorld* w, double dt, int sub_steps, int solver_iterations);
void pcore_sdk_set_clock(PCoreWorld* w, PCoreClockFn now_us, void* ctx);
```

- `gravity` 是**标量**，只沿 −Y 施加（零重力给 0）。要别的方向就用引力源或力场。
- `world_init` 是**完全重置**：停用所有刚体、释放所有共享形状（含凸包顶点、半空间平面、惰性棱表）
  与复合体引用、清空平面与关节、清力场与 `sim_time`，然后重设重力。可以反复调用来切场景。
  **分配器与时钟钩子不会被重置**——那是创建世界时配置的平台服务。
- 推荐步进参数：`4 子步 × 14 迭代`。`solver_iterations` 最小 1，越小越软。

```c
typedef struct {
    void* user;                              /* 原样传回下面两个钩子 */
    void* (*alloc)(void* user, size_t size);
    void  (*free)(void* user, void* ptr);
} PCoreAllocatorSpec;

typedef double (*PCoreClockFn)(void* ctx);   /* 单调递增微秒，只看差 */
```

- 世界内部**所有**堆分配都走这两个钩子：`PCoreWorld` 自身、凸包顶点与半空间平面、网格三角形与
  BVH、惰性棱表。`alloc`/`free` 必须成对给，否则 `create_world_ex` 返回 `NULL`。
  没有 `realloc` 钩子——引擎不存在"原地扩容"的分配形态。
- `set_clock` 传 `NULL` 回到平台默认（Windows QPC / POSIX `CLOCK_MONOTONIC` / C11 `timespec_get`）。
- 销毁顺序有讲究：`destroy_world` 先把 `w->allocator` 拷到栈上，释放完形状与调试缓存后，
  再用**局部分配器**还掉 `PCoreWorld` 自身。自己用钩子记账时不要指望看到最后那次 `free`
  发生在世界还活着的时候。

**阻力模型**（标定参数时用得上）：

```
k_eff   = medium_density * 迎风面积(按朝向投影) * (cd1 + cd2 * |v|)
线速度  : 解析积分（指数衰减），不是欧拉步进 —— 极小阻力下也不会爆
角速度  : 每步乘 exp(-rot_drag * medium_density / mass * dt)
```

`medium_density = 0` 时阻力被内部夹到 1e-8，`rot_drag` 随之失效。想要"水感"就调
`medium_density`，不要调 `cd1`。

### 4.5 材质与配对

```c
void pcore_sdk_init_tables(PCoreWorld* w);
void pcore_sdk_register_material(PCoreWorld* w, int id, double e, double mu,
                                 double cd1, double cd2, double rot_drag);
void pcore_sdk_set_pair(PCoreWorld* w, int id_a, int id_b, double e, double mu);
```

- `id` 必须落在 **0..31**。越界不报错，直接读越界内存。
- `e` = 恢复系数（0 不弹，1 完全弹性），`mu` = 摩擦系数。
- 没配 `set_pair` 时：`e = max(e_a, e_b)`，`mu = sqrt(mu_a * mu_b)`。
  `set_pair` 覆盖上面的规则，且**与顺序无关**。
- `init_tables` 把配对表全部标成"未设置"，它**不清材质表**。材质表创建时 `memset` 成 0，
  所以没注册的 `mat_id` 是"零弹性零摩擦"。

### 4.6 形状（7 种，含复合体与解析地形）

形状是**共享资源**：一个形状可被多个刚体引用，引用计数在 `add_body_with_shape` /
`destroy_shape` / `remove_body` 里自动维护。

```c
int  pcore_sdk_create_sphere_shape (PCoreWorld* w, double radius);
int  pcore_sdk_create_box_shape    (PCoreWorld* w, PCoreVec3 half_extents);        /* 半长 */
int  pcore_sdk_create_capsule_shape(PCoreWorld* w, double radius, double half_height); /* 轴沿 Y */
int  pcore_sdk_create_mesh_shape   (PCoreWorld* w, const PCoreVec3* verts, int vcount,
                                    const int* indices, int icount);
int  pcore_sdk_create_convex_shape (PCoreWorld* w, const PCoreVec3* verts, int vcount); /* 顶点 ≥ 4 */
int  pcore_sdk_create_compound_shape(PCoreWorld* w, const int* child_ids,
                                     const PCoreVec3* local_positions, const double* weights,
                                     int child_count);
int  pcore_sdk_create_compound_shape_ex(PCoreWorld* w, const int* child_ids,
                                        const PCoreVec3* local_positions,
                                        const PCoreQuat* local_rotations,
                                        const double* weights, int child_count);
int  pcore_sdk_create_func_surface_shape(PCoreWorld* w,
        PCoreSurfaceHeightFn height_fn, PCoreSurfaceGradFn grad_fn, PCoreSurfaceDomainFn domain_fn,
        void* ctx, PCoreVec3 bounds_min, PCoreVec3 bounds_max);
bool pcore_sdk_destroy_shape(PCoreWorld* w, int shape_id);
```

全部返回形状 id，失败返回 `-1`。

**各自的坑**

- **mesh**：三角面片集合，用作静态地形。挂上刚体时**质量被强制改成 0**，永远不动。
  两个 mesh 之间不检测碰撞。
- **convex**：只要顶点云，不用给面。凸包面在碰撞阶段实时算（GJK + EPA）。顶点数 < 4 失败。
  相邻/共面的点越多，EPA 越容易在"正好接触"上走保守回退。
- **compound**：单层，子形状**不能**是 mesh 或 compound，最多 16 个。
  `local_positions` 相对父体质心；`weights` 是质量权重（决定惯量分配），传 `NULL` 或非正值按 1.0。
  **旧入口 `create_compound_shape` 不支持子旋转**，要子朝向用 `_ex`（`local_rotations` 传
  `NULL` 或零四元数都退化为单位四元数，两者等价）。
- **destroy_shape**：引用计数 > 0 时返回 `false` 且什么都不做。顺序永远是
  "先 `remove_body`，再 `destroy_shape`"。

**复合体的细节**（`_ex` 之后的口径）

- **AABB**：子形状 AABB 的 8 个角按 `local_rot` 旋转后再并。不这么做，斜装的子形状会被宽相
  按过小的盒子剔除 = 漏检。
- **朝向合成**：`R_child = R_parent ⊗ R_local`，碰撞 / 射线 / 球重叠三条路径一致。
- **惯量**：先 `I_parent = R·diag(Ix,Iy,Iz)·Rᵀ` 取对角，再叠加平行轴定理。
  `PCoreBody.inv_inertia_b` 固定是三分量对角布局，**没有非对角项可放**——这是明确的近似口径。
  子块惯量用外接盒近似（即使是球也按盒子算，误差 5% 以内）。
- **无限平面**：所有子形状的接触点先收进候选缓冲区，最后统一按支撑面积剪 4 个。
  不是"凑够 4 个就停"——那等于按遍历顺序截断，重心偏一侧时四点会整体偏。

**凸包的三个数值口径**

- 相交 GJK，穿透 EPA。EPA 的容差与退化穿透下限按**特征尺度**自适应
  （`PCORE_EPA_TOLERANCE_REL` / `PCORE_EPA_PEN_FLOOR_REL`），毫米级几何和十米级几何都站得住。
- EPA 在退化几何上失败时**不谎报"没碰撞"**，而是走 `pcore_convex_fallback_contact()`：
  在世界六轴 + 刚体三轴 + 质心连线 + 两侧面法线里取**重叠最浅**的那根（MTV 近似）。
  两片薄板面对面重合时质心连线躺在板面内，用它当法线会把物体沿错误方向推开——这条是踩过的。
- 有半空间平面表的凸包（顶点数 ≤ 24）射线走 **Cyrus-Beck 解析裁剪**；否则走采样 + 二分
  （步数按"弦长 / 局部最小半尺寸"自适应，薄板不会被跳过）。

**三角网格 BVH 实测**：8192 三角形、10000 条射线，BVH 6 ms，暴力全扫 817 ms（**136×**），
结果逐条一致。

### 4.7 刚体、碰撞筛选、CCD

```c
int  pcore_sdk_add_sphere (PCoreWorld* w, PCoreVec3 pos, double radius, double mass, int mat_id);
int  pcore_sdk_add_capsule(PCoreWorld* w, PCoreVec3 pos, double radius, double half_height,
                           double mass, int mat_id);
int  pcore_sdk_add_box    (PCoreWorld* w, PCoreVec3 pos, PCoreVec3 half_extents, double mass, int mat_id);
int  pcore_sdk_add_body_with_shape(PCoreWorld* w, int shape_id, PCoreVec3 pos, double mass, int mat_id);
int  pcore_sdk_add_plane  (PCoreWorld* w, PCoreVec3 point, PCoreVec3 normal, int mat_id);
bool pcore_sdk_remove_body(PCoreWorld* w, int body_id);

void pcore_sdk_set_collision_filter(PCoreWorld* w, int body_id,
                                    uint32_t category_bits, uint32_t mask_bits);
void pcore_sdk_set_ccd(PCoreWorld* w, int body_id, double motion_threshold);
```

- `mass <= 0` 即静态：不受力、不积分、不参与 SAP 配对，但照样参与碰撞和查询。
  想临时冻住一个物体就 `set_mass(w, id, 0)`，想放开再设回去（惯量跟着重算）。
- **刚体 id 是槽位号**，`remove_body` 之后会被新物体复用。不要长期缓存 id 并假设它还有效。
- **`add_plane` 返回的不是刚体 id**：平面占的是平面数组，返回值是平面下标；它的 `mat_id`
  只用来和刚体配对算 `e`/`mu`。接触信息里平面的 `body_b == -1`、`plane_idx >= 0`。
- 所有 `add_*` **不设朝向**，出生朝向永远是单位四元数。要摆姿态用 `set_rotation`。
- 筛选规则：两边都要满足 `(a.category & b.mask) != 0`。
- `set_ccd(id, 0.05)` = "单步位移超过 5 cm 就做扫掠检测"，默认 0 关闭。高速小物体必开，
  否则会穿墙。

### 4.8 关节

```c
int  pcore_sdk_add_ball_joint    (w, a, b, anchor_a, anchor_b);
int  pcore_sdk_add_distance_joint(w, a, b, anchor_a, anchor_b, rest_len);
int  pcore_sdk_add_hinge_joint   (w, a, b, anchor_a, anchor_b, axis_a, axis_b);
int  pcore_sdk_add_slider_joint  (w, a, b, anchor_a, anchor_b, axis_a, axis_b, rest_offset);
bool pcore_sdk_remove_joint      (w, int joint_id);

void pcore_sdk_set_joint_softness(w, int joint_id, double freq_hz, double damping, bool tension_only);
void pcore_sdk_set_joint_limit   (w, int joint_id, bool enable, double lower, double upper);
void pcore_sdk_set_joint_motor   (w, int joint_id, bool enable, double motor_speed, double max_force);
```

| 类型 | 约束 | 轴向 | limit 单位 | motor 驱动 |
|---|---|---|---|---|
| ball | 三个平动自由度 | — | 不支持 | 不支持 |
| distance | 单距离（可设为绳：只拉不推） | — | 不支持 | 不支持 |
| hinge | 锁 2 转动 + 3 平动，剩 1 个绕轴 | `axis_a/axis_b`（体坐标） | 弧度 | 角速度 rad/s |
| slider | 锁 3 转动 + 2 平动，沿轴自由 | 同上 | 米 | 线速度 m/s |

- **`b = -1` 表示"钉在世界坐标系"**：此时 `anchor_b` 是**世界坐标**。这是把东西挂到墙上的做法。
  静态刚体锚点同样**过旋转变换**，只有力臂保持 0。
- `axis_a / axis_b` 都是**体坐标**里的方向，两个轴会被一起约束。
- `tension_only = true` 时只阻止拉长、允许靠近 —— 就是绳子。
- 软约束：`freq_hz` 是刚度（Hz），`0` 表示完全刚，`damping` 经验值取 `freq_hz * 2`。三个限制：
  1. 它只关掉**位置修正**那一遍，速度层照样是硬的；
  2. **滑块关节不支持软约束**（永远刚性）；
  3. 一旦 `set_joint_limit`，该关节**退回刚性**。
- 限位度量：hinge 是**弧度**，slider 是**沿轴位移（米）**，都相对两锚点的初始状态。
- motor 的 `max_force` 是**力**（每步按 `force * dt` 夹成冲量），不是力矩上限。
- 关节两端的物体**不再互相碰撞**。

### 4.9 驱动、质量、姿态、速度

```c
void   pcore_sdk_apply_impulse(PCoreWorld* w, int body_id, PCoreVec3 impulse, PCoreVec3 world_offset);
void   pcore_sdk_apply_force  (PCoreWorld* w, int body_id, PCoreVec3 force,   PCoreVec3 world_offset);
void   pcore_sdk_apply_torque (PCoreWorld* w, int body_id, PCoreVec3 torque);
void   pcore_sdk_set_momentum (PCoreWorld* w, int body_id, PCoreVec3 mom);
void   pcore_sdk_set_angular_momentum(PCoreWorld* w, int body_id, PCoreVec3 ang_mom);
void   pcore_sdk_set_mass     (PCoreWorld* w, int body_id, double mass);
void   pcore_sdk_set_rotation (PCoreWorld* w, int body_id, PCoreQuat rot);
void   pcore_sdk_set_position (PCoreWorld* w, int body_id, PCoreVec3 pos);

double pcore_sdk_get_mass     (const PCoreWorld* w, int body_id);
int    pcore_sdk_get_body_count(const PCoreWorld* w);
bool   pcore_sdk_get_transform(const PCoreWorld* w, int body_id, PCoreVec3* out_pos, PCoreQuat* out_rot);
bool   pcore_sdk_get_body_aabb(const PCoreWorld* w, int body_id, PCoreAABBInfo* out_aabb);
bool   pcore_sdk_get_velocity (const PCoreWorld* w, int body_id,
                               PCoreVec3* out_lin_vel, PCoreVec3* out_ang_vel);
```

- **`world_offset` 是从质心出发的世界坐标向量**，不是体坐标。传 `{0,0,0}` 是纯平动、不产生自旋。
  想在世界点 `p` 施冲量：`world_offset = p - body_pos`。
- `apply_force` / `apply_torque` 是**累积**，一步后被 `step` 消化并自动清零（不用手动清）。
  持续施力就每帧调一次。`apply_impulse` 是**立即**改动量。
- 给静态体（`mass == 0`）施加任何东西都是空操作。
- `set_rotation` 会顺带重算 AABB，但**不动角动量**；`set_momentum` 也不动姿态。两者互不干扰。
- `set_position` **不是"只改一个坐标"**：它同时重算 AABB、**立即同步查询树**（下一帧才同步等于
  这一帧的射线还打在旧位置）、唤醒刚体、删掉旧位姿留下的接触流形、清分离轴缓存、置位接地审计。
  所以传送之后当帧的射线/重叠查询看到的就是新位置，当帧的求解也不会拿旧锚点去推它。
- `get_velocity`：线速度 = `mom / mass`，角速度 = 世界系 `I⁻¹ L`。
  **静态体与休眠体一律返回零向量**；两个输出指针都可以传 `NULL`。
- `get_body_count` 返回**槽位上界**（最大用过的 id + 1），中间可能有空洞。
  `get_transform` 只查 id 范围，回收的槽位也返回 `true`。要判断"这个刚体还在吗"，
  用 `pcore_sdk_get_body_render_data(w, id, NULL, NULL, NULL, NULL)` 的返回值。

### 4.10 查询与接触信息

```c
bool pcore_sdk_raycast(const PCoreWorld* w, PCoreVec3 origin, PCoreVec3 dir, double max_dist,
                       uint32_t layer_mask, PCoreRayHitInfo* out_hit);
int  pcore_sdk_overlap_sphere(const PCoreWorld* w, PCoreVec3 center, double radius,
                              uint32_t layer_mask, int* out_body_ids, int max_results);
int  pcore_sdk_overlap_aabb  (const PCoreWorld* w, PCoreAABBInfo box,
                              uint32_t layer_mask, int* out_body_ids, int max_results);

int  pcore_sdk_get_contact_count(const PCoreWorld* w);   /* 每帧最大 PCORE_MAX_BODIES * 4 */
bool pcore_sdk_get_contact(const PCoreWorld* w, int index, PCoreContactInfo* out_info);
```

- `dir` 会被归一化，`distance` 是**世界单位（米）**，不是 `dir` 的倍数。
- `layer_mask`：命中条件是 `(body.category_bits & layer_mask) != 0`。不设筛选传 `0xFFFFFFFF`。
- 命中平面时 `body_id == -1`、`plane_idx >= 0`；命中刚体时反过来。`hit == false` 时其余字段无意义。
- 射线对**所有 7 种形体**求交。凸包：顶点 ≤ 24（有平面表）走 Cyrus-Beck 解析裁剪，
  法线与距离是解析值；更多顶点回退到"采样 + 二分 + 横向差分求法线"（约 1e-5 × AABB 对角线）。
  起点在凸包内部时返回 `distance = 0`，法线退回质心向外方向并保证单位长度。
- `overlap_sphere` 对凸包和复合体是**精确**的（GJK 判交），不是外接盒；
  `overlap_aabb` 只比 AABB，会多报，适合粗筛。
- 每个流形一条接触信息：`body_a` / `body_b`（平面时 `body_b == -1`）、`plane_idx`、`normal`、
  `contact_point`（多个接触点的**平均**）、`penetration`（最大穿透）、`normal_impulse`
  （法向冲量总和，可直接当"这一帧撞得多狠"用）。

空间查询走独立的 **DBVT**（`PCoreWorldDBVT`：2N 节点值内嵌、空闲链表、零 malloc）。
胖包围盒外扩 `PCORE_DBVT_FAT_MARGIN`，真实 AABB 不越界就不动树——静止刚体零重构。
节点池溢出时置 `overflowed`，所有查询自动退回线性扫描，**宁可慢也绝不漏结果**。
宽相配对仍然是持久化 SAP，不走 DBVT。

### 4.11 睡眠与岛屿

- 判据：线速度 < `PCORE_SLEEP_LIN_VEL_THRESH`、角速度 < `PCORE_SLEEP_ANG_VEL_THRESH`、
  **且有支撑**，持续 `PCORE_SLEEP_TIME_THRESH` 才允许。
- **整岛同步入睡**（并查集岛），不是逐个睡。逐个睡再被邻居唤醒，是 20 层塔睡不着的原因。
- **有根支撑审计**：只有沿接触/关节能连到接地点（静态刚体或无限平面）的岛才允许睡；
  睡着的岛一旦失去接地通路（底球被删、支撑面被转走、关节被拆）**当帧唤醒**，
  并清零悬空期间冻住的热启动冲量（否则醒来第一帧会吃到假载荷向上弹）。
  常态零开销：只在外部变更置脏、有岛临近入睡、或每 15 帧兜底巡检时跑一次 O(V+E) BFS。
- 轨道运动**不允许睡眠**（有引力源时强制关掉），否则远地点一睡轨道就冻死。
- 已知取舍：一串球"上下同轴顶着"是刀锋平衡。对这种形态数值上能站住（μ 高时甚至站很久），
  这是模型口径，不是解算错误。

### 4.12 求解器内部口径

**速度层主线**（`step_solve_velocity`）：

1. `build_solver_inertia()`：把每个动态刚体的**世界系逆惯量张量**压成 6 个分量，
   迭代内层不再做体轴系往返投影。
2. `build_contact_cache()`：每个接触点预算两个力臂 + 两套分母（自由模式与单向锁定模式不同）。
3. 热启动：`acc_jn / acc_jt1 / acc_jt2` 乘 `PCORE_WARM_START_FACTOR` 施回。
4. 迭代：按岛分配轮数（小岛降轮），按 `min(layer[a], layer[b])` 升序求解。
5. 按岛残差早退（三重门禁：最低轮数 / 连续安静轮数 / 无显著残留穿透）。
6. 冲击传播：自底向上单向扫掠，遍数按岛的最大拓扑层数自适应（2..8 遍）。

**位置层是 Split Impulse**：穿透折算成伪速度（`PCoreBody.pseudo_vel`），多轮迭代后一次性积分位姿，
步末清零。伪冲量**只作用于平动**：曾经让角向也吃伪冲量，四角接触会解出非零净角速度，
5 层塔 300 步内就被推倒；只走平动时同一座塔 1500 步竖向变化只有 0.04。那条实验分支已删除，
不要重开。

**缓存布局**（`_Static_assert` 钉死前两个尺寸）：

| 结构 | 大小 | 为什么 |
|---|---|---|
| `PCoreSolverInertia` | **64 B** | 世界逆惯量 6 分量 + 逆质量，正好一条 cache line |
| `PCoreContactCache` | **96 B** | 两点力臂 + 自由/锁定两套分母；存分母不存倒数（1 ulp 会改流形数） |
| `PCoreContactPoint` | 48 B | 只放每轮都读写的东西 |
| `PCoreManifoldMeta` | 冷数据 | 跨帧锚点，求解热循环完全不碰 |

**跨帧持久接触流形**：`manifold_pool` 常驻，`manifold_hash` 用开放寻址以
`(body_a, body_b, plane_idx)` 为键做 O(1) 查找（取代了原来的 O(M²) 距离匹配）。
接触点存局部锚点（无限平面存世界坐标），每帧重建回世界系；法向分离或切向滑移超过
`PCORE_PERSIST_BREAK_DIST` 才失效。新点落在 `PCORE_PERSIST_MATCH_DIST` 内则保留原冲量。
超过 4 点时按"最深点 + 两点最远 + 撑出最大四边形面积"贪心剪枝。

实测（1500 步）：3 层塔侧向漂移 0.0098 → **0.0012**，5 层 0.1552 → **0.0037**；
8 层塔在 50 次速度迭代下 1000 步不塌且 8/8 入睡。

流形双缓冲（`manifold_bufs[2]`）每帧省掉一次整块 `memcpy`；`manifolds` / `prev_manifolds`
是指向两块的指针，`w->manifolds[i]` 的写法不变。

### 4.13 自定义三维力场（`PCORE_ENABLE_FIELD`）

```c
typedef PCoreVec3 (*PCoreForceFieldFn)(int body_id, PCoreVec3 pos, PCoreVec3 vel, double mass,
                                       double sim_time, void* ctx);

int  pcore_sdk_add_force_field(PCoreWorld* w, PCoreForceFieldFn fn, void* ctx, uint32_t layer_mask);
bool pcore_sdk_remove_force_field(PCoreWorld* w, int field_id);
void pcore_sdk_clear_force_fields(PCoreWorld* w);
```

```c
static PCoreVec3 drag(int id, PCoreVec3 p, PCoreVec3 v, double m, double t, void* ctx)
{ return (PCoreVec3){-2.0 * v.x, -2.0 * v.y, -2.0 * v.z}; }

int fid = pcore_sdk_add_force_field(w, drag, NULL, 0xFFFFFFFFu);
```

- 最多 `PCORE_MAX_CUSTOM_FIELDS`（16）个，全部值内嵌在世界里，**零分配**。
- `layer_mask` 与刚体 `category_bits` 相与：同一世界里只推其中一部分刚体。
- 力直接加进外力累加器，随单体积分器的**闭式解**一起走（不是 Euler 踢一脚）；
  超过 `PCORE_FORCE_WAKE_EPS_SQ` 会唤醒休眠体，不会"加了力却不动"。
- `sim_time` 是**仿真时间**：每（子）步 `+= dt`，`world_init` 清零。与墙钟无关，
  所以带时变力场的场景可以逐位复现。
- 没注册力场时，这一步的开销是**一次整数比较**。

### 4.14 解析函数地形（`PCORE_SHAPE_FUNC_SURFACE` / `PCORE_ENABLE_SURFACE`）

用一条数学公式代替网格：`y = f(x, z)`，Y 轴朝上。资产里只有三个回调 + 一个局部矩形，
**零堆分配**。

```c
typedef double (*PCoreSurfaceHeightFn)(double x, double z, void* ctx);      /* 返回世界 y */
typedef void   (*PCoreSurfaceGradFn)  (double x, double z, double* dhdx, double* dhdz, void* ctx);
typedef bool   (*PCoreSurfaceDomainFn)(double x, double z, void* ctx);      /* 不等式裁剪 */

static double ground(double x, double z, void* ctx) { return 0.4 * sin(x) * cos(z); }
static bool   disk  (double x, double z, void* ctx) { return x * x + z * z < 4.0; }  /* Desmos 风格 */

int shape = pcore_sdk_create_func_surface_shape(w, ground, NULL, disk, NULL,
        /* bounds_min */ (PCoreVec3){-3, -0.4, -3}, /* bounds_max */ (PCoreVec3){3, 0.4, 3});
pcore_sdk_add_body_with_shape(w, shape, (PCoreVec3){0,0,0}, 0.0 /* 强制静态 */, mat);
```

**坐标口径（最容易写错的一处）**

| 量 | 坐标系 |
|---|---|
| `height / grad / domain` 的 `x, z` 实参 | **世界**坐标 |
| `height` 的返回值 | **世界** y（曲面绝对高度） |
| `bounds` 的 x、z | **相对刚体位置**的水平裁剪矩形 |
| `bounds` 的 y | **相对刚体位置**的可接受高度带 |

地形刚体放原点时两者重合，直接按世界坐标写。高度落在声明高度带外的采样点判为无效
（`PCORE_SURFACE_BAND_SLOP` = 1e-6 m），所以 `bounds` 的 y 要真的把 `f` 的值域包住。

规则与能力：

- 挂到刚体时**质量强制 0**，`set_mass` 被拒；`set_rotation` **被忽略**（回调定义在世界空间，
  旋转只会把定义域矩形剪歪）。
- 定义域是**谓词**不是包围盒：`{0<x<1, 0<z<1}`、`{x²+z²<4}` 都能直接写。
  传 `NULL` = 整个矩形有效。同一世界可放任意多块不同定义的地形。
- 窄相支持球 / 胶囊 / 盒 / 凸包 / 复合体（走子形状递归），法线严格 `body_a -> body_b`。
  球与胶囊用水平投影 + 法向距离，带崖边夹紧兜底；盒与凸包逐顶点测局部切平面穿透后剪到 4 点。
- 射线：AABB 求交后用自适应步长找 `y(t) - f(x(t), z(t))` 的 **+ → −** 翻转，再二分到 1e-10 m，
  返回解析法线。**单面语义**：从曲面下方往上不命中，跨越定义域空洞的射线也不命中。
- `overlap_sphere` 复用同一套球面判定，与仿真不会不一致；CCD 扫掠也走同一条射线。
- 已知边界：两片解析地形之间不检测碰撞（"谁在上面"没有良定义的接触）。

### 4.15 渲染桥

```c
bool pcore_sdk_get_body_render_data(const PCoreWorld* w, int body_id, int* out_shape,
                                    PCoreVec3* out_pos, PCoreQuat* out_rot, PCoreVec3* out_half_ext);
int  pcore_sdk_get_body_render_parts(const PCoreWorld* w, int body_id,
                                     PCoreRenderPart* out_parts, int max_parts);
```

```c
typedef struct {
    int shape;            /* 0 球 / 1 盒 / 2 胶囊 / 4 凸包 */
    PCoreVec3 local_pos;  /* 相对父体，单体恒为 0 */
    PCoreVec3 half_ext;
    const double* points; /* 3 * point_count，部件局部坐标；非凸包为 NULL */
    int point_count;
    const int* edges;     /* 2 * edge_count，顶点索引对；非凸包为 NULL */
    int edge_count;
} PCoreRenderPart;
```

- `get_body_render_parts` 把**复合体拆成多个部件**，每个部件带自己的 `local_pos`。
- `points` / `edges` **指向 SDK 内部数据**，形状销毁前一直有效（复合体子形状只要还被引用就有效）。
  直接当顶点流用，**不要 free，也不要跨帧缓存指针**。
- `edges` 是去重后的凸包棱（三角剖分产生的共面对角线已剔掉），画 `GL_LINES` 就是线框。
  顶点数 > 24 的凸包不生成棱表（`edges = NULL`），碰撞不受影响。
- 棱表**不在形状资产里**：它是纯视图数据，由 `plugins/pcore/pcore_debug_draw.c` 按顶点流
  惰性生成并缓存在世界里（第一次查询才枚举面）。缓存内存归世界分配器，
  形状销毁 / 清空形状 / 世界重置时统一回收，所以**永远不会返回需要你 free 的裸指针**。

### 4.16 编译期上限

| 常量 | 值 | 说明 |
|---|---|---|
| `PCORE_MAX_BODIES` | 1024（可 `-D` 覆盖） | 刚体槽位 |
| `PCORE_MAX_SHAPES` | 128 | 共享形状槽位 |
| `PCORE_MAX_MATERIALS` | 32 | 材质 id 上界 |
| `PCORE_MAX_PLANES` | 32 | 平面 |
| `PCORE_MAX_JOINTS` | 256 | 关节 |
| `PCORE_MAX_GRAVITY_SOURCES` | 64 | 平方反比引力源 |
| `PCORE_MAX_COMPOUND_CHILDREN` | 16 | 复合体子形状数 |
| `PCORE_MAX_MANIFOLD_POINTS` | 4 | 单流形接触点上限 |
| `PCORE_MAX_CUSTOM_FIELDS` | 16 | 自定义力场槽位 |
| `PCORE_EM_MAX_BODIES` / `PCORE_EM_MAX_SOURCES` | 1024 / 64 | 电磁翼属性表与点电荷池 |
| `PCORE_OPTICS_MAX_MATERIALS` / `_MAX_BOUNCES` | 32 / 32 | 光学材质表与递归上限 |
| `PCORE_ENABLE_SURFACE` / `PCORE_ENABLE_FIELD` | 1 | 两个可选扩展的条件编译开关（0 = 不进二进制） |

槽位不够时创建函数返回 `-1`，不会崩。`world_init` 回收形状槽位；刚体槽位靠 `remove_body`。

### 4.17 能力边界与性能

**本机实测**（MinGW gcc 15.2，`-O2 -fno-fast-math -ffp-contract=off`，单线程，float64，
`tests/pcore_bench.c`，`--frames 100`）：

| 规模 | 整帧耗时 | 60 FPS 余量 |
|---|---|---|
| N=1000 | **5.22 ms** | 3.2× |
| N=2000 | **13.9 ms** | 1.2× |
| N=4000 | **36.2 ms** | 0.46×（只有 15 FPS 级） |

七阶段占比（N=2000，1719 个流形）：

```
integrate 1.5% · broadphase 0.2% · narrowphase 28.3% · vel_solver 48.0% · pos_solver 21.4% · sleep 0.4%
```

> 这几个数字和仓库早期文档对不上：那份写的是 `pos_solver 4.2%`，今天实测是 **21.4%**。
> 早期表格已过期，以本节为准（复测方法见 [§7.5](#75-基准)）。
> 单次运行噪声可达 20%，做 A/B 必须同 `--frames`、≥4 轮交叉取中位数，
> 并用 `git archive <commit>` 建对照树。

射线查询：世界级 `pcore_sdk_raycast` 在 2000 刚体、每帧 2 万条的批次下 **1.03 µs/条**
（全命中）；换成"解析地形 + 4 个力场"的重场景是 3.89 µs/条。
DBVT 与全表扫描的**命中结果逐条一致**（`--queries` 会打印 `hits match yes`）；
加速比在 ms 级计时器下测不准，本次复现不出早期文档写的 28×，故不引用。

**优势（都有断言或基线兜着）**

- **逐位可复现**：1601 行轨迹基线，同一二进制同输入 bit 级一致，102 项断言里有一批专抓 1 ulp 偏差。
  很多商业引擎不保证这条（跨平台 SIMD / 多线程通常会打散它）。
- **热路径零分配**：世界单块分配；"200 步 + 4000 条射线（含地形碰撞与力场）分配 0 块"是断言。
- **小体积**：一个公开头 + `core/` 约 1.1 万行 + `libm`，无第三方依赖。
- **可审计性**：每个修复都有"撤掉必须变红"的反向验证；两处反向验证未变红的改动在 CHANGELOG
  里如实标注（CHANGELOG 是本地文档，不入库）。

**结构性限制（是设计取舍，不是没做完）**

- **float64 + 标量 + 单线程**：这三条正是"逐位可复现"的前提，也正是吞吐落后于商业引擎的主因。
  换掉能快数倍，但 1601 行基线全部作废、跨平台 bit 级一致失效。
- **宽相仍是持久化 SAP**：一列垂直堆叠（X/Z 投影全重叠）会退化到接近 O(N²)。
  DBVT 只救了三种查询，没救宽相配对。
- **未做**：heightfield（用三角网格代替）、软体/布料、6DOF / cone-twist / wheel 关节、
  character controller、保守推进式 CCD（现在只是扫掠钳位）、复合体嵌套、动态三角网格。

**未验证（不知道，不要假设）**

- 跨平台：只在 MinGW x86-64 验过；Linux、ARM64、WASM、MSVC、Clang 未测。
- 极限鲁棒性：验到 20 层塔、4000 刚体；没有千层塔或万级三角形的实证。
- 与商业引擎的横向对比：**本仓库没有跑过任何第三方 benchmark**，
  所以"慢几倍"是结构性推断，不是实测结论。

**结论**：小体量、要确定性回放、要塞进小体积的模拟——够用，而且逐位可复现是别人给不了的。
AAA 生产级（万级刚体、软体布料、完整工具链、跨平台保证）——差得很远，不是补几个特性的距离。

### 4.18 已知限制

1. **凸包不存面信息**。碰撞用 GJK/EPA + 半空间平面表；渲染线框靠插件惰性枚举支撑面再抽棱，
   顶点数 > 24 时不生成棱（`edges = NULL`）。
2. **EPA 在"顶点/棱正好重合"的退化情形**构不出四面体，SDK 退回保守接触（法线取质心连线附近、
   重叠最浅的那根），不会谎报"没碰撞"。表现是极浅接触时冲量方向略糙。
3. **复合体旧的 `create_compound_shape` 入口只有平移**，没有子旋转；`_ex` 有子旋转但仍是单层，
   不支持嵌套。
4. **复合体子块惯量用外接盒近似**，即使子块是球也按盒子算（误差 5% 以内，但不是精确值）。
5. **mesh 只能静态**，且 mesh 之间不碰撞。
6. **没有连续碰撞恢复**：CCD 只是把单步位移钳制住，不是真正的 TOI 求解。
7. **堆叠深度**：3 层盒塔稳定并入睡；5 层盒塔在 Split Impulse 下不再散架（侧向漂移
   4.76 → 0.13 m / 1500 步），但极限层数仍受接触流形点数限制，不是解算器的通用上限。
8. **顶点 > 24 的凸包**不生成半空间平面表，射线回退到数值路径（32 段采样 + 20 次二分）。
9. **解析地形是单面的高度场**：没有厚度、不能旋转、不能是动态体；两片地形之间不检测碰撞；
   射线只认 + → − 的穿越。
10. **没有滚动摩擦/滚动约束**。球以静止姿态停在斜面上时，冲量式摩擦会把它锁成静平衡
    （无相对滑移 → 无摩擦冲量 → 无滚动力矩）：`mu > tanθ` 时这是**正确的静摩擦行为**，
    但它不会自己"滚"下去。要它滚，给初速度，或把摩擦调成 0 让它滑。
11. **发布二进制与验收二进制的编译口径不一致**：`CMakeLists.txt` 的 Release 档带 `-ffast-math`
    与 `-march=native`，而全部审计目标用 `-O2 -fno-fast-math -ffp-contract=off`。
    这意味着"过验收的那份代码"和"发出去的那个 DLL"行为可能不同（`-ffast-math` 会破坏
    内核对 `isnan` 与阈值比较的依赖）。**这是待决项，不是已完成的设计。**

---

## 5. 三翼

"一核四翼"的另外三块。它们的共同纪律：**只用内核的公开 API**（力场钩子 / 状态查询 / 力矩 / 冲量），
内核完全不认识它们。

### 5.1 引力翼（`addons/gravity`）

> 这七个接口已经搬出微内核，声明在 `addons/gravity/pcore_gravity_api.h`。
> 只用核心的宿主不需要它；用到引力源就额外 include 这个头，并把它加进搜索路径（源码里不写相对路径）。

```c
int  pcore_sdk_add_gravity_source        (PCoreWorld* w, PCoreVec3 pos, double mu);
int  pcore_sdk_add_gravity_source_for_body(PCoreWorld* w, int body_id, double mu);
void pcore_sdk_clear_gravity_sources     (PCoreWorld* w);
void pcore_sdk_set_gravity_source_pos    (PCoreWorld* w, int source_idx, PCoreVec3 pos);
void pcore_sdk_set_gravity_source_mu     (PCoreWorld* w, int source_idx, double mu);
void pcore_sdk_set_gravity_softening     (PCoreWorld* w, double softening);
void pcore_sdk_set_circular_orbit        (PCoreWorld* w, int body_id, int source_idx);
```

```
a = mu * (src - pos) / (|src - pos|^2 + softening^2)^(3/2)
```

- **`mu` 是 `G*M`（引力参数），不是质量。** 记成 μ 是因为轨道速度只依赖它：圆轨道 `v = sqrt(μ/r)`，
  周期 `T = 2π√(r³/μ)`。想要某个半径上"看着舒服"的速度，直接反解 μ。
- 两种源：**固定源**（位置写死，适合中心恒星）与**跟随刚体的源**（源每步跟着那个刚体走，
  刚体之间互相吸引 = N 体模式；刚体不会被自己的源吸引，自作用已排除）。
- 源与标量重力 `gravity` 是**叠加**不是替换。做纯轨道场景就把 `world_init` 的重力给 0。
- **有源时刚体不会睡眠**，否则椭圆轨道在远地点会冻死。
- `softening` 防正对撞时 `1/r²` 炸掉，**默认 0**；真会让刚体穿过原点就设一点（0.01~0.05，与
  天体半径同量级）。
- 计算量 = 刚体数 × 源数，每帧一次。几十个源以内无所谓。静态体不参与，可以直接当"看得见的恒星"。

**积分器**：引力场走**算子分裂 + Yoshida 四阶辛**（Forest–Ruth 组合 `D(c1)K(d1)…K(d3)D(c4)`，
`c`/`d` 各自求和为 1）。每个子步先单独把光滑引力场推 dt，再处理匀强重力 / 外力 / 阻尼 / 约束。
有引力源时 `pcore_single_step` 必须传 `advance_position = false`，否则自由飞行会被算两遍。

实测：阻尼 0 的自由落体与解析抛物线差 **4e-13**；圆轨道跑 10 圈半径漂移 < 1e-4；
八字三体跑满一个周期回原位误差 **0.005**（一阶版是 0.194）。

**匀强重力也进这个四阶格式**：有引力源时 `gravity_accel` 一并加上 `-g`，`pcore_single_step` 的
`g` 参数传 0，所以"中心天体 + 地面重力"的混合场里自由落体与解析抛物线差 < 1e-13
（不再是每步 `½gΔt²` 的截断）。没有引力源时仍走闭式解，两条路都精确。

**阻力与引力场同时开时**，位置只做纯自由飞行，阻力造成的位移滞后不计入位置（动量仍正确衰减）。
纯轨道场景把 `medium_density` 给 0 就没这个近似。

**角动量**也走闭式解，姿态用一次指数映射左乘：

```
dL/dt = τ - γL,  γ = rot_drag·ρ/m
L₁ = L₀e^{-y} + τ(1-e^{-y})/γ                       y = γ·dt
L̄  = L₀·(1-e^{-y})/y + τ·exp_lag_factor(y)/(γy)
q  ← rotvec(Ī⁻¹L̄·dt) ⊗ q
```

实测：恒定力矩 + 阻尼下累计转角与解析式 `θ(t) = τ/(Iγ)·(t-(1-e^{-γt})/γ)` 相对误差 **1.6e-14**，
四元数模长漂移 0。

**N 体的一个可用解：八字**（Chenciner-Montgomery）。三个等质量天体走同一条 8 字轨道：
位置 ×s、速度 ×s、`mu = G*m ×s³` 时轨道形状不变，周期恒为 ~6.33 s。
demo 里 `[7]` 场景就是这个。

### 5.2 电磁翼（`addons/em`）

准静态电磁 + 一阶感应，Boris 推进。

```c
#include "pcore_em_api.h"

PCoreEMContext *em = pcore_em_create(NULL, NULL, NULL);   /* 定长池，一次分配 */
pcore_em_bind_world(em, w);                               /* 绑定即注册力场钩子 */
pcore_em_set_constants(em, /*ke*/1.0, /*mu0/4pi*/1.0, /*soften*/1e-3);
pcore_em_set_uniform_field(em, E0, B0, r0);               /* 匀强场 + 磁轴中心 */
pcore_em_set_b_dot(em, Bdot, false);                      /* false = 用给定的显式值 */
pcore_em_add_charge_source_for_body(em, star, +1.0);      /* 跟随刚体的点电荷源 */
pcore_em_set_body_charge(em, probe, -1.0);
pcore_em_set_body_current(em, coil, IL_local);            /* 局部电流元 I·L */
pcore_em_set_body_magnetic_moment(em, magnet, m0_local);  /* 局部磁矩 */

for (...) {
    pcore_em_step(em, sub_dt);            /* 每个物理子步前一次 */
    pcore_sdk_step(w, sub_dt, 1, iters);  /* 必须 1 个子步 */
}
```

- **必须一个物理子步配一次 `pcore_em_step`**：`sub_dt` 与 Boris 半步严格绑定。要
  `step(w, dt, 4, iters)` 就自己循环 4 次 `em_step(dt/4)` + `step(dt/4, 1, iters)`。
- **不双重施力**：平动只来自力场回调（返回 Boris 等效力 + 安培力），转动只来自 `apply_torque`。
- 模型：

```
E = E0 + Σ ke q r/(r²+ε²)^{3/2} + (-½ Ḃ×(x-r0))
B = B0 + Σ μ0/4π [q v×r + I L×r]/(r²+ε²)^{3/2}
        + Σ μ0/4π [3(m·r)r/r² - m]/(r²+ε²)^{3/2}
```

  偶极子之间额外有点偶极子力 `3μ/4πr⁴[(m₁·m₂)r̂ + ...]`，否则两块磁铁只会转不会吸/斥。
  偶极力与偶极场是**同一个势的精确梯度**（子系统保守），两磁铁 600 步 `|KE+U|` 漂移 4.3e-6。
- 自作用一律跳过（源或刚体 id == 当前刚体）。

实测：Boris 2000 步动能相对漂移 **2.4e-15**，回旋半径误差 < 1e-12，转角 = `2·atan(θ/2)`；
E×B 速度选择器横向偏离 **0.0 m**（判据 1e-10）；一步匀强电场 `dv = qE dt/m` 误差 1e-12。

### 5.3 光学翼（`addons/optics`）

3D 几何/波动光学，建在 `pcore_sdk_raycast` + 材质查询之上。

```c
#include "pcore_optics_api.h"

PCoreOpticsContext *o = pcore_optics_create(NULL, NULL, NULL);
pcore_optics_set_environment(o, 1.0);                                   /* 环境折射率 */
pcore_optics_set_material(o, mat_mirror, OPTICS_MAT_MIRROR,      0.98, 1.0, 0.0,   axis);
pcore_optics_set_material(o, mat_glass,  OPTICS_MAT_DIELECTRIC,  0.0,  1.5, 0.004, axis);
pcore_optics_set_material(o, mat_pol,    OPTICS_MAT_POLARIZER,   0.0,  1.0, 0.0,   axis);
pcore_optics_set_radiation_pressure(o, true, 1.0 / 60.0);               /* 可选：光压 */

PCoreOpticsRaySeg segs[64];
int n = pcore_optics_trace_beam(o, w, origin, dir, 550.0, 1.0, pol_dir, 8, segs, 64);
int m = pcore_optics_trace_polychromatic(o, w, origin, dir, wavelengths, 3, 1.0, pol_dir, 8, segs, 64);
```

- `mat_id` 就是世界里 `register_material` 用的那个 id（`get_body_material` / `_plane_material`
  查出来）。没描述过的一律当不透明。
- 内外介质由 `d·n` 符号判定；TIR 判定 + Schlick 菲涅尔**劈成两支**（先透射后反射，深度优先写进
  调用方的段数组），强度低于 `PCORE_OPTICS_INTENSITY_FLOOR` 的支路丢弃。
- 每次出射沿新方向偏移 **1e-6 m** 防自交。介质内部靠"命中体 AABB + 反向探测"找回远面
  （内核闭合形状从内部打射线返回 `t = 0`，这是既有语义，不改）。
- 偏振片按**面**处理（穿过后沿轴向重新偏振，强度乘马吕斯因子）；体状滤光片会穿透到远面再衰减一次。

实测：平面镜反射方向误差 1e-16；抛物面解析地形聚光到焦点 2e-11 m；棱镜色散对独立 2D Snell
参考 1e-6（红蓝劈开 2.34°）；TIR 强度 100%；正交偏振片出射归零；光压 `2IΔt/c` 相对误差 1e-9。

---

## 6. 宿主与插件

### 6.1 `include/base_api.h`：唯一的契约（80 行）

插件是 DLL，导出 `PluginDescriptor* get_plugin_descriptor(void)`：

```c
typedef struct {
    const char* name;
    const char* parent_name;          /* 拓扑激活用 */
    bool (*on_load)  (BaseHost* host);
    void (*on_update)(BaseHost* host, double dt);
    void (*on_unload)(BaseHost* host);
} PluginDescriptor;

typedef struct {
    PCoreService*    pcore;           /* step / get_render_bodies / get_body_transform */
    RendererService* renderer;        /* is_window_open / begin_frame / draw_grid / draw_body / end_frame / is_key_pressed */
    PlayerService*   player;          /* update_player(dt, out_cam) */
    void*            world_ctx;
    int              tracked_body_id;
    int              active_camera_mode;
    void (*on_reset_scene)(void);
    void (*log_info)(const char* tag, const char* msg);
} BaseHost;
```

`base/base_main.c` 只做四件事：扫描 `bin/plugins/*.dll` → 按 `parent_name` 拓扑激活 →
每帧调 `on_update(dt)` → 渲染循环。**它不认识物理**。

渲染桥只有 `begin_frame / draw_grid / draw_body / end_frame / is_key_pressed`：
没有画线、没有三角形、没有鼠标、没有颜色通路——颜色由形状决定。

**步进归属**：`pcore_plugin` 拥有 `host->pcore->step`，但场景插件可以接管。
`pcore_em_step` 就是靠这个把电磁半步和物理子步对齐的。

### 6.2 五个插件

| 插件 | 父插件 | 职责 |
|---|---|---|
| `renderer` | `base` | OpenGL 窗口与绘制，链接 `opengl32 glu32 gdi32 user32` |
| `world_camera` | `renderer` | 第一人称自由相机（`update_player`） |
| `object_camera` | `renderer` | 环绕刚体的第三人称相机 |
| `pcore` | `base` | 物理桥：持有 `PCoreWorld` 与 `step` 指针；`pcore_debug_draw.c` 生成凸包棱表 |
| `demo` | `pcore` | 十个场景的实验室 + 3D 抓取器（`G` 打射线建软关节） |

`plugins/` 下新增一个文件夹（含 `*.c`）就会被 CMake 自动发现并编成同名 DLL。

### 6.3 demo 的十个场景

```bash
./bin/base.exe            # 数字键 1..9,0；R 重置；G 抓取；B/V/T/R 开关可视化
PCORE_DEMO_SCENE=3 ./bin/base.exe   # 直接进第 4 个场景
```

| # | 场景 | 看什么 |
|---|---|---|
| 1 | CCD 穿甲 | 同一块薄板，左边子弹不开 CCD 打穿，右边开 CCD 被钳住 |
| 2 | 马达车 + 升降叉臂 | `I/K` 驱动车轮，`U/O` 抬降叉臂，过门 |
| 3 | 三座金字塔 + 500 刚体 | `Space` 从相机位置打一发径向冲击 |
| 4 | 贾尼别科夫翻转（零重力） | 中间轴不稳定性，看着它自己翻 |
| 5 | 变质量火箭 | 400 N 发动机 / 干重 10 kg，T/W 4.1，燃料烧完质量下降 |
| 6 | Desmos 碗 + 涡旋力场 | 解析地形 `{x²+z²<36}` + 三维涡旋，`G` 抓球 |
| 7 | 八字三体 | `addons/gravity`，周期 ~6.3 s |
| 8 | 洛伦兹圆 + 磁铁 | `addons/em`，`r = mv/qB = 1.5 m`，偶极对相斥/相吸 |
| 9 | 抛物面镜 + 光帆 | `addons/optics`，9 束光聚到焦点，光压推帆 |
| 0 | 白光棱镜 | `addons/optics`，Cauchy 色散，两次折射 |

每个场景每秒自己往控制台打印一行「解析值 vs 实测值」（`EMCHK` `ROCKET` `MIRRORCHK`
`PRISMCHK` `BOWLCHK` `EIGHTCHK`）。**对错不用问人，看控制台。**

---

## 7. 验收与回归

十套，全部可以在**没有窗口、没有 CMake** 的情况下用 gcc 直接跑。数字是本文档写作时实测的。

### 7.1 十套，284 项断言

| 套件 | 断言 | 验什么 |
|---|---|---|
| `test_analytical_upgrade` | **102** | 主套件：积分器解析解、接触、关节、睡眠、内存账本 |
| `pcore_surface_field` | **56** | 解析地形 `y=f(x,z)` + 三维力场 + 状态直写接口 |
| `pcore_wings` | **26** | 三翼：内核纯洁性、Boris、法拉第、毕奥-萨伐尔、偶极子、E×B、光学、零分配 |
| `pcore_demo_smoke` | **33** | demo 无头冒烟：十场景逐帧合法性、3D 抓取器、堆账本归零 |
| `pcore_shape_probe` | **35** | 形状策略表、凸包/复合体端到端、引用计数与释放 |
| `pcore_scene_smoke` | **19** | 凸包斜坡 + 复合体两个场景的无头版 + 渲染部件数据 + 槽位回收 |
| `pcore_gravity` | **8** | 圆轨道半径漂移/周期、Kepler 第三定律、近远地点、八字闭合、softening、不睡 |
| `pcore_integrator` | **5** | 自由落体解析抛物线、恒外力 `x=½at²`、阻力终端速度、三轴力比、算子分裂耦合 |
| `pcore_gjk_sat_fuzz` | 3959 组 | 拿 OBB-OBB SAT 当参照对拍 GJK/EPA：漏报 0 / 误报 0 / 深度误差 0 / 法线角 0° |
| `pcore_trajectory` | **1601 行** | 六个场景逐位零漂移（见 §7.4） |

有 CMake 就跑审计目标（GNU 工具链才有，`--wrap` 是 ld 特性）：

```bash
cmake --build build --target upgrade_test surface_field_test wings_test demo_smoke_test
cmake --build build --target ubsan_check        # 十套全跑一遍 UBSan
```

没有 CMake 就照下面手敲——**注意四个套件要 `--wrap`，否则账本链接不过**：

```bash
INC="-Iinclude -Icore -Iaddons/gravity"
ALL="core/*.c addons/gravity/*.c"
WRAP="-Wl,--wrap=malloc -Wl,--wrap=calloc -Wl,--wrap=realloc -Wl,--wrap=free"
F="-O2 -std=c11 -fno-fast-math -ffp-contract=off -Wall -Wextra -Wpedantic"

gcc $F tests/test_analytical_upgrade.c $ALL $INC -lm $WRAP -o build/upgrade      && ./build/upgrade
gcc $F tests/pcore_surface_field.c     $ALL $INC -lm $WRAP -o build/surface      && ./build/surface
gcc $F tests/pcore_shape_probe.c       $ALL $INC -lm         -o build/probe      && ./build/probe
gcc $F tests/pcore_gjk_sat_fuzz.c      $ALL $INC -lm         -o build/fuzz       && ./build/fuzz
gcc $F tests/pcore_gravity.c           $ALL $INC -lm         -o build/grav       && ./build/grav
gcc $F tests/pcore_integrator.c        $ALL $INC -lm         -o build/inter      && ./build/inter
gcc $F tests/pcore_scene_smoke.c       $ALL $INC -Iplugins/pcore plugins/pcore/pcore_debug_draw.c \
                                                                        -lm -o build/smoke     && ./build/smoke

# 需要三翼的两个
WINGS="$ALL addons/em/*.c addons/optics/*.c"
WINC="$INC -Iaddons/em -Iaddons/optics"
gcc $F tests/pcore_wings.c      $WINGS $WINC -lm $WRAP -o build/wings && ./build/wings
gcc $F tests/pcore_demo_smoke.c $WINGS $WINC -Iplugins/demo plugins/demo/*.c \
                                                      -lm $WRAP -o build/demo_smoke && ./build/demo_smoke
```

`-ffp-contract=off` 不能省：`-std=gnu11` 下 GCC 默认开 FMA 合并，单个 ulp 的重结合就足以让
主套件里「长板偏心载荷不翻倒」那项越界。

### 7.2 内存账本（`--wrap`）

验收套件自带堆账本：用链接器 `--wrap` 拦下引擎自己的 `malloc/calloc/realloc/free`，
用静态指针登记表统计"活块/活字节"，结束时断言 **分配次数 == 释放次数** 且 **净字节 == 0**。

```bash
gcc -O2 -std=c11 -Iinclude -Icore -Iaddons/gravity tests/test_analytical_upgrade.c core/*.c addons/gravity/*.c \
    -lm -Wl,--wrap=malloc -Wl,--wrap=calloc -Wl,--wrap=realloc -Wl,--wrap=free \
    -o build/upgrade_test && ./build/upgrade_test
# 期望：alloc 693 / free 693 / net bytes 0
```

`--wrap` 只作用于我们目标文件里的引用，msvcrt 内部调用拦不到——正好，只算引擎的账。
进程启动阶段（stdio 首次 printf）有 2 块 / 83 字节常驻分配，所以账本取基线后比对增量。

### 7.3 UBSan trap（无需 libubsan）

这套 MinGW **不带 libubsan 运行时**，所以用 GCC 的免运行时模式：检查照样全部插入，
命中时直接 `ud2` 而不是调 `__ubsan_handle_*`。

```bash
gcc -O1 -g -std=c11 -fsanitize=undefined -fsanitize-undefined-trap-on-error \
    -fno-omit-frame-pointer -Iinclude -Icore -Iaddons/gravity \
    tests/<套件>.c core/*.c addons/gravity/*.c -lm -o build/ub && ./build/ub
```

遇到两个账本套件（`test_analytical_upgrade` / `pcore_surface_field`）还要再把 `--wrap` 四件套
接在后面，否则 `__real_*` 是未定义符号。

退出码 0 = 全流程无 UB；任何 UB（有符号溢出、越界、除零、空指针、对齐、`object-size`、
`pointer-overflow`…）会直接 Illegal instruction。
`objdump -d binary | grep -c ud2` 可以确认检查真的编进去了：同一套件（`pcore_integrator`）
普通 `-O1` 构建 **0** 条，UBSan 构建 **5213** 条。

### 7.4 轨迹零漂移（最硬的一条门）

耗时、流形数、入睡数只能证明"没崩"，证明不了"物理是对的"。纯重构（拆函数、挪结构体、去重）的
验收标准是**逐位一致**，而逐位一致必须拿刚体状态本身比。

```bash
gcc -O2 -std=c11 -Wall -Wextra tests/pcore_trajectory.c core/*.c addons/gravity/*.c \
    $INC -lm -o build/traj.exe

./build/traj.exe                                                 # 人眼视图（含 KE/PE/E）
./build/traj.exe --dump > /tmp/t.txt                             # 全精度快照（%.17g）
./build/traj.exe --check tests/baselines/trajectory_baseline.txt  # 零漂移比对
# 期望：trajectory compare: 1601 lines, 0 mismatched, max numeric deviation 0
#       ZERO-DRIFT PASS (bit-identical)
```

六个场景：20 层塔 / 15 球金字塔倾倒 / 8 节链条 / 8 球垂直单列 / 抽底球唤醒 / 45° 复合体落地。
每帧打印 `pos / 四元数 / mom / ang_mom / 睡眠 / 流形数`，全精度存基线。
**判定是逐位相等**：任何一位变了都会报 FAIL，所以刻意改变物理的提交必须先改基线并在提交信息里点名。

两个踩过的坑：

- **采样要按 id 表，不能按 `bodies[0..n-1]`**。场景里的静态墙/锚点排在前面，按槽位采样会把墙
  当成被审计的刚体，还会漏掉真正的球。
- **球堆必须给四壁**。`medium_density = 0` 且没有滚动摩擦时，球在平面上是纯滚动，摩擦不耗能——
  物理上它们会永远滚下去、永远不得睡，"逐个入睡"这条根本验不了。

### 7.5 基准

```bash
gcc -O2 -std=c11 -fno-fast-math -DPCORE_MAX_BODIES=4096 \
    -Iinclude -Icore -Iaddons/gravity -Iaddons/em -Iaddons/optics \
    tests/pcore_bench.c core/*.c addons/*/*.c -lm -o build/bench

./build/bench --n 1000 2000 4000 --frames 100      # 帧耗时
./build/bench --queries --n 2000                   # DBVT vs 全表扫描（命中数必须一致）
./build/bench --ext --n 2000 --frames 60 --rays 20000   # 扩展 A/B + 七阶段占比
./build/bench --wings --n 500 --frames 20 --beams 200   # 500 带电/磁矩刚体 + 200 束激光
```

`--ext` 输出三段：A/B 帧耗时表（附两边各自命中的体数/流形数/岛数/入睡数，证明场景确实
"同等规模且活着"）、七阶段 µs + 占比表（标出 `<== hotspot`）、以及一句免责声明——
七阶段只覆盖 `pcore_world_step`，射线批次在它之外，所以单独按 µs/ray 报，否则它会从表里凭空消失。

**本机噪声可达 20%。** 做 A/B 必须：同 `--frames`、≥4 轮交叉取中位数、用
`git archive <commit>` 建干净对照树，并检查两个规模的流形数逐规模一致（不一致说明场景变了，
比较无意义）。

### 7.6 编译告警

两档都要零告警：

```bash
gcc -O2 -std=c11 -Wall -Wextra -Wpedantic ...
gcc -O3 -std=c11 -Wall -Wextra -Wpedantic ...
```

---

## 8. API 速查

| 分类 | 函数 |
|---|---|
| 世界 | `create_world{,_ex}` `world_init` `destroy_world` `step` `set_clock` |
| 剖析 | `set_step_profiling` `get_step_stats` |
| 材质 | `init_tables` `register_material` `set_pair` `get_body_material` `get_plane_material` |
| 形状 | `create_{sphere,box,capsule,mesh,convex,compound,compound_ex,func_surface}_shape` `destroy_shape` |
| 刚体 | `add_{sphere,capsule,box}` `add_body_with_shape` `add_plane` `remove_body` `set_collision_filter` `set_ccd` |
| 关节 | `add_{ball,distance,hinge,slider}_joint` `remove_joint` `set_joint_{softness,limit,motor}` |
| 驱动 | `apply_{impulse,force,torque}` `set_{momentum,angular_momentum,mass,rotation,position}` |
| 读取 | `get_mass` `get_body_count` `get_transform` `get_body_aabb` `get_velocity` `get_contact{_count}` |
| 力场 | `add_force_field` `remove_force_field` `clear_force_fields` |
| 查询 | `raycast` `overlap_{sphere,aabb}` |
| 渲染 | `get_body_render_data` `get_body_render_parts` |
| 引力翼 | `pcore_gravity_api.h`：`add_gravity_source{,_for_body}` `clear_gravity_sources` `set_gravity_source_{pos,mu}` `set_gravity_softening` `set_circular_orbit` |
| 电磁翼 | `pcore_em_api.h`：`create/destroy/bind_world` `set_constants` `set_uniform_field` `set_b_dot` `add_charge_source{,_for_body}` `clear_sources` `set_body_{charge,current,magnetic_moment}` `step` |
| 光学翼 | `pcore_optics_api.h`：`create/destroy` `set_environment` `set_material` `set_radiation_pressure` `trace_beam` `trace_polychromatic` |

---

## 9. 改动约定

1. **零漂移**：纯重构或新增可选模块，1601 行轨迹必须 0 行不同。要改物理就单开一个提交并点名。
2. **单向依赖**：`core` 不认识 addon；翼只认公开 API；插件只认 `base_api.h` + 公开头。
3. **热路径零分配**：新增子系统用 `--wrap` 账本证明"0 块 / 0 次"，不要把大数组放线程栈。
4. **验收先写后做**：验收标准提前写成谓词（正向 / 反向 / 回归 / 做不到就停下说，不许硬凑），
   "看起来对"不算通过。
5. **反向验证**：每个修复都要能"撤掉实现就变红"。撤掉不变红的，要在提交信息里如实说明。
6. **假验证禁令**：`sleep 36 && echo ok` 不算测过；必须打印实测数字（通过数 / 偏差 / 耗时）。
7. **魔法数字要说出处**：`sub_steps = 4`、`iterations = 14` 是既有值；新加的常数要在注释里
   写清"为什么是这个数"。所有物理阈值集中在 `pcore_config.h`。
8. **一次只改一处**，改之前先跑一遍记基线，改完看 `git diff`。

---

## 10. 许可

GPL-3.0，见 [`LICENSE`](LICENSE)。
