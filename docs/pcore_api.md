# PCore SDK 开发手册

> 面向外部调用者。对应 `core/pcore_api.h`（微内核）与 `addons/*/pcore_*_api.h`（三翼）的导出函数。
> 编译期只需要这一个头文件 + `libpcore_sdk.dll.a`（或 MSVC 的 `.lib`），运行时需要 `libpcore_sdk.dll`。

---

## 1. 它是什么

一个**纯 C11、零依赖**的刚体物理库：位置型求解器 + 顺序冲量、7 种碰撞形体（含 `y = f(x, z)`
解析地形）、4 种约束、SAP 宽相 + 扫掠 CCD、几何查询、可选的三维自定义力场。
整个 SDK 就是 `libpcore_sdk.dll`，没有别的依赖。

**它不做的事**：渲染、窗口、输入、场景管理、资源加载、多线程。这些都在调用方。

---

## 2. 30 秒上手

```c
#include "pcore_api.h"

PCoreWorld* w = pcore_sdk_create_world(9.8, 0.0);   // 重力, 介质密度
pcore_sdk_init_tables(w);
pcore_sdk_register_material(w, 0, 0.2, 0.7, 0.0, 0.0, 0.02);  // id, e, mu, cd1, cd2, rot_drag

pcore_sdk_add_plane(w, (PCoreVec3){0,0,0}, (PCoreVec3){0,1,0}, 0);
int ball = pcore_sdk_add_sphere(w, (PCoreVec3){0, 3, 0}, 0.25, 1.0, 0);

for (int i = 0; i < 300; ++i) {
    pcore_sdk_step(w, 1.0 / 60.0, 4, 14);   // dt, 子步数, 求解迭代
    PCoreVec3 p; PCoreQuat q;
    pcore_sdk_get_transform(w, ball, &p, &q);
    /* p.y 应该从 3.0 落到 ≈0.25 */
}
pcore_sdk_destroy_world(w);
```

顺序上只有一条硬规矩：**先 `init_tables` / 注册材质，再建物体**。物体的 `mat_id` 只是索引，
建的时候不做校验。

---

## 3. 约定（踩过才知道的部分）

| 项目 | 约定 |
|---|---|
| 坐标系 | 右手系，**+Y 向上**。重力一般是 `(0, -9.8, 0)`，但接口里 `gravity` 是标量，只沿 −Y |
| 长度 / 质量 / 时间 | 米 / 千克 / 秒。密度按 `kg/m³` |
| 角度 | 全部弧度；`set_joint_motor` 的 `motor_speed` 是**角速度或线速度的每秒值**，不是角度 |
| 四元数 | `(w, x, y, z)`，单位长度。传进来会归一化 |
| **动量不是速度** | `mom` 是 `m * v`。`set_momentum(mom)` 里给 60，1 kg 的球就是 60 m/s；100 kg 的楔块才是 0.6 m/s |
| 角动量 | 同样是 `I * ω`，读写它比读写角速度省事 |
| **冲量偏移是世界坐标** | `apply_impulse(..., world_offset)` 的偏移是**从质心出发的世界坐标**向量，不是体坐标 |
| 法线方向 | 接触流形法线由 `body_a` 指向 `body_b`；**对平面而言 `body_b == -1`，所以法线朝下**（指向平面内部） |
| 关节锚点 | `body_b >= 0` 时 `anchor_b` 是**体坐标**；`body_b == -1` 时 `anchor_b` 是**世界坐标** |
| 静态体 | `mass == 0` 即静态：不受力、不积分、不参与 SAP 配对，但照样参与碰撞和查询 |

### 质量为零就永远不动

`mass <= 0` 的物体完全跳过积分。想临时冻住一个物体，用 `set_mass(w, id, 0)`；
想让它重新动起来，`set_mass` 回正常值即可（惯量会跟着重算）。

---

## 4. 世界

```c
PCoreWorld* pcore_sdk_create_world(double gravity, double medium_density);
PCoreWorld* pcore_sdk_create_world_ex(double gravity, double medium_density,
                                     const PCoreAllocatorSpec* allocator);
void pcore_sdk_world_init(PCoreWorld* w, double gravity, double medium_density);
void pcore_sdk_destroy_world(PCoreWorld* w);
void pcore_sdk_step(PCoreWorld* w, double dt, int sub_steps, int solver_iterations);
void pcore_sdk_set_clock(PCoreWorld* w, PCoreClockFn now_us, void* ctx);
```

- `gravity`：标量，施加在 −Y。想要零重力就给 0。
- `medium_density`：介质密度，**同时**进线阻力和角阻尼（见下），平时给 0 或 0.15。
- `world_init` 是**完全重置**：停用所有刚体、释放所有共享形状（含凸包顶点、半空间平面、
  惰性调试棱表）与复合体引用、清空平面与关节，然后重设重力。可以反复调用来切场景。
  **分配器与时钟钩子不会被重置**——那是创建世界时配置的平台服务。
- `step`：内部按 `dt / sub_steps` 跑 `sub_steps` 次。推荐 `4 子步 × 14 迭代`。
  `solver_iterations` 最小 1，越小越软。

### 4.1 平台钩子：自定义分配器与时钟

```c
typedef struct {
    void* user;                                  /* 原样传回下面两个钩子 */
    void* (*alloc)(void* user, size_t size);
    void  (*free)(void* user, void* ptr);
} PCoreAllocatorSpec;

typedef double (*PCoreClockFn)(void* ctx);        /* 单调递增微秒数，只看差 */
```

- 世界内部**所有**堆分配都走这两个钩子：`PCoreWorld` 自身、凸包顶点与半空间平面、
  网格三角形与 BVH、惰性调试棱表。`alloc` / `free` 必须成对提供，否则 `create_world_ex`
  返回 `NULL`。没有 `realloc` 钩子——引擎不存在"原地扩容"的分配形态。
- `pcore_sdk_set_clock(w, fn, ctx)` 注入剖析器用的时钟；传 `NULL` 回到平台默认
  （Windows QPC / POSIX `CLOCK_MONOTONIC` / C11 `timespec_get`）。
- 销毁顺序是有讲究的：`destroy_world` 先把 `w->allocator` 拷到栈上，释放完形状与调试缓存后
  再用**局部分配器**还掉 `PCoreWorld` 自身。自己用钩子记账时不要指望能看到最后那次 `free`
  发生在世界还在的时候。

### 阻力模型（标定参数时用得上）

```
k_eff   = medium_density * 迎风面积(按朝向投影) * (cd1 + cd2 * |v|)
线速度  : 解析积分（指数衰减），不是欧拉步进 —— 极小阻力下也不会爆
角速度  : 每步乘 exp(-rot_drag * medium_density / mass * dt)
```

所以 `medium_density = 0` 时阻力几乎为零（内部被夹到 1e-8），`rot_drag` 也就失效了。
想要"水感"，调大 `medium_density`，而不是调 `cd1`。

---

## 5. 材质与配对表

```c
void pcore_sdk_init_tables(PCoreWorld* w);
void pcore_sdk_register_material(PCoreWorld* w, int id, double e, double mu, double cd1, double cd2, double rot_drag);
void pcore_sdk_set_pair(PCoreWorld* w, int id_a, int id_b, double e, double mu);
```

- `id` 必须落在 **0..31**。越界不会报错，直接读越界内存。
- `e` = 恢复系数（0 完全不弹，1 完全弹性），`mu` = 摩擦系数。
- 两个物体相撞时，如果没配 `set_pair`：
  - `e = max(e_a, e_b)`
  - `mu = sqrt(mu_a * mu_b)`
- `set_pair(a, b, e, mu)` 覆盖上面的规则，且**与顺序无关**。
- `init_tables` 把配对表全部标成"未设置"。它**不清材质表**——材质表本身是 `memset` 成 0 的，
  也就是说没注册的材质 id 是"零弹性零摩擦"。

---

## 6. 形状（7 种）

形状是**共享资源**：一个形状可以被多个刚体引用，引用计数在 `add_body_with_shape` /
`destroy_shape` / `remove_body` 里自动维护。

```c
int  pcore_sdk_create_sphere_shape (PCoreWorld* w, double radius);
int  pcore_sdk_create_box_shape    (PCoreWorld* w, PCoreVec3 half_extents);   // 半长，不是全长
int  pcore_sdk_create_capsule_shape(PCoreWorld* w, double radius, double half_height); // 轴沿 Y
int  pcore_sdk_create_mesh_shape   (PCoreWorld* w, const PCoreVec3* verts, int vcount, const int* indices, int icount);
int  pcore_sdk_create_convex_shape (PCoreWorld* w, const PCoreVec3* verts, int vcount);   // 顶点 ≥ 4
int  pcore_sdk_create_compound_shape(PCoreWorld* w, const int* child_ids, const PCoreVec3* local_positions,
                                     const double* weights, int child_count);
/* 解析函数地形 y = f(x, z)（第 6.5 节） */
int  pcore_sdk_create_func_surface_shape(PCoreWorld* w, PCoreSurfaceHeightFn height_fn, PCoreSurfaceGradFn grad_fn,
                                         PCoreSurfaceDomainFn domain_fn, void* ctx,
                                         PCoreVec3 bounds_min, PCoreVec3 bounds_max);
bool pcore_sdk_destroy_shape(PCoreWorld* w, int shape_id);
```

全部返回形状 id，失败返回 `-1`。

### 各自的坑

- **mesh**：三角面片集合，用作静态地形。用 `add_body_with_shape` 挂上去时**质量会被强制改成 0**，
  它永远不动。两个 mesh 之间不检测碰撞。
- **convex**：只需要顶点云，不用给面。凸包面由碰撞阶段实时算（GJK+EPA）。顶点数 < 4 会失败。
  相邻/共面的点越多，EPA 越容易在"正好接触"的退化情形上需要走保守回退（见第 13 节）。
- **compound**：单层，子形状**不能**是 mesh 或 compound。最多 16 个子形状。
  `local_positions` 是相对父体质心的位置，`weights` 是质量权重（决定惯量分配和渲染配色没有关系），
  传 `NULL` 或非正值时按 1.0 处理。子形状的**旋转不支持**，只有平移。
- **destroy_shape**：引用计数 > 0 时返回 `false`，什么都不做。所以顺序永远是
  "先 `remove_body`，再 `destroy_shape`"。

### 复合体的惯量

按平行轴定理合成：每个子块先算自己的惯量，再加上 `m * d²`。子块惯量用它的外接盒近似
（凸包子块也用外接盒，这是已知近似）。

---

### 6.5 解析函数地形 `PCORE_SHAPE_FUNC_SURFACE`

用一条数学公式定义地形，不需要网格、不分配内存。

```c
typedef double (*PCoreSurfaceHeightFn)(double x, double z, void* ctx);           /* 返回世界 y */
typedef void   (*PCoreSurfaceGradFn)  (double x, double z, double* dhdx, double* dhdz, void* ctx); /* 可 NULL */
typedef bool   (*PCoreSurfaceDomainFn)(double x, double z, void* ctx);           /* 不等式裁剪，可 NULL */

int shape = pcore_sdk_create_func_surface_shape(w, height, grad_or_NULL, domain_or_NULL, ctx,
                                                (PCoreVec3){-4, -0.4, -4},   /* bounds_min（局部） */
                                                (PCoreVec3){ 4,  0.4,  4});  /* bounds_max（局部） */
int ground = pcore_sdk_add_body_with_shape(w, shape, (PCoreVec3){0, 0, 0}, 0.0, mat);
```

坐标口径（**这是最容易写错的一处**）：

| 量 | 坐标系 |
|---|---|
| `height / grad / domain` 的 `x, z` 实参 | **世界**坐标 |
| `height` 的返回值 | **世界** y（曲面的绝对高度） |
| `bounds_min / bounds_max` 的 x、z | **相对刚体位置**的水平裁剪矩形 |
| `bounds_min / bounds_max` 的 y | **相对刚体位置**的可接受高度带 |

地形刚体放在原点时，局部矩形与世界矩形重合，直接按世界坐标写就行。
高度落在声明的高度带之外的采样点会被判为无效（`PCORE_SURFACE_BAND_SLOP` = 1e-6 m 容差），
所以 `bounds` 的 y 范围要真的把 `f` 的值域包住。

规则：

- 挂到刚体时**质量强制为 0**（永远静止）；`set_mass` 被拒绝；`set_rotation` **被忽略**
  （回调定义在世界空间，旋转只会把定义域矩形剪歪，不会把曲面转过去）。
- 定义域是**谓词**不是包围盒：`{0<x<1, 0<z<1}`、`{x²+z²<4}` 都能直接写成 `domain_fn`；
  传 `NULL` 表示整个矩形有效。同一世界可以放任意多块不同定义的地形。
- 窄相支持球 / 胶囊 / 盒 / 凸包 / 复合体（走子形状递归），法线严格 `body_a -> body_b`。
  球和胶囊用水平投影 + 法向距离，带崖边夹紧兜底；盒与凸包逐顶点测局部切平面穿透后剪到 4 点。
- 射线：与 AABB 求交后用自适应步长找 `y(t) - f(x(t), z(t))` 的 **+ → −** 翻转，再二分到
  1e-10 m，返回解析法线。**单面语义**：从曲面下方往上不命中，跨越定义域空洞的射线也不命中。
- `overlap_sphere` 复用同一套球面判定，与仿真不会不一致；CCD 扫掠也走同一条射线。

已知边界：两片解析地形之间不检测碰撞（"谁在上面"没有良定义的接触）。

---

## 7. 刚体

```c
int  pcore_sdk_add_sphere (PCoreWorld* w, PCoreVec3 pos, double radius, double mass, int mat_id);
int  pcore_sdk_add_capsule(PCoreWorld* w, PCoreVec3 pos, double radius, double half_height, double mass, int mat_id);
int  pcore_sdk_add_box    (PCoreWorld* w, PCoreVec3 pos, PCoreVec3 half_extents, double mass, int mat_id);
int  pcore_sdk_add_body_with_shape(PCoreWorld* w, int shape_id, PCoreVec3 pos, double mass, int mat_id);
int  pcore_sdk_add_plane  (PCoreWorld* w, PCoreVec3 point, PCoreVec3 normal, int mat_id);
bool pcore_sdk_remove_body(PCoreWorld* w, int body_id);
```

- 刚体 id 是**槽位号**，`remove_body` 之后会被新物体复用。所以不要长期缓存 id 并假设它还有效——
  用 `get_transform` 的返回值判断。
- `add_plane` 返回的也是"刚体 id"？**不是**：平面占的是平面数组，返回值是平面下标；
  它的 `mat_id` 用来和刚体配对算 `e`/`mu`。平面在接触信息里的 `body_b`/`plane_idx` 是 `-1`/下标。
- 所有 `add_*` 都**不做**朝向设置，出生朝向永远是单位四元数。要摆姿态用 `set_rotation`（见第 9 节）。

### 碰撞筛选与 CCD

```c
void pcore_sdk_set_collision_filter(PCoreWorld* w, int body_id, uint32_t category_bits, uint32_t mask_bits);
void pcore_sdk_set_ccd(PCoreWorld* w, int body_id, double motion_threshold);
```

- 筛选规则：两边都要满足 `(a.category & b.mask) != 0`。
- `set_ccd(id, 0.05)` 表示"单步位移超过 5 cm 就做扫掠检测"。默认 0 = 关闭。
  高速小物体（子弹）必开，否则会穿墙。

---

## 8. 平方反比引力（`addons/gravity`）

> 这七个接口已经搬出微内核，声明在 `addons/gravity/pcore_gravity_api.h`。
> 只用核心的宿主不需要它；用到引力源就要额外 `#include "pcore_gravity_api.h"` 并链接同一个库
> （构建时把 `addons/gravity` 加进头文件搜索路径即可，源码里不要写相对路径）。

```c
int  pcore_sdk_add_gravity_source(PCoreWorld* w, PCoreVec3 pos, double mu);
int  pcore_sdk_add_gravity_source_for_body(PCoreWorld* w, int body_id, double mu);
void pcore_sdk_clear_gravity_sources(PCoreWorld* w);
void pcore_sdk_set_gravity_source_pos(PCoreWorld* w, int source_idx, PCoreVec3 pos);
void pcore_sdk_set_gravity_source_mu (PCoreWorld* w, int source_idx, double mu);
void pcore_sdk_set_gravity_softening (PCoreWorld* w, double softening);
void pcore_sdk_set_circular_orbit   (PCoreWorld* w, int body_id, int source_idx);
```

加速度是标准牛顿形式：

```
a = mu * (src - pos) / (|src - pos|^2 + softening^2)^(3/2)
```

**`mu` 是 `G*M`（引力参数），不是质量。** 记成 μ 是因为轨道速度只依赖它：
圆轨道 `v = sqrt(μ/r)`，周期 `T = 2π√(r³/μ)`。想要某个半径上"看着舒服"的速度，
直接反解 μ 就行。

两种源：

- **固定源**：`add_gravity_source(pos, mu)`，位置写死，适合中心恒星。
- **跟随刚体的源**：`add_gravity_source_for_body(body_id, mu)`，源每步跟着那个刚体走，
  于是刚体之间互相吸引 —— 这就是 N 体模式。刚体不会被自己的源吸引（自作用已排除）。

要点：

- 源和标量重力 `gravity` **叠加**，不是替换。做纯轨道场景就把 `world_init` 的重力给 0。
- **有源时刚体不会进入睡眠**。否则椭圆轨道在远地点速度很小，一觉睡下去轨道就冻死了。
- `softening` 防止正对撞时 `1/r²` 炸掉。**默认 0**，真的会让刚体穿过原点的话记得设一点
  （0.01~0.05 量级，跟天体半径相当即可）。
- 计算量是 `刚体数 × 源数`，每帧一次。几十个源以内无所谓。
- 静态体（`mass == 0`）不参与，可以直接拿来当"看得见的恒星"。

### 积分器

引力场走的是**算子分裂 + Yoshida 四阶辛积分**（Forest–Ruth 组合，`D(c1)K(d1)…K(d3)D(c4)`，
`c`/`d` 各自求和为 1）。每个子步先单独把光滑引力场推 dt，再处理匀强重力 / 外力 / 阻尼 / 约束。

实测：阻尼为 0 的自由落体与解析抛物线相差 **4e-13**；圆轨道跑 10 圈半径漂移 < 1e-4；
八字三体跑满一个周期回到原位的误差 **0.005**（一阶版是 0.194）。

**匀强重力也进这个四阶格式**：有引力源时 `gravity_accel` 里一并加上 `-g`，
`pcore_single_step` 的 `g` 参数传 0，所以"中心天体 + 地面重力"的混合场里自由落体
与解析抛物线相差 < 1e-13（不再是每步 `½gΔt²` 的截断）。没有引力源时仍走阶段 B 的
闭式解，两条路都精确。

**阻力与引力场同时开时**，位置只做纯自由飞行，阻力造成的位移滞后不计入位置
（动量仍然正确衰减）。纯轨道场景把 `medium_density` 给 0 就没有这个近似。

### 角动量

力矩与旋转阻尼也走闭式解，姿态用一次指数映射左乘：

```
dL/dt = τ - γL,  γ = rot_drag·ρ/m
L₁ = L₀e^{-y} + τ(1-e^{-y})/γ          y = γ·dt
L̄  = L₀·(1-e^{-y})/y + τ·exp_lag_factor(y)/(γy)
q  ← rotvec(Ī⁻¹L̄·dt) ⊗ q
```

实测：恒定力矩 + 阻尼下累计转角与解析式 `θ(t)=τ/(Iγ)·(t-(1-e^{-γt})/γ)`
相对误差 1.6e-14，四元数模长漂移 0。

### N 体的一个可用解：八字

```c
/* 三个等质量天体互相吸引，走同一条 8 字轨道（Chenciner-Montgomery）。
   位置 ×s、速度 ×s、mu = G*m ×s³ 时轨道形状不变，周期恒为 ~6.33 s。 */
```

demo 里 `[9]` 场景就是这个，参数在 `scene_figure_eight()` 里。

## 9. 关节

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
| hinge | 去掉 3 平动 + 2 转动 | `axis_a/axis_b`（体坐标） | 弧度 | 角速度 rad/s |
| slider | 去掉 2 平动 + 3 转动 | 同上 | 米 | 线速度 m/s |

- **`b = -1` 表示"钉在世界原点坐标系"**：此时 `anchor_b` 是**世界坐标**。
  这是把东西挂到墙上/地上的做法。
- `axis_a` / `axis_b` 都是**体坐标**里的方向。两个轴会被一起约束。
- `tension_only = true` 时只阻止拉长，允许靠近 —— 就是绳子。
- 软约束：`freq_hz` 是刚度（Hz），`0` 表示完全刚。`damping` 经验值取 `freq_hz * 2` 左右。
  **三个限制要注意**：
  1. 它只关掉**位置修正**那一遍，速度层照样是硬的；
  2. **滑块关节不支持软约束**（滑块永远刚性）；
  3. 一旦开了 `set_joint_limit`，该关节就**退回刚性**。
- 限位的度量：hinge 是**弧度**，slider 是**沿轴的位移（米）**，都相对两锚点的初始状态。
- motor 的 `max_motor_force` 是力（每步按 `force * dt` 夹成冲量），不是力矩上限。
- 关节两端的物体**不再互相碰撞**（内部按"是否被关节连接"直接跳过窄相）。

---

## 10. 力、冲量、质量、姿态

```c
void   pcore_sdk_apply_impulse(PCoreWorld* w, int body_id, PCoreVec3 impulse, PCoreVec3 world_offset);
void   pcore_sdk_apply_force  (PCoreWorld* w, int body_id, PCoreVec3 force,   PCoreVec3 world_offset);
void   pcore_sdk_apply_torque (PCoreWorld* w, int body_id, PCoreVec3 torque);
void   pcore_sdk_set_momentum (PCoreWorld* w, int body_id, PCoreVec3 mom);
void   pcore_sdk_set_mass     (PCoreWorld* w, int body_id, double mass);
void   pcore_sdk_set_rotation (PCoreWorld* w, int body_id, PCoreQuat rot);
double pcore_sdk_get_mass     (const PCoreWorld* w, int body_id);
int    pcore_sdk_get_body_count(const PCoreWorld* w);
bool   pcore_sdk_get_transform(const PCoreWorld* w, int body_id, PCoreVec3* out_pos, PCoreQuat* out_rot);
bool   pcore_sdk_get_body_aabb(const PCoreWorld* w, int body_id, PCoreAABBInfo* out_aabb);
```

- **`world_offset` 是从质心出发的世界坐标向量**。传 `{0,0,0}` 就是纯平动、不产生自旋。
  想在一个物体的世界坐标点 `p` 上施加冲量：`world_offset = p - body_pos`。
- `apply_force` / `apply_torque` 是**累积**，一步之后由 `step` 消化，消化完自动清零
  （不需要你手动清）。要持续施力就每帧调一次。
- `apply_impulse` 是**立即**改变动量，不用等 `step`。
- 给静态体（`mass == 0`）施加任何东西都是空操作。
- `set_rotation` 会顺带重算 AABB，但**不动角动量**；`set_momentum` 也不会。两者互不干扰。
- `get_body_count` 返回的是**槽位上界**（最大用过的 id + 1），中间可能有空洞。
  遍历时用 `get_transform` 的返回值过滤掉空槽。

### 10.1 状态直写：传送 / 速度

```c
void pcore_sdk_set_position(PCoreWorld* w, int body_id, PCoreVec3 pos);
bool pcore_sdk_get_velocity(const PCoreWorld* w, int body_id, PCoreVec3* out_lin_vel, PCoreVec3* out_ang_vel);
void pcore_sdk_set_angular_momentum(PCoreWorld* w, int body_id, PCoreVec3 ang_mom);
```

- `set_position` 不是"只改一个坐标"：它同时重算 AABB、**立即同步查询树**（下一帧才同步等于
  这一帧的射线还打在旧位置）、唤醒刚体、删掉旧位姿留下的接触流形、清分离轴缓存，
  并置位睡眠接地审计。所以传送之后当帧的射线 / 重叠查询看到的就是新位置，
  当帧的求解也不会拿旧锚点去推它。
- `get_velocity`：线速度 = `mom / mass`，角速度 = 世界系 `I⁻¹ L`。
  **静态体与休眠体一律返回零向量**（休眠岛按定义没有速度）；两个输出指针都可以传 `NULL`。
- `set_angular_momentum`：非零值会唤醒刚体（和 `set_momentum` 同一套规矩）。

### 10.2 自定义三维力场

```c
typedef PCoreVec3 (*PCoreForceFieldFn)(int body_id, PCoreVec3 pos, PCoreVec3 vel, double mass,
                                       double sim_time, void* ctx);
int  pcore_sdk_add_force_field(PCoreWorld* w, PCoreForceFieldFn fn, void* ctx, uint32_t layer_mask); /* 返回 field_id，满了 -1 */
bool pcore_sdk_remove_force_field(PCoreWorld* w, int field_id);
void pcore_sdk_clear_force_fields(PCoreWorld* w);
```

- 最多 `PCORE_MAX_CUSTOM_FIELDS`（16）个力场，全部值内嵌在世界里，**零分配**。
- `layer_mask` 与刚体 `category_bits` 相与：同一世界里只推其中一部分刚体。
- 力直接加进刚体的外力累加器，随单体积分器的闭式解一起走（不是 Euler 踢一脚）；
  超过 `PCORE_FORCE_WAKE_EPS_SQ` 会唤醒休眠体，不会出现"力加了但不动"。
- `sim_time` 是**仿真时间**：每（子）步 `+= dt`，`pcore_sdk_world_init` 清零。
  与墙钟无关，所以带时变力场的场景可以逐位复现。
- 没有注册任何力场时，这一步的力场开销是**一次整数比较**。

---

## 11. 查询

```c
bool pcore_sdk_raycast      (const PCoreWorld* w, PCoreVec3 origin, PCoreVec3 dir, double max_dist,
                             uint32_t layer_mask, PCoreRayHitInfo* out_hit);
int  pcore_sdk_overlap_sphere(const PCoreWorld* w, PCoreVec3 center, double radius,
                              uint32_t layer_mask, int* out_body_ids, int max_results);
int  pcore_sdk_overlap_aabb  (const PCoreWorld* w, PCoreAABBInfo box,
                              uint32_t layer_mask, int* out_body_ids, int max_results);
```

- `dir` 会被归一化，所以 `distance` 是**世界单位（米）**，不是 `dir` 的倍数。
- `layer_mask`：命中条件是 `(body.category_bits & layer_mask) != 0`。默认 category 是全 1，
  不设筛选就传 `0xFFFFFFFF`。
- 命中平面时 `body_id == -1`、`plane_id >= 0`；命中刚体时反过来。`hit` 字段为 false 时其余无意义。
- 射线对**所有 6 种形体**精确求交。凸包：顶点数 ≤ 24（有平面表）时走 **Cyrus-Beck 半空间
  解析裁剪**，法线和距离都是解析值；顶点更多时回退到"采样 + 二分 + 横向差分求法线"。
  射线起点在凸包内部时返回 `distance = 0`，法线退回质心向外方向并保证单位长度。
- `overlap_sphere` 对凸包和复合体是**精确**的（GJK 判交），不是外接盒。
  `overlap_aabb` 顾名思义只比 AABB，会多报，适合粗筛。

### 接触信息

```c
int  pcore_sdk_get_contact_count(const PCoreWorld* w);
bool pcore_sdk_get_contact(const PCoreWorld* w, int index, PCoreContactInfo* out_info);
```

每个流形一条：`body_a` / `body_b`（平面时 `body_b == -1`）、`plane_idx`、`normal`、
`contact_point`（多个接触点的**平均**）、`penetration`（最大穿透深度）、`normal_impulse`
（法向冲量总和，可以直接当"这一帧撞得多狠"用）。

`get_contact_count` 每帧最大 `PCORE_MAX_BODIES * 4`。

---

## 11.5 电磁翼（`addons/em`）

准静态电磁 + 一阶感应。只用公开 API（力场钩子 / 状态查询 / 力矩 / 冲量），内核不认识电磁。

```c
#include "pcore_em_api.h"

PCoreEMContext *em = pcore_em_create(NULL, NULL, NULL);   /* 定长池，一次分配 */
pcore_em_bind_world(em, w);                               /* 绑定即注册力场钩子 */
pcore_em_set_constants(em, 1.0, 1.0, 1e-3);               /* ke, mu0/4pi, 软化半径 */
pcore_em_set_uniform_field(em, E0, B0, r0);               /* 匀强场 + 磁轴中心 */
pcore_em_set_b_dot(em, Bdot, false);                      /* false = 用给定的显式值 */
pcore_em_add_charge_source_for_body(em, star, +1.0);      /* 跟随刚体的点电荷源 */
pcore_em_set_body_charge(em, probe, -1.0);
pcore_em_set_body_current(em, coil, IL_local);            /* 局部电流元 I·L */
pcore_em_set_body_magnetic_moment(em, magnet, m0_local);  /* 局部磁矩 */

for (...) {
    pcore_em_step(em, sub_dt);            /* 每个物理子步前一次 */
    pcore_sdk_step(w, sub_dt, 1, iters);  /* 必须 1 个子步，见下 */
}
```

- **必须一个物理子步配一次 `pcore_em_step`**：`sub_dt` 与 Boris 半步严格绑定；如果你要
  `pcore_sdk_step(w, dt, 4, iters)`，就自己循环 4 次 `em_step(dt/4)` + `step(dt/4, 1, iters)`。
- **不双重施力**：平动只来自力场回调（返回 Boris 等效力 + 安培力），转动只来自 `apply_torque`。
- 模型：`E = E0 + Σ ke q r/(r²+ε²)^{3/2} + (-½ Ḃ×(x-r0))`；
  `B = B0 + Σ μ0/4π [q v×r + I L×r]/(r²+ε²)^{3/2} + Σ μ0/4π [3(m·r)r/r² - m]/(r²+ε²)^{3/2}`。
  偶极子之间额外有点偶极子力 `3μ/4πr⁴[(m₁·m₂)r̂ + ...]`，否则两块磁铁只会转不会吸/斥。
- 自作用一律跳过（源或刚体 id == 当前刚体）。

## 11.6 光学翼（`addons/optics`）

3D 几何/波动光学，建在 `pcore_sdk_raycast` + 材质查询之上。

```c
#include "pcore_optics_api.h"

PCoreOpticsContext *o = pcore_optics_create(NULL, NULL, NULL);
pcore_optics_set_environment(o, 1.0);                          /* 环境折射率 */
pcore_optics_set_material(o, mat_mirror, OPTICS_MAT_MIRROR, 0.98, 1.0, 0.0, axis);
pcore_optics_set_material(o, mat_glass,  OPTICS_MAT_DIELECTRIC, 0.0, 1.5, 0.004, axis);
pcore_optics_set_material(o, mat_pol,    OPTICS_MAT_POLARIZER, 0.0, 1.0, 0.0, axis);
pcore_optics_set_radiation_pressure(o, true, 1.0 / 60.0);      /* 可选：光压 */

PCoreOpticsRaySeg segs[64];
int n = pcore_optics_trace_beam(o, w, origin, dir, 550.0, 1.0, pol_dir, 8, segs, 64);
int m = pcore_optics_trace_polychromatic(o, w, origin, dir, wavelengths, 3, 1.0, pol_dir, 8, segs, 64);
```

- `mat_id` 就是世界里 `register_material` 用的那个 id（`pcore_sdk_get_body_material` /
  `_plane_material` 查出来）。没过描述的一律当不透明。
- 内外介质由 `d·n` 符号判定；TIR 判定 + Schlick 菲涅尔**劈成两支**（先透射后反射，深度优先写进
  调用方的段数组），强度低于 `PCORE_OPTICS_INTENSITY_FLOOR` 的支路丢弃。
- 每次出射沿新方向偏移 **1e-6 m** 防自交。介质内部靠「命中体 AABB + 反向探测」找回远面
  （内核闭合形状从内部打射线返回 `t=0`，这是既有语义，不改）。
- 偏振片按**面**处理（穿过后沿轴向重新偏振，强度乘马吕斯因子）；体状滤光片会穿透到远面再衰减一次。

## 12. 渲染桥

```c
bool pcore_sdk_get_body_render_data(const PCoreWorld* w, int body_id,
                                    int* out_shape, PCoreVec3* out_pos, PCoreQuat* out_rot, PCoreVec3* out_half_ext);
int  pcore_sdk_get_body_render_parts(const PCoreWorld* w, int body_id,
                                     PCoreRenderPart* out_parts, int max_parts);
```

- `get_body_render_data`：给渲染层最基础的一条——形状枚举、位姿、外接尺寸。
  `half_ext` 对球是 `(r, r, r)`，对胶囊是 `(r, half_height, r)`，对盒子是半长。
- `get_body_render_parts`：**复合体会被拆成多个部件**，每个部件带自己的 `local_pos`。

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

`points` / `edges` **指向 SDK 内部数据**，在对应形状被销毁前一直有效（复合体的子形状只要还被引用就有效）。
直接当作渲染用的顶点流即可，**不要 free，也不要跨帧缓存指针**。

`edges` 是去重后的凸包棱（三角剖分产生的共面对角线已经被剔掉），拿去画 `GL_LINES` 就是线框。
顶点数超过 24 的凸包不生成棱表（`edges = NULL`），碰撞不受影响。

棱表**不在形状资产里**：它是纯视图数据，由渲染侧（`plugins/pcore/pcore_debug_draw.c`）按顶点流
惰性生成并缓存在世界里（第一次查询才枚举面，之后命中缓存）。缓存内存归世界分配器，
形状销毁 / 清空形状 / 世界重置时统一回收，所以**永远不会返回一块需要你 free 的裸指针**。

---

## 13. 上限（编译期常量，`pcore_types.h`）

| 常量 | 值 | 说明 |
|---|---|---|
| `PCORE_MAX_BODIES` | 1024 | 刚体槽位 |
| `PCORE_MAX_SHAPES` | 128 | 共享形状槽位 |
| `PCORE_MAX_MATERIALS` | 32 | 材质 id 上界 |
| `PCORE_MAX_PLANES` | 32 | 平面 |
| `PCORE_MAX_JOINTS` | 256 | 关节 |
| `PCORE_MAX_GRAVITY_SOURCES` | 64 | 平方反比引力源 |
| `PCORE_MAX_COMPOUND_CHILDREN` | 16 | 复合体子形状数 |
| `PCORE_MAX_MANIFOLD_POINTS` | 4 | 单个流形的接触点上限 |
| `PCORE_MAX_CUSTOM_FIELDS` | 16 | 自定义三维力场槽位（`pcore_config.h`） |
| `PCORE_EM_MAX_BODIES` / `PCORE_EM_MAX_SOURCES` | 1024 / 64 | 电磁翼的刚体属性表与点电荷池（`addons/em`） |
| `PCORE_OPTICS_MAX_MATERIALS` / `_MAX_BOUNCES` | 32 / 32 | 光学材质表与递归上限（`addons/optics`） |
| `PCORE_ENABLE_SURFACE` / `PCORE_ENABLE_FIELD` | 1 | 两个可选扩展的条件编译开关（0 = 整个模块不进二进制） |

槽位不够时创建函数返回 `-1`，不会崩。`world_init` 会回收形状槽位；刚体槽位靠 `remove_body` 回收。

---

## 14. 已知限制

1. **凸包不存面信息**。碰撞用 GJK/EPA + 半空间平面表；渲染线框靠插件里的 `pcore_debug_draw`
   惰性枚举支撑面再抽棱，顶点数 > 24 时不生成棱（`edges = NULL`）。
2. **EPA 在"顶点/棱正好重合"的退化情形构不出四面体**。SDK 会退回一个保守接触
   （法线取两质心连线、穿透量 1e-3），不会谎报"没碰撞"。表现是极浅接触时冲量方向略糙。
3. **复合体只有平移，没有子旋转**，且不支持嵌套。
4. **复合体子块惯量用外接盒近似**，即使子块是球也按盒子算（误差在 5% 以内，但确实不是精确值）。
5. **mesh 只能静态**，且 mesh 之间不碰撞。
6. **没有连续碰撞恢复**：CCD 只是把单步位移钳制住，不是真正的 TOI 求解。
7. **堆叠深度**：3 层盒塔稳定并进入休眠；5 层盒塔在 Split Impulse 下不再散架
   （侧向漂移 4.76 → 0.13 m / 1500 步），但极限层数仍受接触流形点数限制，
   不是刚体解算器的通用上限。
8. **顶点超过 24 个的凸包**不生成半空间平面表，单体射线求交回退到数值路径
   （32 段采样 + 20 次二分，精度约 1e-5 × AABB 对角线）。24 个顶点以内走
   Cyrus-Beck 半空间裁剪，是**解析解**（法线与距离误差在 1e-12 量级）。
9. **解析地形是单面的高度场**：没有厚度、不能旋转、不能是动态体；两片解析地形之间不检测碰撞。
   射线只认 + → − 的穿越（从曲面下方打上去不算命中）。
10. **没有滚动摩擦/滚动约束**。球体以静止姿态停在斜面上时，冲量式摩擦会把它锁成静平衡
    （无相对滑移 → 无摩擦冲量 → 无滚动力矩）：`mu > tanθ` 时这是正确的静摩擦行为，
    但它不会自己「滚」下去。要让它滚，要么给初速度，要么把摩擦调成 0 让它滑。

---

## 15. 函数速查

| 分类 | 函数 |
|---|---|
| 世界 | `create_world` `world_init` `destroy_world` `step` |
| 材质 | `init_tables` `register_material` `set_pair` |
| 形状 | `create_{sphere,box,capsule,mesh,convex,compound,func_surface}_shape` `destroy_shape` |
| 刚体 | `add_{sphere,capsule,box}` `add_body_with_shape` `add_plane` `remove_body` `set_collision_filter` `set_ccd` |
| 关节 | `add_{ball,distance,hinge,slider}_joint` `remove_joint` `set_joint_{softness,limit,motor}` |
| 驱动 | `apply_{impulse,force,torque}` `set_{momentum,angular_momentum,mass,rotation,position}` |
| 读取 | `get_mass` `get_body_count` `get_transform` `get_body_aabb` `get_velocity` `get_contact{_count}` |
| 力场 | `add_force_field` `remove_force_field` `clear_force_fields` |
| 引力翼 | `pcore_gravity_api.h`：`add_gravity_source{,_for_body}` `clear_gravity_sources` `set_gravity_source_{pos,mu}` `set_gravity_softening` `set_circular_orbit` |
| 电磁翼 | `pcore_em_api.h`：`create/destroy/bind_world` `set_constants` `set_uniform_field` `set_b_dot` `add_charge_source{,_for_body}` `clear_sources` `set_body_{charge,current,magnetic_moment}` `step` |
| 光学翼 | `pcore_optics_api.h`：`create/destroy` `set_environment` `set_material` `set_radiation_pressure` `trace_beam` `trace_polychromatic` |
| 查询 | `raycast` `overlap_{sphere,aabb}` |
| 引力 | `add_gravity_source{,_for_body}` `clear_gravity_sources` `set_gravity_source_{pos,mu}` `set_gravity_softening` `set_circular_orbit` |
| 渲染 | `get_body_render_data` `get_body_render_parts` |

---

## 15.5 内部结构

- `pcore_config.h`：**所有**物理阈值、积分切换界限、求解器阻尼与容差常数，按量纲分组。
  各 `.c` 里不再有裸魔法数字，调参只改这里。
- `pcore_math.h`：所有 `static inline` 数学（向量、体/世界系变换、`exp_lag_factor`、
  `pcore_quat_from_rotvec` / `pcore_quat_mul`）。各 `.c` 不再重复定义。
- `pcore_shape.h/.c`：形状子系统。形状工厂、凸包拓扑、销毁/清理，以及**静态策略表**
  `PCoreShapeOps { compute_aabb, compute_inertia, projected_area, raycast, overlap_sphere }`。
  `world / single / query` 不再按 `b->shape` 写 if-else，统一走
  `pcore_shape_get_ops()` + `pcore_shape_*` 分派入口；非法枚举返回全 NULL 的安全空表。
  MESH / CONVEX 的射线与球重叠直接绑 `pcore_mesh.c` / `pcore_convex.c` 的实现。
- `pcore_gravity.h/.c`：平方反比引力源管理与 Yoshida 四阶辛积分。
  对外仍是 `pcore_world_*` 签名（声明在 `pcore_world.h`），额外暴露
  `pcore_gravity_yoshida_step()` 与 `pcore_gravity_reset()` 给步进/重置用。
- `pcore_pair.c` / `pcore_joint.c` 顶部的 `PCORE_CONTACT_*` / `PCORE_SAT_*` / `PCORE_JOINT_*`：
  接触与关节求解的标定常数，改行为时改这里。
- `PCoreShapeAsset.convex_planes`：凸包半空间平面表（`n·x ≤ offset`，n 朝外），
  只在顶点数 ≤ 24 时生成。
- `PCoreShapeAsset.bvh_nodes`：三角网格的扁平 BVH（中点分割，叶子 ≤4 三角）。
  `pcore_mesh_raycast` / `pcore_mesh_detect_body` / `pcore_mesh_overlap_sphere`
  都走 64 深定栈遍历，零动态分配；没有 BVH 时自动回退全量扫描。
  实测 8192 三角形、10000 条射线：BVH 6 ms，暴力 817 ms（**136x**），结果逐条一致。
- `PCoreWorld.sap_indices / sap_member`：持久化 SAP 索引数组，跨帧复用 + 插入排序，
  每帧只做 O(N) 的增删与近序校正。
- `PCoreWorld.manifold_bufs[2]`：接触流形双缓冲。`manifolds` / `prev_manifolds`
  是指向两块的指针，`w->manifolds[i]` 的写法不变，但每帧省掉一次整块 memcpy。
- **跨帧持久接触流形**：`PCoreWorld.manifold_pool` 是常驻池，`manifold_hash`
  用开放寻址以 `(body_a, body_b, plane_idx)` 为键做 O(1) 查找，彻底取代了原来的
  O(M²) 距离匹配。接触点在 `local_pt_a / local_pt_b` 里存局部锚点（无限平面存世界坐标），
  每帧重建回世界系；法向分离或切向滑移超过 `PCORE_PERSIST_BREAK_DIST` 才失效。
  新点若落在 `PCORE_PERSIST_MATCH_DIST` 内则保留原有冲量。超过 4 点时按
  "最深点 + 两点最远 + 撑出最大四边形面积" 贪心剪枝。
  实测（1500 步）：3 层塔侧向漂移 0.0098 → **0.0012**，5 层 0.1552 → **0.0037**；
  8 层塔在 50 次速度迭代下 1000 步不塌且 8/8 入睡。
- **单步剖析**：`pcore_sdk_set_step_profiling(w, true)` + `pcore_sdk_get_step_stats()`
  可读七个阶段的微秒耗时。时钟来自 `pcore_platform.h`（Windows QPC / POSIX `CLOCK_MONOTONIC` /
  C11 `timespec_get`），也可以用 `pcore_sdk_set_clock` 换成自己的。关闭时只有一个 `if` 的开销。
- **Split Impulse**：`pcore_pair_solve_position` 不再直接改 `pos`，而是把穿透
  折算成伪速度（`PCoreBody.pseudo_vel`），多轮迭代后一次性积分位姿。
  伪冲量只作用在平动上：曾经试过让伪冲量也带动角向，四角接触会解出非零净角速度，
  5 层塔 300 步内就被推倒；只走平动时同一座塔 1500 步竖向变化只有 0.04。
  那条实验分支已经删除，`PCoreBody` 里不再有角向伪速度字段。

## 16. 改 SDK 时跑什么

```bash
gcc -std=c11 -O2 -Wall -Wextra -Wpedantic -Iinclude -Icore -Iaddons/gravity     tests/pcore_shape_probe.c  core/*.c addons/gravity/*.c -lm -o build/probe.exe  && ./build/probe.exe
gcc -std=c11 -O2 -Wall -Wextra -Wpedantic -Iinclude -Icore -Iaddons/gravity     tests/pcore_gjk_sat_fuzz.c core/*.c addons/gravity/*.c -lm -o build/fuzz.exe   && ./build/fuzz.exe
gcc -std=c11 -O2 -Wall -Wextra -Wpedantic -Iinclude -Icore -Iaddons/gravity -Iplugins/pcore     tests/pcore_scene_smoke.c  core/*.c addons/gravity/*.c plugins/pcore/pcore_debug_draw.c -lm     -o build/smoke.exe && ./build/smoke.exe
gcc -std=c11 -O2 -Wall -Wextra -Wpedantic -Iinclude -Icore -Iaddons/gravity     tests/pcore_gravity.c      core/*.c addons/gravity/*.c -lm -o build/grav.exe   && ./build/grav.exe
gcc -std=c11 -O2 -Wall -Wextra -Wpedantic -Iinclude -Icore -Iaddons/gravity     tests/pcore_integrator.c   core/*.c addons/gravity/*.c -lm -o build/inter.exe  && ./build/inter.exe
gcc -std=c11 -O2 -Wall -Wextra -Wpedantic -Iinclude -Icore -Iaddons/gravity     tests/test_analytical_upgrade.c core/*.c addons/gravity/*.c -lm     -Wl,--wrap=malloc -Wl,--wrap=calloc -Wl,--wrap=realloc -Wl,--wrap=free     -o build/upgrade_test.exe && ./build/upgrade_test.exe
gcc -std=c11 -O2 -Wall -Wextra -Wpedantic -Iinclude -Icore -Iaddons/gravity     tests/pcore_surface_field.c core/*.c addons/gravity/*.c -lm     -Wl,--wrap=malloc -Wl,--wrap=calloc -Wl,--wrap=realloc -Wl,--wrap=free     -o build/surface_field.exe && ./build/surface_field.exe
# 物理不许漂移（纯重构/新增可选模块后的硬门）
gcc -std=c11 -O2 -Wall -Wextra -Wpedantic -Iinclude -Icore -Iaddons/gravity     tests/pcore_trajectory.c core/*.c addons/gravity/*.c -lm -o build/traj.exe     && ./build/traj.exe --check tests/baselines/trajectory_baseline.txt
```

全绿 = 现有行为没退化（主套件 102 项、扩展专项 56 项、轨迹 1601 行 `ZERO-DRIFT`）。
`pcore_scene_smoke` 同时覆盖 demo 里 `[6]` 凸包斜坡和 `[7]` 复合体两个场景的物理。
