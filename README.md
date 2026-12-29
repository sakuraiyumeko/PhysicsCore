# PhysicsCore

![license](https://img.shields.io/badge/license-GPL--3.0-blue)
![language](https://img.shields.io/badge/C-11-informational)
![dependencies](https://img.shields.io/badge/dependencies-none_(libm)-success)
![determinism](https://img.shields.io/badge/replay-bit--identical-orange)

> 一个 C11、零依赖、**逐位可复现**的 3D 刚体物理内核，外加三块可选的物理翼，和一层能跑起来的插件宿主。
> 核心是一个 DLL（`pcore_sdk`），公开 ABI 一共四个头文件，只依赖 `libm`。

*PhysicsCore is a C11 rigid-body physics kernel with three optional extensions (gravity /
electromagnetism / optics). Zero third-party dependencies, no rendering inside the kernel, and
bit-identical replay on the same binary — that last property is the design constraint everything
else is traded against.*

![三座金字塔 + 500 刚体](docs/img/hero.png)

*场景 3：三座金字塔 + 500 个刚体。整岛同步入睡、跨帧持久接触流形、持久化 SAP 宽相 —— 塔塌完之后每一块都回到睡眠。*

| 解析地形 `y = f(x, z)` | CCD 扫掠钳位 |
|---|---|
| ![解析地形碗](docs/img/analytic-terrain.png) | ![CCD](docs/img/ccd.png) |
| 场景 6：`{x²+z²<36}` 的 Desmos 表达式直接当地形，叠一个三维涡旋力场 | 场景 1：同一块薄板，左边子弹没开 CCD 打穿了，右边被钳在面上 |

截图全部来自 `bin/base.exe`，用 `PCORE_DEMO_SCENE=<0..9>` 直接进场景。

| 项 | 状态 |
|---|---|
| 语言 / 标准 | C11，`-Wall -Wextra -Wpedantic` 零告警（`-O2` 与 `-O3` 两档） |
| 依赖 | `libm`。没有 STL、没有平台库、没有动态分配热点 |
| 内核规模 | `core/` 11096 行；三翼 1678 行；插件与宿主 3063 行 |
| 验收 | 12 套断言共 **317 项** + 3959 组随机对拍 + **1601 行**轨迹基线逐位零漂移 |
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
- 不打算和商业引擎比吞吐。理由写在 [手册 §1.17](docs/manual.md#117-能力边界与性能)。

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
docs/          manual.md（技术手册）+ img/（README 截图）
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

### 3.1 要一个 DLL（CMake）

```bash
cmake -B build -S . -G "MinGW Makefiles"
cmake --build build --parallel
```

Windows 上装了 Visual Studio 就自带 CMake（在 `…/Common7/IDE/CommonExtensions/Microsoft/CMake/`），
不需要单独装；MSYS2 用户可 `pacman -S mingw-w64-ucrt-x86_64-cmake`。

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

### 3.3 编译选项

1. **不要加 `-ffast-math`。** 内核靠 `> PCORE_EPSILON` 这类阈值比较和 `isnan` 语义做保护，
   `-ffast-math` 会把这两点一起破坏；`-std=gnu11` 默认还开着 FMA 合并，单个 ulp 的重结合
   就足以让接触求解结果偏移。推荐 `-fno-math-errno`。
   （注：`CMakeLists.txt` 的 Release 档目前仍带 `-march=native -ffast-math`，见
   [手册 §1.18](docs/manual.md#118-已知限制) 第 11 条。）
2. **`-march=native` 会进 DLL。** 换机器可能直接 illegal instruction。给别人的二进制要手动去掉。

审计与基准一律用 `-O2 -fno-fast-math -ffp-contract=off`，与发布档分开：**发布** `-O3 -fno-math-errno`，**验收** 上面那一档。

---

## 4. 特性一览

| 层 | 内容 |
|---|---|
| **形状** | 球 / 盒 / 胶囊 / 三角网格 / 凸包 / 复合体（含子朝向与子惯量）/ 解析高度场 `y = f(x, z)` |
| **求解器** | 顺序冲量，动量空间状态，热启动，Split Impulse 位置层，岛内残差三重早退，冲击传播 |
| **宽相 / 窄相** | 持久化 SAP + GJK·EPA + 支撑面积 4 点剪枝；接触流形跨帧存活（不是每帧重建） |
| **约束** | 球窝 / 距离（可当绳）/ 铰链 / 滑块；软约束、马达、限位、连接体间碰撞开关 |
| **查询** | 射线（凸包 ≤24 顶点走解析裁剪）、球重叠（GJK 精确）、AABB 重叠、DBVT 加速 |
| **积分** | 有引力源时 Yoshida 四阶辛算子分裂；无源时单刚体闭式解（含解析阻力与角阻尼） |
| **睡眠** | 整岛同步入睡 + 有根支撑审计 + 断根当帧唤醒 + 假载荷清除 |
| **扩展** | 三维自定义力场（16 槽，`layer_mask` 过滤）、解析地形、三块物理翼 |
| **宿主** | `base` + 渲染/相机/物理桥/demo 五个插件，十个数键可切的场景 |

## 5. 性能

本机实测（`-O2 -fno-fast-math -ffp-contract=off`，`--frames 100`，单线程）：

| 规模 | 整帧 | 60 FPS 余量 |
|---|---|---|
| N=1000 | **5.22 ms** | 3.2× |
| N=2000 | **13.9 ms** | 1.2× |
| N=4000 | **36.2 ms** | 0.46× |

N=2000 时七阶段占比：`vel_solver 48.0% · narrowphase 28.3% · pos_solver 21.4% · integrate 1.5% · sleep 0.4% · broadphase 0.2%`。
世界级射线查询 **1.03 µs/条**（2000 刚体、每帧 2 万条）；三角网格 BVH 对 8192 三角形、1 万条射线比全扫快 **136×**，结果逐条一致。

单次运行噪声可达 20%，A/B 对比的完整方法学见 [手册 §4.5](docs/manual.md#45-基准)。

## 6. 能力边界

**适合**：小体量模拟、需要确定性回放、要塞进小体积的刚体交互。逐位可复现（1601 行基线）是它别人给不了的那一条。

**不适合**：万级刚体、软体布料、完整工具链、跨平台保证——差得不是几个特性的距离。
结构性取舍（float64 / 标量 / 单线程换确定性）、已知限制十二条、未验证清单，全部在
[手册 §1.17–§1.18](docs/manual.md#117-能力边界与性能)。

## 7. 验收

十四套验收，**不需要窗口**，gcc 直接编就能跑：

```bash
mkdir -p build
INC="-Iinclude -Icore -Iaddons/gravity"
WRAP="-Wl,--wrap=malloc -Wl,--wrap=calloc -Wl,--wrap=realloc -Wl,--wrap=free"
gcc -O2 -std=c11 -fno-fast-math -ffp-contract=off -Wall -Wextra -Wpedantic \
    tests/test_analytical_upgrade.c core/*.c addons/gravity/*.c $INC -lm $WRAP \
    -o build/upgrade && ./build/upgrade          # 期望 passed 102, failed 0

gcc -O2 -std=c11 tests/pcore_trajectory.c core/*.c addons/gravity/*.c $INC -lm \
    -o build/traj && ./build/traj --check tests/baselines/trajectory_baseline.txt
# 期望 trajectory compare: 1601 lines, 0 mismatched / ZERO-DRIFT PASS
```

全套十四套的命令、内存账本、UBSan trap、基准方法见 [手册 §4](docs/manual.md#4-验收与回归)。

## 8. 文档

| 文件 | 内容 |
|---|---|
| `README.md` | 你正在看的这页：是什么、跑起来、构建、特性、边界 |
| [`docs/manual.md`](docs/manual.md) | 技术手册：18 小节内核详解（管线/分层/约定/形状/关节/查询/求解器/力场/地形/渲染桥）、三翼模型、插件契约、十个 demo 场景、完整 API 速查、改动约定 |

## 9. 许可

GPL-3.0，见 [`LICENSE`](LICENSE)。
