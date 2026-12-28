# pcore 验证脚本

这两个程序不参与 CMake 构建（CMake 只 glob `sdk/`、`base/`、`plugins/`），
直接用 gcc 编译即可，编译时会把 sdk 源码一起编进去，不需要 DLL。

在仓库根目录执行：

```bash
gcc -std=c11 -O2 tests/pcore_shape_probe.c core/*.c addons/gravity/*.c -Iinclude -Icore -Iaddons/gravity -lm -o build/probe.exe && ./build/probe.exe
gcc -std=c11 -O2 tests/pcore_gjk_sat_fuzz.c  core/*.c addons/gravity/*.c -Iinclude -Icore -Iaddons/gravity -lm -o build/fuzz.exe  && ./build/fuzz.exe
gcc -std=c11 -O2 tests/pcore_scene_smoke.c  core/*.c addons/gravity/*.c plugins/pcore/pcore_debug_draw.c -Iinclude -Icore -Iaddons/gravity -Iplugins/pcore -lm -o build/smoke.exe && ./build/smoke.exe
gcc -std=c11 -O2 tests/pcore_gravity.c      core/*.c addons/gravity/*.c -Iinclude -Icore -Iaddons/gravity -lm -o build/grav.exe  && ./build/grav.exe
gcc -std=c11 -O2 tests/pcore_integrator.c   core/*.c addons/gravity/*.c -Iinclude -Icore -Iaddons/gravity -lm -o build/inter.exe && ./build/inter.exe
```

- `pcore_shape_probe.c`：凸包 / 复合形状的端到端行为断言（静止高度、解析惯量、
  射线命中点、球体重叠、形状引用计数与释放）。全绿时退出码 0。
- `pcore_gjk_sat_fuzz.c`：拿 OBB-OBB SAT 当参照，4000 组随机姿态对拍 GJK/EPA，
  统计漏报、误报、穿透深度与法线夹角。
- `pcore_gravity.c`：平方反比引力的直接量验证（圆轨道半径漂移与周期、Kepler 第三定律、
  椭圆近/远地点、八字三体解是否闭合、softening 是否防 NaN、引力场里不会睡着）。
- `pcore_integrator.c`：积分器专项（自由落体与解析抛物线、恒外力 x=½at²、阻力终端速度、
  三轴力比一致性、算子分裂下的一阶耦合是否等于解析预测）。
- `pcore_scene_smoke.c`：demo 里 `[6]` 凸包斜坡与 `[7]` 复合体两个场景的无头版，
  外加渲染部件数据（顶点/棱/复合拆分/裸形体尺寸）与形状槽位回收。

## demo 插件无头冒烟（`pcore_demo_smoke.c`，30 项）

demo 是图形插件，但它只通过 `base_api.h` 和宿主说话，所以可以在无窗口下驱动：

```bash
gcc -O2 -std=c11 -Wall -Wextra -Wpedantic -ffp-contract=off \
    -Iinclude -Icore -Iaddons/gravity -Iaddons/em -Iaddons/optics -Iplugins/demo \
    tests/pcore_demo_smoke.c core/*.c addons/gravity/*.c addons/em/*.c addons/optics/*.c plugins/demo/*.c \
    -lm -Wl,--wrap=malloc -Wl,--wrap=calloc -Wl,--wrap=realloc -Wl,--wrap=free \
    -o build/demo_smoke.exe && ./build/demo_smoke.exe
```

它提供假宿主（`pcore->step` 指针、脚本化键盘、固定 `CameraView`），然后：

- 用 `get_plugin_descriptor()` 拿描述符，走 `on_load` → 逐场景按数字键 → 每场景 240 帧；
  检查世界非空、位置全有限、`em`/`optics` 上下文**按场景**存在、切换后销毁；
- 验证 3D 抓取器：`G` 真的打射线、建锚点+软关节、把刚体拖动 13.6 m、再按 `G` 拆干净；
- 验证 `B`/`V`/`T`/`R` 与"卸载后堆账本归零、`pcore->step` 还原"。

> 注意：`pcore_sdk_get_body_count` 是**槽位高水位**，不是活体数；`pcore_sdk_get_transform`
> 只查 id 范围（回收槽位也返回 true）。要判断"这个刚体还在吗"，用
> `pcore_sdk_get_body_render_data(w, id, NULL, NULL, NULL, NULL)`。

## 一核四翼（`pcore_wings.c`，25 项）

```bash
gcc -O2 -std=c11 -Wall -Wextra -Wpedantic -ffp-contract=off     -Iinclude -Icore -Iaddons/gravity -Iaddons/em -Iaddons/optics     tests/pcore_wings.c core/*.c addons/gravity/*.c addons/em/*.c addons/optics/*.c -lm     -Wl,--wrap=malloc -Wl,--wrap=calloc -Wl,--wrap=realloc -Wl,--wrap=free     -o build/wings.exe && ./build/wings.exe
```

| 组 | 断言 |
|---|---|
| 内核纯洁性 | 只读材质查询（刚体/平面/无效 id）、查询是纯读 |
| Boris | 2000 步动能相对漂移 2.4e-15；回旋半径 < 1e-12；转角 = 2·atan(θ/2) |
| 法拉第 | 静止电荷受 `a = -½ Ḃ×r`（1e-9），只切向；0.42 s 后速度按 a₀t 增长 |
| 毕奥-萨伐尔 | 运动电荷使第二个运动电荷 `dv = qv×B·dt`（1e-9），反向源翻转符号 |
| 磁偶极子 | 同向相斥 / 反向相吸，力 = `3μ m²/(4πr⁴)`（1e-6）；匀强场中只转不移 |
| E×B | 速度选择器直线穿过，横向偏离 **0.0 m**（判据 1e-10） |
| 无双重施力 | 一步匀强电场 `dv = qE dt/m`（1e-12） |
| 光学 | 平面镜反射方向（1e-16）；抛物面解析地形聚光到焦点（2e-11 m）；棱镜色散对独立 2D Snell 参考（1e-6，红蓝劈开 2.34°）；TIR 强度 100%；正交偏振片出射归零；光压 `2IΔt/c`（相对 1e-9）；多波长展开 |
| 分配 | 两个上下文共 2 次分配；`em_step` × 200 + 2000 束光线 **0 块 / 0 次** |

`--wings` 压测：500 带电/磁矩刚体 + 200 束多弹射激光，见下文基准段。

## 解析函数地形 + 自定义力场专项（`pcore_surface_field.c`）

```bash
gcc -O2 -std=c11 -Wall -Wextra -Wpedantic -Iinclude -Icore -Iaddons/gravity \
    tests/pcore_surface_field.c core/*.c addons/gravity/*.c -lm \
    -Wl,--wrap=malloc -Wl,--wrap=calloc -Wl,--wrap=realloc -Wl,--wrap=free \
    -o build/surface_field.exe && ./build/surface_field.exe
```

**56 项**，覆盖 `y = f(x, z)` 解析地形与三维自定义力场这两个扩展，验收全都是直接量而不是"看着对"：

| 组 | 断言 |
|---|---|
| 资产/分派 | 参数校验、mass 强制 0、非对称 local_aabb、`set_rotation`/`set_mass` 被拒、策略表五个指针齐全 |
| 正弦波浪 | 波谷静止高度误差 2e-4 m（判据 1e-3）、全过程最大穿透 2e-4 m、斜坡释放后滑入波谷并停住 |
| 不等式裁剪 | `{0<x<1,0<z<1}` 与 `{x²+z²<4}`：域内落稳 / 域外穿透下落；射线域内对齐解析高度 1e-9、域外 `hit==false`；`overlap_sphere` 命中/不命中 |
| 射线 | 5 条射线高度误差 ≤4.4e-11 m、法线误差 0；单面语义（从下方不命中）；无 `func_grad` 时 1e-5 中心差分仍精确 |
| 形状覆盖 | 胶囊（2 端点）/ 盒（4 点）/ 凸包 / 复合体 递归命中解析面 |
| 多块地形 | 抛物面碗 + 斜坡共存互不干扰，两块各按自己的 f 落稳 |
| 力场 | 谐振子对齐**离散映射的精确闭式解**（1e-9）；`layer_mask` 精确过滤（轨道半径 0.5000~0.5133）；阻尼场精确几何衰减（2e-16）；涡旋场闭合轨道 |
| 唤醒/时间 | 休眠体被力场唤醒并立刻移动（1 步 vx=0.125000）；`sim_time` 每步精确加 dt；`world_init` 清空力场与时钟 |
| 状态接口 | `set_position` 后射线立刻命中新位置、旧流形当帧清零、休眠岛一帧后唤醒下落；`get_velocity` 读写一致；软弹簧把被拖体精确搬到解析平衡点 (0.58579, -1.41421) |
| 零分配 | 200 步 + 4000 条射线（含地形碰撞与力场）堆分配增量 **0 块 / 0 次** |

`-ffp-contract=off` 是必需的：`-std=gnu11` 下 GCC 默认开 FMA 合并，单个 ulp 的重结合就足以让
主套件里「长板偏心载荷不翻倒」那项越界（已在 CMake 审计目标里显式关掉）。

新增形状类型或改动碰撞分发时，两个都要跑。

## 内存账本（--wrap）与 UBSan

验收套件自带堆内存账本：用链接器 `--wrap` 拦下引擎自己的 malloc/calloc/realloc/free，
用静态指针登记表统计"活块/活字节"，结束时断言 分配次数 == 释放次数 且 净字节 == 0。

```bash
gcc -O2 -std=c11 -Wall -Wextra -Iinclude -Icore -Iaddons/gravity     tests/test_analytical_upgrade.c core/*.c addons/gravity/*.c -lm     -Wl,--wrap=malloc -Wl,--wrap=calloc -Wl,--wrap=realloc -Wl,--wrap=free     -o build/upgrade_test && ./build/upgrade_test
```

`--wrap` 只作用于我们目标文件里的引用，msvcrt 内部调用拦不到——正好，只算引擎的账。
进程启动阶段（stdio 等在首次 printf 时）会有 2 块 / 83 字节的常驻分配，
所以账本取基线后比对增量，绝对值也一并打印。

UBSan：这套 MinGW **不带 libubsan 运行时**（`-lubsan` 不存在，clang 也没装），
所以用 GCC 的免运行时模式——检查照样全部插入，命中时直接 `ud2` 陷阱而不是调
`__ubsan_handle_*`：

```bash
gcc -O1 -g -std=c11 -fsanitize=undefined -fsanitize-undefined-trap-on-error     -fno-omit-frame-pointer -Iinclude -Icore -Iaddons/gravity     tests/<任意一个测试>.c core/*.c addons/gravity/*.c -lm -o build/ub_test && ./build/ub_test
```

退出码 0 = 全流程无未定义行为；任何 UB（有符号溢出、越界、除零、空指针、对齐、
`object-size`、`pointer-overflow`…）会直接 Illegal instruction。
可用 `objdump -d binary | grep -c ud2` 确认检查真的编进去了
（普通 -O1 构建是 0，UBSan 构建实测 2843 条）。

## 极限吞吐量压测

```bash
# 默认容量（1024 刚体）
gcc -O2 -std=c11 -Iinclude -Icore -Iaddons/gravity tests/pcore_bench.c core/*.c addons/gravity/*.c -lm -o build/bench && ./build/bench

# 把容量调到 4096 才能摸到 60/30/15 FPS 临界点（只影响这次编译）
gcc -O2 -std=c11 -DPCORE_MAX_BODIES=4096 -Iinclude -Icore -Iaddons/gravity tests/pcore_bench.c core/*.c addons/gravity/*.c -lm -o build/bench && ./build/bench

# 扩展 A/B：原基准场景 vs 同规模重负载（解析地形 + 4 个力场 + 20000 条射线/帧）
./build/bench --ext --n 2000 --frames 60 --rays 20000

# 一核四翼综合压测：500 带电/磁矩刚体（em）+ 200 束多弹射激光（optics）
gcc -O2 -std=c11 -DPCORE_MAX_BODIES=4096 -Iinclude -Icore     -Iaddons/gravity -Iaddons/em -Iaddons/optics     tests/pcore_bench.c core/*.c addons/gravity/*.c addons/em/*.c addons/optics/*.c -lm     -o build/bench && ./build/bench --wings --n 500 --frames 20 --beams 200
```

`--ext` 输出三段：

1. **A/B 帧耗时表**——(A) 原纯刚体场景、(B) 只算步进、(A)/(B) 各自只算射线批次、(B) 合计；
   附差值/倍率/百分比，以及两边各自命中体数/流形数/岛数/入睡数（证明场景确实是"同等规模且活着"）。
2. **七阶段 µs + 占比表**——两个场景各一份，直接标出 `<== hotspot`。
3. **一句免责声明**——七阶段只覆盖 `pcore_world_step`，射线批次在它之外，所以单独按 µs/ray 报，
   否则它会从表里凭空消失。

`PCORE_MAX_BODIES` 现在是可覆盖的；`pcore_bench` 用七阶段剖析（`pcore_sdk_set_step_profiling`）
统计 gravity / integrate / broadphase / narrowphase / vel_solver / pos_solver / sleep 的微秒级耗时，
并给出 60/30/15 FPS 的最大承载刚体数。

## 物理轨迹自检（§5.4 零漂移标尺）

耗时、流形数、入睡数只能证明"没崩"，证明不了"物理是对的"。纯重构（拆函数、挪结构体、
去重）的验收标准是**逐位一致**，而逐位一致必须拿刚体状态本身比——所以有了这个探针。

```bash
gcc -O2 -std=c11 -Wall -Wextra tests/pcore_trajectory.c core/*.c addons/gravity/*.c \
    -Iinclude -Icore -Iaddons/gravity -lm -o build/traj.exe

./build/traj.exe                                                      # 人眼视图
./build/traj.exe --dump > /tmp/t.txt                                  # 全精度快照（%.17g）
./build/traj.exe --check tests/baselines/trajectory_baseline.txt       # 零漂移比对
```

三个场景（覆盖 §5.4 要求的三组）：

| 场景 | 配置 | 采样帧 | 审计要点 |
|---|---|---|---|
| `tower` | 20 层方块塔（0.3 + i·0.6，half 0.3），1000 步 / 14 迭代 | 1 / 60 / 300 / 600 / 1000 | y 单调趋近目标、\|x\|,\|z\| < 1 cm、20/20 入睡 |
| `spheres` | 15 球金字塔从 5 m 落下，四壁兜住，900 步 | 每 30 帧 | 冲量朝分离方向、总机械能单调下降、15/15 入睡 |
| `chain` | 8 节球铰链（顶部静态盒），600 步 / 14 迭代 | 每 50 帧 | 段长拉伸 < 8% 且不随时间增长、无横向甩摆 |

人眼视图每帧打印 `pos / |mom| / mom 方向 / |ω| / manifold_count / sleeping`，
外加该帧的 `KE / PE / E`（用来区分"能量注入"与"堆在塌"：KE 上升而 PE 同步下降是物理的）。

`--check` 的输出是 `ZERO-DRIFT PASS（逐位一致）` 或首个不一致的行号 + 全量最大数值偏差。
**判定是逐位相等**：任何一位变了都会报 FAIL，所以刻意改变物理的提交必须先改基线并在提交信息里点名。

两个坑（都踩过）：

- **采样要按 id 表，不能按 `bodies[0..n-1]`**。场景里的静态墙/静态锚点排在前面，
  按槽位采样会把墙当成被审计的刚体，还会漏掉真正的球。
- **球堆必须给四壁**。`medium_density = 0` 且没有滚动阻力时，球在平面上是纯滚动，
  摩擦不耗能——物理上它们会永远滚下去，永远不得睡，"逐个入睡"这条根本验不了。
