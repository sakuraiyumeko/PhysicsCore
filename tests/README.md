# pcore 验证脚本

这两个程序不参与 CMake 构建（CMake 只 glob `sdk/`、`base/`、`plugins/`），
直接用 gcc 编译即可，编译时会把 sdk 源码一起编进去，不需要 DLL。

在仓库根目录执行：

```bash
gcc -std=c11 -O2 tests/pcore_shape_probe.c sdk/pcore/*.c -Iinclude -Isdk/pcore -lm -o build/probe.exe && ./build/probe.exe
gcc -std=c11 -O2 tests/pcore_gjk_sat_fuzz.c  sdk/pcore/*.c -Iinclude -Isdk/pcore -lm -o build/fuzz.exe  && ./build/fuzz.exe
gcc -std=c11 -O2 tests/pcore_scene_smoke.c  sdk/pcore/*.c -Iinclude -Isdk/pcore -lm -o build/smoke.exe && ./build/smoke.exe
gcc -std=c11 -O2 tests/pcore_gravity.c      sdk/pcore/*.c -Iinclude -Isdk/pcore -lm -o build/grav.exe  && ./build/grav.exe
gcc -std=c11 -O2 tests/pcore_integrator.c   sdk/pcore/*.c -Iinclude -Isdk/pcore -lm -o build/inter.exe && ./build/inter.exe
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

新增形状类型或改动碰撞分发时，两个都要跑。

## 内存账本（--wrap）与 UBSan

验收套件自带堆内存账本：用链接器 `--wrap` 拦下引擎自己的 malloc/calloc/realloc/free，
用静态指针登记表统计"活块/活字节"，结束时断言 分配次数 == 释放次数 且 净字节 == 0。

```bash
gcc -O2 -std=c11 -Wall -Wextra -Iinclude -Isdk/pcore     tests/test_analytical_upgrade.c sdk/pcore/*.c -lm     -Wl,--wrap=malloc -Wl,--wrap=calloc -Wl,--wrap=realloc -Wl,--wrap=free     -o build/upgrade_test && ./build/upgrade_test
```

`--wrap` 只作用于我们目标文件里的引用，msvcrt 内部调用拦不到——正好，只算引擎的账。
进程启动阶段（stdio 等在首次 printf 时）会有 2 块 / 83 字节的常驻分配，
所以账本取基线后比对增量，绝对值也一并打印。

UBSan：这套 MinGW **不带 libubsan 运行时**（`-lubsan` 不存在，clang 也没装），
所以用 GCC 的免运行时模式——检查照样全部插入，命中时直接 `ud2` 陷阱而不是调
`__ubsan_handle_*`：

```bash
gcc -O1 -g -std=c11 -fsanitize=undefined -fsanitize-undefined-trap-on-error     -fno-omit-frame-pointer -Iinclude -Isdk/pcore     tests/<任意一个测试>.c sdk/pcore/*.c -lm -o build/ub_test && ./build/ub_test
```

退出码 0 = 全流程无未定义行为；任何 UB（有符号溢出、越界、除零、空指针、对齐、
`object-size`、`pointer-overflow`…）会直接 Illegal instruction。
可用 `objdump -d binary | grep -c ud2` 确认检查真的编进去了
（普通 -O1 构建是 0，UBSan 构建实测 2843 条）。

## 极限吞吐量压测

```bash
# 默认容量（1024 刚体）
gcc -O2 -std=c11 -Iinclude -Isdk/pcore tests/pcore_bench.c sdk/pcore/*.c -lm -o build/bench && ./build/bench

# 把容量调到 4096 才能摸到 60/30/15 FPS 临界点（只影响这次编译）
gcc -O2 -std=c11 -DPCORE_MAX_BODIES=4096 -Iinclude -Isdk/pcore tests/pcore_bench.c sdk/pcore/*.c -lm -o build/bench && ./build/bench
```

`PCORE_MAX_BODIES` 现在是可覆盖的；`pcore_bench` 用七阶段剖析（`pcore_sdk_set_step_profiling`）
统计 gravity / integrate / broadphase / narrowphase / vel_solver / pos_solver / sleep 的微秒级耗时，
并给出 60/30/15 FPS 的最大承载刚体数。

## 物理轨迹自检（§5.4 零漂移标尺）

耗时、流形数、入睡数只能证明"没崩"，证明不了"物理是对的"。纯重构（拆函数、挪结构体、
去重）的验收标准是**逐位一致**，而逐位一致必须拿刚体状态本身比——所以有了这个探针。

```bash
gcc -O2 -std=c11 -Wall -Wextra tests/pcore_trajectory.c sdk/pcore/*.c \
    -Iinclude -Isdk/pcore -lm -o build/traj.exe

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
