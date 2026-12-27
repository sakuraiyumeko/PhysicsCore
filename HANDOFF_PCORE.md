# PCORE 交接文档（Handoff）

> **基线提交：`9b5078d`**（睡眠接地审计 + 单点曲率接触紧死区）。
> 在此之前的链：`5a74af7`（列场景探针）、`6132f27`（凸包射线语义 + 自适应步进 + EPA 去重/回退）。
> 在此之前的链：`6b5729a`（§5.4 轨迹探针 + 逐位基线）、`5708b4f`（流形压实短路）、`7e0856f`（真实 bug 组 9 项）。
> **状态**：单核性能攻坚四阶段（1→4.2→A→B）全部完成；真实 bug 组已落地；
> **提交 1（Cyrus-Beck 射线语义）与提交 2'（睡眠接地审计 + 单点紧死区）已完成**。
> 下一轮从 §4 的 **提交 2**（拆 `pcore_world_step`）开始。
> 本文件只描述**已实测**的现状、负面经验与剩余工作，不含未验证结论。

---

## 0. 新对话开工前必读（3 条）

1. **先跑 §5.1 的六套回归 + §5.4 物理轨迹自检**，确认基线绿且轨迹符合物理直觉，再动手改。
   `test_analytical_upgrade` 现在是 **78 项**（不是 42 / 57 / 60 / 66 / 74）。
   轨迹自检一条命令：`./build/traj.exe --check tests/baselines/trajectory_baseline.txt`，
   期望 `ZERO-DRIFT PASS（逐位一致）`。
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
六套测试 -O2：      test_analytical_upgrade 78 项全绿；其余五套 0 失败
-O3 -march=native： 六套同样全绿、零告警
内存账本（--wrap）：alloc == free，净字节 0，未知释放 0
UBSan trap 全套：   6/6 exit=0（**命令必须带 -Wl,--wrap=...**，见 §5.2 的坑）
全量 CMake 构建：   零错误零告警（-Wall -Wextra），SDK + base + 5 插件全过
引擎内 printf：     0
20 层塔：           1000 步 / 14 迭代 / 20-20 入睡（轨迹与 6132f27 逐位一致）
物理轨迹：          与 6b5729a 基线逐位一致（731 行）
```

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

## 4. 未完成任务与下一轮执行顺序（**一次一个小提交，全部逐位一致除非注明**）

### ~~提交 1：Cyrus-Beck 射线距离语义~~ —— **已完成（`6132f27`）**

实测记录，后续别再重新发现一遍：

| 改动 | 反向验证（撤掉必须红） |
|---|---|
| `*out_t = t_cb`（原为 `t_cb / dir_len`） | REV：恢复 `/dir_len` → 2 项红（解析 t 从 9 变 3） |
| 采样步数按「弦长 / 局部最小半尺寸」自适应（32…1024）+ 二分按 1e-10 容差退出 | REV：恢复固定 32 步 → 薄板采样直接 `t=-1`（完全没打中）；恢复固定 20 次二分 → 2 项红（偏差 1.58e-08） |
| EPA 去重阈值 1e-6/1e-8 → `1e-3/1e-4 × char_scale` 再平方 | **REV 未变红**：它修的是「EPA 会失败」，而新的 MTV 回退已经把失败兜住，两种阈值下可观测结果一样 |
| EPA 退化回退法线：质心连线 → 候选轴取最浅重叠（MTV） | REV：恢复质心连线 → 1 项红（法线 y=0.8321 而不是 1.0） |

三个容易踩的坑：

- **这个 bug 在公开 API 上隐身**：`pcore_world_raycast` 总是先归一化 `dir` 再往下传，
  所以「非单位 dir 返回世界距离」的老用例一直绿。要抓它必须直接打 `pcore_convex_raycast`。
- **薄板用例要注意采样相位**：板子居中时，偶数步采样恰好有一根落在弦中点 = 板面中心，
  固定 32 步会「碰巧命中」而看不出差别；射线必须横向偏开（本用例偏 0.3 m）。
- **`out_n` 不能给 NULL**：`pcore_convex_raycast` 会无条件写 `*out_n`，传 NULL 直接段错误，
  而且崩溃发生在很久之后（stdio 缓冲一丢，看到的输出会完全对不上崩溃点）。

### ~~提交 2'：睡眠接地审计 + 单点曲率接触紧死区~~ —— **已完成（`9b5078d`）**

插队提交（原计划里没有），起因是实机截图 + §5.4 探针：一串球在底球被抽走后悬空 5 秒。

| 改动 | 反向验证 |
|---|---|
| `build_sleep_support()`：从静态刚体/平面出发沿**流形 + 关节**做有根 BFS，不接地不许睡；睡着的悬空分量当帧唤醒并清零 `acc_jn/acc_jt1/acc_jt2` | 关掉 `sleep_support_wake` → 唤醒断言红（0/3 醒、y 不变） |
| 单点流形（`point_count == 1`）死区 0.2 mm / 增益 0.45；多点面接触仍 2 mm / 0.25 | 撤掉单点死区 → 穿透 2.474 mm 红；只撤 β → 1.053 mm 红 |
| 关节也算接地根 | 撤掉关节 BFS → 吊摆 `rooted` 1→0 红 |

实测：球-球静置穿透 2.68~2.82 mm → **0.65~0.67 mm**；`tower` 105 行 / `chain` 130 行轨迹**逐位一致**。

**踩过的坑（写下来免得重犯）**：
1. 睡眠门禁第一版写成"本帧没审计过就不放行入睡"，结果死锁：审计不跑 → `sleep_rooted` 陈旧 →
   复位计时器 → 永远 `near_sleep` 不到 → 审计永不跑。20 层塔从 20/20 入睡掉到 0/20。
   正确写法是**只在"本帧审计过"时采信 `sleep_rooted`**，其余情况照旧放行（靠 `near_sleep` 保证
   真要入睡的帧一定审计过）。
2. **"球-球静置穿透 < 0.3 mm" 是做不到的**：稳态穿透 ≈ 死区 + ½g·dt²，dt=1/120 时
   ½g·dt² = 0.34 mm 已经是地板（实测 0.65~0.67 mm）。再往下只能改积分顺序或减 dt。
3. 球柱倾斜阶段仍由**摩擦**主导，不是穿透：μ 压到 0.05 时第 100 帧 KE 4.27 J（μ=0.7 时 1.99 J）。
   也就是说想让球柱"立刻散架"必须动 μ 或加滚阻（方案 B/C），方案 A 只负责把 4.6 cm 的
   虚假套筒余量砍到 2.2 cm。

### 提交 2：§3 拆分 `pcore_world_step` + `PCoreWorld` 子结构体分组
拆成 `step_integrate / step_broadphase / step_narrowphase / step_build_islands /
step_solve_velocity / step_solve_position / step_update_sleep`，执行顺序 100% 等价。
再把高度内聚状态分组为 `PCoreContactPool` / `PCoreIslandSolver` / `PCoreBroadphaseSAP`
**值成员**内嵌（零额外访存、单次整块分配）。
验收：74 项全绿 + **轨迹基线逐位一致**（`traj.exe --check`）+ 流形数逐规模一致 + 整帧耗时不变（±3%）。

### 提交 3：§1.3 内核纯化
剥离 `PCoreWorld.debug_edges` 与内核对 `pcore_debug_draw` 的反向依赖；
消除 `pcore_sdk.c` 里 `(PCoreWorld *)w` 去 const 强转；保持 `PCoreRenderPart` 向后兼容。
建议做法：棱表改为**无状态纯外部辅助**（调用方给缓冲区），世界结构体不持有任何渲染数据。
验收：`pcore_scene_smoke` 的 `render_parts_sanity`（含复合体凸包部件）全绿 +
账本净字节 0（棱表不再由世界分配器持有）。

### 提交 4：§2.2 复合体与凸包/EPA 边界
`PCoreCompoundChild.local_rot`（默认单位四元数，`create_compound_shape` 签名不变，
另给 `_ex`）；`make_child_world_body` / 射线 / 重叠查询正确合成
`pcore_quat_mul(parent->rot, ch->local_rot)`；`inertia_compound` 先按 `local_rot`
把子形状局部惯量张量转到父坐标系再叠加平行轴定理。
顺带：复合体-平面 4 点剪枝（走 `pcore_pair_select_points`）、
EPA 硬编码 `1e-6/1e-8` 改 `char_scale²` 自适应、`convex_ray_march` 步数按
AABB 穿越距离自适应、EPA 退化法线（扁平凸包不能只用质心连线）。
验收：新增「复合体旋转惯量」「毫米级微小凸包 EPA」「扁平凸包不弹飞」三项；
注意**会改物理轨迹**，需声明并重标定 §5.4 的轨迹自检。

### 提交 5：§3 去重收口 + §2.3 剩余关节 + §4 严格验证
`pcore_mesh.c` 单三角形逻辑合并（省 ~200 行）、`eval_joint_frame` 抽公共前导、
`AX_X/AX_Y/AX_Z/AX_DIM` 收口、`build_axis_tangents` 删除、魔法数字进 `pcore_config.h`
（带物理单位注释）、删僵尸字段 `hinge/slider.acc_ang_j`、`pcore_single_quat_axes` 提升为
`pcore_math.h` 内联、`pcore_pair_select_points` 下沉（让 `pcore_convex.c` 不再 include
`pcore_pair.h`）、`s_proj` 参数化解 `pcore_single.c → pcore_shape.h` 依赖。
§2.3 剩余：静态刚体锚点必须过旋转变换（力臂仍为 0）、单端滑块三轴全锁、
`PCoreJoint.collide_connected`（默认 false）替换宽相硬编码跳过、限位加温和
Baumgarte 偏置。
验证：`-Wall -Wextra -Wpedantic -O3 -fno-math-errno` 零警告 + UBSan trap 全套 + `--wrap`。

### 上游还欠的（不在本轮 5 个提交内，按需插入）
- `sep_cache` 在「检测判否」时也记轴（§3.3，预估窄相 −8%，逐位一致）
- 凸包邻接表爬山（本场景 6 顶点凸包只值 −1.5%，**建议不做**）
- box-box `R_ab/AbsR` 重写（实测只值 −0.7% 窄相，**建议不做**）
- `convex/mesh` AABB 紧致化（会改宽相顺序 = 破逐位一致，需单独 A/B 决策）

---

## 5. 验收规范（每次开工前 + 收尾后都必须跑）

### 5.1 六套回归
```bash
export PATH="/d/Support Library/MinGW/MinGW/ucrt64/bin:$PATH"
for t in test_analytical_upgrade pcore_shape_probe pcore_gjk_sat_fuzz \
         pcore_scene_smoke pcore_gravity pcore_integrator; do
  W=""; [ "$t" = "test_analytical_upgrade" ] && \
    W="-Wl,--wrap=malloc -Wl,--wrap=calloc -Wl,--wrap=realloc -Wl,--wrap=free"
  gcc -O2 -std=c11 -Wall -Wextra tests/$t.c sdk/pcore/*.c -Iinclude -Isdk/pcore -lm $W \
      -o build/$t.exe && ./build/$t.exe | tail -2
done
```

### 5.2 UBSan trap 全套
```bash
mkdir -p build/ubsan
for t in test_analytical_upgrade pcore_shape_probe pcore_gjk_sat_fuzz \
         pcore_scene_smoke pcore_gravity pcore_integrator; do
  # test_analytical_upgrade 自己定义 __wrap_malloc/calloc/realloc/free，
  # 漏传 --wrap 会 undefined reference to __real_malloc（exit=127），别当成 UBSan 挂了
  W=""; [ "$t" = "test_analytical_upgrade" ] && \
    W="-Wl,--wrap=malloc -Wl,--wrap=calloc -Wl,--wrap=realloc -Wl,--wrap=free"
  gcc -O1 -g -std=c11 -fsanitize=undefined -fsanitize-undefined-trap-on-error \
      -Iinclude -Isdk/pcore tests/$t.c sdk/pcore/*.c -lm $W -o build/ubsan/$t.exe && ./build/ubsan/$t.exe
  echo "$t exit=$?"
done
```

### 5.3 基准（**必须同 `--frames`、≥4 轮交叉取中位数**）
```bash
gcc -O2 -std=c11 -DPCORE_MAX_BODIES=4096 tests/pcore_bench.c sdk/pcore/*.c \
    -Iinclude -Isdk/pcore -lm -o build/bench.exe
./build/bench.exe --n 1000 1500 2000 3000 4000 --frames 200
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
