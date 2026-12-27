#ifndef PCORE_CONFIG_H
#define PCORE_CONFIG_H

/* 引擎全局配置：物理阈值 / 积分切换 / 求解器阻尼与容差。
   各 .c 不再自带魔法数字，调参只改这里。
   单位：长度 m、质量 kg、时间 s、角度 rad；(无量纲) 表示比例系数。 */

#define PCORE_PI 3.14159265358979323846
#define PCORE_EPSILON 1e-12      /* 通用除法保护（m 或无量纲，视上下文） */
#define PCORE_GEOM_EPS 1e-12     /* 几何退化判定：长度 m */
#define PCORE_MATH_EPS 1e-12     /* pcore_math.h 里向量退化判定 */
#define PCORE_MIN_DIST_EPS 1e-9  /* 距离/方向的最小模长 m */
#define PCORE_INVALID_INDEX (-1)
#define PCORE_INVALID_PROP (-1.0)  /* 配对表未设置标记 (无量纲) */
#define PCORE_ALL_BITS_MASK 0xFFFFFFFFu
#define PCORE_TRI_INDICES 3
#define PCORE_AXIS_ALIGN_THRESH 0.7 /* 构造参考轴时的平行判定 (无量纲) */
#define PCORE_AABB_MARGIN 0.005        /* 包围盒外扩，防漏检 m */
/* DBVT 的胖包围盒外扩量：刚体真实 AABB 只要还在胖盒里就不重插，
   静止/微动的刚体因此零树重构开销。太小会频繁重插，太大会让查询多走几层。 */
#define PCORE_DBVT_FAT_MARGIN 0.05
#define PCORE_SLEEP_LIN_VEL_THRESH 0.05 /* 入睡线速度阈值 m/s */
#define PCORE_SLEEP_ANG_VEL_THRESH 0.05 /* 入睡角速度阈值 rad/s */
#define PCORE_SLEEP_TIME_THRESH 0.5     /* 连续低速多久后入睡 s */
#define PCORE_FORCE_WAKE_EPS_SQ 1e-8    /* 外力/力矩唤醒阈值 (N)^2 或 (N·m)^2 */
#define PCORE_MIN_SOLVER_ITERS 1        /* 速度求解最少迭代次数 */
#define PCORE_CONTACT_POS_SLOP 0.002      /* 位置纠偏死区，避免抖动 m */
#define PCORE_CONTACT_BAUMGARTE_BETA 0.45 /* 位置纠偏比例 (无量纲) */
/* 单点曲率接触（球/胶囊/尖角，point_count == 1）的专用死区与增益。
   为什么不能直接改全局 slop：2 mm 死区是 20 层盒子塔防抖的标定基准（面接触会互锁）；
   但球-球这种点接触不一样——2.8 mm 残余穿透经球面几何放大后，每对球能横向错开
   sqrt(2·d·pen) = 4.6 cm 而接触不断，一串球就能当刚性斜杆用（§5.4 的糖葫芦现象）。
   实测：20 层塔与链条的流形全是 4 点面接触，这条规则对它们一条都不命中。 */
#define PCORE_CONTACT_POS_SLOP_POINT_REL 0.1 /* 单点接触死区 = 0.1 * 面接触死区 (无量纲) */
#define PCORE_CONTACT_POS_SLOP_POINT (PCORE_CONTACT_POS_SLOP * PCORE_CONTACT_POS_SLOP_POINT_REL) /* 0.2 mm */
#ifndef PCORE_POSITION_BETA_POINT
#define PCORE_POSITION_BETA_POINT 0.45 /* 单点接触的纠偏增益（收敛更快，仍 < 1 不发散） */
#endif
/* 睡眠接地审计：有睡眠体时每隔这么多帧做一次有根支撑巡检（应对底层纯滑脱） */
#ifndef PCORE_SLEEP_AUDIT_INTERVAL
#define PCORE_SLEEP_AUDIT_INTERVAL 15
#endif
#ifndef PCORE_POSITION_ITERATIONS
#define PCORE_POSITION_ITERATIONS 8       /* Split Impulse 的伪速度迭代轮数 */
#endif
#ifndef PCORE_POSITION_MAX_CORRECTION
#define PCORE_POSITION_MAX_CORRECTION 0.02 /* 单步最多推开的穿透量，防一次弹飞 m */
#endif
#ifndef PCORE_POSITION_BETA
#define PCORE_POSITION_BETA 0.25          /* 伪速度法的纠偏比例 */
#endif
/* 冲击传播遍数按岛的最大拓扑层数自适应：
   max_layer <= PCORE_ISLAND_DEEP_LAYER 的浅岛只做 PCORE_SHOCK_PASSES_MIN 遍（保住吞吐），
   高层堆叠岛提升到 min(PCORE_SHOCK_PASSES_MAX, max_layer / 2) 遍（保住 20 层塔）。 */
#ifndef PCORE_SHOCK_PASSES_MAX
#define PCORE_SHOCK_PASSES_MAX 8 /* 冲击传播遍数上限：实测 20 层塔需要 8 遍 */
#endif
#ifndef PCORE_SHOCK_PASSES_MIN
#define PCORE_SHOCK_PASSES_MIN 2 /* 浅岛只做 2 遍（恢复极速吞吐） */
#endif
#ifndef PCORE_ISLAND_DEEP_LAYER
#define PCORE_ISLAND_DEEP_LAYER 4 /* 超过这个拓扑层数才算高层堆叠岛 */
#endif
#ifndef PCORE_ISLAND_SMALL_BODIES
#define PCORE_ISLAND_SMALL_BODIES 3 /* 刚体数 <= 该值的岛降低速度迭代次数 */
#endif
#ifndef PCORE_ISLAND_SMALL_ITERS
/* 实测：5 次会让 7 号复合体场景（三个旋转哑铃互撞）把哑铃弹到 5.67 m（基线 2.5 m 以内），
   6 次起与基线行为一致。小岛本来流形就少，6 次已能拿到 25% 的节省，不必担风险。 */
#define PCORE_ISLAND_SMALL_ITERS 6 /* 小岛使用的速度迭代次数 */
#endif
/* 窄相分离轴缓存：独立开放寻址表，容量取 2 的幂，键是刚体对（升序） */
#define PCORE_SEP_CACHE_BUCKETS (1u << 14)
#define PCORE_SEP_CACHE_PROBE 8 /* 线性探测上限，满了就抢最老的槽位 */
/* ---------- 按岛残差早退（阶段 B） ----------
   三重门禁：最低轮数 + 连续安静轮数 + 无显著残留穿透。
   阈值由五场景联合标定（见 HANDOFF 与提交信息），改动前必须重跑那五组。 */
/* ---------- 法向 2×2 块求解（LCP 4 分支闭式） ----------
   det(K) = K00·K11 - K01²。下面两条是**相对**判据（无量纲）：
   - DET_REL：det 相对 K00·K11 的下限，低于它认为两点几乎重合/矩阵奇异；
   - COND_MAX：条件数保护，K00²（或 K11²）超过 det 的这么多倍就认为病态。
   两个都过不去就退回逐点 1D PGS，宁可慢一点也不产生 NaN 或破坏冲击传播标定。 */
#ifndef PCORE_BLOCK_LCP_DET_REL
#define PCORE_BLOCK_LCP_DET_REL 1e-8
#endif
#ifndef PCORE_BLOCK_LCP_COND_MAX
#define PCORE_BLOCK_LCP_COND_MAX 1000.0
#endif

#ifndef PCORE_SOLVER_EARLY_EXIT_EPS
/* 单轮冲量修正残差阈值（动量单位 kg·m/s）。五场景联合标定结果：
   1e-5 / 1e-4：护栏全绿，但几乎不触发（承重接触每轮仍要修正 ~1e-2）；
   3e-3：链条拉长仍 5.0%、20 层塔 20/20、布娃娃不变 —— 合法上限，取它；
   1e-2：链条 5.1%（触及 5.0% 红线，弃）；
   3e-2：链条 8.6%（明显退化，弃）。 */
#define PCORE_SOLVER_EARLY_EXIT_EPS 3e-3
#endif
#ifndef PCORE_SOLVER_EARLY_EXIT_MIN_ITER
#define PCORE_SOLVER_EARLY_EXIT_MIN_ITER 2 /* 至少跑满这么多轮才允许判收敛 */
#endif
#ifndef PCORE_SOLVER_EARLY_EXIT_QUIET
#define PCORE_SOLVER_EARLY_EXIT_QUIET 2 /* 连续这么多轮安静才算收敛 */
#endif
#ifndef PCORE_SOLVER_EARLY_EXIT_PEN_MULT
/* 残留穿透门禁 = 该系数 * PCORE_CONTACT_POS_SLOP：
   有深穿透的岛必须先让位置求解有机会动手，不许提前退。 */
#define PCORE_SOLVER_EARLY_EXIT_PEN_MULT 1.5
#endif
#ifndef PCORE_SOLVER_EARLY_EXIT_EPS_DRIVE
/* 带软弹簧或活跃电机的岛用更严的阈值（驱动约束的残差衰减更慢） */
#define PCORE_SOLVER_EARLY_EXIT_EPS_DRIVE 0.25
#endif
#define PCORE_WARM_START_FACTOR 0.85      /* 跨帧热启动冲量保留比例 (无量纲) */
#define PCORE_WARM_MATCH_DIST 0.04        /* 热启动接触点匹配距离 m */
#define PCORE_RESTITUTION_SLOP_G_MULT 2.0 /* 弹性阈值 = 该系数 * |g| * dt m/s */
#ifndef PCORE_RESTITUTION_SLOP_MIN
/* 弹性阈值下限 m/s：gravity == 0（太空 / 纯中心引力场）时上面那项会归零，
   微小接近速度会一直触发恢复系数，物体在接触面上无限微弹。 */
#define PCORE_RESTITUTION_SLOP_MIN 0.05
#endif
#define PCORE_MANIFOLD_CAP_MULT 4         /* 流形容量 = 该倍数 * 刚体数 */
#define PCORE_PERSIST_BREAK_DIST 0.04 /* 接触点失效距离：法向分离或切向滑移超过它 m */
#define PCORE_PERSIST_MATCH_DIST 0.02 /* 新旧接触点合并的匹配半径 m */
#define PCORE_MANIFOLD_POOL_MULT 4    /* 持久流形池容量 = 该倍数 * 刚体数 */
#define PCORE_MANIFOLD_HASH_MULT 2    /* 哈希桶数 = 该倍数 * 池容量（开放寻址需留余量） */
#define PCORE_MANIFOLD_POOL_CAP (PCORE_MAX_BODIES * PCORE_MANIFOLD_POOL_MULT)
#define PCORE_MANIFOLD_HASH_BUCKETS (PCORE_MANIFOLD_POOL_CAP * PCORE_MANIFOLD_HASH_MULT)
#define PCORE_MAX_MANIFOLD_POINTS_DEFAULT 4
#define PCORE_SAT_FACE_BIAS 0.995       /* 面轴优先偏置 (无量纲) */
#define PCORE_BOX_CLIP_DEPTH_SLOP 0.01  /* 裁剪时允许的面外深度容差 m */
#define PCORE_BOX_CLIP_EXTENT_SLOP 0.02 /* 裁剪时允许的面内范围容差 m */
#define PCORE_CCD_CONTACT_BIAS 0.01 /* 扫掠钳位留出的接触余量 m */
#define PCORE_CONVEX_FACET_MAX_VERTS 24 /* 超过此顶点数不建拓扑，射线走 GJK 回退 */
#define PCORE_CONVEX_FACET_MAX 128      /* 面/棱/平面表容量 */
#define PCORE_CONVEX_PLANE_DEDUP_DOT 1e-6 /* 半空间平面按法线去重 (无量纲) */
#define PCORE_GJK_MAX_ITERS 48
#define PCORE_EPA_MAX_ITERS 48
#define PCORE_EPA_MAX_FACES 128
#define PCORE_EPA_TOLERANCE_MIN 1e-9     /* EPA 收敛容差下限 m */
#define PCORE_EPA_TOLERANCE_REL 1e-6     /* EPA 相对容差 = 系数 * 特征尺度 (无量纲) */
#define PCORE_EPA_PEN_FLOOR_REL 0.01     /* 退化穿透下限 = 系数 * 特征尺度 (无量纲) */
#define PCORE_EPA_PEN_FLOOR_MAX 1e-3     /* 退化穿透下限封顶 m */
/* EPA 内部的两个去重阈值原来写死成长度平方的绝对值（1e-6 / 1e-8），
   等价于"1 mm / 0.1 mm 以内算同一点"——这对毫米级几何体是灾难（会把整个单形判成重复点），
   对 10 m 大物体又偏紧。改成按特征尺度缩放，单位：无量纲（乘 char_scale 后才是 m）。 */
#define PCORE_EPA_DUP_REL 1e-3  /* 单形重复顶点距离 = 系数 * 特征尺度 */
#define PCORE_EPA_EDGE_REL 1e-4 /* 松散边配对距离 = 系数 * 特征尺度 */
/* 退化回退法线的候选轴预算：世界六轴 + 质心连线 + 两侧的凸包面法线 */
#define PCORE_EPA_FALLBACK_MAX_AXES 64
#define PCORE_CHAR_SCALE_MIN 1e-6        /* 特征尺度下限 m */
#define PCORE_HULL_RAY_MARCH_STEPS 32
#define PCORE_HULL_RAY_BISECT_STEPS 20
#define PCORE_HULL_RAY_FD_REL 1e-3 /* 横向差分步长 = 系数 * AABB 对角线 (无量纲) */
/* 薄片凸包的 AABB 弦长可以远大于板厚（一片 2 m × 2 m × 2 mm 的板转 45°，
   竖直射线的 AABB 弦长 1.42 m，壳层却只有 2.8 mm）。固定 32 步会把壳层整段跳过去，
   所以采样步数按"弦长 / 局部最小半尺寸（板厚）"自适应：至少 STEPS 步，最多 MAX 步。 */
#ifndef PCORE_HULL_RAY_MARCH_FEATURE_FRAC
#define PCORE_HULL_RAY_MARCH_FEATURE_FRAC 0.5  /* 采样间距上限 = 系数 * 局部最小半尺寸 (无量纲) */
#define PCORE_HULL_RAY_MARCH_STEPS_MAX 1024   /* 自适应采样步数上限（防病态输入爆时间） */
#endif /* PCORE_HULL_RAY_MARCH_FEATURE_FRAC */
/* 二分终止：固定 20 次迭代时精度天花板 = 弦长/2^20（2 m 弦长只到 2 µm），
   达不到"解析分支对齐到 1e-9"的验收要求，所以改成"迭代上限 + 长度容差提前退出"。 */
#ifndef PCORE_HULL_RAY_BISECT_TOL
#define PCORE_HULL_RAY_BISECT_TOL 1e-10 /* 二分区间终止宽度 m */
#define PCORE_HULL_RAY_BISECT_STEPS_MAX 128
#endif /* PCORE_HULL_RAY_BISECT_TOL */
#define PCORE_QUAT_TINY_SQ 1e-16 /* 旋转矢量转四元数的泰勒分支阈值 rad^2 */
#define PCORE_QUAT_TAYLOR_Y2 8.0 /* cos 展开系数：1 - θ²/8 */
#define PCORE_QUAT_TAYLOR_S2 48.0 /* sin/θ 展开系数：1/2 - θ²/48 */
#define PCORE_MIN_DRAG_COEFF 1e-8 /* 阻力系数夹底；低于此值走无阻力精确分支 */
/* 二次风阻闭式解的两个判据（单位见注释）：
   - MIN_DRAG_EPS：动量/外力的"可忽略"阈值，低于它就不必算方向（kg·m/s）
   - QUAD_DRAG_LINEAR_REL：cd1 相对 cd2·|v| 的可用上限，超过它说明线性项不可忽略，
     闭式解不再适用，退回瞬时 k_eff 的指数解（无量纲） */
#define PCORE_MIN_DRAG_EPS 1e-12
#define PCORE_QUAD_DRAG_LINEAR_REL 1e-6
#define PCORE_SPHERE_INERTIA_FACTOR 0.4    /* 实心球 I = 2/5 m r² */
#define PCORE_SPHERE_INV_FACTOR 2.5        /* 逆惯量 = 2.5 / (m r²) */
#define PCORE_BOX_INERTIA_FACTOR 3.0       /* 盒 I = m(h²+h²)/3 */
#define PCORE_CAPSULE_HEMI_VOL 1.3333333333333333 /* 半球体积系数 4/3 */
#define PCORE_CAPSULE_CYL_AXIAL 0.5        /* 圆柱轴向惯量系数 1/2 */
#define PCORE_CAPSULE_SPH_FACTOR 0.4       /* 球/半球惯量系数 2/5 */
#define PCORE_CAPSULE_CYL_TRANS_R 3.0
#define PCORE_CAPSULE_CYL_TRANS_H 4.0
#define PCORE_CAPSULE_CYL_TRANS_DENOM 12.0
#define PCORE_CAPSULE_HEMI_COM 0.75        /* 半球质心偏移系数 3/4 */
#define PCORE_JOINT_POS_BETA 0.35        /* 平移/轴向纠偏比例 (无量纲) */
#define PCORE_JOINT_SLIDER_ROT_BETA 0.25 /* 滑块双体旋转纠偏比例 (无量纲) */
#define PCORE_JOINT_MIN_DT 1e-12         /* 关节求解的最小步长 s */
/* 关节求解器里"有效质量倒数/惯量项太小 -> 该方向约束没意义"的统一判据。
   单位：(kg^-1) 或 (kg·m²)^-1，看上下文；它们都只是除法保护，不是物理阈值。 */
#define PCORE_JOINT_INV_MASS_EPS 1e-12
/* 关节轴/参考轴退化判定（无量纲）：叉乘长度低于它就认为两轴共线 */
#define PCORE_JOINT_AXIS_EPS 1e-9
/* 关节限位的温和偏置（Baumgarte on velocity level）：
   越界深度超过死区后才给一个**单向**回推速度，避免"高速撞限位 -> 硬掰 -> 弹回 -> 再撞"
   的极限环。死区吃掉数值抖动，系数 < 1 保证不把限位当墙弹。 */
#define PCORE_JOINT_LIMIT_SLOP 0.002   /* 限位死区：线性 m / 角度 rad */
#define PCORE_JOINT_LIMIT_BETA 0.2     /* 限位回推比例 (无量纲，< 1) */
#define PCORE_MESH_TRI_PAD 0.01 /* 网格包围盒/三角形 AABB 外扩 m */
#define PCORE_BVH_LEAF_SIZE 4      /* 叶子最多容纳的三角形数 */
#define PCORE_BVH_MAX_DEPTH 32     /* 建树深度上限，防病态输入退化成链表 */
#define PCORE_BVH_MIN_EXTENT 1e-9  /* 质心跨度低于此值不再切分 m */
#define PCORE_BVH_STACK_SIZE 64    /* 遍历用的固定栈深度，零动态分配 */
#define PCORE_FORCE_EPS_SQ 1e-8 /* 施力唤醒阈值 (N)^2 */

#endif
