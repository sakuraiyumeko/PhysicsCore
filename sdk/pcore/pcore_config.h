#ifndef PCORE_CONFIG_H

#define PCORE_CONFIG_H



/* ============================================================================

   引擎全局配置：所有物理阈值、积分切换界限、求解器阻尼与容差常数。

   各 .c 文件不再自带魔法数字，改行为时只改这里。



   单位约定：长度 m、质量 kg、时间 s、角度 rad。

   凡是标了 (无量纲) 的量都是比例/系数，乘在对应的物理量上。

   ============================================================================ */



/* ---------- 通用数值 ---------- */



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



/* ---------- 世界 / 睡眠 ---------- */



#define PCORE_AABB_MARGIN 0.005        /* 包围盒外扩，防漏检 m */

#define PCORE_SLEEP_LIN_VEL_THRESH 0.05 /* 入睡线速度阈值 m/s */

#define PCORE_SLEEP_ANG_VEL_THRESH 0.05 /* 入睡角速度阈值 rad/s */

#define PCORE_SLEEP_TIME_THRESH 0.5     /* 连续低速多久后入睡 s */

#define PCORE_FORCE_WAKE_EPS_SQ 1e-8    /* 外力/力矩唤醒阈值 (N)^2 或 (N·m)^2 */

#define PCORE_MIN_SOLVER_ITERS 1        /* 速度求解最少迭代次数 */



/* ---------- 接触求解 ---------- */



#define PCORE_CONTACT_POS_SLOP 0.002      /* 位置纠偏死区，避免抖动 m */

#define PCORE_CONTACT_BAUMGARTE_BETA 0.45 /* 位置纠偏比例 (无量纲) */

#ifndef PCORE_POSITION_ITERATIONS

#define PCORE_POSITION_ITERATIONS 8       /* Split Impulse 的伪速度迭代轮数 */

#endif

#ifndef PCORE_POSITION_MAX_CORRECTION

#define PCORE_POSITION_MAX_CORRECTION 0.02 /* 单步最多推开的穿透量，防一次弹飞 m */

#endif

#ifndef PCORE_POSITION_BETA

#define PCORE_POSITION_BETA 0.25          /* 伪速度法的纠偏比例 */

#endif

#define PCORE_WARM_START_FACTOR 0.85      /* 跨帧热启动冲量保留比例 (无量纲) */

#define PCORE_WARM_MATCH_DIST 0.04        /* 热启动接触点匹配距离 m */

#define PCORE_RESTITUTION_SLOP_G_MULT 2.0 /* 弹性阈值 = 该系数 * g * dt m/s */

#define PCORE_MANIFOLD_CAP_MULT 4         /* 流形容量 = 该倍数 * 刚体数 */

#define PCORE_PERSIST_BREAK_DIST 0.04 /* 接触点失效距离：法向分离或切向滑移超过它 m */

#define PCORE_PERSIST_MATCH_DIST 0.02 /* 新旧接触点合并的匹配半径 m */

#define PCORE_MANIFOLD_POOL_MULT 4    /* 持久流形池容量 = 该倍数 * 刚体数 */

#define PCORE_MANIFOLD_HASH_MULT 2    /* 哈希桶数 = 该倍数 * 池容量（开放寻址需留余量） */
#define PCORE_MANIFOLD_POOL_CAP (PCORE_MAX_BODIES * PCORE_MANIFOLD_POOL_MULT)
/* 桶数跟随池容量：默认 4096 池 → 8192 桶，必须是 2 的幂（掩码取模） */
#define PCORE_MANIFOLD_HASH_BUCKETS (PCORE_MANIFOLD_POOL_CAP * PCORE_MANIFOLD_HASH_MULT)

#define PCORE_MAX_MANIFOLD_POINTS_DEFAULT 4



/* ---------- 盒盒 SAT / 裁剪 ---------- */



#define PCORE_SAT_FACE_BIAS 0.995       /* 面轴优先偏置 (无量纲) */

#define PCORE_BOX_CLIP_DEPTH_SLOP 0.01  /* 裁剪时允许的面外深度容差 m */

#define PCORE_BOX_CLIP_EXTENT_SLOP 0.02 /* 裁剪时允许的面内范围容差 m */



/* ---------- CCD ---------- */



#define PCORE_CCD_CONTACT_BIAS 0.01 /* 扫掠钳位留出的接触余量 m */



/* ---------- 凸包 / GJK / EPA ---------- */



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

#define PCORE_EPA_FALLBACK_PEN 1e-3      /* EPA 失败时的保守穿透量 m */

#define PCORE_CHAR_SCALE_MIN 1e-6        /* 特征尺度下限 m */



/* 凸包射线：无平面表时的数值回退 */

#define PCORE_HULL_RAY_MARCH_STEPS 32

#define PCORE_HULL_RAY_BISECT_STEPS 20

#define PCORE_HULL_RAY_FD_REL 1e-3 /* 横向差分步长 = 系数 * AABB 对角线 (无量纲) */



/* ---------- 四元数 ---------- */



#define PCORE_QUAT_TINY_SQ 1e-16 /* 旋转矢量转四元数的泰勒分支阈值 rad^2 */

#define PCORE_QUAT_TAYLOR_Y2 8.0 /* cos 展开系数：1 - θ²/8 */

#define PCORE_QUAT_TAYLOR_S2 48.0 /* sin/θ 展开系数：1/2 - θ²/48 */



/* ---------- 单刚体积分 ---------- */



#define PCORE_MIN_DRAG_COEFF 1e-8 /* 阻力系数夹底；低于此值走无阻力精确分支 */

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



/* ---------- 关节 ---------- */



#define PCORE_JOINT_POS_BETA 0.35        /* 平移/轴向纠偏比例 (无量纲) */

#define PCORE_JOINT_SLIDER_ROT_BETA 0.25 /* 滑块双体旋转纠偏比例 (无量纲) */

#define PCORE_JOINT_MIN_DT 1e-12         /* 关节求解的最小步长 s */



/* ---------- 三角网格 ---------- */



#define PCORE_MESH_TRI_PAD 0.01 /* 网格包围盒/三角形 AABB 外扩 m */



/* ---------- 三角网格 BVH ---------- */



#define PCORE_BVH_LEAF_SIZE 4      /* 叶子最多容纳的三角形数 */

#define PCORE_BVH_MAX_DEPTH 32     /* 建树深度上限，防病态输入退化成链表 */

#define PCORE_BVH_MIN_EXTENT 1e-9  /* 质心跨度低于此值不再切分 m */

#define PCORE_BVH_STACK_SIZE 64    /* 遍历用的固定栈深度，零动态分配 */



/* ---------- 显式外力 ---------- */



#define PCORE_FORCE_EPS_SQ 1e-8 /* 施力唤醒阈值 (N)^2 */



#endif

