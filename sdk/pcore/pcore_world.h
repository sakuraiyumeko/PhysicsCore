#ifndef PCORE_WORLD_H
#define PCORE_WORLD_H
#include "pcore_integrator.h"
#include "pcore_platform.h"
#include "pcore_types.h"
/* 单步七个子阶段的耗时（微秒）。enabled=0 时这些字段恒为 0。 */
typedef struct
{
    int enabled;
    double t_gravity;     /* 阶段 A：引力场 Yoshida 辛积分 */
    double t_integrate;   /* 阶段 B：单刚体闭式积分 + CCD + AABB */
    double t_broadphase;  /* 持久化 SAP 维护与配对筛选 */
    double t_narrowphase; /* 窄相检测 + 持久流形刷新/剪枝 */
    double t_vel_solver;  /* 热启动 + 速度约束迭代 + 关节速度 */
    double t_pos_solver;  /* Split Impulse 迭代 + 关节位置 */
    double t_sleep;       /* 支撑传播与休眠状态更新 */
} PCoreStepStats;

/* ============================================================================
   世界状态按职责分组为三个**值内嵌**子结构体（零额外分配、零额外访存：
   编译期就是同一块连续内存，只是名字分了三层）。
   拆出来是为了让七大子阶段的读写边界在类型上显式可见：
   接触池只被窄相/求解器碰，岛求解器只被建岛/求解/睡眠碰，SAP 只被宽相碰。
   ============================================================================ */

/* 接触池：持久流形 + 冷数据锚点 + 哈希/复选 + 分离轴缓存 + 求解预计算块 */
typedef struct
{
    PCoreManifold pool[PCORE_MAX_BODIES * PCORE_MANIFOLD_POOL_MULT];
    /* 池首指针。`w->manifolds[i]` 的既有写法保留，指向 pool。 */
    PCoreManifold *manifolds;
    int count; /* 池中活跃流形数（= 对外可见的流形数） */
    /* 接触池溢出的累计次数：静默丢弃流形是最难查的一类"鬼穿模"，
       留一个可观测计数器，调用方可以据此把 PCORE_MANIFOLD_POOL_MULT 调大。 */
    long overflow_count;
    /* 与 pool 一一对应的冷数据（跨帧锚点）。求解器热循环完全不碰它，
       但 compact / remove_body 压缩槽位时必须同步搬移，否则锚点错位。 */
    PCoreManifoldMeta meta[PCORE_MAX_BODIES * PCORE_MANIFOLD_POOL_MULT];
    int hash[PCORE_MANIFOLD_HASH_BUCKETS]; /* 开放寻址，值是池下标，-1 空 */
    unsigned char seen[PCORE_MAX_BODIES * PCORE_MANIFOLD_POOL_MULT];
    /* 接触点预计算块：按 [流形池槽位 * 4 + 点下标] 1:1 对应 pool，
       只在速度迭代前填一次，迭代内层纯标量读。 */
    PCoreContactCache cache[PCORE_MAX_BODIES * PCORE_MANIFOLD_POOL_MULT * PCORE_MAX_MANIFOLD_POINTS];
    /* 窄相分离轴缓存（独立开放寻址表，不占用池的计数） */
    PCoreSepAxisEntry sep[PCORE_SEP_CACHE_BUCKETS];
    int sep_stamp;
} PCoreContactPool;

/* 岛求解器：分层 / 求解顺序 / 并查集岛 / 残差与早退 / 逆惯量缓存 / 睡眠接地审计 */
typedef struct
{
    /* 冲击传播用的层号与求解顺序 */
    int layer[PCORE_MAX_BODIES];
    int layer_head[PCORE_MAX_BODIES + 1];        /* BFS 邻接链表头（按刚体索引） */
    int layer_next[PCORE_MANIFOLD_POOL_CAP * 2]; /* 邻接链表：每条流形两端各一个节点 */
    int layer_queue[PCORE_MAX_BODIES];           /* BFS 队列 */
    int solve_order[PCORE_MANIFOLD_POOL_CAP];    /* 只含"至少一侧清醒"的流形 */
    int solve_count;                             /* solve_order 的有效长度 */
    unsigned char solve_iter[PCORE_MANIFOLD_POOL_CAP];  /* 该流形参与的迭代轮数（按岛） */
    unsigned char solve_shock[PCORE_MANIFOLD_POOL_CAP]; /* 该流形参与的冲击传播遍数（按岛） */
    int solve_root[PCORE_MANIFOLD_POOL_CAP];            /* 该流形所属岛的根（残差归集用） */
    /* 并查集模拟岛：1~3 刚体的小岛降迭代，大岛保默认；整岛同睡同醒。
       parent/rank 是并查集本体（按体索引），其余按压实后的根索引。 */
    int parent[PCORE_MAX_BODIES];
    int rank[PCORE_MAX_BODIES];
    int root[PCORE_MAX_BODIES];      /* 每个刚体所属岛的根 */
    int size[PCORE_MAX_BODIES];      /* 每个根的动态刚体数 */
    int max_layer[PCORE_MAX_BODIES]; /* 每个根的最大拓扑层数 */
    int iter_limit[PCORE_MAX_BODIES];
    int shock_limit[PCORE_MAX_BODIES];
    unsigned char sleep_ok[PCORE_MAX_BODIES]; /* 每个根：成员是否都达到入睡条件 */
    int island_count;
    /* 关节岛归属：单端（动态↔静态锚点）关节不对静态体做 union，
       否则一块共享地面会把整世界粘成一个岛。 */
    int joint_root[PCORE_MAX_JOINTS];
    /* 紧凑的岛根列表：清残差/统计收敛只遍历这些根，不扫全体刚体 */
    int roots[PCORE_MAX_BODIES];
    int root_count;
    int has_joint[PCORE_MAX_BODIES];   /* 岛内有活跃关节约束 */
    int has_drive[PCORE_MAX_BODIES];   /* 岛内有软弹簧或活跃电机（早退要更严） */
    double max_delta[PCORE_MAX_BODIES];/* 本轮所有约束冲量修正的最大绝对值 */
    int quiet_streak[PCORE_MAX_BODIES];/* 连续安静轮数 */
    unsigned char converged[PCORE_MAX_BODIES]; /* 本步已收敛，可跳过剩余轮次 */
    double max_pen[PCORE_MAX_BODIES];  /* 步首最大有效穿透 */
    int skip_manifold_solves;          /* 统计：本步因早退跳过的流形求解次数 */
    /* 支撑图标记：每帧重置后由流形/关节填。放世界结构体里是为了省掉栈上
       每帧一次 memset + 保证大刚体数下不爆线程栈。 */
    bool has_support[PCORE_MAX_BODIES];
    /* 速度求解器的世界逆惯量缓存（1:1 直接索引，和 PCoreBody 同下标） */
    PCoreSolverInertia inertia[PCORE_MAX_BODIES];
    /* ---------- 睡眠接地审计（有根支撑可达性） ----------
       只有沿接触/关节能连到接地点（静态刚体或无限平面）的岛才允许睡。
       sleep_rooted 每帧重算，sleep_audit_dirty 由外部变更（删刚体/删关节/
       改质量/改朝向）置位，让悬空岛在下一帧的首个求解阶段之前就被叫醒。 */
    unsigned char sleep_rooted[PCORE_MAX_BODIES];
    bool sleep_audit_dirty;
    long step_tick;         /* 步计数，用于周期巡检与"本帧是否审计过"戳 */
    long sleep_audit_stamp; /* 最近一次审计的 step_tick，-1 表示从未审计 */
    int sleep_queue[PCORE_MAX_BODIES];    /* 审计 BFS 队列（预分配，零动态分配） */
    int joint_head[PCORE_MAX_BODIES];     /* 关节邻接链表头（按体索引） */
    int joint_next[PCORE_MAX_JOINTS * 2]; /* 关节邻接链表：每根关节两端各一个节点 */
} PCoreIslandSolver;

/* 动态包围盒树（DBVT），**只服务全局空间查询**（射线 / 球重叠 / AABB 重叠）。
   宽相仍然是上面的持久化 SAP —— 不动宽相的枚举顺序，才能守住流形求解次序与
   逐位可复现基线；DBVT 只是把查询从 O(N) 线性扫描降到 O(log N)。

   全部内存值内嵌在 PCoreWorld 里（2N 个节点 + 每个刚体一个叶下标），
   空闲链表管理，步进与查询全程零 malloc/free。

   节点约定：parent/left/right 一律是**节点下标**（-1 = 无），刚体下标单独放 body。
   以前把"叶的刚体号"塞进 right_or_body 复用，结果旋转时很容易把体号当子节点下标去重排
   （多个叶指向同一个刚体那种串味），宁可多花 4 字节也要把两者分开。
     body >= 0  -> 叶节点，对应刚体下标
     body == -1 -> 内部节点（left/right 都指向子节点）
     height     -> AVL 式平衡用（叶为 0）
     fat        -> 带 PCORE_DBVT_FAT_MARGIN 外扩的胖包围盒；真实 AABB 越出它才重插 */
typedef struct
{
    PCoreAABB fat;
    int parent;
    int left;
    int right;
    int body;
    int height;
} PCoreDBVTNode;

typedef struct
{
    PCoreDBVTNode nodes[2 * PCORE_MAX_BODIES];
    int leaf_of[PCORE_MAX_BODIES]; /* 每个刚体的叶节点下标，-1 = 不在树里 */
    int free_head;                 /* 空闲链表头，-1 = 空 */
    int root;
    int live_nodes;
    /* 节点池满了（刚体数超过 PCORE_MAX_BODIES 的 2N 约束）：置位后所有查询
       无条件退回线性扫描，宁可慢也绝不漏结果。 */
    bool overflowed;
} PCoreWorldDBVT;

/* 宽相：持久化 SAP。索引数组跨帧复用，靠插入排序吃到帧间连贯性。 */
typedef struct
{
    int indices[PCORE_MAX_BODIES];
    int count;
    bool member[PCORE_MAX_BODIES];
} PCoreBroadphaseSAP;

typedef struct PCoreWorld
{
    /* 平台服务：内存分配器与时钟钩子。world_init 必须保留它们（只重置世界内容）。 */
    PCoreAllocator allocator;
    PCoreClockHook clock_hook;
    void *clock_ctx;
    /* 当前积分器策略（匀强重力 / 平滑保守力场），由引力子系统切换 */
    const PCoreIntegratorOps *integration;
    PCoreMaterial materials[PCORE_MAX_MATERIALS];
    PCorePairProp pair_table[PCORE_PAIR_TABLE_SIZE];
    PCoreShapeAsset shapes[PCORE_MAX_SHAPES];
    PCoreBody bodies[PCORE_MAX_BODIES];
    int body_count;
    int free_bodies[PCORE_MAX_BODIES];
    int free_body_count;
    PCorePlane planes[PCORE_MAX_PLANES];
    int plane_count;
    PCoreJoint joints[PCORE_MAX_JOINTS];
    int joint_count;
    int free_joints[PCORE_MAX_JOINTS];
    int free_joint_count;
    /* ---- 三个高内聚子状态（值内嵌，单次整块分配，零额外访存） ---- */
    PCoreContactPool contacts;      /* 接触池 */
    PCoreIslandSolver islands;      /* 岛求解器 + 睡眠审计 */
    PCoreBroadphaseSAP sap;         /* 持久化 SAP（宽相，保持枚举顺序） */
    PCoreWorldDBVT dbvt;            /* 查询加速树（只读路径用，不参与宽相） */
    /* 单步性能剖析（默认关闭，关闭时代价只有一个 if） */
    PCoreStepStats stats;
    /* 平方反比引力源（可选，与标量 gravity 叠加使用） */
    PCoreGravitySource gravity_sources[PCORE_MAX_GRAVITY_SOURCES];
    int gravity_source_count;
    double gravity_softening;
    double gravity;
    double medium_density;
} PCoreWorld;

void pcore_init_tables(PCoreWorld *w);
void pcore_register_material(PCoreWorld *w, int id, PCoreMaterial mat);
void pcore_set_pair(PCoreWorld *w, int id_a, int id_b, double e, double mu);
// Shared Collision Shape, Mesh, Convex Hull & Compound Assets
int pcore_world_create_sphere_shape(PCoreWorld *w, double radius);
int pcore_world_create_box_shape(PCoreWorld *w, Vec3 half_extents);
int pcore_world_create_capsule_shape(PCoreWorld *w, double radius, double half_height);
int pcore_world_create_mesh_shape(PCoreWorld *w, const Vec3 *vertices, int vertex_count, const int *indices, int index_count);
int pcore_world_create_convex_shape(PCoreWorld *w, const Vec3 *vertices, int vertex_count);
int pcore_world_create_compound_shape(PCoreWorld *w, const int *child_shape_ids, const Vec3 *local_positions, const double *weights, int child_count);
/* 带子形状朝向的重载：local_rotations 为 NULL 时等价于上一个入口（单位四元数） */
int pcore_world_create_compound_shape_ex(PCoreWorld *w, const int *child_shape_ids, const Vec3 *local_positions,
                                         const Quat *local_rotations, const double *weights, int child_count);
bool pcore_world_destroy_shape(PCoreWorld *w, int shape_id);
// World init 是完全重置：会停用所有刚体并释放形共享形状（包括凸包与复合体）。
// 第一次使用前必须先把 PCoreWorld 整体清零（pcore_sdk_create_world 已经做了），
// 否则它会去 free 形状表里的野指针。
void pcore_world_init(PCoreWorld *w, double gravity, double medium_density);
void pcore_world_clear_shapes(PCoreWorld *w);
int pcore_world_add_body_with_shape(PCoreWorld *w, int shape_id, Vec3 pos, double mass, int mat_id);
int pcore_world_add_sphere(PCoreWorld *w, Vec3 pos, double radius, double mass, int mat_id);
int pcore_world_add_capsule(PCoreWorld *w, Vec3 pos, double radius, double half_height, double mass, int mat_id);
int pcore_world_add_box(PCoreWorld *w, Vec3 pos, Vec3 half_extents, double mass, int mat_id);
bool pcore_world_remove_body(PCoreWorld *w, int body_id);
int pcore_world_add_plane(PCoreWorld *w, Vec3 point, Vec3 normal, int mat_id);
int pcore_world_add_ball_joint(PCoreWorld *w, int body_a, int body_b, Vec3 anchor_a, Vec3 anchor_b);
int pcore_world_add_distance_joint(PCoreWorld *w, int body_a, int body_b, Vec3 anchor_a, Vec3 anchor_b, double rest_length);
int pcore_world_add_hinge_joint(PCoreWorld *w, int body_a, int body_b, Vec3 anchor_a, Vec3 anchor_b, Vec3 axis_a, Vec3 axis_b);
int pcore_world_add_slider_joint(PCoreWorld *w, int body_a, int body_b, Vec3 anchor_a, Vec3 anchor_b, Vec3 axis_a, Vec3 axis_b, double rest_offset);
bool pcore_world_remove_joint(PCoreWorld *w, int joint_id);
void pcore_world_set_joint_softness(PCoreWorld *w, int joint_id, double frequency_hz, double damping, bool tension_only);
void pcore_world_set_joint_limit(PCoreWorld *w, int joint_id, bool enable, double lower_limit, double upper_limit);
void pcore_world_set_joint_collide_connected(PCoreWorld *w, int joint_id, bool enable);
void pcore_world_set_joint_motor(PCoreWorld *w, int joint_id, bool enable, double motor_speed, double max_motor_force);
void pcore_world_set_mass(PCoreWorld *w, int body_id, double mass);
void pcore_world_set_rotation(PCoreWorld *w, int body_id, Quat rot);
void pcore_world_set_collision_filter(PCoreWorld *w, int body_id, uint32_t category_bits, uint32_t mask_bits);
void pcore_world_set_ccd(PCoreWorld *w, int body_id, double motion_threshold);
bool pcore_world_get_body_aabb(const PCoreWorld *w, int body_id, PCoreAABB *out_aabb);
void pcore_world_apply_impulse(PCoreWorld *w, int body_id, Vec3 impulse, Vec3 contact_r);
void pcore_world_apply_force(PCoreWorld *w, int body_id, Vec3 force, Vec3 contact_r);
void pcore_world_apply_torque(PCoreWorld *w, int body_id, Vec3 torque);
void pcore_world_clear_forces(PCoreWorld *w);

// 平方反比引力
int  pcore_world_add_gravity_source(PCoreWorld *w, Vec3 pos, double mu);
int  pcore_world_add_gravity_source_for_body(PCoreWorld *w, int body_id, double mu);
void pcore_world_clear_gravity_sources(PCoreWorld *w);
void pcore_world_set_gravity_source_pos(PCoreWorld *w, int idx, Vec3 pos);
void pcore_world_set_gravity_source_mu(PCoreWorld *w, int idx, double mu);
void pcore_world_set_gravity_softening(PCoreWorld *w, double softening);
void pcore_world_set_circular_orbit(PCoreWorld *w, int body_id, int source_idx);

// 动态包围盒树（只服务空间查询，不参与宽相配对）
void pcore_world_dbvt_reset(PCoreWorld *w);
void pcore_world_dbvt_sync(PCoreWorld *w); /* 每步末：真实 AABB 越出胖盒的重插 */
void pcore_world_dbvt_remove_body_hook(PCoreWorld *w, int body_id); /* remove_body 时摘叶 */
bool pcore_world_dbvt_usable(const PCoreWorld *w);
bool pcore_world_dbvt_raycast(const PCoreWorld *w, Vec3 origin, Vec3 dir, double max_dist, uint32_t layer_mask,
                              int *out_body, double *out_t, Vec3 *out_n);
int pcore_world_dbvt_overlap_sphere(const PCoreWorld *w, Vec3 center, double radius, uint32_t layer_mask, int *out_ids,
                                    int max_results);
int pcore_world_dbvt_overlap_aabb(const PCoreWorld *w, PCoreAABB box, uint32_t layer_mask, int *out_ids, int max_results);
// 单步性能剖析开关（默认关闭）
void pcore_world_set_profiling(PCoreWorld *w, bool enable);
void pcore_world_step(PCoreWorld *w, double dt, int solver_iterations);
#endif