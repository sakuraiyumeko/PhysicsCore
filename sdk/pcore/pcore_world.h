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

typedef struct PCoreWorld
{
    /* 平台服务：内存分配器与时钟钩子。world_init 必须保留它们（只重置世界内容）。 */
    PCoreAllocator allocator;
    PCoreClockHook clock_hook;
    void *clock_ctx;
    /* 当前积分器策略（匀强重力 / 平滑保守力场），由引力子系统切换 */
    const PCoreIntegratorOps *integration;
    /* 渲染棱表缓存（惰性填充，不占形状资产） */
    PCoreDebugEdgeCache debug_edges[PCORE_MAX_SHAPES];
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
    /* 跨帧持久化流形池。
       每帧窄相只会"刷新/新建"命中的流形，没被命中的直接回收；
       manifolds 指向池首，外部 w->manifolds[i] 的写法不变。 */
    PCoreManifold manifold_pool[PCORE_MAX_BODIES * PCORE_MANIFOLD_POOL_MULT];
    int manifold_count; /* 池中活跃流形数（= 对外可见的流形数） */
    /* 接触池溢出的累计次数：静默丢弃流形是最难查的一类"鬼穿模"，
       留一个可观测计数器，调用方可以据此把 PCORE_MANIFOLD_POOL_MULT 调大。 */
    long manifold_overflow_count;
    /* 与 manifold_pool 一一对应的冷数据（跨帧锚点）。求解器热循环完全不碰它，
       但 compact / remove_body 压缩槽位时必须同步搬移，否则锚点错位。 */
    PCoreManifoldMeta manifold_meta[PCORE_MAX_BODIES * PCORE_MANIFOLD_POOL_MULT];
    int manifold_hash[PCORE_MANIFOLD_HASH_BUCKETS]; /* 开放寻址，值是池下标，-1 空 */
    unsigned char manifold_seen[PCORE_MAX_BODIES * PCORE_MANIFOLD_POOL_MULT];
    /* 冲击传播用的层号与求解顺序 */
    int layer[PCORE_MAX_BODIES];
    int layer_head[PCORE_MAX_BODIES + 1];      /* BFS 邻接链表头（按刚体索引） */
    int layer_next[PCORE_MANIFOLD_POOL_CAP * 2]; /* 邻接链表：每条流形两端各一个节点 */
    int layer_queue[PCORE_MAX_BODIES];         /* BFS 队列 */
    int solve_order[PCORE_MANIFOLD_POOL_CAP];  /* 只含“至少一侧清醒”的流形 */
    int solve_count;                           /* solve_order 的有效长度 */
    unsigned char solve_iter[PCORE_MANIFOLD_POOL_CAP];  /* 该流形参与的迭代轮数（按岛） */
    unsigned char solve_shock[PCORE_MANIFOLD_POOL_CAP]; /* 该流形参与的冲击传播遍数（按岛） */
    int solve_root[PCORE_MANIFOLD_POOL_CAP];            /* 该流形所属岛的根（残差归集用） */
    /* 并查集模拟岛：1~3 刚体的小岛降迭代，大岛保默认；整岛同睡同醒。
       parent/rank 是并查集本体（按体索引），其余按压实后的根索引。 */
    int isl_parent[PCORE_MAX_BODIES];
    int isl_rank[PCORE_MAX_BODIES];
    int isl_root[PCORE_MAX_BODIES];     /* 每个刚体所属岛的根 */
    int isl_size[PCORE_MAX_BODIES];     /* 每个根的动态刚体数 */
    int isl_max_layer[PCORE_MAX_BODIES];/* 每个根的最大拓扑层数 */
    int isl_iter_limit[PCORE_MAX_BODIES];  /* 每个根的速度迭代轮数 */
    int isl_shock_limit[PCORE_MAX_BODIES]; /* 每个根的冲击传播遍数 */
    unsigned char isl_sleep_ok[PCORE_MAX_BODIES]; /* 每个根：成员是否都达到入睡条件 */
    int island_count;
    /* ---------- 关节岛归属与全约束残差统计（阶段 A/B） ---------- */
    /* 每个活跃关节归属的岛根（-1 = 双静态，求解时直接跳过）。
       单端（动态↔静态锚点）关节不对静态体做 union，只把归属记到动态那一端，
       否则一块共享地面会把整世界粘成一个岛。 */
    int joint_isl_root[PCORE_MAX_JOINTS];
    /* 紧凑的岛根列表：清残差/统计收敛只遍历这些根，不扫全体刚体 */
    int isl_roots[PCORE_MAX_BODIES];
    int isl_root_count;
    int isl_has_joint[PCORE_MAX_BODIES];   /* 岛内有活跃关节约束 */
    int isl_has_drive[PCORE_MAX_BODIES];   /* 岛内有软弹簧或活跃电机（早退要更严） */
    double isl_max_delta[PCORE_MAX_BODIES];/* 本轮所有约束冲量修正的最大绝对值 */
    int isl_quiet_streak[PCORE_MAX_BODIES];/* 连续安静轮数 */
    unsigned char isl_converged[PCORE_MAX_BODIES]; /* 本步已收敛，可跳过剩余轮次 */
    double isl_max_pen[PCORE_MAX_BODIES];  /* 步首最大有效穿透 */
    int skip_manifold_solves;              /* 统计：本步因早退跳过的流形求解次数 */
    /* 支撑图标记：每帧重置后由流形/关节填。放世界结构体里是为了省掉栈上
       每帧一次 memset + 保证大刚体数下不爆线程栈。 */
    bool has_support[PCORE_MAX_BODIES];
    /* ---------- 睡眠接地审计（有根支撑可达性） ----------
       只有沿接触/关节能连到接地点（静态刚体或无限平面）的岛才允许睡。
       sleep_rooted 每帧重算，sleep_audit_dirty 由外部变更（删刚体/删关节/
       改质量/改朝向）置位，让悬空岛在下一帧的首个求解阶段之前就被叫醒。 */
    unsigned char sleep_rooted[PCORE_MAX_BODIES];
    bool sleep_audit_dirty;
    long step_tick;          /* 步计数，用于周期巡检与“本帧是否审计过”戳 */
    long sleep_audit_stamp;  /* 最近一次审计的 step_tick，-1 表示从未审计 */
    int sleep_queue[PCORE_MAX_BODIES];        /* 审计 BFS 队列（预分配，零动态分配） */
    int joint_head[PCORE_MAX_BODIES];         /* 关节邻接链表头（按体索引） */
    int joint_next[PCORE_MAX_JOINTS * 2];     /* 关节邻接链表：每根关节两端各一个节点 */
    /* 速度求解器的世界逆惯量缓存（1:1 直接索引，和 PCoreBody 同下标） */
    PCoreSolverInertia solver_inertia[PCORE_MAX_BODIES];
    /* 接触点预计算块：按 [流形池槽位 * 4 + 点下标] 1:1 对应 manifold_pool，
       只在速度迭代前填一次，迭代内层纯标量读。 */
    PCoreContactCache contact_cache[PCORE_MAX_BODIES * PCORE_MANIFOLD_POOL_MULT * PCORE_MAX_MANIFOLD_POINTS];
    /* 窄相分离轴缓存（独立开放寻址表，不占用 manifold_pool 的计数） */
    PCoreSepAxisEntry sep_cache[PCORE_SEP_CACHE_BUCKETS];
    int sep_stamp;
    PCoreManifold *manifolds;
    /* 单步性能剖析（默认关闭，关闭时代价只有一个 if） */
    PCoreStepStats stats;
    /* 持久化 SAP：索引数组跨帧复用，靠插入排序吃到帧间连贯性 */
    int sap_indices[PCORE_MAX_BODIES];
    int sap_count;
    bool sap_member[PCORE_MAX_BODIES];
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

// 单步性能剖析开关（默认关闭）
void pcore_world_set_profiling(PCoreWorld *w, bool enable);
void pcore_world_step(PCoreWorld *w, double dt, int solver_iterations);
#endif