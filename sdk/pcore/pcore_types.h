#ifndef PCORE_TYPES_H
#define PCORE_TYPES_H

#include <stdbool.h>
#include <stdint.h>

#include "pcore_config.h"

#define PCORE_MAX_MATERIALS 32
#define PCORE_PAIR_TABLE_SIZE ((PCORE_MAX_MATERIALS * (PCORE_MAX_MATERIALS + 1)) / 2)
#define PCORE_MAX_SHAPES 128
#define PCORE_MAX_COMPOUND_CHILDREN 16
#ifndef PCORE_MAX_BODIES
#define PCORE_MAX_BODIES 1024
#endif
#define PCORE_MAX_PLANES 32
#define PCORE_MAX_JOINTS 256
#define PCORE_MAX_GRAVITY_SOURCES 64
#define PCORE_MAX_MANIFOLD_POINTS 4

typedef struct
{
    double x, y, z;
} Vec3;

typedef struct
{
    double w, x, y, z;
} Quat;

typedef struct
{
    Vec3 min;
    Vec3 max;
} PCoreAABB;

typedef enum
{
    PCORE_SHAPE_SPHERE = 0,
    PCORE_SHAPE_BOX = 1,
    PCORE_SHAPE_CAPSULE = 2,
    PCORE_SHAPE_MESH = 3,
    PCORE_SHAPE_CONVEX = 4,
    PCORE_SHAPE_COMPOUND = 5
} PCoreShape;

typedef struct
{
    Vec3 v0, v1, v2;
    Vec3 normal;
    PCoreAABB aabb;
} PCoreTriangle;

struct PCoreShapeAsset;

typedef struct
{
    int child_shape_id;
    Vec3 local_pos;
    /* 子形状相对父刚体的朝向（归一化存储；创建时零四元数一律退回单位四元数）。
       提交 4 新增：以前只能平移，斜着装的复合体会被当成轴对齐的，惯量与 AABB 都错。 */
    Quat local_rot;
    double mass_weight;
    const struct PCoreShapeAsset *child_asset;
} PCoreCompoundChild;

/* 三角网格的扁平 BVH 节点。内部节点：tri_count == 0，left / right_or_first 是子节点下标
   叶子节点：tri_count  > 0，right_or_first 是 asset->triangles 里的起始下标 */
typedef struct
{
    PCoreAABB aabb;
    int left;
    int right_or_first;
    int tri_count;
} PCoreBVHNode;

/* 凸包面：局部空间半空间 n·x <= offset，n 指向凸包外部。
   命名有意避开已有的 PCorePlane（那是世界的无限大平面）。 */
typedef struct
{
    Vec3 normal;
    double offset;
} PCoreConvexPlane;

typedef struct PCoreShapeAsset
{
    bool active;
    int ref_count;
    PCoreShape type;
    double radius;
    Vec3 half_extents;
    PCoreTriangle *triangles;
    int triangle_count;
    PCoreBVHNode *bvh_nodes; /* 扁平 BVH（仅三角网格） */
    int bvh_node_count;
    Vec3 *convex_verts;
    int convex_vert_count;
    /* 凸包半空间平面（Cyrus-Beck 射线裁剪用）；顶点过多时不生成，走 GJK 回退 */
    PCoreConvexPlane *convex_planes;
    int convex_plane_count;
    PCoreCompoundChild children[PCORE_MAX_COMPOUND_CHILDREN];
    int child_count;
    PCoreAABB local_aabb;
} PCoreShapeAsset;

typedef struct
{
    double restitution;
    double friction;
    double drag_cd1;
    double drag_cd2;
    double rot_drag;
} PCoreMaterial;

typedef struct
{
    double e;
    double mu;
} PCorePairProp;

typedef struct
{
    bool active;
    bool sleeping;
    double sleep_timer;
    int shape_id;
    PCoreShape shape;
    int mat_id;
    uint32_t category_bits;
    uint32_t mask_bits;
    double ccd_motion_threshold;
    Vec3 pos;
    Vec3 mom;
    Vec3 force;
    Quat rot;
    Vec3 ang_mom;
    Vec3 torque;
    /* Split Impulse 用的伪速度：只用来把穿透推开，步末清零，绝不污染 mom / ang_mom。
       只作用于平动——角向伪速度的实现在 5 层塔上 300 步内就倒，实验分支已删除。 */
    Vec3 pseudo_vel;
    double mass;
    double radius;
    Vec3 half_extents;
    Vec3 inv_inertia_b;
    const PCoreShapeAsset *shape_asset;
    PCoreAABB aabb;
} PCoreBody;

typedef struct
{
    Vec3 point;
    Vec3 normal;
    int mat_id;
} PCorePlane;

/* 平方反比引力源：加速度 a = mu * (src - pos) / |src - pos|^3，mu = G*M。
   body_id >= 0 时源会跟随那个刚体（互相吸引的 N 体模式），
   否则用写死的 pos（中心星体模式）。 */
typedef struct
{
    bool active;
    Vec3 pos;
    double mu;
    int body_id;
} PCoreGravitySource;

typedef enum
{
    PCORE_JOINT_BALL = 0,
    PCORE_JOINT_DISTANCE = 1,
    PCORE_JOINT_HINGE = 2,
    PCORE_JOINT_SLIDER = 3
} PCoreJointType;

typedef struct
{
    bool active;
    PCoreJointType type;
    int body_a;
    int body_b;
    Vec3 local_anchor_a;
    Vec3 local_anchor_b;

    double frequency_hz;
    double damping;
    bool tension_only;

    bool enable_limit;
    double lower_limit;
    double upper_limit;

    bool enable_motor;
    double motor_speed;
    double max_motor_force;
    /* 关节连接的两颗刚体之间是否保留碰撞（默认 false = 关掉，和提交 4 之前的行为一致）。
       以前宽相里是硬编码"有活跃关节就跳过这一对"。 */
    bool collide_connected;

    union
    {
        struct
        {
            double rest_length;
            double acc_j;
        } dist;
        struct
        {
            double acc_j[3];
        } ball;
        struct
        {
            Vec3 local_axis_a;
            Vec3 local_axis_b;
            Vec3 local_ref_a;
            Vec3 local_ref_b;
            double acc_j[3];
            double acc_ang_j[2];
            double acc_motor_j;
            double acc_limit_j;
        } hinge;
        struct
        {
            Vec3 local_axis_a;
            Vec3 local_axis_b;
            /* 创建时记录的正交参考轴：单端滑块（body_b == -1）要靠它锁定全部 3 个
               旋转自由度，只对一根轴做叉乘误差会留下 2 个自由转动。 */
            Vec3 local_ref_a;
            Vec3 local_ref_b;
            double rest_offset;
            double acc_j[3];
            double acc_ang_j[3];
            double acc_motor_j;
            double acc_limit_j;
        } slider;
    } data;
} PCoreJoint;

/* 接触点的**热**数据：每个速度/位置迭代轮都要读写，必须紧凑。
   6 个 double = 48 B，一点不多。 */
typedef struct
{
    Vec3 world_pt;
    double penetration;
    double acc_jn;
    double acc_jt1;
    double acc_jt2;
    double acc_push; /* Split Impulse 的伪冲量累计（非负钳位，不参与真实动量） */
} PCoreContactPoint;

/* 接触点的**冷**数据：只在窄相合并时（一帧一次）用到，绝不进求解器热循环。
   按流形槽位平行存放（PCoreManifoldMeta），压缩槽位时必须同步搬移。 */
typedef struct
{
    /* 跨帧持久化用的局部锚点：
       刚体对 -> 两侧体坐标；无限平面 -> local_pt_b 存世界坐标。
       下一帧把它们变换回世界系，就能判断接触点是否还成立。 */
    Vec3 local_pt_a;
    Vec3 local_pt_b;
    int feature_id;  /* 预留的特征编号（-1 表示按距离匹配） */
    int life_frames; /* 存活帧数，用于调试与老化统计 */
} PCoreContactPointMeta;

typedef struct
{
    int body_a;
    int body_b;
    int plane_idx;
    Vec3 normal;
    Vec3 tangent1;
    Vec3 tangent2;
    PCorePairProp prop;
    PCoreContactPoint points[PCORE_MAX_MANIFOLD_POINTS];
    int point_count;
} PCoreManifold;

/* vel_solver 用的世界系逆惯量缓存：严格 64 B = 1 条 cache line。
   [ixx iyy izz ixy ixz iyz] 是 I_world^-1 这个对称张量的 6 个独立分量，
   inv_mass 单独占一格。动量空间直接用 ω = I_world^-1 · L 做对称矩阵乘向量，
   把"每轮迭代都调 pcore_single_quat_axes + 体轴系三轴往返投影"彻底消掉。

   只对"活跃且未休眠"的动态刚体填非零值；静态/休眠体全 0（inv_mass 也是 0），
   求解器据此天然把它们当静态支撑，不需要额外分支。 */
typedef struct
{
    double ixx, iyy, izz;
    double ixy, ixz, iyz;
    double inv_mass;
    double pad; /* 对齐到 64 B */
} PCoreSolverInertia;

_Static_assert(sizeof(PCoreSolverInertia) == 64, "PCoreSolverInertia 必须是 64 字节（1 条 cache line）");

/* 速度求解器的接触点预计算块（独立平行数组，**不进** PCoreManifold）。
   每点 96 B：两个力臂 + 自由/锁定两套动量空间有效质量分母（各 3 个方向）。

   【偏离规格的三处，都是"逐位一致"倒逼的】
   1) 存分母不存倒数：x/d 与 x*(1/d) 差 1 ulp，1 ulp 就足以让堆叠场景的流形数漂移
      （实测过 ±5%）。硬要求是"与 4d1a1d6 逐位一致"，所以保留除法。
   2) 96 B 而不是 72 B：4d1a1d6 里锁定侧的力臂是**置 0** 的
      （r_a = a_dyn ? ... : 0，而 a_dyn 含 !lock_a），所以锁定模式下的 rot 项与自由模式
      不同，分母真的有两套。只存一套就必须改冲击传播口径 = 改物理。
      N=4000 实测（见提交信息）证明多这 24 B 不是瓶颈。
   3) 锁定方向固定：la < lb 锁 A、lb < la 锁 B（la == lb 走自由模式），
      和主循环的分派完全一致，所以每个流形只需要一套 denom_lock。 */
typedef struct
{
    Vec3 r_a;
    Vec3 r_b;
    /* 自由模式（双体）分母 */
    double denom_free_n;
    double denom_free_t1;
    double denom_free_t2;
    /* 单向锁定模式分母：锁定侧的力臂被置 0，所以 rot 项真的不一样，
       不能与自由模式合并——合并就会改掉 8 遍冲击传播的口径。 */
    double denom_lock_n;
    double denom_lock_t1;
    double denom_lock_t2;
} PCoreContactCache;

_Static_assert(sizeof(PCoreContactCache) == 96, "PCoreContactCache 必须是 96 字节");

/* 与 PCoreManifold 一一对应的冷数据槽位：不参与求解器遍历。 */
typedef struct
{
    PCoreContactPointMeta points[PCORE_MAX_MANIFOLD_POINTS];
} PCoreManifoldMeta;

/* （提交 3 起）视图棱表不再由世界持有：pcore_debug_build_convex_edges() 是纯函数，
   调用方自带缓冲区；PCoreRenderPart.edges 恒为 NULL / 0（向后兼容）。 */

/* 窄相分离轴缓存条目（独立的开放寻址表，不占 manifold_pool 的计数）。
   只缓存 BOX/BOX 与含 CONVEX 的刚体对上一次的最小穿透轴：
   下一帧先沿这根轴做一次投影，确认已分离就直接跳过完整的 15 轴 SAT 或 GJK/EPA。
   缓存过期只会多算一次，不会算错——判定仍然是精确的分离谓词。 */
/* 空槽 = -1（world_init 的 0xFF 填充天然得到它）；墓碑 = -2。
   删除条目必须写墓碑而不是 -1，否则线性探测链会在中间断掉，
   后面的同类键再也找不到自己的缓存轴（只会退化性能，不会算错）。 */
#define PCORE_SEP_CACHE_TOMBSTONE (-2)

typedef struct
{
    int body_a;   /* 升序的键，-1 空槽 / -2 墓碑 */
    int body_b;
    int stamp;    /* 写入时的帧序号，用于满了以后淘汰最老的槽位 */
    Vec3 axis;    /* 单位向量，方向 A -> B */
} PCoreSepAxisEntry;

#endif
