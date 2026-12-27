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

/* 与 PCoreManifold 一一对应的冷数据槽位：不参与求解器遍历。 */
typedef struct
{
    PCoreContactPointMeta points[PCORE_MAX_MANIFOLD_POINTS];
} PCoreManifoldMeta;

/* 调试/渲染棱表缓存条目：索引就是 shape_id，由 pcore_debug_draw.c 惰性填充。
   built=1 表示"已经尝试过"（哪怕枚举失败），避免每帧重试 O(n^4) 的面枚举。
   内存归世界分配器管，形状销毁时回收。 */
typedef struct
{
    int *edges;
    int edge_count;
    unsigned char built;
} PCoreDebugEdgeCache;

/* 窄相分离轴缓存条目（独立的开放寻址表，不占 manifold_pool 的计数）。
   只缓存 BOX/BOX 与含 CONVEX 的刚体对上一次的最小穿透轴：
   下一帧先沿这根轴做一次投影，确认已分离就直接跳过完整的 15 轴 SAT 或 GJK/EPA。
   缓存过期只会多算一次，不会算错——判定仍然是精确的分离谓词。 */
typedef struct
{
    int body_a;   /* 升序的键，-1 表示空槽 */
    int body_b;
    int stamp;    /* 写入时的帧序号，用于满了以后淘汰最老的槽位 */
    Vec3 axis;    /* 单位向量，方向 A -> B */
} PCoreSepAxisEntry;

#endif
