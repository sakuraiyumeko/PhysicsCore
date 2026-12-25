#ifndef PCORE_TYPES_H
#define PCORE_TYPES_H

#include <stdbool.h>
#include <stdint.h>

#define PCORE_MAX_MATERIALS 32
#define PCORE_PAIR_TABLE_SIZE ((PCORE_MAX_MATERIALS * (PCORE_MAX_MATERIALS + 1)) / 2)
#define PCORE_MAX_BODIES 256
#define PCORE_MAX_PLANES 32
#define PCORE_MAX_JOINTS 128
#define PCORE_MAX_MANIFOLD_POINTS 4

typedef struct
{
    double x, y, z;
} Vec3;

typedef struct
{
    double w, x, y, z;
} Quat;

typedef enum
{
    PCORE_SHAPE_SPHERE = 0,
    PCORE_SHAPE_BOX = 1,
    PCORE_SHAPE_CAPSULE = 2
} PCoreShape;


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
    PCoreShape shape;
    int mat_id;
    uint32_t category_bits;
    uint32_t mask_bits;
    Vec3 pos;
    Vec3 mom;
    Vec3 force;
    Quat rot;
    Vec3 ang_mom;
    Vec3 torque;
    double mass;
    double radius;
    Vec3 half_extents;
    Vec3 inv_inertia_b;
} PCoreBody;

typedef struct
{
    Vec3 point;
    Vec3 normal;
    int mat_id;
} PCorePlane;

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

    // 电机与限位通用纯力学参数（适用于 HINGE 角度/角力矩 和 SLIDER 位移/推力）
    bool enable_limit;
    double lower_limit;
    double upper_limit;

    bool enable_motor;
    double motor_speed;
    double max_motor_force; // HINGE 下为最大力矩(N*m)，SLIDER 下为最大推力(N)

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
            Vec3 local_ref_a; // 初始参考垂直向量（用于精确测量有符号转角）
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

typedef struct
{
    Vec3 world_pt;
    double penetration;
    double acc_jn;
    double acc_jt1;
    double acc_jt2;
} PCoreContactPoint;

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

#endif
