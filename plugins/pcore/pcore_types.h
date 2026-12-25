#ifndef PCORE_TYPES_H
#define PCORE_TYPES_H
#include <stdbool.h>
#define PCORE_MAX_MATERIALS 32
#define PCORE_PAIR_TABLE_SIZE ((PCORE_MAX_MATERIALS * (PCORE_MAX_MATERIALS + 1)) / 2)
#define PCORE_MAX_BODIES 256
#define PCORE_MAX_PLANES 32
#define PCORE_MAX_JOINTS 128
#define PCORE_MAX_MANIFOLD_POINTS 4
#define PCORE_MAT_NAME_LEN 32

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
    PCORE_SHAPE_BOX = 1
} PCoreShape;
typedef struct
{
    char name[PCORE_MAT_NAME_LEN];
    char surface_key[PCORE_MAT_NAME_LEN];
    int surface_id;
    double density;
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
    Vec3 pos;
    Vec3 mom;
    Quat rot;
    Vec3 ang_mom;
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
            double acc_j[3];
            double acc_ang_j[2];
        } hinge;
        struct
        {
            Vec3 local_axis_a; // Slide rail direction in body A (or world if body_b is static/world)
            Vec3 local_axis_b; // Slide rail direction in body B (or world)
            double rest_offset; // Target slide position along axis when frequency_hz > 0
            double acc_j[3];    // [0..1] perpendicular rail constraints, [2] optional axial spring
            double acc_ang_j[3];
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
