#include "pcore_world.h"
#include "pcore_single.h"
#include "pcore_pair.h"
#include "pcore_joint.h"
#include "pcore_query.h"
#include <math.h>
#include <stdlib.h>
#include <string.h>
#include "pcore_math.h"

#define PCORE_PI 3.14159265358979323846
#define PCORE_EPSILON 1e-12
#define PCORE_MIN_DIST_EPS 1e-9
#define PCORE_FORCE_WAKE_EPS_SQ 1e-8
#define PCORE_AABB_MARGIN 0.005
#define PCORE_CCD_CONTACT_BIAS 0.01
#define PCORE_WARM_START_FACTOR 0.85
#define PCORE_WARM_MATCH_DIST 0.04
#define PCORE_RESTITUTION_SLOP_G_MULT 2.0
#define PCORE_SLEEP_LIN_VEL_THRESH 0.05
#define PCORE_SLEEP_ANG_VEL_THRESH 0.05
#define PCORE_SLEEP_TIME_THRESH 0.5
#define PCORE_MANIFOLD_CAP_MULT 4
#define PCORE_MIN_SOLVER_ITERS 1
#define PCORE_INVALID_PROP -1.0
#define PCORE_INVALID_INDEX -1
#define PCORE_ALL_BITS_MASK 0xFFFFFFFFu
#define PCORE_AXIS_ALIGN_THRESH 0.7
#define PCORE_TRI_INDICES 3
/* 凸包棱表生成的上限：超过这个顶点数就只画点不画线（枚举中子集代价 O(n^4)） */
#define PCORE_CONVEX_FACET_MAX_VERTS 24
#define PCORE_CONVEX_FACET_MAX 128

enum
{
    AX_X = 0,
    AX_Y = 1,
    AX_Z = 2,
    AX_DIM = 3
};

/* 引力源用到的最小向量运算 */
static inline int pair_idx(int a, int b)
{
    if (a < b)
    {
        int t = a;
        a = b;
        b = t;
    }
    return (a * (a + 1)) / 2 + b;
}

static void compute_body_aabb(PCoreBody *b)
{
    if (b->shape == PCORE_SHAPE_SPHERE)
    {
        double r = b->radius + PCORE_AABB_MARGIN;
        b->aabb.min = (Vec3){b->pos.x - r, b->pos.y - r, b->pos.z - r};
        b->aabb.max = (Vec3){b->pos.x + r, b->pos.y + r, b->pos.z + r};
    }
    else if (b->shape == PCORE_SHAPE_CAPSULE)
    {
        Vec3 axes[AX_DIM];
        pcore_single_quat_axes(b->rot, axes);
        double h = b->half_extents.y;
        double r = b->radius + PCORE_AABB_MARGIN;
        double ex = fabs(axes[AX_Y].x) * h + r;
        double ey = fabs(axes[AX_Y].y) * h + r;
        double ez = fabs(axes[AX_Y].z) * h + r;
        b->aabb.min = (Vec3){b->pos.x - ex, b->pos.y - ey, b->pos.z - ez};
        b->aabb.max = (Vec3){b->pos.x + ex, b->pos.y + ey, b->pos.z + ez};
    }
    else
    {
        Vec3 axes[AX_DIM];
        pcore_single_quat_axes(b->rot, axes);
        Vec3 h = b->half_extents;
        double ex = fabs(axes[AX_X].x) * h.x + fabs(axes[AX_Y].x) * h.y + fabs(axes[AX_Z].x) * h.z + PCORE_AABB_MARGIN;
        double ey = fabs(axes[AX_X].y) * h.x + fabs(axes[AX_Y].y) * h.y + fabs(axes[AX_Z].y) * h.z + PCORE_AABB_MARGIN;
        double ez = fabs(axes[AX_X].z) * h.x + fabs(axes[AX_Y].z) * h.y + fabs(axes[AX_Z].z) * h.z + PCORE_AABB_MARGIN;
        b->aabb.min = (Vec3){b->pos.x - ex, b->pos.y - ey, b->pos.z - ez};
        b->aabb.max = (Vec3){b->pos.x + ex, b->pos.y + ey, b->pos.z + ez};
    }
}

static inline bool aabb_overlap(const PCoreAABB *a, const PCoreAABB *b)
{
    return (a->min.x <= b->max.x && a->max.x >= b->min.x) &&
           (a->min.y <= b->max.y && a->max.y >= b->min.y) &&
           (a->min.z <= b->max.z && a->max.z >= b->min.z);
}

void pcore_init_tables(PCoreWorld *w)
{
    if (!w)
        return;
    memset(w->materials, 0, sizeof(w->materials));
    for (int i = 0; i < PCORE_PAIR_TABLE_SIZE; ++i)
    {
        w->pair_table[i].e = PCORE_INVALID_PROP;
        w->pair_table[i].mu = PCORE_INVALID_PROP;
    }
}

void pcore_register_material(PCoreWorld *w, int id, PCoreMaterial mat)
{
    if (w && id >= 0 && id < PCORE_MAX_MATERIALS)
        w->materials[id] = mat;
}

void pcore_set_pair(PCoreWorld *w, int id_a, int id_b, double e, double mu)
{
    if (!w || id_a < 0 || id_a >= PCORE_MAX_MATERIALS || id_b < 0 || id_b >= PCORE_MAX_MATERIALS)
        return;
    int idx = pair_idx(id_a, id_b);
    if (idx >= 0 && idx < PCORE_PAIR_TABLE_SIZE)
    {
        w->pair_table[idx].e = e;
        w->pair_table[idx].mu = mu;
    }
}

static PCorePairProp query_pair(const PCoreWorld *w, int id_a, int id_b)
{
    PCorePairProp res = w->pair_table[pair_idx(id_a, id_b)];
    const PCoreMaterial *ma = &w->materials[id_a];
    const PCoreMaterial *mb = &w->materials[id_b];
    if (res.e < 0.0)
        res.e = (ma->restitution > mb->restitution) ? ma->restitution : mb->restitution;
    if (res.mu < 0.0)
        res.mu = sqrt(ma->friction * mb->friction);
    return res;
}

static int alloc_shape_slot(PCoreWorld *w)
{
    if (!w)
        return PCORE_INVALID_INDEX;
    for (int i = 0; i < PCORE_MAX_SHAPES; ++i)
    {
        if (!w->shapes[i].active)
        {
            memset(&w->shapes[i], 0, sizeof(PCoreShapeAsset));
            w->shapes[i].active = true;
            return i;
        }
    }
    return PCORE_INVALID_INDEX;
}

int pcore_world_create_sphere_shape(PCoreWorld *w, double radius)
{
    int id = alloc_shape_slot(w);
    if (id < 0)
        return PCORE_INVALID_INDEX;
    PCoreShapeAsset *s = &w->shapes[id];
    s->type = PCORE_SHAPE_SPHERE;
    s->radius = radius;
    s->local_aabb.min = (Vec3){-radius, -radius, -radius};
    s->local_aabb.max = (Vec3){radius, radius, radius};
    return id;
}

int pcore_world_create_box_shape(PCoreWorld *w, Vec3 half_extents)
{
    int id = alloc_shape_slot(w);
    if (id < 0)
        return PCORE_INVALID_INDEX;
    PCoreShapeAsset *s = &w->shapes[id];
    s->type = PCORE_SHAPE_BOX;
    s->half_extents = half_extents;
    s->local_aabb.min = (Vec3){-half_extents.x, -half_extents.y, -half_extents.z};
    s->local_aabb.max = half_extents;
    return id;
}

int pcore_world_create_capsule_shape(PCoreWorld *w, double radius, double half_height)
{
    int id = alloc_shape_slot(w);
    if (id < 0)
        return PCORE_INVALID_INDEX;
    PCoreShapeAsset *s = &w->shapes[id];
    s->type = PCORE_SHAPE_CAPSULE;
    s->radius = radius;
    s->half_extents = (Vec3){radius, half_height, radius};
    s->local_aabb.min = (Vec3){-radius, -(half_height + radius), -radius};
    s->local_aabb.max = (Vec3){radius, half_height + radius, radius};
    return id;
}

int pcore_world_create_mesh_shape(PCoreWorld *w, const Vec3 *vertices, int vertex_count, const int *indices, int index_count)
{
    if (!w || !vertices || !indices || vertex_count < PCORE_TRI_INDICES || index_count < PCORE_TRI_INDICES)
        return PCORE_INVALID_INDEX;
    int tri_count = index_count / PCORE_TRI_INDICES;
    PCoreTriangle *tris = (PCoreTriangle *)malloc(sizeof(PCoreTriangle) * (size_t)tri_count);
    if (!tris)
        return PCORE_INVALID_INDEX;

    int id = alloc_shape_slot(w);
    if (id < 0)
    {
        free(tris);
        return PCORE_INVALID_INDEX;
    }

    Vec3 min_p = {1e18, 1e18, 1e18};
    Vec3 max_p = {-1e18, -1e18, -1e18};
    int valid_tris = 0;

    for (int t = 0; t < tri_count; ++t)
    {
        int i0 = indices[t * PCORE_TRI_INDICES + 0];
        int i1 = indices[t * PCORE_TRI_INDICES + 1];
        int i2 = indices[t * PCORE_TRI_INDICES + 2];
        if (i0 < 0 || i0 >= vertex_count || i1 < 0 || i1 >= vertex_count || i2 < 0 || i2 >= vertex_count)
            continue;

        Vec3 v0 = vertices[i0];
        Vec3 v1 = vertices[i1];
        Vec3 v2 = vertices[i2];
        Vec3 e1 = {v1.x - v0.x, v1.y - v0.y, v1.z - v0.z};
        Vec3 e2 = {v2.x - v0.x, v2.y - v0.y, v2.z - v0.z};
        Vec3 n = {e1.y * e2.z - e1.z * e2.y, e1.z * e2.x - e1.x * e2.z, e1.x * e2.y - e1.y * e2.x};
        double nl = sqrt(n.x * n.x + n.y * n.y + n.z * n.z);
        if (nl <= PCORE_EPSILON)
            continue;
        n.x /= nl;
        n.y /= nl;
        n.z /= nl;

        PCoreTriangle *dst = &tris[valid_tris++];
        dst->v0 = v0;
        dst->v1 = v1;
        dst->v2 = v2;
        dst->normal = n;
        dst->aabb.min = (Vec3){fmin(v0.x, fmin(v1.x, v2.x)), fmin(v0.y, fmin(v1.y, v2.y)), fmin(v0.z, fmin(v1.z, v2.z))};
        dst->aabb.max = (Vec3){fmax(v0.x, fmax(v1.x, v2.x)), fmax(v0.y, fmax(v1.y, v2.y)), fmax(v0.z, fmax(v1.z, v2.z))};

        if (dst->aabb.min.x < min_p.x)
            min_p.x = dst->aabb.min.x;
        if (dst->aabb.min.y < min_p.y)
            min_p.y = dst->aabb.min.y;
        if (dst->aabb.min.z < min_p.z)
            min_p.z = dst->aabb.min.z;
        if (dst->aabb.max.x > max_p.x)
            max_p.x = dst->aabb.max.x;
        if (dst->aabb.max.y > max_p.y)
            max_p.y = dst->aabb.max.y;
        if (dst->aabb.max.z > max_p.z)
            max_p.z = dst->aabb.max.z;
    }

    if (valid_tris == 0)
    {
        free(tris);
        w->shapes[id].active = false;
        return PCORE_INVALID_INDEX;
    }

    PCoreShapeAsset *s = &w->shapes[id];
    s->type = PCORE_SHAPE_MESH;
    s->triangles = tris;
    s->triangle_count = valid_tris;
    s->local_aabb.min = min_p;
    s->local_aabb.max = max_p;
    s->half_extents = (Vec3){
        fmax(fabs(min_p.x), fabs(max_p.x)),
        fmax(fabs(min_p.y), fabs(max_p.y)),
        fmax(fabs(min_p.z), fabs(max_p.z))};
    return id;
}

/* 用“三点定面 + 全点同侧”暴力枚举凸包面，再去重出棱表。
   顶点数超过 PCORE_CONVEX_FACET_MAX_VERTS 时直接放弃（碰撞完全不受影响）。 */
/* 用"三点定面 + 全点同侧"暴力枚举凸包面，一次算出棱表和半空间平面表。
   顶点数超过 PCORE_CONVEX_FACET_MAX_VERTS 时直接放弃（碰撞不受影响，射线走 GJK 回退）。
   平面约定：n_local 指向凸包外部，n_local·x_local <= offset。 */
static int *build_convex_topology(const Vec3 *verts, int n, int *out_edge_count,
                                  PCoreConvexPlane **out_planes, int *out_plane_count)
{
    *out_edge_count = 0;
    *out_planes = NULL;
    *out_plane_count = 0;
    if (n < 4 || n > PCORE_CONVEX_FACET_MAX_VERTS)
        return NULL;

    double scale = 1.0;
    for (int i = 0; i < n; ++i)
    {
        double ax = fabs(verts[i].x);
        double ay = fabs(verts[i].y);
        double az = fabs(verts[i].z);
        if (ax > scale)
            scale = ax;
        if (ay > scale)
            scale = ay;
        if (az > scale)
            scale = az;
    }
    const double tol = 1e-9 * scale;

    Vec3 facet_n[PCORE_CONVEX_FACET_MAX];
    double facet_d[PCORE_CONVEX_FACET_MAX];
    int facet_i[PCORE_CONVEX_FACET_MAX][PCORE_TRI_INDICES];
    int facet_count = 0;

    for (int i = 0; i < n && facet_count < PCORE_CONVEX_FACET_MAX; ++i)
    {
        for (int j = i + 1; j < n && facet_count < PCORE_CONVEX_FACET_MAX; ++j)
        {
            for (int k = j + 1; k < n && facet_count < PCORE_CONVEX_FACET_MAX; ++k)
            {
                Vec3 e1 = {verts[j].x - verts[i].x, verts[j].y - verts[i].y, verts[j].z - verts[i].z};
                Vec3 e2 = {verts[k].x - verts[i].x, verts[k].y - verts[i].y, verts[k].z - verts[i].z};
                Vec3 nr = {e1.y * e2.z - e1.z * e2.y, e1.z * e2.x - e1.x * e2.z, e1.x * e2.y - e1.y * e2.x};
                double nl = sqrt(nr.x * nr.x + nr.y * nr.y + nr.z * nr.z);
                if (nl <= tol) /* 共线退化三元组 */
                    continue;
                nr.x /= nl;
                nr.y /= nl;
                nr.z /= nl;
                double d = nr.x * verts[i].x + nr.y * verts[i].y + nr.z * verts[i].z;

                double mx = -1e300;
                double mn = 1e300;
                for (int m = 0; m < n; ++m)
                {
                    double t = nr.x * verts[m].x + nr.y * verts[m].y + nr.z * verts[m].z - d;
                    if (t > mx)
                        mx = t;
                    if (t < mn)
                        mn = t;
                }
                if (mx <= tol)
                {
                    facet_n[facet_count] = nr;
                    facet_d[facet_count] = d;
                }
                else if (mn >= -tol)
                {
                    facet_n[facet_count] = (Vec3){-nr.x, -nr.y, -nr.z};
                    facet_d[facet_count] = -d;
                }
                else
                {
                    continue;
                }
                facet_i[facet_count][0] = i;
                facet_i[facet_count][1] = j;
                facet_i[facet_count][2] = k;
                facet_count++;
            }
        }
    }
    if (facet_count == 0)
        return NULL;

    /* ---- 半空间平面：按法线去重 ---- */
    PCoreConvexPlane *planes = (PCoreConvexPlane *)malloc(sizeof(PCoreConvexPlane) * PCORE_CONVEX_FACET_MAX);
    int plane_count = 0;
    if (planes)
    {
        for (int f = 0; f < facet_count; ++f)
        {
            bool dup = false;
            for (int q = 0; q < plane_count; ++q)
            {
                double dot = planes[q].normal.x * facet_n[f].x + planes[q].normal.y * facet_n[f].y +
                             planes[q].normal.z * facet_n[f].z;
                if (dot > 1.0 - 1e-6)
                {
                    dup = true;
                    break;
                }
            }
            if (!dup)
            {
                planes[plane_count].normal = facet_n[f];
                planes[plane_count].offset = facet_d[f];
                plane_count++;
            }
        }
        if (plane_count > 0)
        {
            *out_planes = planes;
            *out_plane_count = plane_count;
        }
        else
        {
            free(planes);
        }
    }

    /* ---- 棱表：剔除三角剖分留下的共面对角线 ---- */
    enum { EDGE_MAX = PCORE_CONVEX_FACET_MAX * PCORE_TRI_INDICES };
    int ea[EDGE_MAX];
    int eb[EDGE_MAX];
    Vec3 en1[EDGE_MAX];
    Vec3 en2[EDGE_MAX];
    int eu[EDGE_MAX];
    int edge_total = 0;

    for (int f = 0; f < facet_count; ++f)
    {
        for (int e = 0; e < PCORE_TRI_INDICES; ++e)
        {
            int va = facet_i[f][e];
            int vb = facet_i[f][(e + 1) % PCORE_TRI_INDICES];
            int lo = (va < vb) ? va : vb;
            int hi = (va < vb) ? vb : va;
            int found = -1;
            for (int q = 0; q < edge_total; ++q)
            {
                if (ea[q] == lo && eb[q] == hi)
                {
                    found = q;
                    break;
                }
            }
            if (found < 0)
            {
                if (edge_total >= EDGE_MAX)
                    continue;
                ea[edge_total] = lo;
                eb[edge_total] = hi;
                en1[edge_total] = facet_n[f];
                en2[edge_total] = facet_n[f];
                eu[edge_total] = 1;
                edge_total++;
            }
            else
            {
                en2[found] = facet_n[f];
                if (eu[found] < 2)
                    eu[found]++;
            }
        }
    }

    int *out = (int *)malloc(sizeof(int) * 2 * (size_t)edge_total);
    if (!out)
        return NULL;
    int keep = 0;
    for (int q = 0; q < edge_total; ++q)
    {
        bool coplanar = (eu[q] >= 2) &&
                        (fabs(en1[q].x * en2[q].x + en1[q].y * en2[q].y + en1[q].z * en2[q].z) > 1.0 - 1e-6);
        if (coplanar)
            continue;
        out[keep * 2 + 0] = ea[q];
        out[keep * 2 + 1] = eb[q];
        keep++;
    }
    if (keep == 0)
    {
        free(out);
        return NULL;
    }
    *out_edge_count = keep;
    return out;
}

int pcore_world_create_convex_shape(PCoreWorld *w, const Vec3 *vertices, int vertex_count)
{
    if (!w || !vertices || vertex_count < 4)
        return PCORE_INVALID_INDEX;

    Vec3 *vcopy = (Vec3 *)malloc(sizeof(Vec3) * (size_t)vertex_count);
    if (!vcopy)
        return PCORE_INVALID_INDEX;

    int id = alloc_shape_slot(w);
    if (id < 0)
    {
        free(vcopy);
        return PCORE_INVALID_INDEX;
    }

    Vec3 min_p = {1e18, 1e18, 1e18};
    Vec3 max_p = {-1e18, -1e18, -1e18};
    for (int i = 0; i < vertex_count; ++i)
    {
        vcopy[i] = vertices[i];
        if (vertices[i].x < min_p.x)
            min_p.x = vertices[i].x;
        if (vertices[i].y < min_p.y)
            min_p.y = vertices[i].y;
        if (vertices[i].z < min_p.z)
            min_p.z = vertices[i].z;
        if (vertices[i].x > max_p.x)
            max_p.x = vertices[i].x;
        if (vertices[i].y > max_p.y)
            max_p.y = vertices[i].y;
        if (vertices[i].z > max_p.z)
            max_p.z = vertices[i].z;
    }

    PCoreShapeAsset *s = &w->shapes[id];
    s->type = PCORE_SHAPE_CONVEX;
    s->convex_verts = vcopy;
    s->convex_vert_count = vertex_count;
    s->convex_edges = build_convex_topology(vcopy, vertex_count, &s->convex_edge_count,
                                            &s->convex_planes, &s->convex_plane_count);
    s->local_aabb.min = min_p;
    s->local_aabb.max = max_p;
    s->half_extents = (Vec3){
        fmax(fabs(min_p.x), fabs(max_p.x)),
        fmax(fabs(min_p.y), fabs(max_p.y)),
        fmax(fabs(min_p.z), fabs(max_p.z))};
    return id;
}

int pcore_world_create_compound_shape(PCoreWorld *w, const int *child_shape_ids, const Vec3 *local_positions, const double *weights, int child_count)
{
    if (!w || !child_shape_ids || !local_positions || child_count <= 0 || child_count > PCORE_MAX_COMPOUND_CHILDREN)
        return PCORE_INVALID_INDEX;

    for (int i = 0; i < child_count; ++i)
    {
        int cid = child_shape_ids[i];
        if (cid < 0 || cid >= PCORE_MAX_SHAPES || !w->shapes[cid].active ||
            w->shapes[cid].type == PCORE_SHAPE_MESH || w->shapes[cid].type == PCORE_SHAPE_COMPOUND)
            return PCORE_INVALID_INDEX;
    }

    int id = alloc_shape_slot(w);
    if (id < 0)
        return PCORE_INVALID_INDEX;

    PCoreShapeAsset *s = &w->shapes[id];
    s->type = PCORE_SHAPE_COMPOUND;
    s->child_count = child_count;

    Vec3 min_p = {1e18, 1e18, 1e18};
    Vec3 max_p = {-1e18, -1e18, -1e18};
    for (int i = 0; i < child_count; ++i)
    {
        int cid = child_shape_ids[i];
        PCoreShapeAsset *ca = &w->shapes[cid];
        ca->ref_count++;
        s->children[i].child_shape_id = cid;
        s->children[i].local_pos = local_positions[i];
        s->children[i].mass_weight = (weights && weights[i] > 0.0) ? weights[i] : 1.0;
        s->children[i].child_asset = ca;

        Vec3 cmin = {local_positions[i].x + ca->local_aabb.min.x,
                     local_positions[i].y + ca->local_aabb.min.y,
                     local_positions[i].z + ca->local_aabb.min.z};
        Vec3 cmax = {local_positions[i].x + ca->local_aabb.max.x,
                     local_positions[i].y + ca->local_aabb.max.y,
                     local_positions[i].z + ca->local_aabb.max.z};
        if (cmin.x < min_p.x)
            min_p.x = cmin.x;
        if (cmin.y < min_p.y)
            min_p.y = cmin.y;
        if (cmin.z < min_p.z)
            min_p.z = cmin.z;
        if (cmax.x > max_p.x)
            max_p.x = cmax.x;
        if (cmax.y > max_p.y)
            max_p.y = cmax.y;
        if (cmax.z > max_p.z)
            max_p.z = cmax.z;
    }

    s->local_aabb.min = min_p;
    s->local_aabb.max = max_p;
    s->half_extents = (Vec3){
        fmax(fabs(min_p.x), fabs(max_p.x)),
        fmax(fabs(min_p.y), fabs(max_p.y)),
        fmax(fabs(min_p.z), fabs(max_p.z))};
    return id;
}

bool pcore_world_destroy_shape(PCoreWorld *w, int shape_id)
{
    if (!w || shape_id < 0 || shape_id >= PCORE_MAX_SHAPES)
        return false;
    PCoreShapeAsset *s = &w->shapes[shape_id];
    if (!s->active || s->ref_count > 0)
        return false;
    if (s->triangles)
    {
        free(s->triangles);
        s->triangles = NULL;
    }
    if (s->convex_verts)
    {
        free(s->convex_verts);
        s->convex_verts = NULL;
    }
    if (s->convex_edges)
    {
        free(s->convex_edges);
        s->convex_edges = NULL;
    }
    if (s->convex_planes)
    {
        free(s->convex_planes);
        s->convex_planes = NULL;
    }
    s->convex_vert_count = 0;
    s->convex_edge_count = 0;
    s->convex_plane_count = 0;
    if (s->type == PCORE_SHAPE_COMPOUND)
    {
        for (int c = 0; c < s->child_count && c < PCORE_MAX_COMPOUND_CHILDREN; ++c)
        {
            int cid = s->children[c].child_shape_id;
            if (cid >= 0 && cid < PCORE_MAX_SHAPES && w->shapes[cid].ref_count > 0)
                w->shapes[cid].ref_count--;
        }
    }
    s->child_count = 0;
    s->active = false;
    return true;
}

void pcore_world_clear_shapes(PCoreWorld *w)
{
    if (!w)
        return;
    for (int i = 0; i < PCORE_MAX_SHAPES; ++i)
    {
        if (w->shapes[i].active && w->shapes[i].triangles)
        {
            free(w->shapes[i].triangles);
            w->shapes[i].triangles = NULL;
        }
        if (w->shapes[i].convex_verts)
        {
            free(w->shapes[i].convex_verts);
            w->shapes[i].convex_verts = NULL;
        }
        if (w->shapes[i].convex_edges)
        {
            free(w->shapes[i].convex_edges);
            w->shapes[i].convex_edges = NULL;
        }
        if (w->shapes[i].convex_planes)
        {
            free(w->shapes[i].convex_planes);
            w->shapes[i].convex_planes = NULL;
        }
        w->shapes[i].convex_vert_count = 0;
        w->shapes[i].convex_edge_count = 0;
        w->shapes[i].convex_plane_count = 0;
        w->shapes[i].child_count = 0;
        memset(w->shapes[i].children, 0, sizeof(w->shapes[i].children));
        w->shapes[i].active = false;
        w->shapes[i].ref_count = 0;
    }
}

static void update_body_inertia(PCoreBody *b)
{
    if (b->mass <= 0.0 || b->shape == PCORE_SHAPE_MESH)
    {
        b->inv_inertia_b = (Vec3){0.0, 0.0, 0.0};
        return;
    }
    if (b->shape == PCORE_SHAPE_SPHERE)
    {
        const double inv_sphere_inertia_factor = 2.5;
        double r2 = b->radius * b->radius;
        double inv_i = (r2 > PCORE_EPSILON) ? (inv_sphere_inertia_factor / (b->mass * r2)) : 0.0;
        b->inv_inertia_b = (Vec3){inv_i, inv_i, inv_i};
    }
    else if (b->shape == PCORE_SHAPE_CAPSULE)
    {
        const double hemi_vol_factor = 4.0 / 3.0;
        const double cyl_axial_factor = 0.5;
        const double sph_inertia_factor = 0.4;
        const double cyl_trans_r_factor = 3.0;
        const double cyl_trans_h_factor = 4.0;
        const double cyl_trans_denom = 12.0;
        const double hemi_com_offset_factor = 0.75;
        double r = b->radius;
        double h = b->half_extents.y;
        double r2 = r * r;
        double cyl_vol = PCORE_PI * r2 * (2.0 * h);
        double sph_vol = hemi_vol_factor * PCORE_PI * r2 * r;
        double tot_vol = cyl_vol + sph_vol;
        if (tot_vol > PCORE_EPSILON)
        {
            double m_cyl = b->mass * (cyl_vol / tot_vol);
            double m_sph = b->mass * (sph_vol / tot_vol);
            double iy = cyl_axial_factor * m_cyl * r2 + sph_inertia_factor * m_sph * r2;
            double ixz = m_cyl * (cyl_trans_r_factor * r2 + cyl_trans_h_factor * h * h) / cyl_trans_denom +
                         m_sph * (sph_inertia_factor * r2 + h * h + hemi_com_offset_factor * r * h);
            b->inv_inertia_b.x = (ixz > PCORE_EPSILON) ? (1.0 / ixz) : 0.0;
            b->inv_inertia_b.y = (iy > PCORE_EPSILON) ? (1.0 / iy) : 0.0;
            b->inv_inertia_b.z = (ixz > PCORE_EPSILON) ? (1.0 / ixz) : 0.0;
        }
        else
        {
            b->inv_inertia_b = (Vec3){0.0, 0.0, 0.0};
        }
    }
    else if (b->shape == PCORE_SHAPE_COMPOUND && b->shape_asset && b->shape_asset->child_count > 0)
    {
        const PCoreShapeAsset *comp = b->shape_asset;
        double sum_w = 0.0;
        for (int c = 0; c < comp->child_count; ++c)
            sum_w += comp->children[c].mass_weight;
        if (sum_w <= PCORE_EPSILON)
        {
            b->inv_inertia_b = (Vec3){0.0, 0.0, 0.0};
            return;
        }
        double tot_ix = 0.0;
        double tot_iy = 0.0;
        double tot_iz = 0.0;
        for (int c = 0; c < comp->child_count; ++c)
        {
            const PCoreCompoundChild *ch = &comp->children[c];
            if (!ch->child_asset)
                continue;
            PCoreBody sub;
            memset(&sub, 0, sizeof(sub));
            sub.shape = ch->child_asset->type;
            sub.shape_asset = ch->child_asset;
            sub.radius = ch->child_asset->radius;
            sub.half_extents = ch->child_asset->half_extents;
            sub.mass = b->mass * (ch->mass_weight / sum_w);
            update_body_inertia(&sub);
            double ix = (sub.inv_inertia_b.x > PCORE_EPSILON) ? (1.0 / sub.inv_inertia_b.x) : 0.0;
            double iy = (sub.inv_inertia_b.y > PCORE_EPSILON) ? (1.0 / sub.inv_inertia_b.y) : 0.0;
            double iz = (sub.inv_inertia_b.z > PCORE_EPSILON) ? (1.0 / sub.inv_inertia_b.z) : 0.0;
            Vec3 lp = ch->local_pos;
            tot_ix += ix + sub.mass * (lp.y * lp.y + lp.z * lp.z);
            tot_iy += iy + sub.mass * (lp.x * lp.x + lp.z * lp.z);
            tot_iz += iz + sub.mass * (lp.x * lp.x + lp.y * lp.y);
        }
        b->inv_inertia_b.x = (tot_ix > PCORE_EPSILON) ? (1.0 / tot_ix) : 0.0;
        b->inv_inertia_b.y = (tot_iy > PCORE_EPSILON) ? (1.0 / tot_iy) : 0.0;
        b->inv_inertia_b.z = (tot_iz > PCORE_EPSILON) ? (1.0 / tot_iz) : 0.0;
    }
    else
    {
        const double inv_box_inertia_factor = 3.0;
        Vec3 h = b->half_extents;
        double ix = h.y * h.y + h.z * h.z;
        double iy = h.x * h.x + h.z * h.z;
        double iz = h.x * h.x + h.y * h.y;
        b->inv_inertia_b.x = (ix > PCORE_EPSILON) ? (inv_box_inertia_factor / (b->mass * ix)) : 0.0;
        b->inv_inertia_b.y = (iy > PCORE_EPSILON) ? (inv_box_inertia_factor / (b->mass * iy)) : 0.0;
        b->inv_inertia_b.z = (iz > PCORE_EPSILON) ? (inv_box_inertia_factor / (b->mass * iz)) : 0.0;
    }
}
void pcore_world_init(PCoreWorld *w, double gravity, double medium_density)
{
    if (!w)
        return;
    for (int i = 0; i < w->body_count; ++i)
    {
        if (w->bodies[i].active && w->bodies[i].shape_id >= 0 && w->bodies[i].shape_id < PCORE_MAX_SHAPES)
        {
            if (w->shapes[w->bodies[i].shape_id].ref_count > 0)
                w->shapes[w->bodies[i].shape_id].ref_count--;
        }
        w->bodies[i].active = false;
    }
    w->body_count = 0;
    w->free_body_count = 0;
    w->plane_count = 0;
    w->joint_count = 0;
    w->free_joint_count = 0;
    w->manifold_count = 0;
    w->prev_manifold_count = 0;
    w->gravity = gravity;
    w->medium_density = medium_density;
    w->gravity_source_count = 0;
    w->gravity_softening = 0.0;
    memset(w->gravity_sources, 0, sizeof(w->gravity_sources));
    /* 重置世界时把共享形状也放掉，否则反复切场景会把 128 个形状槽位漏光 */
    pcore_world_clear_shapes(w);
}
static int alloc_body_slot(PCoreWorld *w)
{
    if (!w)
        return PCORE_INVALID_INDEX;
    if (w->free_body_count > 0)
        return w->free_bodies[--w->free_body_count];
    if (w->body_count < PCORE_MAX_BODIES)
        return w->body_count++;
    return PCORE_INVALID_INDEX;
}
int pcore_world_add_body_with_shape(PCoreWorld *w, int shape_id, Vec3 pos, double mass, int mat_id)
{
    if (!w || shape_id < 0 || shape_id >= PCORE_MAX_SHAPES || !w->shapes[shape_id].active)
        return PCORE_INVALID_INDEX;
    int id = alloc_body_slot(w);
    if (id < 0)
        return PCORE_INVALID_INDEX;
    PCoreShapeAsset *s = &w->shapes[shape_id];
    s->ref_count++;
    PCoreBody *b = &w->bodies[id];
    memset(b, 0, sizeof(PCoreBody));
    b->active = true;
    b->shape_id = shape_id;
    b->shape = s->type;
    b->shape_asset = s;
    b->mat_id = mat_id;
    b->category_bits = PCORE_ALL_BITS_MASK;
    b->mask_bits = PCORE_ALL_BITS_MASK;
    b->pos = pos;
    b->rot = (Quat){1.0, 0.0, 0.0, 0.0};
    // 三角网格强制作为静态不可动表面（mass = 0）
    b->mass = (s->type == PCORE_SHAPE_MESH) ? 0.0 : mass;
    b->radius = s->radius;
    b->half_extents = s->half_extents;
    update_body_inertia(b);
    compute_body_aabb(b);
    return id;
}
int pcore_world_add_sphere(PCoreWorld *w, Vec3 pos, double radius, double mass, int mat_id)
{
    int id = alloc_body_slot(w);
    if (id < 0)
        return PCORE_INVALID_INDEX;
    PCoreBody *b = &w->bodies[id];
    memset(b, 0, sizeof(PCoreBody));
    b->active = true;
    b->shape_id = PCORE_INVALID_INDEX;
    b->shape = PCORE_SHAPE_SPHERE;
    b->mat_id = mat_id;
    b->category_bits = PCORE_ALL_BITS_MASK;
    b->mask_bits = PCORE_ALL_BITS_MASK;
    b->pos = pos;
    b->rot = (Quat){1.0, 0.0, 0.0, 0.0};
    b->mass = mass;
    b->radius = radius;
    update_body_inertia(b);
    compute_body_aabb(b);
    return id;
}
int pcore_world_add_capsule(PCoreWorld *w, Vec3 pos, double radius, double half_height, double mass, int mat_id)
{
    int id = alloc_body_slot(w);
    if (id < 0)
        return PCORE_INVALID_INDEX;
    PCoreBody *b = &w->bodies[id];
    memset(b, 0, sizeof(PCoreBody));
    b->active = true;
    b->shape_id = PCORE_INVALID_INDEX;
    b->shape = PCORE_SHAPE_CAPSULE;
    b->mat_id = mat_id;
    b->category_bits = PCORE_ALL_BITS_MASK;
    b->mask_bits = PCORE_ALL_BITS_MASK;
    b->pos = pos;
    b->rot = (Quat){1.0, 0.0, 0.0, 0.0};
    b->mass = mass;
    b->radius = radius;
    b->half_extents = (Vec3){radius, half_height, radius};
    update_body_inertia(b);
    compute_body_aabb(b);
    return id;
}
int pcore_world_add_box(PCoreWorld *w, Vec3 pos, Vec3 h, double mass, int mat_id)
{
    int id = alloc_body_slot(w);
    if (id < 0)
        return PCORE_INVALID_INDEX;
    PCoreBody *b = &w->bodies[id];
    memset(b, 0, sizeof(PCoreBody));
    b->active = true;
    b->shape_id = PCORE_INVALID_INDEX;
    b->shape = PCORE_SHAPE_BOX;
    b->mat_id = mat_id;
    b->category_bits = PCORE_ALL_BITS_MASK;
    b->mask_bits = PCORE_ALL_BITS_MASK;
    b->pos = pos;
    b->rot = (Quat){1.0, 0.0, 0.0, 0.0};
    b->mass = mass;
    b->half_extents = h;
    update_body_inertia(b);
    compute_body_aabb(b);
    return id;
}
bool pcore_world_remove_body(PCoreWorld *w, int body_id)
{
    if (!w || body_id < 0 || body_id >= w->body_count || !w->bodies[body_id].active)
        return false;
    PCoreBody *b = &w->bodies[body_id];
    if (b->shape_id >= 0 && b->shape_id < PCORE_MAX_SHAPES && w->shapes[b->shape_id].ref_count > 0)
    {
        w->shapes[b->shape_id].ref_count--;
    }
    // 自动摘除所有连接在此刚体上的关节并回收关节槽位
    for (int j = 0; j < w->joint_count; ++j)
    {
        if (w->joints[j].active && (w->joints[j].body_a == body_id || w->joints[j].body_b == body_id))
        {
            pcore_world_remove_joint(w, j);
        }
    }
    // 清除涉及该刚体的上一帧 Warm-Start 接触缓存，防止槽位复用时冲量串号
    for (int pm = 0; pm < w->prev_manifold_count; ++pm)
    {
        if (w->prev_manifolds[pm].body_a == body_id || w->prev_manifolds[pm].body_b == body_id)
        {
            w->prev_manifolds[pm].point_count = 0;
        }
    }
    b->active = false;
    b->shape_asset = NULL;
    w->free_bodies[w->free_body_count++] = body_id;
    return true;
}
int pcore_world_add_plane(PCoreWorld *w, Vec3 point, Vec3 normal, int mat_id)
{
    if (!w || w->plane_count >= PCORE_MAX_PLANES)
        return PCORE_INVALID_INDEX;
    int id = w->plane_count++;
    double l = sqrt(normal.x * normal.x + normal.y * normal.y + normal.z * normal.z);
    w->planes[id].point = point;
    w->planes[id].normal = (l > PCORE_EPSILON) ? (Vec3){normal.x / l, normal.y / l, normal.z / l} : (Vec3){0.0, 1.0, 0.0};
    w->planes[id].mat_id = mat_id;
    return id;
}
static bool validate_joint_bodies(const PCoreWorld *w, int body_a, int body_b)
{
    if (!w)
        return false;
    if (body_a < 0 || body_a >= w->body_count || !w->bodies[body_a].active)
        return false;
    if (body_b >= w->body_count || (body_b >= 0 && !w->bodies[body_b].active))
        return false;
    return true;
}
static int alloc_joint_slot(PCoreWorld *w)
{
    if (!w)
        return PCORE_INVALID_INDEX;
    if (w->free_joint_count > 0)
        return w->free_joints[--w->free_joint_count];
    if (w->joint_count < PCORE_MAX_JOINTS)
        return w->joint_count++;
    return PCORE_INVALID_INDEX;
}
int pcore_world_add_ball_joint(PCoreWorld *w, int body_a, int body_b, Vec3 anchor_a, Vec3 anchor_b)
{
    if (!validate_joint_bodies(w, body_a, body_b))
        return PCORE_INVALID_INDEX;
    int id = alloc_joint_slot(w);
    if (id < 0)
        return PCORE_INVALID_INDEX;
    PCoreJoint *j = &w->joints[id];
    memset(j, 0, sizeof(PCoreJoint));
    j->active = true;
    j->type = PCORE_JOINT_BALL;
    j->body_a = body_a;
    j->body_b = body_b;
    j->local_anchor_a = anchor_a;
    j->local_anchor_b = anchor_b;
    return id;
}
int pcore_world_add_distance_joint(PCoreWorld *w, int body_a, int body_b, Vec3 anchor_a, Vec3 anchor_b, double rest_length)
{
    if (!validate_joint_bodies(w, body_a, body_b))
        return PCORE_INVALID_INDEX;
    int id = alloc_joint_slot(w);
    if (id < 0)
        return PCORE_INVALID_INDEX;
    PCoreJoint *j = &w->joints[id];
    memset(j, 0, sizeof(PCoreJoint));
    j->active = true;
    j->type = PCORE_JOINT_DISTANCE;
    j->body_a = body_a;
    j->body_b = body_b;
    j->local_anchor_a = anchor_a;
    j->local_anchor_b = anchor_b;
    j->data.dist.rest_length = rest_length;
    return id;
}
int pcore_world_add_hinge_joint(PCoreWorld *w, int body_a, int body_b, Vec3 anchor_a, Vec3 anchor_b, Vec3 axis_a, Vec3 axis_b)
{
    if (!validate_joint_bodies(w, body_a, body_b))
        return PCORE_INVALID_INDEX;
    int id = alloc_joint_slot(w);
    if (id < 0)
        return PCORE_INVALID_INDEX;
    PCoreJoint *j = &w->joints[id];
    memset(j, 0, sizeof(PCoreJoint));
    j->active = true;
    j->type = PCORE_JOINT_HINGE;
    j->body_a = body_a;
    j->body_b = body_b;
    j->local_anchor_a = anchor_a;
    j->local_anchor_b = anchor_b;
    j->data.hinge.local_axis_a = axis_a;
    j->data.hinge.local_axis_b = axis_b;
    Vec3 na = axis_a;
    double la = sqrt(na.x * na.x + na.y * na.y + na.z * na.z);
    if (la > PCORE_EPSILON)
    {
        na.x /= la;
        na.y /= la;
        na.z /= la;
    }
    else
    {
        na = (Vec3){0.0, 0.0, 1.0};
    }
    Vec3 up = (fabs(na.x) < PCORE_AXIS_ALIGN_THRESH) ? (Vec3){1.0, 0.0, 0.0} : (Vec3){0.0, 1.0, 0.0};
    Vec3 ref_a = {na.y * up.z - na.z * up.y, na.z * up.x - na.x * up.z, na.x * up.y - na.y * up.x};
    double lr = sqrt(ref_a.x * ref_a.x + ref_a.y * ref_a.y + ref_a.z * ref_a.z);
    if (lr > PCORE_EPSILON)
    {
        ref_a.x /= lr;
        ref_a.y /= lr;
        ref_a.z /= lr;
    }
    j->data.hinge.local_ref_a = ref_a;
    Vec3 ax_a[AX_DIM];
    pcore_single_quat_axes(w->bodies[body_a].rot, ax_a);
    Vec3 w_ref = {
        ax_a[AX_X].x * ref_a.x + ax_a[AX_Y].x * ref_a.y + ax_a[AX_Z].x * ref_a.z,
        ax_a[AX_X].y * ref_a.x + ax_a[AX_Y].y * ref_a.y + ax_a[AX_Z].y * ref_a.z,
        ax_a[AX_X].z * ref_a.x + ax_a[AX_Y].z * ref_a.y + ax_a[AX_Z].z * ref_a.z};
    if (body_b >= 0)
    {
        Vec3 ax_b[AX_DIM];
        pcore_single_quat_axes(w->bodies[body_b].rot, ax_b);
        j->data.hinge.local_ref_b = (Vec3){
            ax_b[AX_X].x * w_ref.x + ax_b[AX_X].y * w_ref.y + ax_b[AX_X].z * w_ref.z,
            ax_b[AX_Y].x * w_ref.x + ax_b[AX_Y].y * w_ref.y + ax_b[AX_Y].z * w_ref.z,
            ax_b[AX_Z].x * w_ref.x + ax_b[AX_Z].y * w_ref.y + ax_b[AX_Z].z * w_ref.z};
    }
    else
    {
        j->data.hinge.local_ref_b = w_ref;
    }
    return id;
}
int pcore_world_add_slider_joint(PCoreWorld *w, int body_a, int body_b, Vec3 anchor_a, Vec3 anchor_b, Vec3 axis_a, Vec3 axis_b, double rest_offset)
{
    if (!validate_joint_bodies(w, body_a, body_b))
        return PCORE_INVALID_INDEX;
    int id = alloc_joint_slot(w);
    if (id < 0)
        return PCORE_INVALID_INDEX;
    PCoreJoint *j = &w->joints[id];
    memset(j, 0, sizeof(PCoreJoint));
    j->active = true;
    j->type = PCORE_JOINT_SLIDER;
    j->body_a = body_a;
    j->body_b = body_b;
    j->local_anchor_a = anchor_a;
    j->local_anchor_b = anchor_b;
    j->data.slider.local_axis_a = axis_a;
    j->data.slider.local_axis_b = axis_b;
    j->data.slider.rest_offset = rest_offset;
    return id;
}
bool pcore_world_remove_joint(PCoreWorld *w, int joint_id)
{
    if (!w || joint_id < 0 || joint_id >= w->joint_count || !w->joints[joint_id].active)
        return false;
    w->joints[joint_id].active = false;
    w->free_joints[w->free_joint_count++] = joint_id;
    return true;
}
void pcore_world_set_joint_softness(PCoreWorld *w, int joint_id, double frequency_hz, double damping, bool tension_only)
{
    if (!w || joint_id < 0 || joint_id >= w->joint_count || !w->joints[joint_id].active)
        return;
    PCoreJoint *j = &w->joints[joint_id];
    j->frequency_hz = frequency_hz;
    j->damping = damping;
    j->tension_only = tension_only;
}
void pcore_world_set_joint_limit(PCoreWorld *w, int joint_id, bool enable, double lower_limit, double upper_limit)
{
    if (!w || joint_id < 0 || joint_id >= w->joint_count || !w->joints[joint_id].active)
        return;
    PCoreJoint *j = &w->joints[joint_id];
    j->enable_limit = enable;
    j->lower_limit = lower_limit;
    j->upper_limit = upper_limit;
}
void pcore_world_set_joint_motor(PCoreWorld *w, int joint_id, bool enable, double motor_speed, double max_motor_force)
{
    if (!w || joint_id < 0 || joint_id >= w->joint_count || !w->joints[joint_id].active)
        return;
    PCoreJoint *j = &w->joints[joint_id];
    j->enable_motor = enable;
    j->motor_speed = motor_speed;
    j->max_motor_force = max_motor_force;
}
void pcore_world_set_mass(PCoreWorld *w, int body_id, double mass)
{
    if (!w || body_id < 0 || body_id >= w->body_count || !w->bodies[body_id].active)
        return;
    PCoreBody *b = &w->bodies[body_id];
    if (b->shape == PCORE_SHAPE_MESH)
        return;
    b->mass = mass;
    update_body_inertia(b);
}
void pcore_world_set_rotation(PCoreWorld *w, int body_id, Quat rot)
{
    if (!w || body_id < 0 || body_id >= w->body_count || !w->bodies[body_id].active)
        return;
    double n = sqrt(rot.w * rot.w + rot.x * rot.x + rot.y * rot.y + rot.z * rot.z);
    if (n <= PCORE_EPSILON)
        return;
    PCoreBody *b = &w->bodies[body_id];
    b->rot = (Quat){rot.w / n, rot.x / n, rot.y / n, rot.z / n};
    /* 惯量是在体坐标里算的，不随朝向变；只需要重算 AABB */
    compute_body_aabb(b);
}
void pcore_world_set_collision_filter(PCoreWorld *w, int body_id, uint32_t category_bits, uint32_t mask_bits)
{
    if (!w || body_id < 0 || body_id >= w->body_count || !w->bodies[body_id].active)
        return;
    w->bodies[body_id].category_bits = category_bits;
    w->bodies[body_id].mask_bits = mask_bits;
}
void pcore_world_set_ccd(PCoreWorld *w, int body_id, double motion_threshold)
{
    if (!w || body_id < 0 || body_id >= w->body_count || !w->bodies[body_id].active)
        return;
    w->bodies[body_id].ccd_motion_threshold = (motion_threshold > 0.0) ? motion_threshold : 0.0;
}
bool pcore_world_get_body_aabb(const PCoreWorld *w, int body_id, PCoreAABB *out_aabb)
{
    if (!w || !out_aabb || body_id < 0 || body_id >= w->body_count || !w->bodies[body_id].active)
        return false;
    *out_aabb = w->bodies[body_id].aabb;
    return true;
}
void pcore_world_apply_impulse(PCoreWorld *w, int body_id, Vec3 impulse, Vec3 contact_r)
{
    if (!w || body_id < 0 || body_id >= w->body_count || !w->bodies[body_id].active)
        return;
    pcore_single_apply_impulse(&w->bodies[body_id], impulse, contact_r);
}
void pcore_world_apply_force(PCoreWorld *w, int body_id, Vec3 force, Vec3 contact_r)
{
    if (!w || body_id < 0 || body_id >= w->body_count || !w->bodies[body_id].active)
        return;
    pcore_single_apply_force(&w->bodies[body_id], force, contact_r);
}
void pcore_world_apply_torque(PCoreWorld *w, int body_id, Vec3 torque)
{
    if (!w || body_id < 0 || body_id >= w->body_count || !w->bodies[body_id].active)
        return;
    PCoreBody *b = &w->bodies[body_id];
    if (b->mass <= 0.0)
        return;
    if (torque.x * torque.x + torque.y * torque.y + torque.z * torque.z > PCORE_FORCE_WAKE_EPS_SQ)
    {
        b->sleeping = false;
        b->sleep_timer = 0.0;
    }
    b->torque.x += torque.x;
    b->torque.y += torque.y;
    b->torque.z += torque.z;
}
void pcore_world_clear_forces(PCoreWorld *w)
{
    if (!w)
        return;
    for (int i = 0; i < w->body_count; ++i)
    {
        if (!w->bodies[i].active)
            continue;
        w->bodies[i].force = (Vec3){0.0, 0.0, 0.0};
        w->bodies[i].torque = (Vec3){0.0, 0.0, 0.0};
    }
}
static bool are_bodies_joint_connected(const PCoreWorld *w, int idx_a, int idx_b)
{
    for (int j = 0; j < w->joint_count; ++j)
    {
        if (!w->joints[j].active)
            continue;
        int ja = w->joints[j].body_a;
        int jb = w->joints[j].body_b;
        if ((ja == idx_a && jb == idx_b) || (ja == idx_b && jb == idx_a))
            return true;
    }
    return false;
}
static void carry_over_warm_impulses(PCoreWorld *w)
{
    const double match_dist_sq = PCORE_WARM_MATCH_DIST * PCORE_WARM_MATCH_DIST;
    for (int m = 0; m < w->manifold_count; ++m)
    {
        PCoreManifold *cur = &w->manifolds[m];
        for (int pm = 0; pm < w->prev_manifold_count; ++pm)
        {
            const PCoreManifold *prev = &w->prev_manifolds[pm];
            if (prev->point_count <= 0)
                continue;
            if (cur->body_a != prev->body_a || cur->body_b != prev->body_b || cur->plane_idx != prev->plane_idx)
                continue;
            for (int i = 0; i < cur->point_count; ++i)
            {
                PCoreContactPoint *cp = &cur->points[i];
                int best_j = PCORE_INVALID_INDEX;
                double best_d2 = match_dist_sq;
                for (int j = 0; j < prev->point_count; ++j)
                {
                    double dx = cp->world_pt.x - prev->points[j].world_pt.x;
                    double dy = cp->world_pt.y - prev->points[j].world_pt.y;
                    double dz = cp->world_pt.z - prev->points[j].world_pt.z;
                    double d2 = dx * dx + dy * dy + dz * dz;
                    if (d2 < best_d2)
                    {
                        best_d2 = d2;
                        best_j = j;
                    }
                }
                if (best_j >= 0)
                {
                    cp->acc_jn = prev->points[best_j].acc_jn * PCORE_WARM_START_FACTOR;
                    cp->acc_jt1 = prev->points[best_j].acc_jt1 * PCORE_WARM_START_FACTOR;
                    cp->acc_jt2 = prev->points[best_j].acc_jt2 * PCORE_WARM_START_FACTOR;
                }
            }
            break;
        }
    }
}
static void reset_joint_accumulators(PCoreJoint *j)
{
    if (j->type == PCORE_JOINT_DISTANCE)
    {
        j->data.dist.acc_j = 0.0;
    }
    else if (j->type == PCORE_JOINT_BALL)
    {
        memset(j->data.ball.acc_j, 0, sizeof(j->data.ball.acc_j));
    }
    else if (j->type == PCORE_JOINT_HINGE)
    {
        memset(j->data.hinge.acc_j, 0, sizeof(j->data.hinge.acc_j));
        memset(j->data.hinge.acc_ang_j, 0, sizeof(j->data.hinge.acc_ang_j));
        j->data.hinge.acc_motor_j = 0.0;
        j->data.hinge.acc_limit_j = 0.0;
    }
    else if (j->type == PCORE_JOINT_SLIDER)
    {
        memset(j->data.slider.acc_j, 0, sizeof(j->data.slider.acc_j));
        memset(j->data.slider.acc_ang_j, 0, sizeof(j->data.slider.acc_ang_j));
        j->data.slider.acc_motor_j = 0.0;
        j->data.slider.acc_limit_j = 0.0;
    }
}
static void apply_swept_ccd_clamp(PCoreWorld *w, int body_idx, Vec3 start_pos)
{
    PCoreBody *b = &w->bodies[body_idx];
    Vec3 delta = {b->pos.x - start_pos.x, b->pos.y - start_pos.y, b->pos.z - start_pos.z};
    double dist = sqrt(delta.x * delta.x + delta.y * delta.y + delta.z * delta.z);
    if (dist <= b->ccd_motion_threshold || dist <= PCORE_MIN_DIST_EPS)
        return;
    Vec3 dir = {delta.x / dist, delta.y / dist, delta.z / dist};
    double core_r = (b->shape == PCORE_SHAPE_BOX)
                        ? fmin(b->half_extents.x, fmin(b->half_extents.y, b->half_extents.z))
                        : b->radius;
    uint32_t saved_cat = b->category_bits;
    b->category_bits = 0;
    PCoreRayHit hit;
    if (pcore_world_raycast(w, start_pos, dir, dist + core_r, b->mask_bits, &hit))
    {
        if (hit.body_id >= 0 && are_bodies_joint_connected(w, body_idx, hit.body_id))
        {
            b->category_bits = saved_cat;
            return;
        }
        double safe_travel = hit.distance - core_r + PCORE_CCD_CONTACT_BIAS;
        if (safe_travel < 0.0)
            safe_travel = 0.0;
        if (safe_travel < dist)
        {
            b->pos.x = start_pos.x + dir.x * safe_travel;
            b->pos.y = start_pos.y + dir.y * safe_travel;
            b->pos.z = start_pos.z + dir.z * safe_travel;
        }
    }
    b->category_bits = saved_cat;
}
/* 平方反比引力：把每个源对刚体的吸引力累加到 force 上（每步清空）。
   质量为零的刚体不参与（静态体当锚点用）。 */
/* ---- 阶段 A：平方反比引力场的 Yoshida 四阶辛积分 -------------------------
   一阶版把引力当外力累加进 b->force，再由半隐式欧拉推进，积分器只有一阶，
   长轨道会明显甩出去。这里改成算子分裂：先单独把光滑引力场用四阶辛格式推 dt，
   再交给 pcore_single_step 处理匀强重力 / 外部持续力 / 阻尼 / 碰撞约束。

   对称组合（Forest-Ruth / Yoshida）：
       D(c1) K(d1) D(c2) K(d2) D(c3) K(d3) D(c4)
   c = { w1/2, (w1+w0)/2, (w1+w0)/2, w1/2 }
   d = { w1, w0, w1 }
   w1 = 1/(2 - 2^(1/3)),  w0 = -2^(1/3) / (2 - 2^(1/3))
   两组常数各自求和都是 1，整体时间步长守恒；d 中出现负系数是四阶格式的固有代价。 */

/* 在当前位置重新评估所有激活引力源的平方反比加速度（不含自作用） */
static void gravity_accel(const PCoreWorld *w, int body_idx, const PCoreBody *b, Vec3 *out_acc)
{
    out_acc->x = 0.0;
    out_acc->y = 0.0;
    out_acc->z = 0.0;
    if (w->gravity_source_count <= 0)
        return;
    /* 匀强重力也一起进四阶辛格式：这样"中心天体 + 地面重力"的混合场里
       自由落体不会有每步 ½gΔt² 的位置截断误差 */
    double eps2 = w->gravity_softening * w->gravity_softening;
    out_acc->y -= w->gravity;
    for (int s = 0; s < w->gravity_source_count; ++s)
    {
        const PCoreGravitySource *g = &w->gravity_sources[s];
        if (!g->active || g->mu == 0.0)
            continue;
        if (g->body_id == body_idx)
            continue; /* 不自己吸自己 */
        Vec3 src = g->pos;
        if (g->body_id >= 0 && g->body_id < w->body_count && w->bodies[g->body_id].active)
            src = w->bodies[g->body_id].pos; /* 跟随刚体的源 */
        Vec3 d = v3_sub(src, b->pos);
        double r2 = v3_dot(d, d) + eps2;
        if (r2 < 1e-12)
            continue;
        double k = g->mu / (r2 * sqrt(r2)); /* mu / r^3 */
        out_acc->x += d.x * k;
        out_acc->y += d.y * k;
        out_acc->z += d.z * k;
    }
}

/* 位置漂移：x += p/m * h */
static void gravity_drift(PCoreWorld *w, double h)
{
    for (int i = 0; i < w->body_count; ++i)
    {
        PCoreBody *b = &w->bodies[i];
        if (!b->active || b->sleeping || b->mass <= 0.0)
            continue;
        double h_over_m = h / b->mass;
        b->pos.x += b->mom.x * h_over_m;
        b->pos.y += b->mom.y * h_over_m;
        b->pos.z += b->mom.z * h_over_m;
    }
}

/* 速度踢动：p += F(x) * h，先把所有加速度算完再统一更新，
   这样 N 体模式下每个刚体看到的都是同一时刻的邻居位置（不是 Gauss-Seidel 顺序） */
static void gravity_kick(PCoreWorld *w, double h)
{
    Vec3 acc[PCORE_MAX_BODIES];
    for (int i = 0; i < w->body_count; ++i)
    {
        PCoreBody *b = &w->bodies[i];
        if (!b->active || b->sleeping || b->mass <= 0.0)
            continue;
        gravity_accel(w, i, b, &acc[i]);
    }
    for (int i = 0; i < w->body_count; ++i)
    {
        PCoreBody *b = &w->bodies[i];
        if (!b->active || b->sleeping || b->mass <= 0.0)
            continue;
        double hm = b->mass * h;
        b->mom.x += acc[i].x * hm;
        b->mom.y += acc[i].y * hm;
        b->mom.z += acc[i].z * hm;
    }
}

/* 对一个子步 dt 施加四阶辛引力推进（没有引力源时直接返回） */
static void integrate_gravity_yoshida(PCoreWorld *w, double dt)
{
    if (!w || w->gravity_source_count <= 0 || dt <= 0.0)
        return;
    static const double c[4] = {0.6756035959798288, -0.1756035959798288,
                                -0.1756035959798288, 0.6756035959798288};
    static const double d[3] = {1.3512071919596578, -1.7024143839193154,
                                1.3512071919596578};
    for (int stage = 0; stage < 3; ++stage)
    {
        gravity_drift(w, c[stage] * dt);
        gravity_kick(w, d[stage] * dt);
    }
    gravity_drift(w, c[3] * dt);
}

int pcore_world_add_gravity_source(PCoreWorld *w, Vec3 pos, double mu)
{
    if (!w || w->gravity_source_count >= PCORE_MAX_GRAVITY_SOURCES)
        return PCORE_INVALID_INDEX;
    int id = w->gravity_source_count++;
    w->gravity_sources[id].active = true;
    w->gravity_sources[id].pos = pos;
    w->gravity_sources[id].mu = mu;
    w->gravity_sources[id].body_id = -1;
    /* 有引力源就不该让刚体“睡着”，否则轨道会突然冻住 */
    for (int i = 0; i < w->body_count; ++i)
    {
        w->bodies[i].sleeping = false;
        w->bodies[i].sleep_timer = 0.0;
    }
    return id;
}

int pcore_world_add_gravity_source_for_body(PCoreWorld *w, int body_id, double mu)
{
    if (!w || body_id < 0 || body_id >= w->body_count || !w->bodies[body_id].active)
        return PCORE_INVALID_INDEX;
    if (w->gravity_source_count >= PCORE_MAX_GRAVITY_SOURCES)
        return PCORE_INVALID_INDEX;
    int id = w->gravity_source_count++;
    w->gravity_sources[id].active = true;
    w->gravity_sources[id].pos = w->bodies[body_id].pos;
    w->gravity_sources[id].mu = mu;
    w->gravity_sources[id].body_id = body_id;
    for (int i = 0; i < w->body_count; ++i)
    {
        w->bodies[i].sleeping = false;
        w->bodies[i].sleep_timer = 0.0;
    }
    return id;
}

void pcore_world_clear_gravity_sources(PCoreWorld *w)
{
    if (!w)
        return;
    memset(w->gravity_sources, 0, sizeof(w->gravity_sources));
    w->gravity_source_count = 0;
}

void pcore_world_set_gravity_source_pos(PCoreWorld *w, int idx, Vec3 pos)
{
    if (!w || idx < 0 || idx >= w->gravity_source_count)
        return;
    w->gravity_sources[idx].pos = pos;
}

void pcore_world_set_gravity_source_mu(PCoreWorld *w, int idx, double mu)
{
    if (!w || idx < 0 || idx >= w->gravity_source_count)
        return;
    w->gravity_sources[idx].mu = mu;
}

void pcore_world_set_gravity_softening(PCoreWorld *w, double softening)
{
    if (!w)
        return;
    w->gravity_softening = (softening > 0.0) ? softening : 0.0;
}

/* 把刚体摆成以某个源为中心的圆轨道：v = sqrt(mu / r)，方向沿切向 */
void pcore_world_set_circular_orbit(PCoreWorld *w, int body_id, int source_idx)
{
    if (!w || body_id < 0 || body_id >= w->body_count || !w->bodies[body_id].active)
        return;
    if (source_idx < 0 || source_idx >= w->gravity_source_count)
        return;
    const PCoreGravitySource *g = &w->gravity_sources[source_idx];
    Vec3 src = g->pos;
    if (g->body_id >= 0 && g->body_id < w->body_count && w->bodies[g->body_id].active)
        src = w->bodies[g->body_id].pos;
    PCoreBody *b = &w->bodies[body_id];
    Vec3 r = v3_sub(b->pos, src);
    double dist = v3_len(r);
    if (dist < 1e-9 || g->mu <= 0.0)
        return;
    Vec3 up = {0.0, 1.0, 0.0};
    Vec3 tangent = v3_cross(r, up);
    if (v3_len_sq(tangent) < 1e-12)
    {
        /* 半径和 Y 轴共线时换一个参考轴 */
        Vec3 fallback = {1.0, 0.0, 0.0};
        tangent = v3_cross(r, fallback);
    }
    double tl = v3_len(tangent);
    if (tl < 1e-12)
        return;
    tangent = v3_scale(tangent, 1.0 / tl);
    double speed = sqrt(g->mu / dist);
    b->mom = v3_scale(tangent, speed * b->mass);
    b->sleeping = false;
    b->sleep_timer = 0.0;
}

void pcore_world_step(PCoreWorld *w, double dt, int solver_iterations)
{
    if (!w || dt <= 0.0)
        return;
    if (solver_iterations < PCORE_MIN_SOLVER_ITERS)
        solver_iterations = PCORE_MIN_SOLVER_ITERS;
    /* 阶段 A：光滑保守引力场单独用四阶辛格式推进（算子分裂） */
    integrate_gravity_yoshida(w, dt);
    /* 阶段 B：匀强重力 / 外力 / 阻尼 / 旋转 / CCD / 碰撞与约束 */
    int sap_indices[PCORE_MAX_BODIES];
    int sap_count = 0;
    for (int i = 0; i < w->body_count; ++i)
    {
        PCoreBody *b = &w->bodies[i];
        if (!b->active)
            continue;
        if (!b->sleeping && b->mass > 0.0)
        {
            Vec3 old_pos = b->pos;
            /* 有引力源时：自由飞行与匀强重力都已经由阶段 A 的四阶辛格式处理过，
               这里的 g 必须传 0，否则匀强重力会被算两遍 */
            pcore_single_step(b, &w->materials[b->mat_id], dt,
                              (w->gravity_source_count > 0) ? 0.0 : w->gravity, w->medium_density,
                              w->gravity_source_count == 0);
            if (b->ccd_motion_threshold > 0.0)
            {
                apply_swept_ccd_clamp(w, i, old_pos);
            }
            compute_body_aabb(b);
        }
        sap_indices[sap_count++] = i;
    }
    for (int i = 1; i < sap_count; ++i)
    {
        int key_idx = sap_indices[i];
        double key_x = w->bodies[key_idx].aabb.min.x;
        int j = i - 1;
        while (j >= 0 && w->bodies[sap_indices[j]].aabb.min.x > key_x)
        {
            sap_indices[j + 1] = sap_indices[j];
            j--;
        }
        sap_indices[j + 1] = key_idx;
    }
    w->manifold_count = 0;
    int max_m = PCORE_MAX_BODIES * PCORE_MANIFOLD_CAP_MULT;
    for (int i = 0; i < w->body_count; ++i)
    {
        const PCoreBody *b = &w->bodies[i];
        if (!b->active || b->mass <= 0.0 || b->sleeping)
            continue;
        for (int p = 0; p < w->plane_count; ++p)
        {
            if (w->manifold_count >= max_m)
                break;
            PCorePairProp prop = query_pair(w, b->mat_id, w->planes[p].mat_id);
            if (pcore_pair_detect_plane(b, i, &w->planes[p], p, prop, &w->manifolds[w->manifold_count]))
            {
                w->manifold_count++;
            }
        }
    }
    for (int si = 0; si < sap_count; ++si)
    {
        int idx_a = sap_indices[si];
        const PCoreBody *ba = &w->bodies[idx_a];
        double max_x_a = ba->aabb.max.x;
        for (int sj = si + 1; sj < sap_count; ++sj)
        {
            if (w->manifold_count >= max_m)
                break;
            int idx_b = sap_indices[sj];
            const PCoreBody *bb = &w->bodies[idx_b];
            if (bb->aabb.min.x > max_x_a)
                break;
            if (ba->sleeping && bb->sleeping)
                continue;
            if (ba->mass <= 0.0 && bb->mass <= 0.0)
                continue;
            if (!aabb_overlap(&ba->aabb, &bb->aabb))
                continue;
            int lo = (idx_a < idx_b) ? idx_a : idx_b;
            int hi = (idx_a < idx_b) ? idx_b : idx_a;
            const PCoreBody *b1 = &w->bodies[lo];
            const PCoreBody *b2 = &w->bodies[hi];
            if ((b1->category_bits & b2->mask_bits) == 0 || (b2->category_bits & b1->mask_bits) == 0)
                continue;
            if (are_bodies_joint_connected(w, lo, hi))
                continue;
            PCorePairProp prop = query_pair(w, b1->mat_id, b2->mat_id);
            if (pcore_pair_detect_bodies(b1, lo, b2, hi, prop, &w->manifolds[w->manifold_count]))
            {
                w->manifold_count++;
            }
        }
    }
    for (int j = 0; j < w->joint_count; ++j)
    {
        if (w->joints[j].active)
            reset_joint_accumulators(&w->joints[j]);
    }
    carry_over_warm_impulses(w);
    for (int m = 0; m < w->manifold_count; ++m)
    {
        pcore_pair_warm_start(w->bodies, &w->manifolds[m]);
    }
    double restitution_slop = PCORE_RESTITUTION_SLOP_G_MULT * w->gravity * dt;
    for (int iter = 0; iter < solver_iterations; ++iter)
    {
        for (int m = 0; m < w->manifold_count; ++m)
        {
            pcore_pair_solve_velocity(w->bodies, &w->manifolds[m], restitution_slop);
        }
        for (int j = 0; j < w->joint_count; ++j)
        {
            pcore_joint_solve_velocity(w->bodies, &w->joints[j], dt);
        }
    }
    for (int m = 0; m < w->manifold_count; ++m)
    {
        pcore_pair_solve_position(w->bodies, &w->manifolds[m]);
    }
    for (int j = 0; j < w->joint_count; ++j)
    {
        pcore_joint_solve_position(w->bodies, &w->joints[j]);
    }
    for (int i = 0; i < w->body_count; ++i)
    {
        PCoreBody *b = &w->bodies[i];
        if (b->active && !b->sleeping && b->mass > 0.0)
            compute_body_aabb(b);
    }
    w->prev_manifold_count = w->manifold_count;
    if (w->manifold_count > 0)
    {
        memcpy(w->prev_manifolds, w->manifolds, sizeof(PCoreManifold) * (size_t)w->manifold_count);
    }
    bool has_support[PCORE_MAX_BODIES] = {false};
    for (int m = 0; m < w->manifold_count; ++m)
    {
        int ia = w->manifolds[m].body_a;
        int ib = w->manifolds[m].body_b;
        has_support[ia] = true;
        if (ib >= 0)
        {
            has_support[ib] = true;
            if (!w->bodies[ia].sleeping && w->bodies[ib].sleeping)
            {
                w->bodies[ib].sleeping = false;
                w->bodies[ib].sleep_timer = 0.0;
            }
            else if (!w->bodies[ib].sleeping && w->bodies[ia].sleeping)
            {
                w->bodies[ia].sleeping = false;
                w->bodies[ia].sleep_timer = 0.0;
            }
        }
    }
    for (int j = 0; j < w->joint_count; ++j)
    {
        if (w->joints[j].active)
        {
            has_support[w->joints[j].body_a] = true;
            if (w->joints[j].body_b >= 0)
                has_support[w->joints[j].body_b] = true;
        }
    }
    for (int i = 0; i < w->body_count; ++i)
    {
        PCoreBody *b = &w->bodies[i];
        if (!b->active || b->mass <= 0.0 || b->sleeping)
            continue;
        if (!has_support[i])
        {
            b->sleep_timer = 0.0;
            continue;
        }
        Vec3 axes[AX_DIM];
        pcore_single_quat_axes(b->rot, axes);
        Vec3 w_vec = pcore_single_ang_vel(b, axes);
        double lin_v = sqrt(b->mom.x * b->mom.x + b->mom.y * b->mom.y + b->mom.z * b->mom.z) / b->mass;
        double ang_v = sqrt(w_vec.x * w_vec.x + w_vec.y * w_vec.y + w_vec.z * w_vec.z);
        /* 有平方反比引力源时不允许睡眠：远地点的速度可能很小，
           一旦睡下去轨道就冻死了 */
        if (w->gravity_source_count == 0 &&
            lin_v < PCORE_SLEEP_LIN_VEL_THRESH && ang_v < PCORE_SLEEP_ANG_VEL_THRESH)
        {
            b->sleep_timer += dt;
            if (b->sleep_timer > PCORE_SLEEP_TIME_THRESH)
            {
                b->sleeping = true;
                b->mom = (Vec3){0.0, 0.0, 0.0};
                b->ang_mom = (Vec3){0.0, 0.0, 0.0};
            }
        }
        else
        {
            b->sleep_timer = 0.0;
        }
    }
    pcore_world_clear_forces(w);
}