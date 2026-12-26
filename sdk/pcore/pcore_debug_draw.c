#include "pcore_debug_draw.h"

#include <math.h>

#include "pcore_math.h"
#include "pcore_platform.h"
#include "pcore_world.h"

/* ============================================================================
   凸包的视图棱表（惰性 + 按 shape_id 缓存）

   面枚举沿用内核里那份"三点定面 + 全点同侧"的判据（两边都只看几何，
   但内核那份还要负责半空间平面表，职责不同，所以各自保留一份，
   不为了少 40 行代码把渲染拓扑塞回资产结构体里）。
   棱表要去掉三角剖分留下的共面对角线：一对相邻面法线几乎平行时，
   它们之间的那条边其实是同一个平面的内部对角线，不该画。
   ============================================================================ */

/* 三点定面 + 全点同侧；返回去重前的三角形面数量，面数据写进调用方给的数组。
   数组成对使用：n[f] 是法线，d[f] 是偏移，i[f][3] 是三个顶点下标。 */
#define DD_FACET_MAX PCORE_CONVEX_FACET_MAX
#define DD_EDGE_MAX (DD_FACET_MAX * PCORE_TRI_INDICES)

static int dd_collect_facets(const Vec3 *verts, int n, Vec3 *fn, double *fd, int fi[][PCORE_TRI_INDICES])
{
    if (n < 4 || n > PCORE_CONVEX_FACET_MAX_VERTS)
        return 0;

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

    int facet_count = 0;
    for (int i = 0; i < n && facet_count < DD_FACET_MAX; ++i)
    {
        for (int j = i + 1; j < n && facet_count < DD_FACET_MAX; ++j)
        {
            for (int k = j + 1; k < n && facet_count < DD_FACET_MAX; ++k)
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
                    fn[facet_count] = nr;
                    fd[facet_count] = d;
                }
                else if (mn >= -tol)
                {
                    fn[facet_count] = (Vec3){-nr.x, -nr.y, -nr.z};
                    fd[facet_count] = -d;
                }
                else
                {
                    continue; /* 平面把凸包切开了，不是面 */
                }
                fi[facet_count][0] = i;
                fi[facet_count][1] = j;
                fi[facet_count][2] = k;
                facet_count++;
            }
        }
    }
    return facet_count;
}

/* 生成棱表：返回顶点索引对数组（2 * count 个），失败返回 NULL。 */
static int *dd_build_edges(struct PCoreWorld *w, const Vec3 *verts, int n, int *out_edge_count)
{
    *out_edge_count = 0;

    Vec3 fn[DD_FACET_MAX];
    double fd[DD_FACET_MAX];
    int fi[DD_FACET_MAX][PCORE_TRI_INDICES];
    int facet_count = dd_collect_facets(verts, n, fn, fd, fi);
    if (facet_count == 0)
        return NULL;

    int ea[DD_EDGE_MAX];
    int eb[DD_EDGE_MAX];
    Vec3 en1[DD_EDGE_MAX];
    Vec3 en2[DD_EDGE_MAX];
    int eu[DD_EDGE_MAX];
    int edge_total = 0;

    for (int f = 0; f < facet_count; ++f)
    {
        for (int e = 0; e < PCORE_TRI_INDICES; ++e)
        {
            int va = fi[f][e];
            int vb = fi[f][(e + 1) % PCORE_TRI_INDICES];
            int found = -1;
            for (int q = 0; q < edge_total; ++q)
            {
                if ((ea[q] == va && eb[q] == vb) || (ea[q] == vb && eb[q] == va))
                {
                    found = q;
                    break;
                }
            }
            if (found < 0)
            {
                if (edge_total >= DD_EDGE_MAX)
                    continue;
                ea[edge_total] = va;
                eb[edge_total] = vb;
                en1[edge_total] = fn[f];
                en2[edge_total] = fn[f];
                eu[edge_total] = 1;
                edge_total++;
            }
            else
            {
                en2[found] = fn[f];
                if (eu[found] < 2)
                    eu[found]++;
            }
        }
    }

    int *out = (int *)pcore_allocator_alloc(&w->allocator, sizeof(int) * 2 * (size_t)edge_total);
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
        pcore_allocator_free(&w->allocator, out);
        return NULL;
    }
    *out_edge_count = keep;
    return out;
}

bool pcore_debug_draw_convex_edges(struct PCoreWorld *w, int shape_id, const int **out_edges, int *out_edge_count)
{
    if (!w || !out_edges || !out_edge_count || shape_id < 0 || shape_id >= PCORE_MAX_SHAPES)
        return false;
    PCoreDebugEdgeCache *slot = &w->debug_edges[shape_id];
    if (!slot->built)
    {
        const PCoreShapeAsset *s = &w->shapes[shape_id];
        if (!s->active || s->type != PCORE_SHAPE_CONVEX || !s->convex_verts || s->convex_vert_count <= 0)
            return false;
        slot->edges = dd_build_edges(w, s->convex_verts, s->convex_vert_count, &slot->edge_count);
        slot->built = 1; /* 建不出来也算建过：别每帧重试 O(n^4) 的面枚举 */
        if (!slot->edges)
            return false;
    }
    if (!slot->edges || slot->edge_count <= 0)
        return false;
    *out_edges = slot->edges;
    *out_edge_count = slot->edge_count;
    return true;
}

void pcore_debug_draw_drop_shape(struct PCoreWorld *w, int shape_id)
{
    if (!w || shape_id < 0 || shape_id >= PCORE_MAX_SHAPES)
        return;
    PCoreDebugEdgeCache *slot = &w->debug_edges[shape_id];
    if (slot->edges)
    {
        pcore_allocator_free(&w->allocator, slot->edges);
        slot->edges = NULL;
    }
    slot->edge_count = 0;
    slot->built = 0;
}
