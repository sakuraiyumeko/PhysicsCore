#include "pcore_debug_draw.h"

#include <math.h>
#include <string.h>

#include "pcore_math.h"

/* ============================================================================
   凸包的视图棱表（**纯函数**：顶点流进、索引对出，不碰世界、不分配）

   提交 3 之后这里不再有任何缓存：调用方给缓冲区，函数只负责几何。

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

/* 生成棱表并写进调用方缓冲区：返回写入的棱数。 */
static int dd_build_edges(const Vec3 *verts, int n, int *out_edges, int max_edges)
{
    if (!out_edges || max_edges <= 0)
        return 0;

    Vec3 fn[DD_FACET_MAX];
    double fd[DD_FACET_MAX];
    int fi[DD_FACET_MAX][PCORE_TRI_INDICES];
    int facet_count = dd_collect_facets(verts, n, fn, fd, fi);
    if (facet_count == 0)
        return 0;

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

    int keep = 0;
    for (int q = 0; q < edge_total && keep < max_edges; ++q)
    {
        bool coplanar = (eu[q] >= 2) &&
                        (fabs(en1[q].x * en2[q].x + en1[q].y * en2[q].y + en1[q].z * en2[q].z) > 1.0 - 1e-6);
        if (coplanar)
            continue;
        out_edges[keep * 2 + 0] = ea[q];
        out_edges[keep * 2 + 1] = eb[q];
        keep++;
    }
    return keep;
}

int pcore_debug_build_convex_edges(const double *points_xyz, int point_count, int *out_edge_indices, int max_edges)
{
    if (!points_xyz || point_count < 4 || point_count > PCORE_CONVEX_FACET_MAX_VERTS || !out_edge_indices ||
        max_edges <= 0)
        return 0;
    /* PCoreRenderPart.points 是 3 * count 个 double 的紧凑布局；Vec3 就是三个 double，
       所以可以直接原地当 Vec3 数组用，不需要拷贝。 */
    const Vec3 *verts = (const Vec3 *)points_xyz;
    return dd_build_edges(verts, point_count, out_edge_indices, max_edges);
}
