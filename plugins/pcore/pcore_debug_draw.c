#include "pcore_debug_draw.h"

#include <math.h>
#include <stdbool.h>
#include <string.h>

/* This file **depends on no pcore kernel header**: standard math.h plus a local three-double struct only.
   It used to include pcore_math.h / pcore_types.h (to borrow Vec3 and a few constants);
   after the move into the plugin those symbols are defined locally, so the kernel directory holds no view code. */
typedef struct
{
    double x, y, z;
} DdVec3;

enum
{
    DD_TRI = 3,               /* the triangle's three vertex indices */
    DD_FACET_MAX = 128,       /* facet table capacity (same order as the kernel's PCORE_CONVEX_FACET_MAX) */
    DD_FACET_MAX_VERTS = 24,  /* beyond this vertex count give up outright (matches the kernel) */
    DD_EDGE_MAX = DD_FACET_MAX * DD_TRI
};

/* ============================================================================
   The convex hull's view edge table (**pure function**: vertex stream in, index pairs out, no world access, no allocation)

   Nothing here is cached after commit 3: the caller supplies the buffer, the function only does geometry.

   Face enumeration reuses the kernel's "three points fix a face + all points on one side" criterion (both
   sides only look at geometry, but the kernel copy also owns the half-space plane table, different duties,
   so each keeps its own instead of shoving render topology back into the asset struct to save 40 lines).
   The edge table must drop the coplanar diagonals left by triangulation: when two adjacent face normals
   are almost parallel, the edge between them is really an interior diagonal of one plane and must not be drawn.
   ============================================================================ */

/* Three points fix a face + all points on one side; returns the pre-dedup triangle facet count, facet data goes into the caller's arrays.
   Arrays are consumed in lockstep: n[f] is the normal, d[f] the offset, i[f][3] the three vertex indices. */

static int dd_collect_facets(const DdVec3 *verts, int n, DdVec3 *fn, double *fd, int fi[][DD_TRI])
{
    if (n < 4 || n > DD_FACET_MAX_VERTS)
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
                DdVec3 e1 = {verts[j].x - verts[i].x, verts[j].y - verts[i].y, verts[j].z - verts[i].z};
                DdVec3 e2 = {verts[k].x - verts[i].x, verts[k].y - verts[i].y, verts[k].z - verts[i].z};
                DdVec3 nr = {e1.y * e2.z - e1.z * e2.y, e1.z * e2.x - e1.x * e2.z, e1.x * e2.y - e1.y * e2.x};
                double nl = sqrt(nr.x * nr.x + nr.y * nr.y + nr.z * nr.z);
                if (nl <= tol) /* collinear, degenerate triple */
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
                    fn[facet_count] = (DdVec3){-nr.x, -nr.y, -nr.z};
                    fd[facet_count] = -d;
                }
                else
                {
                    continue; /* this plane cuts through the hull, so it is not a face */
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

/* Build the edge table into the caller's buffer: returns the number of edges written. */
static int dd_build_edges(const DdVec3 *verts, int n, int *out_edges, int max_edges)
{
    if (!out_edges || max_edges <= 0)
        return 0;

    DdVec3 fn[DD_FACET_MAX];
    double fd[DD_FACET_MAX];
    int fi[DD_FACET_MAX][DD_TRI];
    int facet_count = dd_collect_facets(verts, n, fn, fd, fi);
    if (facet_count == 0)
        return 0;

    int ea[DD_EDGE_MAX];
    int eb[DD_EDGE_MAX];
    DdVec3 en1[DD_EDGE_MAX];
    DdVec3 en2[DD_EDGE_MAX];
    int eu[DD_EDGE_MAX];
    int edge_total = 0;

    for (int f = 0; f < facet_count; ++f)
    {
        for (int e = 0; e < DD_TRI; ++e)
        {
            int va = fi[f][e];
            int vb = fi[f][(e + 1) % DD_TRI];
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
    if (!points_xyz || point_count < 4 || point_count > DD_FACET_MAX_VERTS || !out_edge_indices ||
        max_edges <= 0)
        return 0;
    /* PCoreRenderPart.points is a packed 3 * count array of doubles; DdVec3 is exactly three doubles,
       so it can be used in place as a DdVec3 array, no copy needed. */
    const DdVec3 *verts = (const DdVec3 *)points_xyz;
    return dd_build_edges(verts, point_count, out_edge_indices, max_edges);
}
