#ifndef PCORE_DEBUG_DRAW_H
#define PCORE_DEBUG_DRAW_H

/* Convex-hull wireframe edge-table builder -- **a plugin-internal geometry helper, not part of the physics kernel**.

   It used to hang under sdk/pcore as an "external helper", but its only caller is this plugin (the render bridge).
   The wrap-up commit moved it out of the kernel directory for good:
   - no PCORE_API export marker any more, not compiled into the pcore core library (keeps the public ABI clean);
   - includes no pcore kernel header, only standard math.h;
   - pure function: vertex stream in, index pairs out, no malloc / no free / touches no global state,
     so any number of threads may call it concurrently.

   Kernel side: PCoreWorld holds no view data at all, `PCoreRenderPart.edges` is always NULL / 0,
   callers that want wireframes bring their own buffer and call this function. */

#ifdef __cplusplus
extern "C" {
#endif

/* Build the convex hull's wireframe edge table (coplanar triangulation diagonals already removed).
   Returns the number of edges written; 0 means degenerate geometry / vertex count out of range / buffer too small.
   points_xyz must be 3 * point_count contiguous doubles (that is exactly PCoreRenderPart.points' layout).
   out_edge_indices gets two vertex indices per edge (2 * edge count ints). */
int pcore_debug_build_convex_edges(const double *points_xyz, int point_count, int *out_edge_indices, int max_edges);

#ifdef __cplusplus
}
#endif

#endif
