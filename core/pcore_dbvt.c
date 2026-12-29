#include "pcore_world.h"

#include <math.h>
#include <string.h>

#include "pcore_math.h"
#include "pcore_shape.h"

/* ============================================================================
   Dynamic bounding volume tree (DBVT) -- serves global spatial queries only

   The broad phase is still a persistent SAP: changing the broad-phase enumeration order would
   change the per-manifold PGS order within a layer, and that is the crux of the "bit-for-bit
   reproducible" red line. This tree does **not** take part in narrow-phase pairing; it only takes
   pcore_world_raycast / overlap_sphere / overlap_aabb from O(N) down to O(log N).

   Three design points:
   1. **Fat AABBs**: leave the tree alone while the real AABB still fits the fat box. Resting /
      barely moving bodies cost zero refits;
   2. **Fixed-size pool + free list**: 2N node slots are embedded in PCoreWorld, zero malloc/free
      throughout;
   3. **AVL-style rotation balancing**: pick the sibling by the surface-area heuristic, recompute
      heights and rotate on the way back up, so inserting a column of vertically stacked bodies in
      order does not degenerate into a linked list.

   Node convention: parent/left/right are always node indices (-1 = none); the body index is kept
                    separately in body -- leaves have body >= 0, internal nodes body == -1.
   ============================================================================ */

#define DBVT_NULL (-1)

static inline double dbvt_area(const PCoreAABB *b)
{
    double x = b->max.x - b->min.x;
    double y = b->max.y - b->min.y;
    double z = b->max.z - b->min.z;
    return 2.0 * (x * y + y * z + z * x);
}

static inline PCoreAABB dbvt_union(const PCoreAABB *a, const PCoreAABB *b)
{
    PCoreAABB r;
    r.min.x = fmin(a->min.x, b->min.x);
    r.min.y = fmin(a->min.y, b->min.y);
    r.min.z = fmin(a->min.z, b->min.z);
    r.max.x = fmax(a->max.x, b->max.x);
    r.max.y = fmax(a->max.y, b->max.y);
    r.max.z = fmax(a->max.z, b->max.z);
    return r;
}

static inline PCoreAABB dbvt_fatten(const PCoreAABB *b)
{
    const double m = PCORE_DBVT_FAT_MARGIN;
    PCoreAABB r;
    r.min = (Vec3){b->min.x - m, b->min.y - m, b->min.z - m};
    r.max = (Vec3){b->max.x + m, b->max.y + m, b->max.z + m};
    return r;
}

static inline bool dbvt_contains(const PCoreAABB *outer, const PCoreAABB *inner)
{
    return inner->min.x >= outer->min.x && inner->max.x <= outer->max.x && inner->min.y >= outer->min.y &&
           inner->max.y <= outer->max.y && inner->min.z >= outer->min.z && inner->max.z <= outer->max.z;
}

static inline bool dbvt_overlaps(const PCoreAABB *a, const PCoreAABB *b)
{
    return a->min.x <= b->max.x && a->max.x >= b->min.x && a->min.y <= b->max.y && a->max.y >= b->min.y &&
           a->min.z <= b->max.z && a->max.z >= b->min.z;
}

static inline bool dbvt_leaf(const PCoreDBVTNode *n) { return n->body >= 0; }

static inline int dbvt_height(const PCoreWorldDBVT *t, int idx)
{
    return (idx == DBVT_NULL) ? 0 : t->nodes[idx].height;
}

static inline void dbvt_refit(PCoreWorldDBVT *t, int idx)
{
    PCoreDBVTNode *n = &t->nodes[idx];
    PCoreDBVTNode *l = &t->nodes[n->left];
    PCoreDBVTNode *r = &t->nodes[n->right];
    n->fat = dbvt_union(&l->fat, &r->fat);
    n->height = 1 + ((l->height > r->height) ? l->height : r->height);
}

static void dbvt_reparent(PCoreWorldDBVT *t, int old_child, int new_child)
{
    int p = t->nodes[old_child].parent;
    t->nodes[new_child].parent = p;
    if (p == DBVT_NULL)
        t->root = new_child;
    else if (t->nodes[p].left == old_child)
        t->nodes[p].left = new_child;
    else
        t->nodes[p].right = new_child;
}

/* AVL-style rotation: rebalance i's subtree, return the new subtree root. */
static int dbvt_rotate(PCoreWorldDBVT *t, int i)
{
    PCoreDBVTNode *ni = &t->nodes[i];
    int l = ni->left;
    int r = ni->right;
    if (l == DBVT_NULL || r == DBVT_NULL)
        return i; /* leaf or half-empty nodes do not rotate */
    int hl = t->nodes[l].height;
    int hr = t->nodes[r].height;
    /* Critical: never rotate when the heavy side is a **leaf** -- a leaf has no children, so
       pulling it up leaves the internal node missing one of its children (this is exactly where the
       tree got corrupted historically, making several leaves point at the same body). */
    if (hl < hr - 1 && !dbvt_leaf(&t->nodes[r]))
    {
        int nr_idx = r;
        PCoreDBVTNode *nr = &t->nodes[nr_idx];
        int rl = nr->left;
        ni->right = rl;
        if (rl != DBVT_NULL)
            t->nodes[rl].parent = i;
        nr->left = i;
        dbvt_reparent(t, i, nr_idx);
        ni->parent = nr_idx;
        dbvt_refit(t, i);
        dbvt_refit(t, nr_idx);
        return nr_idx;
    }
    if (hr < hl - 1 && !dbvt_leaf(&t->nodes[l]))
    {
        int nr_idx = l;
        PCoreDBVTNode *nr = &t->nodes[nr_idx];
        int rr = nr->right;
        ni->left = rr;
        if (rr != DBVT_NULL)
            t->nodes[rr].parent = i;
        nr->right = i;
        dbvt_reparent(t, i, nr_idx);
        ni->parent = nr_idx;
        dbvt_refit(t, i);
        dbvt_refit(t, nr_idx);
        return nr_idx;
    }
    return i;
}

static int dbvt_alloc_node(PCoreWorldDBVT *t)
{
    int idx = t->free_head;
    if (idx == DBVT_NULL)
    {
        t->overflowed = true; /* pool exhausted: queries fall back to linear scan, never miss a result */
        return DBVT_NULL;
    }
    t->free_head = t->nodes[idx].right; /* the free list chains the next empty slot through right */
    PCoreDBVTNode *n = &t->nodes[idx];
    memset(n, 0, sizeof(*n));
    n->parent = DBVT_NULL;
    n->left = DBVT_NULL;
    n->right = DBVT_NULL;
    n->body = DBVT_NULL;
    n->height = 0;
    t->live_nodes++;
    return idx;
}

static void dbvt_free_node(PCoreWorldDBVT *t, int idx)
{
    PCoreDBVTNode *n = &t->nodes[idx];
    n->parent = DBVT_NULL;
    n->left = DBVT_NULL;
    n->right = t->free_head;
    n->body = DBVT_NULL;
    n->height = 0;
    t->free_head = idx;
    t->live_nodes--;
}

void pcore_world_dbvt_reset(PCoreWorld *w)
{
    PCoreWorldDBVT *t = &w->dbvt;
    t->root = DBVT_NULL;
    t->live_nodes = 0;
    t->free_head = 0;
    t->overflowed = false;
    for (int i = 0; i < 2 * PCORE_MAX_BODIES; ++i)
    {
        t->nodes[i].parent = DBVT_NULL;
        t->nodes[i].left = DBVT_NULL;
        t->nodes[i].right = (i + 1 < 2 * PCORE_MAX_BODIES) ? (i + 1) : DBVT_NULL;
        t->nodes[i].body = DBVT_NULL;
        t->nodes[i].height = 0;
    }
    for (int i = 0; i < PCORE_MAX_BODIES; ++i)
        t->leaf_of[i] = DBVT_NULL;
}

static void dbvt_insert_leaf(PCoreWorldDBVT *t, int leaf, const PCoreAABB *fat)
{
    t->nodes[leaf].fat = *fat;
    t->nodes[leaf].height = 0;
    t->nodes[leaf].left = DBVT_NULL;
    t->nodes[leaf].right = DBVT_NULL;
    if (t->root == DBVT_NULL)
    {
        t->root = leaf;
        t->nodes[leaf].parent = DBVT_NULL;
        return;
    }
    /* Surface-area heuristic: at each level descend into the child whose merged-area increase is smaller */
    int idx = t->root;
    while (!dbvt_leaf(&t->nodes[idx]))
    {
        int l = t->nodes[idx].left;
        int r = t->nodes[idx].right;
        PCoreAABB ul = dbvt_union(&t->nodes[l].fat, fat);
        PCoreAABB ur = dbvt_union(&t->nodes[r].fat, fat);
        double inc_l = dbvt_area(&ul) - dbvt_area(&t->nodes[l].fat);
        double inc_r = dbvt_area(&ur) - dbvt_area(&t->nodes[r].fat);
        idx = (inc_l <= inc_r) ? l : r;
    }
    int parent = dbvt_alloc_node(t);
    if (parent == DBVT_NULL)
        return;
    int old_parent = t->nodes[idx].parent;
    t->nodes[parent].parent = old_parent;
    t->nodes[parent].left = idx;
    t->nodes[parent].right = leaf;
    t->nodes[parent].fat = dbvt_union(&t->nodes[idx].fat, fat);
    t->nodes[parent].height = 1;
    t->nodes[idx].parent = parent;
    t->nodes[leaf].parent = parent;
    if (old_parent == DBVT_NULL)
        t->root = parent;
    else if (t->nodes[old_parent].left == idx)
        t->nodes[old_parent].left = parent;
    else
        t->nodes[old_parent].right = parent;

    /* Walk back up: recompute heights and rebalance */
    int cur = parent;
    while (cur != DBVT_NULL)
    {
        int up = t->nodes[cur].parent;
        dbvt_refit(t, cur);
        int nr = dbvt_rotate(t, cur);
        cur = (nr == cur) ? up : t->nodes[nr].parent;
    }
}

static void dbvt_detach(PCoreWorldDBVT *t, int leaf)
{
    int parent = t->nodes[leaf].parent;
    if (parent == DBVT_NULL)
    {
        t->root = DBVT_NULL;
        return;
    }
    int sibling = (t->nodes[parent].left == leaf) ? t->nodes[parent].right : t->nodes[parent].left;
    int grand = t->nodes[parent].parent;
    t->nodes[sibling].parent = grand;
    if (grand == DBVT_NULL)
        t->root = sibling;
    else if (t->nodes[grand].left == parent)
        t->nodes[grand].left = sibling;
    else
        t->nodes[grand].right = sibling;
    t->nodes[leaf].parent = DBVT_NULL;
    dbvt_free_node(t, parent);

    int cur = grand;
    while (cur != DBVT_NULL)
    {
        int up = t->nodes[cur].parent;
        dbvt_refit(t, cur);
        int nr = dbvt_rotate(t, cur);
        cur = (nr == cur) ? up : t->nodes[nr].parent;
    }
}

static void dbvt_insert_body(PCoreWorld *w, int body_id)
{
    PCoreWorldDBVT *t = &w->dbvt;
    if (body_id < 0 || body_id >= w->body_count || t->leaf_of[body_id] != DBVT_NULL)
        return;
    int leaf = dbvt_alloc_node(t);
    if (leaf == DBVT_NULL)
        return;
    t->nodes[leaf].body = body_id;
    t->leaf_of[body_id] = leaf;
    PCoreAABB fat = dbvt_fatten(&w->bodies[body_id].aabb);
    dbvt_insert_leaf(t, leaf, &fat);
}

static void dbvt_remove_body(PCoreWorld *w, int body_id)
{
    PCoreWorldDBVT *t = &w->dbvt;
    if (body_id < 0 || body_id >= PCORE_MAX_BODIES)
        return;
    int leaf = t->leaf_of[body_id];
    if (leaf == DBVT_NULL)
        return;
    t->leaf_of[body_id] = DBVT_NULL;
    dbvt_detach(t, leaf);
    dbvt_free_node(t, leaf);
}

void pcore_world_dbvt_remove_body_hook(PCoreWorld *w, int body_id)
{
    dbvt_remove_body(w, body_id);
}

void pcore_world_dbvt_sync(PCoreWorld *w)
{
    for (int i = 0; i < w->body_count; ++i)
    {
        const PCoreBody *b = &w->bodies[i];
        if (!b->active)
        {
            if (w->dbvt.leaf_of[i] != DBVT_NULL)
                dbvt_remove_body(w, i);
            continue;
        }
        if (w->dbvt.leaf_of[i] == DBVT_NULL)
        {
            dbvt_insert_body(w, i);
            continue;
        }
        /* Do nothing while the real AABB is still inside the fat box: resting / barely moving bodies cost zero refits */
        const PCoreAABB *fat = &w->dbvt.nodes[w->dbvt.leaf_of[i]].fat;
        if (!dbvt_contains(fat, &b->aabb))
        {
            dbvt_remove_body(w, i);
            dbvt_insert_body(w, i);
        }
    }
}

bool pcore_world_dbvt_usable(const PCoreWorld *w)
{
    if (w->dbvt.overflowed || w->dbvt.root == DBVT_NULL)
        return false;
    return w->dbvt.live_nodes > 0;
}

/* ---------- Exact queries (fat boxes only prune; the real geometry decides a hit) ---------- */

/* Slab test: dir must be a unit vector, so t is the world distance. false = no intersection. */
static inline bool dbvt_ray_slab(const PCoreAABB *box, Vec3 orig, Vec3 dir, double max_t, double *out_enter)
{
    double t_enter = 0.0;
    double t_exit = max_t;
    const double o[3] = {orig.x, orig.y, orig.z};
    const double d[3] = {dir.x, dir.y, dir.z};
    const double bmin[3] = {box->min.x, box->min.y, box->min.z};
    const double bmax[3] = {box->max.x, box->max.y, box->max.z};
    for (int a = 0; a < 3; ++a)
    {
        if (fabs(d[a]) < 1e-12)
        {
            if (o[a] < bmin[a] || o[a] > bmax[a])
                return false;
            continue;
        }
        double inv = 1.0 / d[a];
        double ta = (bmin[a] - o[a]) * inv;
        double tb = (bmax[a] - o[a]) * inv;
        if (ta > tb)
        {
            double tmp = ta;
            ta = tb;
            tb = tmp;
        }
        if (ta > t_enter)
            t_enter = ta;
        if (tb < t_exit)
            t_exit = tb;
        if (t_enter > t_exit)
            return false;
    }
    *out_enter = t_enter;
    return true;
}

bool pcore_world_dbvt_raycast(const PCoreWorld *w, Vec3 origin, Vec3 dir, double max_dist, uint32_t layer_mask,
                              int *out_body, double *out_t, Vec3 *out_n, bool *out_overflow)
{
    if (!pcore_world_dbvt_usable(w))
        return false;
    int stack[PCORE_BVH_STACK_SIZE];
    double tnear[PCORE_BVH_STACK_SIZE];
    int sp = 1;
    stack[0] = w->dbvt.root;
    tnear[0] = 0.0;
    double best = max_dist;
    int best_body = -1;
    Vec3 best_n = {0.0, 1.0, 0.0};
    while (sp > 0)
    {
        --sp;
        int idx = stack[sp];
        if (tnear[sp] > best)
            continue;
        const PCoreDBVTNode *n = &w->dbvt.nodes[idx];
        double enter;
        if (!dbvt_ray_slab(&n->fat, origin, dir, best, &enter))
            continue;
        if (dbvt_leaf(n))
        {
            int body = n->body;
            if (body < 0 || body >= w->body_count)
                continue;
            const PCoreBody *b = &w->bodies[body];
            if (!b->active || (b->category_bits & layer_mask) == 0)
                continue;
            double t = 0.0;
            Vec3 nrm = {0.0, 1.0, 0.0};
            if (pcore_shape_raycast(b, origin, dir, best, &t, &nrm))
            {
                /* Strictly the same order as the linear scan: swap only when nearer; on an exact
                   tie keep the smaller index */
                if (t < best || (t == best && (best_body < 0 || body < best_body)))
                {
                    best = t;
                    best_body = body;
                    best_n = nrm;
                }
            }
            continue;
        }
        int l = n->left;
        int r = n->right;
        if (sp + 2 > PCORE_BVH_STACK_SIZE)
        {
            /* Skiping this subtree would let a ray pass through a body that is really there. */
            if (out_overflow)
                *out_overflow = true;
            continue;
        }
        double el = 0.0, er = 0.0;
        bool hl = dbvt_ray_slab(&w->dbvt.nodes[l].fat, origin, dir, best, &el);
        bool hr = dbvt_ray_slab(&w->dbvt.nodes[r].fat, origin, dir, best, &er);
        /* Push the far one first, the near one last -> the near one pops first (pairs best with
           the shrinking best_t pruning) */
        if (hl && hr)
        {
            if (el <= er)
            {
                stack[sp] = r;
                tnear[sp] = er;
                sp++;
                stack[sp] = l;
                tnear[sp] = el;
                sp++;
            }
            else
            {
                stack[sp] = l;
                tnear[sp] = el;
                sp++;
                stack[sp] = r;
                tnear[sp] = er;
                sp++;
            }
        }
        else if (hl)
        {
            stack[sp] = l;
            tnear[sp] = el;
            sp++;
        }
        else if (hr)
        {
            stack[sp] = r;
            tnear[sp] = er;
            sp++;
        }
    }
    if (best_body < 0)
        return false;
    *out_body = best_body;
    *out_t = best;
    *out_n = best_n;
    return true;
}

/* Sort the hit indices ascending: the linear scan naturally emits them in index order, and
   callers (especially the brute-force cross-checks in tests) rely on that order. */
static void dbvt_sort_ids(int *ids, int count)
{
    for (int i = 1; i < count; ++i)
    {
        int key = ids[i];
        int j = i - 1;
        while (j >= 0 && ids[j] > key)
        {
            ids[j + 1] = ids[j];
            j--;
        }
        ids[j + 1] = key;
    }
}

int pcore_world_dbvt_overlap_sphere(const PCoreWorld *w, Vec3 center, double radius, uint32_t layer_mask, int *out_ids,
                                    int max_results, bool *out_overflow)
{
    if (!out_ids || max_results <= 0 || !pcore_world_dbvt_usable(w))
        return 0;
    PCoreAABB qbox = {{center.x - radius, center.y - radius, center.z - radius},
                      {center.x + radius, center.y + radius, center.z + radius}};
    int count = 0;
    int stack[PCORE_BVH_STACK_SIZE];
    int sp = 1;
    stack[0] = w->dbvt.root;
    while (sp > 0)
    {
        const PCoreDBVTNode *n = &w->dbvt.nodes[stack[--sp]];
        if (!dbvt_overlaps(&n->fat, &qbox))
            continue;
        if (dbvt_leaf(n))
        {
            int body = n->body;
            if (body < 0 || body >= w->body_count || count >= max_results)
                continue;
            const PCoreBody *b = &w->bodies[body];
            if (!b->active || (b->category_bits & layer_mask) == 0)
                continue;
            if (pcore_shape_overlap_sphere(b, center, radius))
                out_ids[count++] = body;
            continue;
        }
        if (sp + 2 <= PCORE_BVH_STACK_SIZE)
        {
            stack[sp++] = n->right;
            stack[sp++] = n->left;
        }
        else if (out_overflow)
        {
            *out_overflow = true; /* caller redoes this query linearly */
        }
    }
    dbvt_sort_ids(out_ids, count);
    return count;
}

int pcore_world_dbvt_overlap_aabb(const PCoreWorld *w, PCoreAABB box, uint32_t layer_mask, int *out_ids, int max_results,
                                  bool *out_overflow)
{
    if (!out_ids || max_results <= 0 || !pcore_world_dbvt_usable(w))
        return 0;
    int count = 0;
    int stack[PCORE_BVH_STACK_SIZE];
    int sp = 1;
    stack[0] = w->dbvt.root;
    while (sp > 0)
    {
        const PCoreDBVTNode *n = &w->dbvt.nodes[stack[--sp]];
        if (!dbvt_overlaps(&n->fat, &box))
            continue;
        if (dbvt_leaf(n))
        {
            int body = n->body;
            if (body < 0 || body >= w->body_count || count >= max_results)
                continue;
            const PCoreBody *b = &w->bodies[body];
            /* Real AABB recheck: the fat box only prunes; the result set matches the linear scan item for item */
            if (!b->active || (b->category_bits & layer_mask) == 0)
                continue;
            if (dbvt_overlaps(&b->aabb, &box))
                out_ids[count++] = body;
            continue;
        }
        if (sp + 2 <= PCORE_BVH_STACK_SIZE)
        {
            stack[sp++] = n->right;
            stack[sp++] = n->left;
        }
        else if (out_overflow)
        {
            *out_overflow = true; /* caller redoes this query linearly */
        }
    }
    dbvt_sort_ids(out_ids, count);
    return count;
}
