#include "pcore_world.h"
#include "pcore_field.h"
#include "pcore_single.h"
#include "pcore_gravity.h"
#include "pcore_pair.h"
#include "pcore_joint.h"
#include "pcore_query.h"
#include <math.h>
#include <stdlib.h>
#include <string.h>
#include "pcore_math.h"
#include "pcore_platform.h"
#include "pcore_shape.h"
#include "pcore_surface.h"

static void joint_wake_dynamic_sides(PCoreWorld *w, int body_a, int body_b);



/* The clock always goes through the platform layer (pcore_platform.h): QPC / CLOCK_MONOTONIC /
   timespec_get by default, and pcore_sdk_set_clock can inject one. Only this forwarder is kept
   here, so everything inside the world calls it uniformly. */
static void build_contact_cache(PCoreWorld *w);

static inline double world_now_us(const PCoreWorld *w)
{
    return pcore_platform_clock_us(w->clock_hook, w->clock_ctx);
}

/* ---------- Hash map of persistent manifolds (open addressing) ---------- */

static inline unsigned int manifold_hash_of(int body_a, int body_b, int plane)
{
    unsigned int h = (unsigned int)body_a * 73856093u;
    h ^= (unsigned int)(body_b + 1) * 19349663u;
    h ^= (unsigned int)(plane + 1) * 83492791u;
    return h & (PCORE_MANIFOLD_HASH_BUCKETS - 1);
}

static int manifold_lookup(const PCoreWorld *w, int body_a, int body_b, int plane)
{
    unsigned int mask = PCORE_MANIFOLD_HASH_BUCKETS - 1;
    unsigned int h = manifold_hash_of(body_a, body_b, plane);
    for (int i = 0; i < PCORE_MANIFOLD_HASH_BUCKETS; ++i)
    {
        int slot = w->contacts.hash[(h + i) & mask];
        if (slot < 0)
            return PCORE_INVALID_INDEX;
        const PCoreManifold *m = &w->contacts.pool[slot];
        if (m->body_a == body_a && m->body_b == body_b && m->plane_idx == plane)
            return slot;
    }
    return PCORE_INVALID_INDEX;
}

static void manifold_hash_insert(PCoreWorld *w, int slot)
{
    unsigned int mask = PCORE_MANIFOLD_HASH_BUCKETS - 1;
    const PCoreManifold *m = &w->contacts.pool[slot];
    unsigned int h = manifold_hash_of(m->body_a, m->body_b, m->plane_idx);
    for (int i = 0; i < PCORE_MANIFOLD_HASH_BUCKETS; ++i)
    {
        unsigned int idx = (h + i) & mask;
        if (w->contacts.hash[idx] < 0)
        {
            w->contacts.hash[idx] = slot;
            return;
        }
    }
}

static void manifold_rebuild_hash(PCoreWorld *w)
{
    memset(w->contacts.hash, 0xFF, sizeof(w->contacts.hash));
    for (int i = 0; i < w->contacts.count; ++i)
        manifold_hash_insert(w, i);
}

/* ---------- Local anchors of contact points ---------- */

static void point_capture_anchors(PCoreWorld *w, PCoreManifold *m, PCoreContactPoint *cp, PCoreContactPointMeta *mt)
{
    PCoreBody *a = &w->bodies[m->body_a];
    Vec3 ax_a[3];
    pcore_single_quat_axes(a->rot, ax_a);
    mt->local_pt_a = world_to_local(a, ax_a, cp->world_pt);
    if (m->body_b >= 0)
    {
        PCoreBody *b = &w->bodies[m->body_b];
        Vec3 ax_b[3];
        pcore_single_quat_axes(b->rot, ax_b);
        mt->local_pt_b = world_to_local(b, ax_b, cp->world_pt);
    }
    else
    {
        /* infinite plane: store world coordinates, used next frame to compute tangential slip */
        mt->local_pt_b = cp->world_pt;
    }
    mt->feature_id = PCORE_INVALID_INDEX;
    mt->life_frames = 0;
}

/* Rebuild the world position from the anchors and decide whether this contact point still
   holds. Returns 1 and refreshes world_pt / penetration when it holds; returns 0 when it broke. */
static int point_refresh(PCoreWorld *w, PCoreManifold *m, PCoreContactPoint *cp, PCoreContactPointMeta *mt)
{
    PCoreBody *a = &w->bodies[m->body_a];
    Vec3 ax_a[3];
    pcore_single_quat_axes(a->rot, ax_a);
    Vec3 p_a = local_to_world(a, ax_a, mt->local_pt_a);

    Vec3 p_b;
    if (m->body_b >= 0)
    {
        PCoreBody *b = &w->bodies[m->body_b];
        Vec3 ax_b[3];
        pcore_single_quat_axes(b->rot, ax_b);
        p_b = local_to_world(b, ax_b, mt->local_pt_b);
    }
    else
    {
        /* plane: project the current anchor onto the plane to get the "plane side" position */
        const PCorePlane *pl = &w->planes[m->plane_idx];
        double d = v3_dot(v3_sub(p_a, pl->point), pl->normal);
        p_b = v3_sub(p_a, v3_scale(pl->normal, d));
    }

    Vec3 delta = v3_sub(p_b, p_a);
    double pen = -v3_dot(delta, m->normal);
    Vec3 dn = v3_scale(m->normal, v3_dot(delta, m->normal));
    Vec3 dt = v3_sub(delta, dn);
    if (pen < -PCORE_PERSIST_BREAK_DIST || v3_len_sq(dt) > PCORE_PERSIST_BREAK_DIST * PCORE_PERSIST_BREAK_DIST)
        return 0;

    cp->world_pt = v3_scale(v3_add(p_a, p_b), 0.5);
    cp->penetration = (pen > 0.0) ? pen : 0.0;
    mt->life_frames++;
    if (m->body_b < 0)
        mt->local_pt_b = p_b;
    return 1;
}

/* Merge one narrowphase result into the persistent pool: refresh+merge on a hit, create on a miss */
static void contact_event_push(PCoreWorld *w, PCoreContactPhase phase, int a, int b, int plane)
{
    /* One pointer test when nobody listens: the whole event path is skipped, not just the callback */
    if (!w->contact_fn)
        return;
    if (w->contacts.event_count >= PCORE_MANIFOLD_POOL_CAP)
    {
        w->contacts.event_overflow++; /* dropping is observable, never silent */
        return;
    }
    PCoreContactEvent *e = &w->contacts.event_buf[w->contacts.event_count++];
    e->phase = phase;
    e->body_a = a;
    e->body_b = b;
    e->plane_idx = plane;
}

static void manifold_merge(PCoreWorld *w, const PCoreManifold *fresh)
{
    int slot = manifold_lookup(w, fresh->body_a, fresh->body_b, fresh->plane_idx);
    if (slot < 0)
    {
        if (w->contacts.count >= PCORE_MANIFOLD_POOL_CAP)
        {
            w->contacts.overflow_count++; /* pool full: this collision is dropped and must stay observable */
            return;
        }
        slot = w->contacts.count++;
        w->contacts.pool[slot] = *fresh;
        contact_event_push(w, PCORE_CONTACT_BEGIN, fresh->body_a, fresh->body_b, fresh->plane_idx);
        PCoreManifold *m = &w->contacts.pool[slot];
        PCoreManifoldMeta *meta = &w->contacts.meta[slot];
        for (int i = 0; i < m->point_count; ++i)
        {
            m->points[i].acc_jn = 0.0;
            m->points[i].acc_jt1 = 0.0;
            m->points[i].acc_jt2 = 0.0;
            m->points[i].acc_push = 0.0;
            point_capture_anchors(w, m, &m->points[i], &meta->points[i]);
        }
        w->contacts.seen[slot] = 1;
        manifold_hash_insert(w, slot);
        return;
    }

    PCoreManifold *m = &w->contacts.pool[slot];
    w->contacts.seen[slot] = 1;
    /* normal/tangents/material come from this frame's narrowphase */
    m->normal = fresh->normal;
    m->tangent1 = fresh->tangent1;
    m->tangent2 = fresh->tangent2;
    m->prop = fresh->prop;

    /* Candidate set is at most 2x4: rebuild old points first, merge new ones in, then prune to 4.
       Hot data and cold data (anchors) get one candidate array each; pruning moves both along the
       same index list so the anchors never desync. */
    PCoreContactPoint cand[PCORE_MAX_MANIFOLD_POINTS * 2];
    PCoreContactPointMeta cand_meta[PCORE_MAX_MANIFOLD_POINTS * 2];
    int cand_n = 0;
    PCoreManifoldMeta *meta = &w->contacts.meta[slot];

    /* 1) old points: rebuild from the anchors, drop the broken ones */
    for (int i = 0; i < m->point_count && cand_n < (int)(sizeof(cand) / sizeof(cand[0])); ++i)
    {
        PCoreContactPoint cp = m->points[i];
        PCoreContactPointMeta mt = meta->points[i];
        if (point_refresh(w, m, &cp, &mt))
        {
            cand[cand_n] = cp;
            cand_meta[cand_n] = mt;
            cand_n++;
        }
    }

    /* 2) new points: on a match keep the old impulse and swap only the geometry, else add as a candidate */
    const double match2 = PCORE_PERSIST_MATCH_DIST * PCORE_PERSIST_MATCH_DIST;
    for (int i = 0; i < fresh->point_count; ++i)
    {
        const PCoreContactPoint *np = &fresh->points[i];
        int best = -1;
        double best_d2 = match2;
        for (int j = 0; j < cand_n; ++j)
        {
            double d2 = v3_len_sq(v3_sub(np->world_pt, cand[j].world_pt));
            if (d2 < best_d2)
            {
                best_d2 = d2;
                best = j;
            }
        }
        if (best >= 0)
        {
            cand[best].world_pt = np->world_pt;
            cand[best].penetration = np->penetration;
            point_capture_anchors(w, m, &cand[best], &cand_meta[best]);
        }
        else if (cand_n < (int)(sizeof(cand) / sizeof(cand[0])))
        {
            PCoreContactPoint cp = *np;
            cp.acc_jn = 0.0;
            cp.acc_jt1 = 0.0;
            cp.acc_jt2 = 0.0;
            cp.acc_push = 0.0;
            point_capture_anchors(w, m, &cp, &cand_meta[cand_n]);
            cand[cand_n] = cp;
            cand_n++;
        }
    }

    /* prune: compute the index list once, compact hot/cold pairs by the same indices, anchors cannot desync */
    {
        int keep[PCORE_MAX_MANIFOLD_POINTS * 2];
        int keep_n = pcore_pair_select_points(cand, cand_n, keep);
        for (int i = 0; i < keep_n; ++i)
        {
            m->points[i] = cand[keep[i]];
            meta->points[i] = cand_meta[keep[i]];
        }
        m->point_count = keep_n;
    }
}

/* End-of-frame compaction: keep only manifolds hit this frame, rebuild the hash, clear seen */
static void manifold_compact(PCoreWorld *w)
{
    const int before = w->contacts.count;
    int n = 0;
    for (int i = 0; i < w->contacts.count; ++i)
    {
        if (w->contacts.seen[i] && w->contacts.pool[i].point_count > 0)
        {
            w->contacts.pool[n] = w->contacts.pool[i];
            w->contacts.meta[n] = w->contacts.meta[i]; /* anchors must travel with the slot */
            n++;
        }
        else if (w->contact_fn)
        {
            /* The slot dies this frame: the pair separated (or went to sleep-unseen), so the
               contact is over from the caller's point of view. */
            const PCoreManifold *m = &w->contacts.pool[i];
            contact_event_push(w, PCORE_CONTACT_END, m->body_a, m->body_b, m->plane_idx);
        }
    }
    w->contacts.count = n;
    memset(w->contacts.seen, 0, sizeof(w->contacts.seen));
    /* No manifold dropped => no slot moved => every index in manifold_hash is still valid and
       rebuilding is pure waste (at N=4000 rebuild_hash costs ~120k cycles per frame).
       Clear seen only, bitwise identical. */
    if (n == before)
        return;
    manifold_rebuild_hash(w);
}

/* Hand this frame's events to the listener, sorted by (body_a, body_b) so a caller sees a stable
   order regardless of pool iteration order. Plane contacts have body_b == -1 and therefore sort
   first within the same body_a. */
static void contact_events_dispatch(PCoreWorld *w)
{
    if (w->contacts.event_count <= 0)
        return;
    PCoreContactEvent *buf = w->contacts.event_buf;
    const int n = w->contacts.event_count;
    for (int i = 1; i < n; ++i)
    {
        const PCoreContactEvent key = buf[i];
        int j = i - 1;
        while (j >= 0 && (buf[j].body_a > key.body_a ||
                          (buf[j].body_a == key.body_a && buf[j].body_b > key.body_b)))
        {
            buf[j + 1] = buf[j];
            --j;
        }
        buf[j + 1] = key;
    }
    PCoreContactEventFn fn = w->contact_fn;
    if (fn)
    {
        for (int i = 0; i < n; ++i)
            fn(&buf[i], w->contact_ctx);
    }
    w->contacts.event_count = 0;
}

/* When a body is removed, drop every manifold touching it (otherwise slot reuse mixes identities).
   emit_end: a teleport / rotation keeps the body alive and genuinely ends the contact, so the
   listener must hear END. Destroying the body is different -- there is no one left to ask, and the
   slot is about to be recycled, so no event is emitted. */
static void manifold_remove_body(PCoreWorld *w, int body_idx, bool emit_end)
{
    int n = 0;
    for (int i = 0; i < w->contacts.count; ++i)
    {
        PCoreManifold *m = &w->contacts.pool[i];
        if (m->body_a == body_idx || m->body_b == body_idx)
        {
            if (emit_end)
                contact_event_push(w, PCORE_CONTACT_END, m->body_a, m->body_b, m->plane_idx);
            continue;
        }
        w->contacts.pool[n] = *m;
        w->contacts.meta[n] = w->contacts.meta[i];
        n++;
    }
    w->contacts.count = n;
    memset(w->contacts.seen, 0, sizeof(w->contacts.seen));
    manifold_rebuild_hash(w);
}

/* Drop queued events that name a body slot being destroyed: the id is about to be reused, and
   handing it to the listener afterwards would point at an unrelated body. */
static void contact_events_drop_body(PCoreWorld *w, int body_idx)
{
    if (!w->contact_fn)
        return;
    int keep = 0;
    for (int i = 0; i < w->contacts.event_count; ++i)
    {
        const PCoreContactEvent *e = &w->contacts.event_buf[i];
        if (e->body_a == body_idx || e->body_b == body_idx)
            continue;
        w->contacts.event_buf[keep++] = *e;
    }
    w->contacts.event_count = keep;
}

/* Mark an existing manifold as "seen this frame". A sleeping island skips narrowphase recompute,
   but the manifold must stay in the pool (otherwise the warm-start impulses and contact anchors
   are all lost on wake). */
static void manifold_mark_seen(PCoreWorld *w, int body_a, int body_b, int plane)
{
    int slot = manifold_lookup(w, body_a, body_b, plane);
    if (slot >= 0)
        w->contacts.seen[slot] = 1;
}

/* ---------- Narrowphase separation-axis cache (separate open-addressed table) ----------
   Caches only BOX/BOX and CONVEX-containing body pairs: the minimum-penetration axis computed
   last frame (the manifold normal, direction A->B). Each frame both bodies are projected onto
   that axis once: disjoint intervals mean "no contact" outright, skipping the full 15-axis SAT
   or GJK/EPA. The test is an exact separation predicate, so a stale entry only costs one more pass. */

static inline unsigned int sep_cache_hash(int a, int b)
{
    unsigned int h = (unsigned int)a * 73856093u ^ (unsigned int)b * 19349663u;
    h ^= h >> 15;
    return h & (PCORE_SEP_CACHE_BUCKETS - 1);
}

static PCoreSepAxisEntry *sep_cache_lookup(PCoreWorld *w, int a, int b)
{
    unsigned int mask = PCORE_SEP_CACHE_BUCKETS - 1;
    unsigned int h = sep_cache_hash(a, b);
    for (int i = 0; i < PCORE_SEP_CACHE_PROBE; ++i)
    {
        PCoreSepAxisEntry *e = &w->contacts.sep[(h + i) & mask];
        if (e->body_a == -1)
            return NULL; /* truly empty slot: no matching key can exist further along this probe chain */
        if (e->body_a == PCORE_SEP_CACHE_TOMBSTONE)
            continue; /* tombstone: keep probing, the chain must not be cut short */
        if (e->body_a == a && e->body_b == b)
            return e;
    }
    return NULL;
}

static void sep_cache_store(PCoreWorld *w, int a, int b, Vec3 axis)
{
    unsigned int mask = PCORE_SEP_CACHE_BUCKETS - 1;
    unsigned int h = sep_cache_hash(a, b);
    PCoreSepAxisEntry *victim = &w->contacts.sep[h & mask];
    for (int i = 0; i < PCORE_SEP_CACHE_PROBE; ++i)
    {
        PCoreSepAxisEntry *e = &w->contacts.sep[(h + i) & mask];
        if (e->body_a == a && e->body_b == b)
        {
            victim = e;
            break;
        }
        if (e->body_a == -1 || e->body_a == PCORE_SEP_CACHE_TOMBSTONE)
        {
            victim = e; /* reuse an empty slot or a tombstone first */
            break;
        }
        if (e->stamp < victim->stamp)
            victim = e; /* probe window full: steal the oldest entry */
    }
    victim->body_a = a;
    victim->body_b = b;
    victim->stamp = w->contacts.sep_stamp;
    victim->axis = axis;
}

static void sep_cache_clear_all(PCoreWorld *w)
{
    /* all 0xFF: body_a turning into -1 means an empty slot, the axis bit pattern is never read */
    memset(w->contacts.sep, 0xFF, sizeof(w->contacts.sep));
    w->contacts.sep_stamp = 0;
}

static void sep_cache_clear_body(PCoreWorld *w, int body_idx)
{
    for (unsigned int i = 0; i < (unsigned int)PCORE_SEP_CACHE_BUCKETS; ++i)
    {
        /* Write a tombstone instead of -1: clearing outright would truncate every probe chain
           past this slot. Note body_b must be cleared as well, so a stale key left in a
           tombstone slot cannot be mistaken for a "same-class key". */
        if (w->contacts.sep[i].body_a == body_idx || w->contacts.sep[i].body_b == body_idx)
        {
            w->contacts.sep[i].body_a = PCORE_SEP_CACHE_TOMBSTONE;
            w->contacts.sep[i].body_b = -1;
        }
    }
}

/* Only these two shapes join the separation-axis cache (box uses analytic projection, convex hull scans vertices) */
static inline bool sep_cache_eligible(const PCoreBody *b)
{
    if (b->shape == PCORE_SHAPE_BOX)
        return true;
    if (b->shape == PCORE_SHAPE_CONVEX)
        return b->shape_asset && b->shape_asset->convex_verts && b->shape_asset->convex_vert_count > 0;
    return false;
}

/* Half-width along axis (relative to the body centre of mass). Unsupported shapes return -1 = abandon this test. */
static double sep_body_half_extent(const PCoreBody *b, Vec3 axis)
{
    Vec3 ax[AX_DIM];
    pcore_single_quat_axes(b->rot, ax);
    double d0 = v3_dot(ax[AX_X], axis);
    double d1 = v3_dot(ax[AX_Y], axis);
    double d2 = v3_dot(ax[AX_Z], axis);
    if (b->shape == PCORE_SHAPE_BOX)
        return b->half_extents.x * fabs(d0) + b->half_extents.y * fabs(d1) + b->half_extents.z * fabs(d2);
    const PCoreShapeAsset *asset = b->shape_asset;
    if (!asset || !asset->convex_verts || asset->convex_vert_count <= 0)
        return -1.0;
    Vec3 *verts = asset->convex_verts;
    double best = -1e300;
    for (int i = 0; i < asset->convex_vert_count; ++i)
    {
        double t = verts[i].x * d0 + verts[i].y * d1 + verts[i].z * d2;
        if (t > best)
            best = t;
    }
    return best;
}

/* Are the two projected intervals already separated after projecting onto axis (exact predicate, never kills a real hit) */
static bool sep_axis_proves_separated(const PCoreBody *a, const PCoreBody *b, Vec3 axis)
{
    double ra = sep_body_half_extent(a, axis);
    double rb = sep_body_half_extent(b, axis);
    if (ra < 0.0 || rb < 0.0)
        return false;
    double dist = v3_dot(v3_sub(b->pos, a->pos), axis);
    return (ra + rb - fabs(dist)) <= 0.0;
}


/* Upper bound for the convex-hull edge-table build: above this vertex count draw points only, no edges
   (enumerating vertex subsets costs O(n^4)) */

/* Minimal vector helpers used by the gravity sources */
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

/* Brute-force enumerate hull faces by "three points define a plane + all points on the same side", then dedupe into an edge table.
   Above PCORE_CONVEX_FACET_MAX_VERTS vertices give up outright (collision is completely unaffected). */
/* Brute-force enumerate hull faces by "three points define a plane + all points on the same side"; this
   yields both the edge table and the half-space plane table in one pass.
   Above PCORE_CONVEX_FACET_MAX_VERTS vertices give up outright (collision unaffected, raycasts fall back to GJK).
   Plane convention: n_local points outward from the hull, dot(n_local, x_local) <= offset. */
/* Bottom-up layering: static bodies and infinite planes are layer 0; then a standard queue BFS
   along contacts, complexity strictly O(V + E). Bodies with no connection to any static support
   are all recorded as layer 1. */
static void build_layers(PCoreWorld *w)
{
    int head = 0;
    int tail = 0;

    for (int i = 0; i < w->body_count; ++i)
    {
        if (w->bodies[i].active && w->bodies[i].mass <= 0.0)
        {
            w->islands.layer[i] = 0;
            w->islands.layer_queue[tail++] = i;
        }
        else
        {
            w->islands.layer[i] = PCORE_INVALID_INDEX;
        }
    }

    /* A linear scan over "both manifold ends" for adjacency is too slow, so switch to buckets
       keyed by body index + two passes: first link each body's first manifold into a list head,
       then expand along the lists. */
    for (int i = 0; i <= w->body_count; ++i)
        w->islands.layer_head[i] = PCORE_INVALID_INDEX;
    for (int k = 0; k < w->contacts.count; ++k)
    {
        PCoreManifold *m = &w->contacts.pool[k];
        if (m->body_b < 0)
            continue; /* plane manifolds are handled separately below */
        w->islands.layer_next[k * 2 + 0] = w->islands.layer_head[m->body_a];
        w->islands.layer_head[m->body_a] = k * 2 + 0;
        w->islands.layer_next[k * 2 + 1] = w->islands.layer_head[m->body_b];
        w->islands.layer_head[m->body_b] = k * 2 + 1;
    }

    /* plane manifolds: assign layer 1 directly */
    for (int k = 0; k < w->contacts.count; ++k)
    {
        PCoreManifold *m = &w->contacts.pool[k];
        if (m->body_b < 0 && w->islands.layer[m->body_a] < 0)
        {
            w->islands.layer[m->body_a] = 1;
            w->islands.layer_queue[tail++] = m->body_a;
        }
    }

    while (head < tail && tail < PCORE_MAX_BODIES)
    {
        int idx = w->islands.layer_queue[head++];
        int base = w->islands.layer[idx];
        for (int e = w->islands.layer_head[idx]; e >= 0; e = w->islands.layer_next[e])
        {
            int k = e / 2;
            PCoreManifold *m = &w->contacts.pool[k];
            int other = (m->body_a == idx) ? m->body_b : m->body_a;
            if (other < 0 || other >= w->body_count)
                continue;
            if (w->islands.layer[other] < 0)
            {
                w->islands.layer[other] = base + 1;
                w->islands.layer_queue[tail++] = other;
            }
        }
    }

    for (int i = 0; i < w->body_count; ++i)
        if (w->bodies[i].active && w->bodies[i].mass > 0.0 && w->islands.layer[i] < 0)
            w->islands.layer[i] = 1;
}

/* ---------- Sleep grounding audit: rooted-support reachability ----------

   Rule: only islands that can reach a **ground point** along currently active manifolds /
   valid joints may fall asleep.
   Ground point = static body (mass <= 0, including triangle-mesh terrain), infinite-plane
   contact (manifolds with body_b < 0), plus the topology where a joint's other end is a
   static body. A dynamic body that cannot reach one gets sleep_rooted = 0.

   Why the walk must follow joints as well: a chain/pendulum hanging off a static anchor has no
   contact manifold at all; looking at contacts only would classify it as "stranded" and it
   would never sleep again.

   Reuses the contact adjacency lists already built by build_layers (layer_head / layer_next),
   so this function **must be called after build_layers**. Complexity O(V + manifolds + joints),
   preallocated queue, zero dynamic allocation. */
static void build_sleep_support(PCoreWorld *w)
{
    unsigned char *rooted = w->islands.sleep_rooted;
    memset(rooted, 0, sizeof(w->islands.sleep_rooted));

    /* joint adjacency (one node per joint end, list head indexed by body) */
    for (int i = 0; i <= w->body_count; ++i)
        w->islands.joint_head[i] = PCORE_INVALID_INDEX;
    int je = 0;
    for (int j = 0; j < w->joint_count; ++j)
    {
        const PCoreJoint *jt = &w->joints[j];
        if (!jt->active || jt->body_a < 0 || jt->body_b < 0)
            continue;
        if (jt->body_a >= w->body_count || jt->body_b >= w->body_count)
            continue;
        if (je + 2 > PCORE_MAX_JOINTS * 2)
            break;
        w->islands.joint_next[je] = w->islands.joint_head[jt->body_a];
        w->islands.joint_head[jt->body_a] = je++;
        w->islands.joint_next[je] = w->islands.joint_head[jt->body_b];
        w->islands.joint_head[jt->body_b] = je++;
    }

    int head = 0;
    int tail = 0;
    /* root 1: static bodies */
    for (int i = 0; i < w->body_count; ++i)
    {
        if (w->bodies[i].active && w->bodies[i].mass <= 0.0)
        {
            rooted[i] = 1;
            w->islands.sleep_queue[tail++] = i;
        }
    }
    /* root 2: infinite-plane contacts (plane manifolds have body_b == -1 and take no adjacency slot) */
    for (int k = 0; k < w->contacts.count; ++k)
    {
        const PCoreManifold *m = &w->contacts.pool[k];
        if (m->body_b >= 0)
            continue;
        if (m->body_a >= 0 && m->body_a < w->body_count && !rooted[m->body_a])
        {
            rooted[m->body_a] = 1;
            w->islands.sleep_queue[tail++] = m->body_a;
        }
    }

    while (head < tail)
    {
        int idx = w->islands.sleep_queue[head++];
        for (int e = w->islands.layer_head[idx]; e >= 0; e = w->islands.layer_next[e])
        {
            const PCoreManifold *m = &w->contacts.pool[e / 2];
            int other = (m->body_a == idx) ? m->body_b : m->body_a;
            if (other < 0 || other >= w->body_count || rooted[other])
                continue;
            rooted[other] = 1;
            if (tail < PCORE_MAX_BODIES)
                w->islands.sleep_queue[tail++] = other;
        }
        for (int e = w->islands.joint_head[idx]; e >= 0; e = w->islands.joint_next[e])
        {
            const PCoreJoint *jt = &w->joints[e / 2];
            int other = (jt->body_a == idx) ? jt->body_b : jt->body_a;
            if (other < 0 || other >= w->body_count || rooted[other])
                continue;
            rooted[other] = 1;
            if (tail < PCORE_MAX_BODIES)
                w->islands.sleep_queue[tail++] = other;
        }
    }
}

/* Stranded sleeping island: wake the whole island this frame + clear the warm-start impulses
   frozen in while it was stranded. Waking without clearing them first makes the first awake
   frame eat that fake load from the stranded period, and the whole ball chain pops upward. */
static void sleep_support_wake(PCoreWorld *w)
{
    bool any_stranded = false;
    for (int i = 0; i < w->body_count; ++i)
    {
        const PCoreBody *b = &w->bodies[i];
        if (b->active && b->mass > 0.0 && b->sleeping && !w->islands.sleep_rooted[i])
        {
            any_stranded = true;
            break;
        }
    }
    if (!any_stranded)
        return;

    /* clear impulses first: this hits manifolds whose BOTH sides are in the stranded component
       (including contacts that just lost their support) */
    for (int k = 0; k < w->contacts.count; ++k)
    {
        PCoreManifold *m = &w->contacts.pool[k];
        bool rooted_a = (m->body_a >= 0 && m->body_a < w->body_count && w->islands.sleep_rooted[m->body_a]);
        bool rooted_b = (m->body_b < 0) ? true : (m->body_b < w->body_count && w->islands.sleep_rooted[m->body_b]);
        if (rooted_a && rooted_b)
            continue;
        for (int p = 0; p < m->point_count; ++p)
        {
            m->points[p].acc_jn = 0.0;
            m->points[p].acc_jt1 = 0.0;
            m->points[p].acc_jt2 = 0.0;
        }
    }
    for (int i = 0; i < w->body_count; ++i)
    {
        PCoreBody *b = &w->bodies[i];
        if (!b->active || b->mass <= 0.0 || !b->sleeping || w->islands.sleep_rooted[i])
            continue;
        b->sleeping = false;
        b->sleep_timer = 0.0;
    }
}

/* Sort manifolds by "the lower layer of the two contact sides" (lower layers solve first, so
   support can propagate bottom-up). At the same time keep only manifolds with "at least one
   awake side" and fill in the iteration limit and shock passes from the owning island. */
static void sort_manifolds_by_layer(PCoreWorld *w)
{
    int n = 0;
    for (int k = 0; k < w->contacts.count; ++k)
    {
        const PCoreManifold *m = &w->contacts.pool[k];
        /* whole island sleeps together: a manifold pair is either awake on both sides or asleep
           on both (waking already ran before the solver) */
        if (w->bodies[m->body_a].sleeping)
            continue;
        w->islands.solve_order[n++] = k;
    }
    w->islands.solve_count = n;
    for (int i = 1; i < n; ++i)
    {
        int k = w->islands.solve_order[i];
        PCoreManifold *mk = &w->contacts.pool[k];
        int kk = (mk->body_b < 0) ? 0 : ((w->islands.layer[mk->body_a] < w->islands.layer[mk->body_b]) ? w->islands.layer[mk->body_a]
                                                                                        : w->islands.layer[mk->body_b]);
        int j = i - 1;
        while (j >= 0)
        {
            PCoreManifold *mj = &w->contacts.pool[w->islands.solve_order[j]];
            int jk = (mj->body_b < 0) ? 0
                                      : ((w->islands.layer[mj->body_a] < w->islands.layer[mj->body_b]) ? w->islands.layer[mj->body_a]
                                                                                        : w->islands.layer[mj->body_b]);
            if (jk <= kk)
                break;
            w->islands.solve_order[j + 1] = w->islands.solve_order[j];
            j--;
        }
        w->islands.solve_order[j + 1] = k;
    }
    /* iteration rounds, shock passes and island root come from "the island of this manifold's
       dynamic body"; the static side has no say */
    for (int i = 0; i < n; ++i)
    {
        const PCoreManifold *m = &w->contacts.pool[w->islands.solve_order[i]];
        int owner = (w->bodies[m->body_a].mass > 0.0) ? m->body_a : m->body_b;
        int root = (owner >= 0) ? w->islands.root[owner] : 0;
        w->islands.solve_iter[i] = (unsigned char)w->islands.iter_limit[root];
        w->islands.solve_shock[i] = (unsigned char)w->islands.shock_limit[root];
        w->islands.solve_root[i] = root;
    }
}

/* ---------- Union-find simulation islands ---------- */

static int uf_find(int *parent, int x)
{
    while (parent[x] != x)
    {
        parent[x] = parent[parent[x]]; /* path halving keeps tree height logarithmic */
        x = parent[x];
    }
    return x;
}

static void uf_union(int *parent, int *rank, int a, int b)
{
    int ra = uf_find(parent, a);
    int rb = uf_find(parent, b);
    if (ra == rb)
        return;
    if (rank[ra] < rank[rb])
    {
        int t = ra;
        ra = rb;
        rb = t;
    }
    parent[rb] = ra;
    if (rank[ra] == rank[rb])
        rank[ra]++;
}

/* Build islands: contact manifolds and joints both count as connections. Static bodies are not
   bridges: two dynamic bodies each resting on the same ground belong to different islands,
   otherwise the whole world merges into one island.
   All arrays preallocated, zero malloc on the hot path.
   Policy: 1~3 body islands get fewer iterations to save work; deep stack islands get more shock
   propagation passes. */
static void build_islands(PCoreWorld *w, int solver_iterations)
{
    for (int i = 0; i < w->body_count; ++i)
    {
        w->islands.parent[i] = i;
        w->islands.rank[i] = 0;
        w->islands.root[i] = i;
        w->islands.size[i] = 0;
        w->islands.max_layer[i] = 0;
        w->islands.iter_limit[i] = solver_iterations;
        w->islands.shock_limit[i] = PCORE_SHOCK_PASSES_MIN;
        w->islands.sleep_ok[i] = 0;
        w->islands.has_joint[i] = 0;
        w->islands.has_drive[i] = 0;
        w->islands.max_delta[i] = 0.0;
        w->islands.quiet_streak[i] = 0;
        w->islands.converged[i] = 0;
        w->islands.max_pen[i] = 0.0;
    }
    for (int j = 0; j < PCORE_MAX_JOINTS; ++j)
        w->islands.joint_root[j] = PCORE_INVALID_INDEX;
    for (int k = 0; k < w->contacts.count; ++k)
    {
        const PCoreManifold *m = &w->contacts.pool[k];
        if (m->body_b < 0)
            continue;
        if (w->bodies[m->body_a].mass <= 0.0 || w->bodies[m->body_b].mass <= 0.0)
            continue;
        uf_union(w->islands.parent, w->islands.rank, m->body_a, m->body_b);
    }
    for (int j = 0; j < w->joint_count; ++j)
    {
        const PCoreJoint *jt = &w->joints[j];
        if (!jt->active || jt->body_b < 0)
            continue;
        if (w->bodies[jt->body_a].mass <= 0.0 || w->bodies[jt->body_b].mass <= 0.0)
            continue;
        uf_union(w->islands.parent, w->islands.rank, jt->body_a, jt->body_b);
    }
    w->islands.island_count = 0;
    w->islands.root_count = 0;
    for (int i = 0; i < w->body_count; ++i)
    {
        if (!w->bodies[i].active || w->bodies[i].mass <= 0.0)
            continue;
        int r = uf_find(w->islands.parent, i);
        w->islands.root[i] = r;
        if (w->islands.size[r] == 0)
        {
            w->islands.island_count++;
            /* compact root list: clearing residuals / testing convergence walks only these roots */
            if (w->islands.root_count < PCORE_MAX_BODIES)
                w->islands.roots[w->islands.root_count++] = r;
        }
        w->islands.size[r]++;
        if (w->islands.layer[i] > w->islands.max_layer[r])
            w->islands.max_layer[r] = w->islands.layer[i];
    }
    /* ---- joint -> island ownership ----
       dynamic<->dynamic: already unioned above, ownership is isl_root[body_a].
       dynamic<->static anchor (single-ended): **never union the static body** (one shared ground
       would glue the whole world into a single island); record ownership on the dynamic end only.
       static<->static: PCORE_INVALID_INDEX, the solver skips it outright. */
    for (int j = 0; j < w->joint_count; ++j)
    {
        const PCoreJoint *jt = &w->joints[j];
        if (!jt->active)
            continue;
        bool a_dyn = (jt->body_a >= 0 && jt->body_a < w->body_count && w->bodies[jt->body_a].active &&
                      w->bodies[jt->body_a].mass > 0.0);
        bool b_dyn = (jt->body_b >= 0 && jt->body_b < w->body_count && w->bodies[jt->body_b].active &&
                      w->bodies[jt->body_b].mass > 0.0);
        int owner = a_dyn ? jt->body_a : (b_dyn ? jt->body_b : PCORE_INVALID_INDEX);
        if (owner < 0)
            continue; /* static<->static: belongs to no island */
        int root = w->islands.root[owner];
        w->islands.joint_root[j] = root;
        w->islands.has_joint[root] = 1;
        /* soft spring or active motor: the residual decays more slowly, early exit needs a stricter threshold */
        if (jt->frequency_hz > 0.0 || (jt->enable_motor && jt->max_motor_force > 0.0))
            w->islands.has_drive[root] = 1;
    }

    for (int i = 0; i < w->body_count; ++i)
    {
        if (!w->bodies[i].active || w->bodies[i].mass <= 0.0)
            continue;
        if (w->islands.root[i] != i)
            continue; /* only handle island roots */
        if (w->islands.size[i] <= 0)
            continue;
        int iters = (w->islands.size[i] <= PCORE_ISLAND_SMALL_BODIES) ? PCORE_ISLAND_SMALL_ITERS : solver_iterations;
        if (iters > solver_iterations)
            iters = solver_iterations;
        if (iters < PCORE_MIN_SOLVER_ITERS)
            iters = PCORE_MIN_SOLVER_ITERS;
        w->islands.iter_limit[i] = iters;
        int layers = w->islands.max_layer[i];
        int shock = (layers <= PCORE_ISLAND_DEEP_LAYER) ? PCORE_SHOCK_PASSES_MIN : (layers / 2);
        if (shock < PCORE_SHOCK_PASSES_MIN)
            shock = PCORE_SHOCK_PASSES_MIN;
        if (shock > PCORE_SHOCK_PASSES_MAX)
            shock = PCORE_SHOCK_PASSES_MAX;
        w->islands.shock_limit[i] = shock;
        w->islands.sleep_ok[i] = 1;
    }
}

/* Build the world inverse-inertia cache used by vel_solver (1:1 with PCoreBody indices).
   I_world^-1 = sum_k ax_k ax_k^T * inv_I_k; only 6 independent components are needed.
   Static bodies and sleeping bodies are zeroed entirely (inv_mass = 0), so the solver naturally
   treats them as static support. */
static void build_solver_inertia(PCoreWorld *w)
{
    for (int i = 0; i < w->body_count; ++i)
    {
        const PCoreBody *b = &w->bodies[i];
        PCoreSolverInertia *si = &w->islands.inertia[i];
        if (!b->active || b->sleeping || b->mass <= 0.0)
        {
            memset(si, 0, sizeof(*si));
            continue;
        }
        Vec3 ax[AX_DIM];
        pcore_single_quat_axes(b->rot, ax);
        const double ix = b->inv_inertia_b.x, iy = b->inv_inertia_b.y, iz = b->inv_inertia_b.z;
        si->ixx = ax[0].x * ax[0].x * ix + ax[1].x * ax[1].x * iy + ax[2].x * ax[2].x * iz;
        si->iyy = ax[0].y * ax[0].y * ix + ax[1].y * ax[1].y * iy + ax[2].y * ax[2].y * iz;
        si->izz = ax[0].z * ax[0].z * ix + ax[1].z * ax[1].z * iy + ax[2].z * ax[2].z * iz;
        si->ixy = ax[0].x * ax[0].y * ix + ax[1].x * ax[1].y * iy + ax[2].x * ax[2].y * iz;
        si->ixz = ax[0].x * ax[0].z * ix + ax[1].x * ax[1].z * iy + ax[2].x * ax[2].z * iz;
        si->iyz = ax[0].y * ax[0].z * ix + ax[1].y * ax[1].z * iy + ax[2].y * ax[2].z * iz;
        si->inv_mass = 1.0 / b->mass;
        si->pad = 0.0;
    }
}

/* Precompute the lever arm and the momentum-space effective-mass denominator of every active
   contact point. Body positions do not change during the velocity iterations (position updates
   happen in pos_solver), so both quantities stay valid for the whole frame.

   Denominator formula copied verbatim from eval_dir_terms in 4d1a1d6:
     two bodies: (ma + mb) + ma*mb*(rot_a + rot_b)
     one body:   1 + m*rot
   rot = dot(cross(r, dir), I_world^-1 * cross(r, dir)); the locked side has lever arm 0, so its
   rot term disappears entirely.
   The locked direction is fixed by topological layer: la < lb locks A, lb < la locks B (same
   dispatch as the main loop). */
static void build_contact_cache(PCoreWorld *w)
{
    for (int si = 0; si < w->islands.solve_count; ++si)
    {
        int k = w->islands.solve_order[si];
        PCoreManifold *m = &w->contacts.manifolds[k];
        PCoreBody *a = &w->bodies[m->body_a];
        PCoreBody *b = (m->body_b >= 0) ? &w->bodies[m->body_b] : NULL;
        bool a_dyn = (a->mass > 0.0);
        bool b_dyn = (b && b->mass > 0.0);
        const PCoreSolverInertia *si_a = a_dyn ? &w->islands.inertia[m->body_a] : NULL;
        const PCoreSolverInertia *si_b = b_dyn ? &w->islands.inertia[m->body_b] : NULL;
        int la = (m->body_b < 0) ? 0 : w->islands.layer[m->body_a];
        int lb = (m->body_b < 0) ? 0 : w->islands.layer[m->body_b];
        bool lock_a = (la < lb);
        bool lock_b = (lb < la);
        for (int i = 0; i < m->point_count && i < PCORE_MAX_MANIFOLD_POINTS; ++i)
        {
            PCoreContactCache *c = &w->contacts.cache[(k * PCORE_MAX_MANIFOLD_POINTS) + i];
            c->r_a = a_dyn ? v3_sub(m->points[i].world_pt, a->pos) : (Vec3){0.0, 0.0, 0.0};
            c->r_b = b_dyn ? v3_sub(m->points[i].world_pt, b->pos) : (Vec3){0.0, 0.0, 0.0};
            const Vec3 dirs[3] = {m->normal, m->tangent1, m->tangent2};
            double *free_out[3] = {&c->denom_free_n, &c->denom_free_t1, &c->denom_free_t2};
            double *lock_out[3] = {&c->denom_lock_n, &c->denom_lock_t1, &c->denom_lock_t2};
            for (int d = 0; d < 3; ++d)
            {
                double ra = a_dyn ? pcore_inertia_rot_term(si_a, c->r_a, dirs[d]) : 0.0;
                double rb = b_dyn ? pcore_inertia_rot_term(si_b, c->r_b, dirs[d]) : 0.0;
                if (a_dyn && b_dyn)
                {
                    *free_out[d] = (a->mass + b->mass) + (a->mass * b->mass) * (ra + rb);
                    /* the locked side has lever arm 0 -> its rot term disappears */
                    *lock_out[d] = (a->mass + b->mass) + (a->mass * b->mass) * ((lock_a ? 0.0 : ra) + (lock_b ? 0.0 : rb));
                }
                else if (a_dyn)
                {
                    *free_out[d] = 1.0 + a->mass * ra;
                    *lock_out[d] = 1.0 + a->mass * (lock_a ? 0.0 : ra);
                }
                else
                {
                    *free_out[d] = 1.0 + b->mass * rb;
                    *lock_out[d] = 1.0 + b->mass * (lock_b ? 0.0 : rb);
                }
            }
        }
    }
}

/* Whole-island synchronised wake (must run before the solver):
   as soon as one member of the island is awake, every sleeping member is woken and its timer
   cleared. Only fires on the frame where "an awake body just touched a sleeping island", so the
   timers are not cleared every frame. */
static void island_wake_pass(PCoreWorld *w)
{
    bool any_sleeping = false;
    for (int i = 0; i < w->body_count; ++i)
    {
        if (w->bodies[i].active && w->bodies[i].sleeping)
        {
            any_sleeping = true;
            break;
        }
    }
    if (!any_sleeping)
        return;
    unsigned char state[PCORE_MAX_BODIES];
    memset(state, 0, sizeof(state));
    for (int i = 0; i < w->body_count; ++i)
    {
        if (!w->bodies[i].active || w->bodies[i].mass <= 0.0)
            continue;
        /* A body kept awake only by policy (allow_sleep == false) and already settled must not
           count as "awake" here, or it would resurrect its sleeping neighbours every frame and
           no island containing one could ever stay asleep. Still moving -> it counts, and the
           island wakes up, which is the physically correct behaviour. */
        const PCoreBody *b = &w->bodies[i];
        const bool awake = b->sleeping ? false
                                      : (b->allow_sleep || b->sleep_timer <= PCORE_SLEEP_TIME_THRESH);
        if (awake)
            state[w->islands.root[i]] |= 1u;
        if (b->sleeping)
            state[w->islands.root[i]] |= 2u;
    }
    for (int i = 0; i < w->body_count; ++i)
    {
        PCoreBody *b = &w->bodies[i];
        if (!b->active || b->mass <= 0.0 || !b->sleeping)
            continue;
        if ((state[w->islands.root[i]] & 1u) == 0)
            continue; /* the whole island is asleep, keep it that way */
        b->sleeping = false;
        b->sleep_timer = 0.0;
    }
}

/* ---------- Integrator policy table ---------- */

static void integrator_uniform_field_step(PCoreWorld *w, double dt)
{
    /* uniform gravity is handled inside the single-body closed-form solve, stage A does nothing */
    (void)w;
    (void)dt;
}

static double integrator_uniform_g(const PCoreWorld *w)
{
    return w->gravity;
}

static bool integrator_uniform_advance(const PCoreWorld *w)
{
    (void)w;
    return true;
}

static double integrator_smooth_g(const PCoreWorld *w)
{
    /* uniform gravity is already accounted for by stage A's 4th-order symplectic scheme; returning 0
       here is mandatory or it gets applied twice */
    (void)w;
    return 0.0;
}

static bool integrator_smooth_advance(const PCoreWorld *w)
{
    /* position is handled by the symplectic drift, the closed-form solve updates momentum only */
    (void)w;
    return false;
}

const PCoreIntegratorOps pcore_integrator_uniform_ops = {
    "uniform-gravity",
    integrator_uniform_field_step,
    integrator_uniform_g,
    integrator_uniform_advance,
    true,
};

const PCoreIntegratorOps pcore_integrator_smooth_ops = {
    "smooth-gravity-field",
    pcore_gravity_yoshida_step,
    integrator_smooth_g,
    integrator_smooth_advance,
    false, /* orbital motion must not sleep */
};

void pcore_integrator_select(PCoreWorld *w)
{
    if (!w)
        return;
    /* Only sources that are "active and mu != 0" count: after remove_body disables a following
       source this must switch back to uniform gravity so bodies regain their ability to sleep
       (ghost gravity counts here too). */
    bool any = false;
    for (int s = 0; s < w->gravity_source_count; ++s)
    {
        if (w->gravity_sources[s].active && w->gravity_sources[s].mu != 0.0)
        {
            any = true;
            break;
        }
    }
    w->integration = any ? &pcore_integrator_smooth_ops : &pcore_integrator_uniform_ops;
}

void pcore_world_set_profiling(PCoreWorld *w, bool enable)
{
    if (!w)
        return;
    w->stats.enabled = enable ? 1 : 0;
    if (!enable)
        memset(&w->stats, 0, sizeof(w->stats));
}

void pcore_world_init(PCoreWorld *w, double gravity, double medium_density)
{
    if (!w)
        return;
    /* Drop any queued contact events: their body slots are about to be recycled. The listener
       itself is configuration (like the allocator), so it survives -- only the queue is cleared. */
    w->contacts.event_count = 0;
    w->contacts.event_overflow = 0;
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
    w->contacts.count = 0;
    w->gravity = gravity;
    w->medium_density = medium_density;
    pcore_gravity_reset(w);
    /* Simulated time restarts with the world; custom force fields see the new clock from frame 1 */
    w->sim_time = 0.0;
#if PCORE_ENABLE_FIELD
    pcore_field_reset(w);
#endif
    /* initial state of the persistent manifold pool and the persistent SAP */
    w->contacts.manifolds = w->contacts.pool;
    w->contacts.count = 0;
    memset(w->contacts.seen, 0, sizeof(w->contacts.seen));
    memset(w->contacts.meta, 0, sizeof(w->contacts.meta));
    memset(w->contacts.hash, 0xFF, sizeof(w->contacts.hash));
    memset(&w->stats, 0, sizeof(w->stats));
    memset(w->sap.member, 0, sizeof(w->sap.member));
    w->sap.count = 0;
    /* separation-axis cache and simulation islands all invalidated (slots get reallocated) */
    sep_cache_clear_all(w);
    /* DBVT emptied entirely (body slots get reallocated, every leaf index is void) */
    pcore_world_dbvt_reset(w);
    memset(w->islands.parent, 0, sizeof(w->islands.parent));
    memset(w->islands.rank, 0, sizeof(w->islands.rank));
    memset(w->islands.root, 0, sizeof(w->islands.root));
    memset(w->islands.size, 0, sizeof(w->islands.size));
    memset(w->islands.max_layer, 0, sizeof(w->islands.max_layer));
    memset(w->islands.iter_limit, 0, sizeof(w->islands.iter_limit));
    memset(w->islands.shock_limit, 0, sizeof(w->islands.shock_limit));
    memset(w->islands.sleep_ok, 0, sizeof(w->islands.sleep_ok));
    w->islands.island_count = 0;
    w->islands.solve_count = 0;
    /* sleep grounding audit state */
    memset(w->islands.sleep_rooted, 0, sizeof(w->islands.sleep_rooted));
    w->islands.sleep_audit_dirty = true; /* the first frame always needs one audit */
    w->islands.step_tick = 0;
    w->islands.sleep_audit_stamp = -1;
    /* integrator policy back to the default (uniform gravity) */
    pcore_integrator_select(w);
    /* Resetting the world releases shared shapes and debug edge tables too, otherwise switching
       scenes repeatedly leaks all 128 shape slots.
       Note: the three platform fields allocator / clock_hook / clock_ctx are **not reset**;
       they were configured when the world was created and resetting content must not wipe them. */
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
    pcore_body_init_policy(b);
    b->active = true;
    b->shape_id = shape_id;
    b->shape = s->type;
    b->shape_asset = s;
    b->mat_id = mat_id;
    b->category_bits = PCORE_ALL_BITS_MASK;
    b->mask_bits = PCORE_ALL_BITS_MASK;
    b->pos = pos;
    b->rot = (Quat){1.0, 0.0, 0.0, 0.0};
    // triangle meshes and analytic height fields are forced to act as static immovable surfaces (mass = 0)
    b->mass = (s->type == PCORE_SHAPE_MESH ||
#if PCORE_ENABLE_SURFACE
               s->type == PCORE_SHAPE_FUNC_SURFACE ||
#endif
               false)
                  ? 0.0
                  : mass;
    b->radius = s->radius;
    b->half_extents = s->half_extents;
    pcore_shape_update_inertia(b);
    pcore_shape_update_aabb(b);
    return id;
}
int pcore_world_add_sphere(PCoreWorld *w, Vec3 pos, double radius, double mass, int mat_id)
{
    int id = alloc_body_slot(w);
    if (id < 0)
        return PCORE_INVALID_INDEX;
    PCoreBody *b = &w->bodies[id];
    memset(b, 0, sizeof(PCoreBody));
    pcore_body_init_policy(b);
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
    pcore_shape_update_inertia(b);
    pcore_shape_update_aabb(b);
    return id;
}
int pcore_world_add_capsule(PCoreWorld *w, Vec3 pos, double radius, double half_height, double mass, int mat_id)
{
    int id = alloc_body_slot(w);
    if (id < 0)
        return PCORE_INVALID_INDEX;
    PCoreBody *b = &w->bodies[id];
    memset(b, 0, sizeof(PCoreBody));
    pcore_body_init_policy(b);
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
    pcore_shape_update_inertia(b);
    pcore_shape_update_aabb(b);
    return id;
}
int pcore_world_add_box(PCoreWorld *w, Vec3 pos, Vec3 h, double mass, int mat_id)
{
    int id = alloc_body_slot(w);
    if (id < 0)
        return PCORE_INVALID_INDEX;
    PCoreBody *b = &w->bodies[id];
    memset(b, 0, sizeof(PCoreBody));
    pcore_body_init_policy(b);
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
    pcore_shape_update_inertia(b);
    pcore_shape_update_aabb(b);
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
    // automatically detach every joint attached to this body and recycle the joint slots
    for (int j = 0; j < w->joint_count; ++j)
    {
        if (w->joints[j].active && (w->joints[j].body_a == body_id || w->joints[j].body_b == body_id))
        {
            pcore_world_remove_joint(w, j);
        }
    }
    /* detach from the query tree (deferring to the next step would work too, but this is O(log N) and not worth deferring) */
    pcore_world_dbvt_remove_body_hook(w, body_id);
    /* remove every persistent manifold touching this body: otherwise slot reuse carries stale impulses across */
    manifold_remove_body(w, body_id, false);
    contact_events_drop_body(w, body_id);
    /* Removing a body may be exactly what severs a sleeping island's only path to ground
       (pulling the bottom ball out of a stack); set dirty so the next frame's grounding audit
       wakes it immediately. */
    w->islands.sleep_audit_dirty = true;
    /* entries in the separation-axis cache that involve this body must be invalidated too */
    sep_cache_clear_body(w, body_id);
    /* A gravity source following this body must be disabled immediately: after slot reuse it
       becomes "ghost gravity" and drags a completely unrelated new body away. The wing owns that
       logic (it also re-selects the integrator policy, which may restore sleep permission). */
    pcore_gravity_on_remove_body(w, body_id);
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
    /* A body joined to itself is a constraint that can never be solved (zero lever arm, zero
       effective mass), and it creates a self-loop in the island union-find. Reject outright. */
    if (body_a == body_b)
        return false;
    /* A joint between two static bodies produces no motion at all, it only burns solver time */
    bool a_dyn = (w->bodies[body_a].mass > 0.0);
    bool b_dyn = (body_b >= 0 && w->bodies[body_b].mass > 0.0);
    if (!a_dyn && !b_dyn)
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
int pcore_world_add_6dof_joint(PCoreWorld *w, int body_a, int body_b, Vec3 anchor_a, Vec3 anchor_b, Quat frame_a,
                              Quat frame_b)
{
    if (!validate_joint_bodies(w, body_a, body_b))
        return PCORE_INVALID_INDEX;
    int id = alloc_joint_slot(w);
    if (id < 0)
        return PCORE_INVALID_INDEX;
    PCoreJoint *j = &w->joints[id];
    memset(j, 0, sizeof(PCoreJoint));
    j->active = true;
    j->type = PCORE_JOINT_6DOF;
    j->body_a = body_a;
    j->body_b = body_b;
    j->local_anchor_a = anchor_a;
    j->local_anchor_b = anchor_b;
    PCoreJoint6DOFData *d = &w->joint6[id];
    memset(d, 0, sizeof(*d));
    d->frame_a = frame_a;
    d->frame_b = frame_b;
    return id;
}
static PCoreJoint6DOFData *joint6_of(PCoreWorld *w, int joint_id)
{
    if (!w || joint_id < 0 || joint_id >= w->joint_count || !w->joints[joint_id].active)
        return NULL;
    if (w->joints[joint_id].type != PCORE_JOINT_6DOF)
        return NULL;
    return &w->joint6[joint_id];
}
void pcore_world_set_6dof_axis_limit(PCoreWorld *w, int joint_id, int axis, bool enable, double lower, double upper)
{
    PCoreJoint6DOFData *d = joint6_of(w, joint_id);
    if (!d || axis < 0 || axis >= PCORE_6DOF_AXES)
        return;
    if (lower > upper)
    {
        double t = lower;
        lower = upper;
        upper = t;
    }
    d->lower[axis] = lower;
    d->upper[axis] = upper;
    if (enable)
        d->locked_mask = (unsigned char)(d->locked_mask | (1u << axis));
    else
        d->locked_mask = (unsigned char)(d->locked_mask & ~(1u << axis));
    d->acc[axis] = 0.0;
    joint_wake_dynamic_sides(w, w->joints[joint_id].body_a, w->joints[joint_id].body_b);
}
void pcore_world_set_6dof_axis_soft(PCoreWorld *w, int joint_id, int axis, double frequency_hz, double damping_ratio)
{
    PCoreJoint6DOFData *d = joint6_of(w, joint_id);
    if (!d || axis < 0 || axis >= PCORE_6DOF_AXES)
        return;
    d->soft_freq[axis] = (frequency_hz > 0.0) ? frequency_hz : 0.0;
    d->soft_ratio[axis] = (damping_ratio > 0.0) ? damping_ratio : 0.0;
    if (d->soft_freq[axis] > 0.0)
        d->soft_mask = (unsigned char)(d->soft_mask | (1u << axis));
    else
        d->soft_mask = (unsigned char)(d->soft_mask & ~(1u << axis));
    d->acc[axis] = 0.0;
    joint_wake_dynamic_sides(w, w->joints[joint_id].body_a, w->joints[joint_id].body_b);
}
void pcore_world_set_6dof_axis_drive(PCoreWorld *w, int joint_id, int axis, bool enable, double target_pos,
                                     double target_vel, double stiffness, double damping, double max_impulse)
{
    PCoreJoint6DOFData *d = joint6_of(w, joint_id);
    if (!d || axis < 0 || axis >= PCORE_6DOF_AXES)
        return;
    d->tgt_pos[axis] = target_pos;
    d->tgt_vel[axis] = target_vel;
    d->stiff[axis] = (stiffness > 0.0) ? stiffness : 0.0;
    d->damp[axis] = (damping > 0.0) ? damping : 0.0;
    d->max_imp[axis] = (max_impulse > 0.0) ? max_impulse : 0.0;
    if (enable)
        d->drive_mask = (unsigned char)(d->drive_mask | (1u << axis));
    else
        d->drive_mask = (unsigned char)(d->drive_mask & ~(1u << axis));
    d->acc[axis] = 0.0;
    joint_wake_dynamic_sides(w, w->joints[joint_id].body_a, w->joints[joint_id].body_b);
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
    /* Reference orthonormal basis: fill it in from whichever direction is not parallel to the
       world axis {0,1,0}. A single-ended slider relies entirely on this axis set for its 3-DOF
       rotation lock (locking only the rail leaves two free spins). */
    {
        double len = v3_len(axis_b);
        Vec3 n = (len > PCORE_MIN_DIST_EPS) ? v3_scale(axis_b, 1.0 / len) : (Vec3){1.0, 0.0, 0.0};
        Vec3 up = (fabs(n.y) < 0.9) ? (Vec3){0.0, 1.0, 0.0} : (Vec3){1.0, 0.0, 0.0};
        Vec3 t1 = v3_cross(n, up);
        t1 = (v3_len(t1) > PCORE_MIN_DIST_EPS) ? v3_scale(t1, 1.0 / v3_len(t1)) : (Vec3){1.0, 0.0, 0.0};
        Vec3 t2 = v3_cross(n, t1);
        j->data.slider.local_ref_b = t1;
        /* same-named reference axis on the parent side: rotate the same world basis into body_a's body frame */
        Vec3 ax_a[3];
        pcore_single_quat_axes(w->bodies[body_a].rot, ax_a);
        j->data.slider.local_ref_a = (Vec3){v3_dot(t1, ax_a[0]), v3_dot(t1, ax_a[1]), v3_dot(t1, ax_a[2])};
        (void)t2;
    }
    j->data.slider.rest_offset = rest_offset;
    j->collide_connected = false;
    return id;
}
bool pcore_world_remove_joint(PCoreWorld *w, int joint_id)
{
    if (!w || joint_id < 0 || joint_id >= w->joint_count || !w->joints[joint_id].active)
        return false;
    w->joints[joint_id].active = false;
    w->free_joints[w->free_joint_count++] = joint_id;
    /* Joints are part of the support topology: remove the joint a sleeping island hangs from and it loses its root */
    w->islands.sleep_audit_dirty = true;
    return true;
}
/* A joint property was changed from outside: wake the dynamic sides and clear their timers.
   A single-ended joint (other end static, or body_b == -1) has no in-island neighbour to help
   wake it, so without this it keeps sleeping while still carrying the old constraint. */
static void joint_wake_dynamic_sides(PCoreWorld *w, int body_a, int body_b)
{
    if (body_a >= 0 && body_a < w->body_count && w->bodies[body_a].active && w->bodies[body_a].mass > 0.0)
    {
        w->bodies[body_a].sleeping = false;
        w->bodies[body_a].sleep_timer = 0.0;
    }
    if (body_b >= 0 && body_b < w->body_count && w->bodies[body_b].active && w->bodies[body_b].mass > 0.0)
    {
        w->bodies[body_b].sleeping = false;
        w->bodies[body_b].sleep_timer = 0.0;
    }
}

void pcore_world_set_joint_softness(PCoreWorld *w, int joint_id, double frequency_hz, double damping, bool tension_only)
{
    if (!w || joint_id < 0 || joint_id >= w->joint_count || !w->joints[joint_id].active)
        return;
    PCoreJoint *j = &w->joints[joint_id];
    j->frequency_hz = frequency_hz;
    j->damping = damping;
    j->tension_only = tension_only;
    joint_wake_dynamic_sides(w, j->body_a, j->body_b);
}
/* Zeroing on an "enable-state flip" of joint limit/motor: the old accumulated impulse only
   becomes meaningless once the bound moved. It is not zeroed normally; accumulated impulses
   must persist across frames (warm start). */
static void joint_zero_limit_acc(PCoreJoint *j)
{
    if (j->type == PCORE_JOINT_HINGE)
        j->data.hinge.acc_limit_j = 0.0;
    else if (j->type == PCORE_JOINT_SLIDER)
        j->data.slider.acc_limit_j = 0.0;
}

static void joint_zero_motor_acc(PCoreJoint *j)
{
    if (j->type == PCORE_JOINT_HINGE)
        j->data.hinge.acc_motor_j = 0.0;
    else if (j->type == PCORE_JOINT_SLIDER)
        j->data.slider.acc_motor_j = 0.0;
}

void pcore_world_set_joint_limit(PCoreWorld *w, int joint_id, bool enable, double lower_limit, double upper_limit)
{
    if (!w || joint_id < 0 || joint_id >= w->joint_count || !w->joints[joint_id].active)
        return;
    PCoreJoint *j = &w->joints[joint_id];
    if (enable != j->enable_limit)
        joint_zero_limit_acc(j); /* enable-state flip: the old limit impulse means nothing for the new bound */
    j->enable_limit = enable;
    j->lower_limit = lower_limit;
    j->upper_limit = upper_limit;
    joint_wake_dynamic_sides(w, j->body_a, j->body_b);
}
void pcore_world_set_joint_collide_connected(PCoreWorld *w, int joint_id, bool enable)
{
    if (!w || joint_id < 0 || joint_id >= w->joint_count || !w->joints[joint_id].active)
        return;
    w->joints[joint_id].collide_connected = enable;
    /* One flip of the switch and the pair skipped so far may immediately need a manifold (or the reverse), so wake both sides and recompute */
    joint_wake_dynamic_sides(w, w->joints[joint_id].body_a, w->joints[joint_id].body_b);
}
void pcore_world_set_joint_motor(PCoreWorld *w, int joint_id, bool enable, double motor_speed, double max_motor_force)
{
    if (!w || joint_id < 0 || joint_id >= w->joint_count || !w->joints[joint_id].active)
        return;
    PCoreJoint *j = &w->joints[joint_id];
    if (enable != j->enable_motor)
        joint_zero_motor_acc(j);
    j->enable_motor = enable;
    j->motor_speed = motor_speed;
    j->max_motor_force = max_motor_force;
    joint_wake_dynamic_sides(w, j->body_a, j->body_b);
}
void pcore_world_set_ball_joint_limit(PCoreWorld *w, int joint_id, bool enable_cone, double cone_max_angle,
                                      bool enable_twist, double twist_lower, double twist_upper,
                                      Vec3 ref_axis_a, Vec3 ref_axis_b)
{
    if (!w || joint_id < 0 || joint_id >= w->joint_count || !w->joints[joint_id].active)
        return;
    PCoreJoint *j = &w->joints[joint_id];
    if (j->type != PCORE_JOINT_BALL)
        return;
    double la = v3_len(ref_axis_a);
    double lb = v3_len(ref_axis_b);
    if (la <= PCORE_JOINT_AXIS_EPS || lb <= PCORE_JOINT_AXIS_EPS)
        return; /* a zero reference axis would make the cone undefined */
    if (cone_max_angle < 0.0)
        cone_max_angle = 0.0;
    if (cone_max_angle > PCORE_PI)
        cone_max_angle = PCORE_PI;
    if (twist_lower > twist_upper)
    {
        double t = twist_lower;
        twist_lower = twist_upper;
        twist_upper = t;
    }
    j->data.ball.local_ref_a = v3_scale(ref_axis_a, 1.0 / la);
    j->data.ball.local_ref_b = v3_scale(ref_axis_b, 1.0 / lb);
    j->data.ball.enable_cone = enable_cone;
    j->data.ball.enable_twist = enable_twist;
    j->data.ball.cone_max_angle = cone_max_angle;
    j->data.ball.twist_lower = twist_lower;
    j->data.ball.twist_upper = twist_upper;
    j->data.ball.acc_cone = 0.0;
    j->data.ball.acc_twist = 0.0;
    /* Reuse the generic limit flag so the position solver stops early-returning for this joint. */
    j->enable_limit = (enable_cone || enable_twist);
    joint_wake_dynamic_sides(w, j->body_a, j->body_b);
}
void pcore_world_set_ball_joint_drive(PCoreWorld *w, int joint_id, bool enable, Quat target_rot, double stiffness,
                                      double damping, double max_impulse)
{
    if (!w || joint_id < 0 || joint_id >= w->joint_count || !w->joints[joint_id].active)
        return;
    PCoreJoint *j = &w->joints[joint_id];
    if (j->type != PCORE_JOINT_BALL)
        return;
    if (enable != j->data.ball.enable_drive)
    {
        j->data.ball.acc_drive = (Vec3){0, 0, 0};
    }
    double n = sqrt(target_rot.w * target_rot.w + target_rot.x * target_rot.x + target_rot.y * target_rot.y +
                    target_rot.z * target_rot.z);
    if (n <= PCORE_MATH_EPS)
        target_rot = (Quat){1.0, 0.0, 0.0, 0.0};
    else
        target_rot = (Quat){target_rot.w / n, target_rot.x / n, target_rot.y / n, target_rot.z / n};
    j->data.ball.enable_drive = enable;
    j->data.ball.target_rot = target_rot;
    j->data.ball.drive_stiffness = (stiffness > 0.0) ? stiffness : 0.0;
    j->data.ball.drive_damping = (damping > 0.0) ? damping : 0.0;
    j->data.ball.drive_max_impulse = (max_impulse > 0.0) ? max_impulse : 0.0;
    joint_wake_dynamic_sides(w, j->body_a, j->body_b);
}
void pcore_world_set_mass(PCoreWorld *w, int body_id, double mass)
{
    if (!w || body_id < 0 || body_id >= w->body_count || !w->bodies[body_id].active)
        return;
    PCoreBody *b = &w->bodies[body_id];
    /* Policy: triangle meshes and analytic height fields are always static surfaces, mass changes
       are refused (a semantic constraint, not shape dispatch) */
    if (b->shape == PCORE_SHAPE_MESH)
        return;
#if PCORE_ENABLE_SURFACE
    if (b->shape == PCORE_SHAPE_FUNC_SURFACE)
        return;
#endif
    if (mass != b->mass)
    {
        /* A mass jump changes inertia and gravity response, so it must wake; the 0 -> positive
           transition is especially deadly (static becomes dynamic, and whatever rests on top of
           it is still asleep and therefore left stranded). */
        b->sleeping = false;
        b->sleep_timer = 0.0;
    }
    b->mass = mass;
    pcore_shape_update_inertia(b);
    /* A static/dynamic flip changes "who is the root", so the whole support graph must be re-audited */
    w->islands.sleep_audit_dirty = true;
}

void pcore_world_set_body_allow_sleep(PCoreWorld *w, int body_id, bool allow_sleep)
{
    if (!w || body_id < 0 || body_id >= w->body_count || !w->bodies[body_id].active)
        return;
    PCoreBody *b = &w->bodies[body_id];
    if (b->allow_sleep == allow_sleep)
        return;
    b->allow_sleep = allow_sleep;
    if (!allow_sleep)
    {
        /* Take effect now, not at the next natural wake-up: a body that happens to be asleep
           when the policy is switched off must start simulating this frame. */
        b->sleeping = false;
        b->sleep_timer = 0.0;
    }
    w->islands.sleep_audit_dirty = true;
}

void pcore_world_set_body_gravity_scale(PCoreWorld *w, int body_id, double scale)
{
    if (!w || body_id < 0 || body_id >= w->body_count || !w->bodies[body_id].active)
        return;
    PCoreBody *b = &w->bodies[body_id];
    if (b->gravity_scale == scale)
        return;
    b->gravity_scale = scale;
    /* A gravity change is an external load change: whatever rests on this body must re-solve,
       and a sleeping body would otherwise ignore the new scale forever. */
    b->sleeping = false;
    b->sleep_timer = 0.0;
    w->islands.sleep_audit_dirty = true;
}

void pcore_world_set_body_damping(PCoreWorld *w, int body_id, double linear_damping,
                                 double angular_damping)
{
    if (!w || body_id < 0 || body_id >= w->body_count || !w->bodies[body_id].active)
        return;
    w->bodies[body_id].linear_damping = linear_damping;
    w->bodies[body_id].angular_damping = angular_damping;
}

void pcore_world_set_contact_listener(PCoreWorld *w, PCoreContactEventFn fn, void *ctx)
{
    if (!w)
        return;
    w->contact_fn = fn;
    w->contact_ctx = ctx;
    /* A freshly installed listener must not inherit whatever was queued for the previous one. */
    w->contacts.event_count = 0;
}
void pcore_world_set_rotation(PCoreWorld *w, int body_id, Quat rot)
{
    if (!w || body_id < 0 || body_id >= w->body_count || !w->bodies[body_id].active)
        return;
#if PCORE_ENABLE_SURFACE
    /* An analytic terrain has no meaningful orientation: the callbacks are defined in world space
       and the domain rectangle is axis aligned, so rotating it would silently shear the domain
       instead of rotating the surface. Refused explicitly rather than half-applied. */
    if (w->bodies[body_id].shape == PCORE_SHAPE_FUNC_SURFACE)
        return;
#endif
    double n = sqrt(rot.w * rot.w + rot.x * rot.x + rot.y * rot.y + rot.z * rot.z);
    if (n <= PCORE_EPSILON)
        return;
    PCoreBody *b = &w->bodies[body_id];
    b->rot = (Quat){rot.w / n, rot.x / n, rot.y / n, rot.z / n};
    /* inertia is computed in body coordinates and does not change with orientation; only the AABB needs recomputing */
    pcore_shape_update_aabb(b);
    /* A rotation moves the query volume exactly like a teleport does (a long box turned 90 degrees
       occupies a different slice of space), so the DBVT leaf has to follow in the same frame.
       Deferring to the next step's sync leaves one frame where rays / overlap queries hit the old
       orientation. */
    pcore_world_dbvt_sync(w);
    /* An external jump must wake the body: a sleeping body has been placed at a new orientation
       while the old contact anchors were recorded for the old one, so next frame point_refresh
       would solve a bogus penetration and feed it into the warm-start impulses.
       Drop the manifolds involving it outright (next frame's narrowphase rebuilds a clean set). */
    b->sleeping = false;
    b->sleep_timer = 0.0;
    manifold_remove_body(w, body_id, true);
    /* Same reason as set_position: a cached "these two are apart" axis was measured against the
       old orientation and can suppress a brand-new contact for a frame. */
    sep_cache_clear_body(w, body_id);
    /* rotating a support surface away leaves the sleeping islands on top of it with no path to ground */
    w->islands.sleep_audit_dirty = true;
}
/* Teleport. Four things must happen together or the body keeps living in its old pose for one
   more frame:
     1. position + AABB, then the DBVT leaf (queries must hit the new spot immediately, not after
        the next step's sync),
     2. wake: a sleeping body still has stale zeroed momentum and would ignore the move,
     3. drop the manifolds recorded for the old pose (their anchors and warm-start impulses now
        describe a contact that no longer exists),
     4. drop the separation-axis cache entries, otherwise a cached "these two are apart" axis can
        suppress a brand-new contact at the destination for a frame.
   sleep_audit_dirty because removing support from under a sleeping island must be re-audited. */
void pcore_world_set_position(PCoreWorld *w, int body_id, Vec3 pos)
{
    if (!w || body_id < 0 || body_id >= w->body_count || !w->bodies[body_id].active)
        return;
    PCoreBody *b = &w->bodies[body_id];
    b->pos = pos;
    pcore_shape_update_aabb(b);
    pcore_world_dbvt_sync(w);
    if (b->mass > 0.0)
    {
        b->sleeping = false;
        b->sleep_timer = 0.0;
    }
    w->islands.sleep_audit_dirty = true;
    manifold_remove_body(w, body_id, true);
    sep_cache_clear_body(w, body_id);
}

Vec3 pcore_world_get_angular_velocity(const PCoreWorld *w, int body_id)
{
    if (!w || body_id < 0 || body_id >= w->body_count || !w->bodies[body_id].active)
        return (Vec3){0.0, 0.0, 0.0};
    const PCoreBody *b = &w->bodies[body_id];
    if (b->mass <= 0.0 || b->sleeping)
        return (Vec3){0.0, 0.0, 0.0};
    Vec3 axes[AX_DIM];
    pcore_single_quat_axes(b->rot, axes);
    return pcore_single_ang_vel(b, axes);
}

void pcore_world_set_angular_momentum(PCoreWorld *w, int body_id, Vec3 ang_mom)
{
    if (!w || body_id < 0 || body_id >= w->body_count || !w->bodies[body_id].active)
        return;
    PCoreBody *b = &w->bodies[body_id];
    b->ang_mom = ang_mom;
    /* Same rule as set_momentum: writing a non-zero angular momentum is writing a spin, and a
       sleeping body would simply swallow it. */
    if (b->mass > 0.0 && v3_len_sq(ang_mom) > 0.0)
    {
        b->sleeping = false;
        b->sleep_timer = 0.0;
    }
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
/* Should collision be **skipped** between the two bodies a joint connects:
   only joints that explicitly turned collide_connected off (the default) skip.
   This used to be hard-coded as "any active joint skips", so opening a hole for chains/ragdolls
   meant editing the source. */
static bool are_bodies_collision_disabled(const PCoreWorld *w, int idx_a, int idx_b)
{
    for (int j = 0; j < w->joint_count; ++j)
    {
        const PCoreJoint *jt = &w->joints[j];
        if (!jt->active || jt->collide_connected)
            continue;
        int ja = jt->body_a;
        int jb = jt->body_b;
        if ((ja == idx_a && jb == idx_b) || (ja == idx_b && jb == idx_a))
            return true;
    }
    return false;
}
static void apply_swept_ccd_clamp(PCoreWorld *w, int body_idx, Vec3 start_pos)
{
    PCoreBody *b = &w->bodies[body_idx];
    Vec3 delta = {b->pos.x - start_pos.x, b->pos.y - start_pos.y, b->pos.z - start_pos.z};
    double dist = sqrt(delta.x * delta.x + delta.y * delta.y + delta.z * delta.z);
    if (dist <= b->ccd_motion_threshold || dist <= PCORE_MIN_DIST_EPS)
        return;
    Vec3 dir = {delta.x / dist, delta.y / dist, delta.z / dist};
    /* Equivalent core radius for CCD: a box has no radius, so use its shortest half-axis; other
       shapes use radius. This is a choice of derived quantity, not shape-behaviour dispatch. */
    double core_r = (b->shape == PCORE_SHAPE_BOX)
                        ? fmin(b->half_extents.x, fmin(b->half_extents.y, b->half_extents.z))
                        : b->radius;
    uint32_t saved_cat = b->category_bits;
    b->category_bits = 0;
    PCoreRayHit hit;
    if (pcore_world_raycast(w, start_pos, dir, dist + core_r, b->mask_bits, &hit))
    {
        if (hit.body_id >= 0 && are_bodies_collision_disabled(w, body_idx, hit.body_id))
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
/* Inverse-square gravity: accumulate every source's pull on a body into force (cleared each step).
   Zero-mass bodies do not take part (static bodies are used as anchors). */

/* Seven-stage profiling context: after the split each stage function marks its own segment.
   When disabled the only extra cost is passing the struct, which is negligible. */
typedef struct
{
    int enabled;
    double t;
} PCoreProfCtx;

static void prof_mark(PCoreWorld *w, PCoreProfCtx *pc, double *field)
{
    if (!pc->enabled)
        return;
    double now = world_now_us(w);
    *field = now - pc->t;
    pc->t = now;
}

/* ---------- step_integrate ---------- */
static void step_integrate(PCoreWorld *w, double dt, PCoreProfCtx *pc)
{

    /* Current integrator policy: uniform gravity (default) or smooth conservative field.
       The gravity-source system swaps the policy table on add/remove, so the main loop no longer
       special-cases gravity_source_count. */
    const PCoreIntegratorOps *ops = w->integration ? w->integration : &pcore_integrator_uniform_ops;

    /* Stage A: the smooth conservative field advances on its own 4th-order symplectic scheme
       (operator splitting); the uniform-gravity policy is a no-op */
    ops->field_step(w, dt);
    prof_mark(w, pc, &w->stats.t_gravity);
    /* Policy queries are loop invariants, hoisted out of the loop (once per frame, no indirect call per body) */
    const double uniform_g = ops->uniform_g(w);
    const bool advance_pos = ops->advance_position(w);
    /* Custom 3D force fields (stage B): accumulated into b->force before the closed form, so a
       field force rides the same exponential / constant-acceleration solution as gravity.
       One compare-and-return when nothing is registered -> bit-identical to the old path. */
#if PCORE_ENABLE_FIELD
    pcore_field_apply_all(w);
#endif
    /* Stage B: uniform gravity / external forces / damping / rotation / CCD / collisions and constraints */

    for (int i = 0; i < w->body_count; ++i)
    {
        PCoreBody *b = &w->bodies[i];
        if (!b->active)
            continue;
        if (!b->sleeping && b->mass > 0.0)
        {
            Vec3 old_pos = b->pos;
            /* With gravity sources present: free flight and uniform gravity were both already handled
               by stage A's 4th-order symplectic scheme, so g must be passed as 0 here or uniform
               gravity is applied twice */
            /* Frontal area is computed here by shape policy (the integrator takes one scalar, it no longer depends back on pcore_shape) */
            Vec3 step_axes[AX_DIM];
            pcore_single_quat_axes(b->rot, step_axes);
            double s_proj = pcore_shape_projected_area(b, step_axes);
            pcore_single_step(b, &w->materials[b->mat_id], dt, uniform_g * b->gravity_scale, w->medium_density, s_proj, advance_pos);
            if (b->ccd_motion_threshold > 0.0)
            {
                apply_swept_ccd_clamp(w, i, old_pos);
            }
            pcore_shape_update_aabb(b);
        }
    }

    prof_mark(w, pc, &w->stats.t_integrate);
}

/* ---------- step_broadphase ---------- */
static void step_broadphase(PCoreWorld *w, PCoreProfCtx *pc)
{

    /* Persistent SAP set: drop dead entries first, then append the newly activated ones at the
       tail. Last frame's array is nearly sorted, so the insertion sort that follows is close to O(N). */
    {
        int n = 0;
        for (int k = 0; k < w->sap.count; ++k)
        {
            int idx = w->sap.indices[k];
            if (idx >= 0 && idx < w->body_count && w->bodies[idx].active)
                w->sap.indices[n++] = idx;
            else if (idx >= 0 && idx < PCORE_MAX_BODIES)
                w->sap.member[idx] = false;
        }
        w->sap.count = n;
        for (int i = 0; i < w->body_count; ++i)
        {
            if (!w->bodies[i].active || w->sap.member[i])
                continue;
            if (w->sap.count >= PCORE_MAX_BODIES)
                break;
            w->sap.indices[w->sap.count++] = i;
            w->sap.member[i] = true;
        }
    }
    int *sap_indices = w->sap.indices;
    int sap_count = w->sap.count;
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
    prof_mark(w, pc, &w->stats.t_broadphase);
}

/* ---------- step_narrowphase ---------- */
static void step_narrowphase(PCoreWorld *w, PCoreProfCtx *pc)
{
    /* The SAP array was already sorted in the previous stage (insertion sort cashes in frame coherence), read-only here */
    const int *sap_indices = w->sap.indices;
    const int sap_count = w->sap.count;

    /* Narrowphase is no longer "clear and rebuild": results land in scratch first, then manifold_merge folds them into the persistent pool */
    PCoreManifold scratch;
    for (int i = 0; i < w->body_count; ++i)
    {
        const PCoreBody *b = &w->bodies[i];
        if (!b->active || b->mass <= 0.0)
            continue;
        if (b->sleeping)
        {
            /* whole island asleep: do not recompute, but last frame's manifolds must still be marked "seen" or compaction drops them */
            for (int p = 0; p < w->plane_count; ++p)
                manifold_mark_seen(w, i, -1, p);
            continue;
        }        for (int p = 0; p < w->plane_count; ++p)
        {
            PCorePairProp prop = query_pair(w, b->mat_id, w->planes[p].mat_id);
            if (pcore_pair_detect_plane(b, i, &w->planes[p], p, prop, &scratch))
                manifold_merge(w, &scratch);
        }
    }
    w->contacts.sep_stamp++;
    const PCoreBody *bodies = w->bodies; /* loop invariant: do not recompute w->bodies inside the double loop */
    for (int si = 0; si < sap_count; ++si)
    {
        int idx_a = sap_indices[si];
        const PCoreBody *ba = &bodies[idx_a];
        const double max_x_a = ba->aabb.max.x;
        const bool a_eligible = sep_cache_eligible(ba);
        for (int sj = si + 1; sj < sap_count; ++sj)
        {
            if (w->contacts.count >= PCORE_MANIFOLD_POOL_CAP)
                break;
            int idx_b = sap_indices[sj];
            const PCoreBody *bb = &bodies[idx_b];
            if (bb->aabb.min.x > max_x_a)
                break;
            if (ba->mass <= 0.0 && bb->mass <= 0.0)
                continue;
            if (!aabb_overlap(&ba->aabb, &bb->aabb))
                continue;
            int lo = (idx_a < idx_b) ? idx_a : idx_b;
            int hi = (idx_a < idx_b) ? idx_b : idx_a;
            const PCoreBody *b1 = &bodies[lo];
            const PCoreBody *b2 = &bodies[hi];
            /* red line: a sleeping pair must be mark_seen'd before skipping, otherwise a sleeping
               tower's manifolds are treated as "not hit this frame" and deleted by frame-end
               manifold_compact. */
            if (b1->sleeping && b2->sleeping)
            {
                manifold_mark_seen(w, lo, hi, -1);
                continue;
            }
            if ((b1->category_bits & b2->mask_bits) == 0 || (b2->category_bits & b1->mask_bits) == 0)
                continue;
            if (are_bodies_collision_disabled(w, lo, hi))
                continue;
            /* separation-axis cache early out: if last frame's minimum-penetration axis already
               separates them this frame, skip the full 15-axis SAT / GJK+EPA */
            bool cacheable = a_eligible && sep_cache_eligible(b2);
            if (cacheable)
            {
                PCoreSepAxisEntry *ce = sep_cache_lookup(w, lo, hi);
                if (ce && sep_axis_proves_separated(b1, b2, ce->axis))
                    continue;
            }
            PCorePairProp prop = query_pair(w, b1->mat_id, b2->mat_id);
            if (pcore_pair_detect_bodies(b1, lo, b2, hi, prop, &scratch))
            {
                manifold_merge(w, &scratch);
                if (cacheable)
                    sep_cache_store(w, lo, hi, scratch.normal);
            }
        }
    }
    /* Keep only manifolds hit this frame; unhit ones are recycled, hash rebuilt */
    manifold_compact(w);
    contact_events_dispatch(w);
    prof_mark(w, pc, &w->stats.t_narrowphase);
}

/* ---------- step_build_islands ---------- */
static void step_build_islands(PCoreWorld *w, int solver_iterations)
{
    /* Joint accumulators are **no longer** zeroed every frame: accumulated impulses must persist
       across frames, re-applied after decaying inside pcore_joint_warm_start. Bound changes for
       limits/motors are zeroed by set_joint_limit / set_joint_motor instead. */

    /* build layers -> build islands -> whole-island wake -> solve order (low layers first, awake manifolds only) */
    build_layers(w);

    /* ---- gate for the sleep grounding audit ----
       The normal case (no sleeping bodies, no island near sleep, no external change) skips the
       whole O(V+E) BFS pass. */
    w->islands.step_tick++;
    {
        bool any_sleeping = false;
        bool near_sleep = false;
        for (int i = 0; i < w->body_count; ++i)
        {
            const PCoreBody *b = &w->bodies[i];
            if (!b->active || b->mass <= 0.0)
                continue;
            if (b->sleeping)
                any_sleeping = true;
            else if (b->sleep_timer >= 0.5 * PCORE_SLEEP_TIME_THRESH)
                near_sleep = true;
            if (any_sleeping && near_sleep)
                break;
        }
        bool need_audit = w->islands.sleep_audit_dirty || near_sleep ||
                          (any_sleeping && (w->islands.step_tick % PCORE_SLEEP_AUDIT_INTERVAL) == 0);
        if (need_audit)
        {
            build_sleep_support(w); /* fill sleep_rooted */
            sleep_support_wake(w);  /* wake stranded sleeping islands this frame + clear frozen impulses */
            w->islands.sleep_audit_stamp = w->islands.step_tick;
            w->islands.sleep_audit_dirty = false;
        }
    }

    build_islands(w, solver_iterations);
    island_wake_pass(w);
    sort_manifolds_by_layer(w);

}

/* ---------- step_solve_velocity ---------- */
static void step_solve_velocity(PCoreWorld *w, double dt, int solver_iterations,
                                       PCoreProfCtx *pc)
{
    /* World inverse-inertia cache + contact precompute: shared by the velocity iterations and shock
       propagation; the position iterations do not need them */
    build_solver_inertia(w);
    build_contact_cache(w);
    /* Max effective penetration at step start: an island with deep penetration may not early-exit
       (the position solve has not had a chance to act yet) */
    for (int ri = 0; ri < w->islands.root_count; ++ri)
        w->islands.max_pen[w->islands.roots[ri]] = 0.0;
    for (int si = 0; si < w->islands.solve_count; ++si)
    {
        const PCoreManifold *m = &w->contacts.manifolds[w->islands.solve_order[si]];
        int owner = (w->bodies[m->body_a].mass > 0.0) ? m->body_a : m->body_b;
        if (owner < 0)
            continue;
        int root = w->islands.root[owner];
        double deep = 0.0;
        for (int i = 0; i < m->point_count; ++i)
            if (m->points[i].penetration > deep)
                deep = m->points[i].penetration;
        if (deep > w->islands.max_pen[root])
            w->islands.max_pen[root] = deep;
    }
    w->islands.skip_manifold_solves = 0;
    /* Warm start: contacts and joints both re-apply last frame's impulse (decayed) before the velocity iterations */
    for (int si = 0; si < w->islands.solve_count; ++si)
    {
        pcore_pair_warm_start(w->bodies, &w->contacts.manifolds[w->islands.solve_order[si]]);
    }
    for (int j = 0; j < w->joint_count; ++j)
    {
        if (w->joints[j].active)
            pcore_joint_warm_start(w->bodies, &w->joints[j], dt);
    }
    /* The restitution threshold needs a lower bound: with gravity == 0 (space / pure central field)
       the term below collapses to zero, and tiny approach speeds keep tripping the restitution
       coefficient, so objects micro-bounce on the contact surface forever. */
    double restitution_slop = fmax(PCORE_RESTITUTION_SLOP_MIN,
                                   PCORE_RESTITUTION_SLOP_G_MULT * fabs(w->gravity) * dt);

    for (int iter = 0; iter < solver_iterations; ++iter)
    {
        /* Clear each island's residual every round, then gather contacts + joints uniformly */
        for (int ri = 0; ri < w->islands.root_count; ++ri)
            w->islands.max_delta[w->islands.roots[ri]] = 0.0;
        for (int si = 0; si < w->islands.solve_count; ++si)
        {
            if (iter >= (int)w->islands.solve_iter[si])
                continue; /* small island: fewer iteration rounds */
            if (w->islands.converged[w->islands.solve_root[si]])
            {
                w->islands.skip_manifold_solves++; /* island already converged: skip all remaining rounds this step */
                continue;
            }
            double d = pcore_pair_solve_velocity(w->bodies, w->islands.inertia,
                                                 &w->contacts.cache[w->islands.solve_order[si] * PCORE_MAX_MANIFOLD_POINTS],
                                                 &w->contacts.manifolds[w->islands.solve_order[si]], restitution_slop);
            int root = w->islands.solve_root[si];
            if (d > w->islands.max_delta[root])
                w->islands.max_delta[root] = d;
        }
        for (int j = 0; j < w->joint_count; ++j)
        {
            int root = w->islands.joint_root[j];
            if (root >= 0 && w->islands.converged[root])
                continue; /* converged island, joints stay put too */
            double d = pcore_joint_solve_velocity(w->bodies, &w->joints[j], dt, &w->joint6[j]);
            if (root >= 0 && d > w->islands.max_delta[root])
                w->islands.max_delta[root] = d;
        }

        /* ---- triple gate for per-island residual early exit (never a global scalar) ----
           1) minimum rounds: run at least PCORE_SOLVER_EARLY_EXIT_MIN_ITER full rounds so the
              warm-start impulse has time to spread through multi-body chains and tall stacks;
           2) max|delta impulse| below threshold for PCORE_SOLVER_EARLY_EXIT_QUIET consecutive
              rounds (islands with soft springs/active motors use a stricter threshold);
           3) the island has no leftover penetration beyond (factor x position slop).
           Only when all three hold is converged set and the island's remaining rounds skipped. */
        for (int ri = 0; ri < w->islands.root_count; ++ri)
        {
            int root = w->islands.roots[ri];
            if (w->islands.converged[root])
                continue;
            double eps = w->islands.has_drive[root] ? (PCORE_SOLVER_EARLY_EXIT_EPS * PCORE_SOLVER_EARLY_EXIT_EPS_DRIVE)
                                                : PCORE_SOLVER_EARLY_EXIT_EPS;
            if ((iter + 1) >= PCORE_SOLVER_EARLY_EXIT_MIN_ITER && w->islands.max_delta[root] < eps)
                w->islands.quiet_streak[root]++;
            else
                w->islands.quiet_streak[root] = 0;
            if (w->islands.quiet_streak[root] >= PCORE_SOLVER_EARLY_EXIT_QUIET &&
                w->islands.max_pen[root] <= PCORE_CONTACT_POS_SLOP * PCORE_SOLVER_EARLY_EXIT_PEN_MULT)
                w->islands.converged[root] = 1;
        }
    }

    /* Shock propagation: bottom-up single-direction sweep that keeps pushing the support force
       from lower layers upward. It reuses and accumulates the existing acc_jn / acc_jt1 / acc_jt2
       instead of zeroing and recomputing.
       Pass count adapts to the island's max topological layer: shallow islands 2 passes, deep
       stacked islands up to 8. */
    for (int pass = 0; pass < PCORE_SHOCK_PASSES_MAX; ++pass)
    {
        for (int si = 0; si < w->islands.solve_count; ++si)
        {
            if (pass >= (int)w->islands.solve_shock[si])
                continue;
            if (w->islands.converged[w->islands.solve_root[si]])
            {
                w->islands.skip_manifold_solves++;
                continue;
            }
            PCoreManifold *m = &w->contacts.manifolds[w->islands.solve_order[si]];
            int la = (m->body_b < 0) ? 0 : w->islands.layer[m->body_a];
            int lb = (m->body_b < 0) ? 0 : w->islands.layer[m->body_b];
            const PCoreContactCache *cc = &w->contacts.cache[w->islands.solve_order[si] * PCORE_MAX_MANIFOLD_POINTS];
            double d;
            if (la < lb)
                d = pcore_pair_solve_velocity_shock(w->bodies, w->islands.inertia, cc, m, restitution_slop, true, false);
            else if (lb < la)
                d = pcore_pair_solve_velocity_shock(w->bodies, w->islands.inertia, cc, m, restitution_slop, false, true);
            else
                d = pcore_pair_solve_velocity(w->bodies, w->islands.inertia, cc, m, restitution_slop);
            int root = w->islands.solve_root[si];
            if (d > w->islands.max_delta[root])
                w->islands.max_delta[root] = d;
        }
    }
    prof_mark(w, pc, &w->stats.t_vel_solver);
}

/* ---------- step_solve_position ---------- */
static void step_solve_position(PCoreWorld *w, double dt, PCoreProfCtx *pc)
{

    /* Position solve: Split Impulse. Pseudo-velocities accumulate over several rounds, then the
       pose is integrated once at the end, instead of the old behaviour of writing pos directly per
       manifold (which injected positional energy straight into the system). */
    for (int it = 0; it < PCORE_POSITION_ITERATIONS; ++it)
    {
        for (int si = 0; si < w->islands.solve_count; ++si)
        {
            /* The position layer also pushes one-way bottom-up, but with only half a step:
               a one-sided lock dumps the whole "shared between two bodies" correction onto the
               upper body, so an equal-mass small stack (3-layer tower) gets pushed ~2x the distance
               and pops up; 0.5 restores exactly the two-body shared magnitude. A 20-layer tower
               needs this one-sidedness to stay stable. */
            PCoreManifold *m = &w->contacts.manifolds[w->islands.solve_order[si]];
            int la = (m->body_b < 0) ? 0 : w->islands.layer[m->body_a];
            int lb = (m->body_b < 0) ? 0 : w->islands.layer[m->body_b];
            if (la < lb)
                pcore_pair_solve_position_shock(w->bodies, m, 0.5 * dt, true, false);
            else if (lb < la)
                pcore_pair_solve_position_shock(w->bodies, m, 0.5 * dt, false, true);
            else
                pcore_pair_solve_position(w->bodies, m, dt);
        }
    }
    for (int j = 0; j < w->joint_count; ++j)
    {
        pcore_joint_solve_position(w->bodies, &w->joints[j]);
    }
    for (int i = 0; i < w->body_count; ++i)
    {
        PCoreBody *b = &w->bodies[i];
        if (!b->active || b->sleeping || b->mass <= 0.0)
            continue;
        pcore_pair_apply_pseudo(b, dt);
    }
    for (int i = 0; i < w->body_count; ++i)
    {
        PCoreBody *b = &w->bodies[i];
        if (b->active && !b->sleeping && b->mass > 0.0)
            pcore_shape_update_aabb(b);
    }
    /* prev_manifolds already points at this frame's buffer at step start, so no whole-block memcpy is needed */
    /* Pose is settled; reinsert incrementally the bodies whose fat box was escaped. A resting or barely
       moving body costs just 6 comparisons here. */
    pcore_world_dbvt_sync(w);
    prof_mark(w, pc, &w->stats.t_pos_solver);
}

/* ---------- step_update_sleep ---------- */
static void step_update_sleep(PCoreWorld *w, double dt, PCoreProfCtx *pc)
{
    /* allow_sleep is an integrator policy flag (orbital motion may not sleep), used only in this section */
    const PCoreIntegratorOps *ops = w->integration ? w->integration : &pcore_integrator_uniform_ops;

    bool *has_support = w->islands.has_support;
    memset(has_support, 0, sizeof(w->islands.has_support));
    for (int m = 0; m < w->contacts.count; ++m)
    {
        int ia = w->contacts.manifolds[m].body_a;
        int ib = w->contacts.manifolds[m].body_b;
        has_support[ia] = true;
        if (ib >= 0)
            has_support[ib] = true;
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
        int root = w->islands.root[i];
        /* Awake by policy, not by motion: such a body never holds its island back, and the wake
           pass below inspects its sleep_timer to decide whether it still counts as "moving". */
        const bool policy_awake = !b->allow_sleep;
        if (!has_support[i])
        {
            b->sleep_timer = 0.0;
            if (!policy_awake)
                w->islands.sleep_ok[root] = 0;
            continue;
        }
        /* A stranded island with no ground path is never allowed to sleep. sleep_rooted is consulted
           only when "an audit ran this frame", otherwise it deadlocks: audit does not run -> flag is
           stale -> timer reset -> never reaches near_sleep -> audit never runs. */
        if (w->islands.sleep_audit_stamp == w->islands.step_tick && !w->islands.sleep_rooted[i])
        {
            b->sleep_timer = 0.0;
            if (!policy_awake)
                w->islands.sleep_ok[root] = 0;
            continue;
        }
        Vec3 axes[AX_DIM];
        pcore_single_quat_axes(b->rot, axes);
        Vec3 w_vec = pcore_single_ang_vel(b, axes);
        double lin_v = sqrt(b->mom.x * b->mom.x + b->mom.y * b->mom.y + b->mom.z * b->mom.z) / b->mass;
        double ang_v = sqrt(w_vec.x * w_vec.x + w_vec.y * w_vec.y + w_vec.z * w_vec.z);
        /* allow_sleep is a policy flag: orbital motion may not sleep, one sleep at apoapsis freezes the orbit for good */
        if (ops->allow_sleep && lin_v < PCORE_SLEEP_LIN_VEL_THRESH && ang_v < PCORE_SLEEP_ANG_VEL_THRESH)
        {
            b->sleep_timer += dt;
            if (b->sleep_timer <= PCORE_SLEEP_TIME_THRESH && !policy_awake)
                w->islands.sleep_ok[root] = 0; /* not accumulated long enough yet, the whole island keeps waiting */
        }
        else
        {
            b->sleep_timer = 0.0;
            if (!policy_awake)
                w->islands.sleep_ok[root] = 0;
        }
    }
    /* Whole-island synchronised sleep: every member must qualify before any of them sleeps.
       Letting each body fall asleep on its own and be woken by its neighbours is exactly why a
       20-layer tower never slept: members cross the threshold on naturally staggered frames, and
       whichever slept first was zeroed by its neighbour's "wake rule" the next frame. */
    for (int i = 0; i < w->body_count; ++i)
    {
        PCoreBody *b = &w->bodies[i];
        if (!b->active || b->mass <= 0.0 || b->sleeping)
            continue;
        int root = w->islands.root[i];
        if (!w->islands.sleep_ok[root] || b->sleep_timer <= PCORE_SLEEP_TIME_THRESH)
            continue;
        if (!b->allow_sleep)
            continue; /* kept awake on purpose; its neighbours still sleep */
        b->sleeping = true;
        b->mom = (Vec3){0.0, 0.0, 0.0};
        b->ang_mom = (Vec3){0.0, 0.0, 0.0};
    }
    prof_mark(w, pc, &w->stats.t_sleep);
    /* External forces/torques are cleared every step (this line used to sit after #undef PCORE_PROF_MARK
       and was very nearly deleted along with it when the function was split out; the analytic suite
       caught it instantly with "constant torque rotates 670x too far"). */
    pcore_world_clear_forces(w);
}

/* ============================================================================
   Main step flow: split by responsibility into seven static sub-functions (it used to be a
   460-line god function). Execution order is line-by-line equivalent to before the split, so the
   physics trajectory must be bitwise identical (section 5.4's traj --check gates on this).

     1 step_integrate      stage A smooth conservative field (4th-order symplectic) + stage B single-body closed-form integration / CCD / AABB
     2 step_broadphase     persistent SAP maintenance and pair filtering
     3 step_narrowphase    narrowphase detection + persistent manifold refresh/prune/compact
     4 step_build_islands  sleep grounding audit -> build layers -> build islands -> whole-island wake -> solve order
     5 step_solve_velocity inverse-inertia/contact denominator cache -> warm start -> iterations -> shock propagation
     6 step_solve_position Split Impulse position iterations + joint positions + pseudo-velocity integration
     7 step_update_sleep   support graph -> sleep gate -> whole-island sleep -> clear external forces

   The profiler's seven segment marks still land in the matching sub-functions (prof_mark), so the
   per-segment accounting is unchanged.
   ============================================================================ */
void pcore_world_step(PCoreWorld *w, double dt, int solver_iterations)
{
    if (!w || dt <= 0.0)
        return;
    if (solver_iterations < PCORE_MIN_SOLVER_ITERS)
        solver_iterations = PCORE_MIN_SOLVER_ITERS;

    /* Simulated time advances by dt once per (sub)step; world time never goes backwards, so
       time-varying force fields stay reproducible from the step schedule alone. */
    w->sim_time += dt;

    PCoreProfCtx pc;
    pc.enabled = w->stats.enabled;
    pc.t = 0.0;
    if (pc.enabled)
    {
        w->stats.t_gravity = 0.0;
        w->stats.t_integrate = 0.0;
        w->stats.t_broadphase = 0.0;
        w->stats.t_narrowphase = 0.0;
        w->stats.t_vel_solver = 0.0;
        w->stats.t_pos_solver = 0.0;
        w->stats.t_sleep = 0.0;
        pc.t = world_now_us(w);
    }

    step_integrate(w, dt, &pc);
    step_broadphase(w, &pc);
    step_narrowphase(w, &pc);
    step_build_islands(w, solver_iterations);
    step_solve_velocity(w, dt, solver_iterations, &pc);
    step_solve_position(w, dt, &pc);
    step_update_sleep(w, dt, &pc);
}
