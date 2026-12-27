#include "pcore_world.h"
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


/* 时钟一律走平台层（pcore_platform.h）：默认 QPC / CLOCK_MONOTONIC / timespec_get，
   也可以由 pcore_sdk_set_clock 注入。这里只保留一个转发，方便世界内统一调用。 */
static void build_contact_cache(PCoreWorld *w);

static inline double world_now_us(const PCoreWorld *w)
{
    return pcore_platform_clock_us(w->clock_hook, w->clock_ctx);
}

/* ---------- 持久化流形的哈希映射（开放寻址） ---------- */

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

/* ---------- 接触点的局部锚点 ---------- */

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
        /* 无限平面：存世界坐标，下一帧用来算切向滑移 */
        mt->local_pt_b = cp->world_pt;
    }
    mt->feature_id = PCORE_INVALID_INDEX;
    mt->life_frames = 0;
}

/* 用锚点重建世界位置，并判断这个接触点是否还成立。
   成立返回 1 并刷新 world_pt / penetration；失效返回 0。 */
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
        /* 平面：把当前锚点投影到平面上，得到"平面一侧"的位置 */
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

/* 把一次窄相检测结果并进持久池：命中就刷新+合并，没命中就新建 */
static void manifold_merge(PCoreWorld *w, const PCoreManifold *fresh)
{
    int slot = manifold_lookup(w, fresh->body_a, fresh->body_b, fresh->plane_idx);
    if (slot < 0)
    {
        if (w->contacts.count >= PCORE_MANIFOLD_POOL_CAP)
        {
            w->contacts.overflow_count++; /* 池满：这条碰撞被丢弃，必须可观测 */
            return;
        }
        slot = w->contacts.count++;
        w->contacts.pool[slot] = *fresh;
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
    /* 法线/切向/材质以本帧窄相为准 */
    m->normal = fresh->normal;
    m->tangent1 = fresh->tangent1;
    m->tangent2 = fresh->tangent2;
    m->prop = fresh->prop;

    /* 候选集最多 2×4 个：旧点先重建，新点再并进来，最后统一剪枝到 4 个。
       热数据与冷数据（锚点）各一份候选，剪枝时按同一份下标同步搬移。 */
    PCoreContactPoint cand[PCORE_MAX_MANIFOLD_POINTS * 2];
    PCoreContactPointMeta cand_meta[PCORE_MAX_MANIFOLD_POINTS * 2];
    int cand_n = 0;
    PCoreManifoldMeta *meta = &w->contacts.meta[slot];

    /* 1) 旧点：用锚点重建，失效的剔除 */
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

    /* 2) 新点：匹配上就保留旧冲量只换几何，否则作为新候选 */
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

    /* 剪枝：只算一次下标，热/冷两份按同一下标压缩，锚点不会错位 */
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

/* 帧末压实：只留下这一帧被命中的流形，重建哈希，清 seen */
static void manifold_compact(PCoreWorld *w)
{
    const int before = w->contacts.count;
    int n = 0;
    for (int i = 0; i < w->contacts.count; ++i)
    {
        if (w->contacts.seen[i] && w->contacts.pool[i].point_count > 0)
        {
            w->contacts.pool[n] = w->contacts.pool[i];
            w->contacts.meta[n] = w->contacts.meta[i]; /* 锚点必须跟着槽位一起走 */
            n++;
        }
    }
    w->contacts.count = n;
    memset(w->contacts.seen, 0, sizeof(w->contacts.seen));
    /* 没有流形被丢弃 => 没有任何槽位前移 => manifold_hash 里的下标仍然全部有效，
       重建纯属白烧（N=4000 时 rebuild_hash 单帧约 12 万 cycles）。
       只清 seen，逐位一致。 */
    if (n == before)
        return;
    manifold_rebuild_hash(w);
}

/* 刚体被移除时把所有涉及它的流形摘掉（否则槽位复用会串号） */
static void manifold_remove_body(PCoreWorld *w, int body_idx)
{
    int n = 0;
    for (int i = 0; i < w->contacts.count; ++i)
    {
        PCoreManifold *m = &w->contacts.pool[i];
        if (m->body_a == body_idx || m->body_b == body_idx)
            continue;
        w->contacts.pool[n] = *m;
        w->contacts.meta[n] = w->contacts.meta[i];
        n++;
    }
    w->contacts.count = n;
    memset(w->contacts.seen, 0, sizeof(w->contacts.seen));
    manifold_rebuild_hash(w);
}

/* 把已存在的流形标记为"本帧见过"。整岛休眠时窄相不再重算，
   但流形必须留在池里（否则醒来时热启动冲量与接触锚点全丢）。 */
static void manifold_mark_seen(PCoreWorld *w, int body_a, int body_b, int plane)
{
    int slot = manifold_lookup(w, body_a, body_b, plane);
    if (slot >= 0)
        w->contacts.seen[slot] = 1;
}

/* ---------- 窄相分离轴缓存（独立开放寻址表） ----------
   只缓存 BOX/BOX 与含 CONVEX 的刚体对：上一帧算出的最小穿透轴（流形法线，方向 A->B）。
   本帧先把两个刚体沿这根轴投影一次：区间不相交就直接判"无接触"，
   跳过完整的 15 轴 SAT 或 GJK/EPA。判定是精确的分离谓词，缓存过期只会多算一次。 */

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
            return NULL; /* 真空槽：这条探测链后面不可能再有同键 */
        if (e->body_a == PCORE_SEP_CACHE_TOMBSTONE)
            continue; /* 墓碑：继续往后探，不能提前断链 */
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
            victim = e; /* 空槽或墓碑都优先复用 */
            break;
        }
        if (e->stamp < victim->stamp)
            victim = e; /* 探测窗口满了就抢最老的那一个 */
    }
    victim->body_a = a;
    victim->body_b = b;
    victim->stamp = w->contacts.sep_stamp;
    victim->axis = axis;
}

static void sep_cache_clear_all(PCoreWorld *w)
{
    /* 全 0xFF：body_a 变成 -1 就是空槽，axis 的位模式不会被读到 */
    memset(w->contacts.sep, 0xFF, sizeof(w->contacts.sep));
    w->contacts.sep_stamp = 0;
}

static void sep_cache_clear_body(PCoreWorld *w, int body_idx)
{
    for (unsigned int i = 0; i < (unsigned int)PCORE_SEP_CACHE_BUCKETS; ++i)
    {
        /* 写墓碑而不是 -1：直接置空会把这之后的所有探测链截断。
           注意 body_b 也要清掉，避免墓碑槽的残留键被误判成"同类键"。 */
        if (w->contacts.sep[i].body_a == body_idx || w->contacts.sep[i].body_b == body_idx)
        {
            w->contacts.sep[i].body_a = PCORE_SEP_CACHE_TOMBSTONE;
            w->contacts.sep[i].body_b = -1;
        }
    }
}

/* 只有这两种形状参与分离轴缓存（盒用解析投影，凸包扫顶点） */
static inline bool sep_cache_eligible(const PCoreBody *b)
{
    if (b->shape == PCORE_SHAPE_BOX)
        return true;
    if (b->shape == PCORE_SHAPE_CONVEX)
        return b->shape_asset && b->shape_asset->convex_verts && b->shape_asset->convex_vert_count > 0;
    return false;
}

/* 沿 axis 的半宽（相对刚体质心）。不支持的形状返回 -1 表示放弃本次测试。 */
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

/* 沿 axis 投影后两段区间是否已经分离（精确谓词，不会误杀） */
static bool sep_axis_proves_separated(const PCoreBody *a, const PCoreBody *b, Vec3 axis)
{
    double ra = sep_body_half_extent(a, axis);
    double rb = sep_body_half_extent(b, axis);
    if (ra < 0.0 || rb < 0.0)
        return false;
    double dist = v3_dot(v3_sub(b->pos, a->pos), axis);
    return (ra + rb - fabs(dist)) <= 0.0;
}


/* 凸包棱表生成的上限：超过这个顶点数就只画点不画线（枚举中子集代价 O(n^4)） */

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

/* 用“三点定面 + 全点同侧”暴力枚举凸包面，再去重出棱表。
   顶点数超过 PCORE_CONVEX_FACET_MAX_VERTS 时直接放弃（碰撞完全不受影响）。 */
/* 用"三点定面 + 全点同侧"暴力枚举凸包面，一次算出棱表和半空间平面表。
   顶点数超过 PCORE_CONVEX_FACET_MAX_VERTS 时直接放弃（碰撞不受影响，射线走 GJK 回退）。
   平面约定：n_local 指向凸包外部，n_local·x_local <= offset。 */
/* 自底向上分层：静态刚体与无限平面是第 0 层，沿接触做标准队列 BFS，
   复杂度严格 O(V + E)。悬空（没连到任何静态支撑）的刚体统一记第 1 层。 */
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

    /* 邻接用"流形两端"的线性扫描太慢，这里改成按体索引桶 + 两遍扫描：
       先把每个刚体参与的第一个流形建成链表头，再顺着链表扩展。 */
    for (int i = 0; i <= w->body_count; ++i)
        w->islands.layer_head[i] = PCORE_INVALID_INDEX;
    for (int k = 0; k < w->contacts.count; ++k)
    {
        PCoreManifold *m = &w->contacts.pool[k];
        if (m->body_b < 0)
            continue; /* 平面在下面单独处理 */
        w->islands.layer_next[k * 2 + 0] = w->islands.layer_head[m->body_a];
        w->islands.layer_head[m->body_a] = k * 2 + 0;
        w->islands.layer_next[k * 2 + 1] = w->islands.layer_head[m->body_b];
        w->islands.layer_head[m->body_b] = k * 2 + 1;
    }

    /* 平面流形：直接给第 1 层 */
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

/* ---------- 睡眠接地审计：有根支撑可达性 ----------

   规则：只有沿当前活跃流形 / 有效关节能连到**接地点**的岛才允许入睡。
   接地点 = 静态刚体（mass <= 0，含三角网格地形）、无限平面接触（body_b < 0 的流形）、
   以及关节另一端是静态刚体的那类拓扑。走不到的动态刚体 sleep_rooted = 0。

   为什么必须沿关节也走：吊在静态锚点上的链/摆根本没有任何接触流形，
   只看接触的话它们会被当成"悬空"，从此永远睡不着。

   复用 build_layers 已经建好的接触邻接表（layer_head / layer_next），所以本函数
   **必须在 build_layers 之后调用**。复杂度 O(V + 流形 + 关节)，预分配队列，零动态分配。 */
static void build_sleep_support(PCoreWorld *w)
{
    unsigned char *rooted = w->islands.sleep_rooted;
    memset(rooted, 0, sizeof(w->islands.sleep_rooted));

    /* 关节邻接（每根关节两端各一个节点，链表头按体索引） */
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
    /* 根 1：静态刚体 */
    for (int i = 0; i < w->body_count; ++i)
    {
        if (w->bodies[i].active && w->bodies[i].mass <= 0.0)
        {
            rooted[i] = 1;
            w->islands.sleep_queue[tail++] = i;
        }
    }
    /* 根 2：无限平面接触（平面流形的 body_b == -1，不占邻接表槽位） */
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

/* 悬空睡眠岛：当帧全岛唤醒 + 清掉悬空期间冻住的热启动冲量。
   不先清冲量就直接醒，醒来第一帧会吃到悬空时那份假载荷，整串球会向上弹一下。 */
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

    /* 先清冲量：命中的是"两侧都在悬空分量里"的流形（含刚被摘掉支撑的接触） */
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

/* 按"接触双方的较低层级"给流形排序（低层先解，支撑才能自下而上传递）。
   同时只保留"至少一侧清醒"的流形，并按所属岛填好迭代上限与冲击遍数。 */
static void sort_manifolds_by_layer(PCoreWorld *w)
{
    int n = 0;
    for (int k = 0; k < w->contacts.count; ++k)
    {
        const PCoreManifold *m = &w->contacts.pool[k];
        /* 整岛同睡：一对流形要么两侧都醒、要么两侧都睡（唤醒在求解器前做过了） */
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
    /* 迭代轮数、冲击遍数与所属岛根按"该流形所属动态刚体的岛"取，静态一侧不参与决定 */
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

/* ---------- 并查集模拟岛 ---------- */

static int uf_find(int *parent, int x)
{
    while (parent[x] != x)
    {
        parent[x] = parent[parent[x]]; /* 路径减半，树高对数级 */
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

/* 建岛：接触流形与关节都算连接。静态刚体不当桥——
   两个各自压在同一块地面上的动态刚体属于不同的岛，否则整个世界会并成一个岛。
   全预分配数组，热路径零 malloc。
   优先级：1~3 刚体的小岛降迭代省算力；高层堆叠岛提升冲击传播遍数。 */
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
            /* 紧凑根列表：清残差 / 判收敛只遍历这些根 */
            if (w->islands.root_count < PCORE_MAX_BODIES)
                w->islands.roots[w->islands.root_count++] = r;
        }
        w->islands.size[r]++;
        if (w->islands.layer[i] > w->islands.max_layer[r])
            w->islands.max_layer[r] = w->islands.layer[i];
    }
    /* ---- 关节 -> 岛归属 ----
       动态↔动态：已在上面 union 过，归属就是 isl_root[body_a]。
       动态↔静态锚点（单端）：**绝不 union 静态体**（一块共享地面会把整世界粘成一个岛），
       只把归属记到动态那一端。
       双静态：PCORE_INVALID_INDEX，求解时直接跳过。 */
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
            continue; /* 双静态：不归属任何岛 */
        int root = w->islands.root[owner];
        w->islands.joint_root[j] = root;
        w->islands.has_joint[root] = 1;
        /* 软弹簧或活跃电机：残差衰减更慢，早退要用更严的阈值 */
        if (jt->frequency_hz > 0.0 || (jt->enable_motor && jt->max_motor_force > 0.0))
            w->islands.has_drive[root] = 1;
    }

    for (int i = 0; i < w->body_count; ++i)
    {
        if (!w->bodies[i].active || w->bodies[i].mass <= 0.0)
            continue;
        if (w->islands.root[i] != i)
            continue; /* 只处理岛的根 */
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

/* 构建 vel_solver 用的世界逆惯量缓存（1:1 对应 PCoreBody 下标）。
   I_world^-1 = Σ_k ax_k ax_kᵀ * inv_I_k，只需要 6 个独立分量。
   静态刚体与休眠刚体整格清零（inv_mass = 0），求解器据此天然当成静态支撑。 */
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

/* 预计算每个活跃接触点的力臂与动量空间有效质量分母。
   速度迭代期间刚体位置不变（位置更新发生在 pos_solver），所以这两个量整帧有效。

   分母口径严格照抄 4d1a1d6 的 eval_dir_terms：
     双体：(ma + mb) + ma*mb*(rot_a + rot_b)
     单体：1 + m*rot
   rot = (r×dir)·I_world^-1·(r×dir)，锁定侧力臂为 0 → rot 项整个消失。
   锁定方向按拓扑层固定：la < lb 锁 A、lb < la 锁 B（与主循环分派一致）。 */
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
                    /* 锁定侧力臂为 0 → 它的 rot 项消失 */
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

/* 整岛同步唤醒（必须在求解器之前跑）：
   岛内只要有一个清醒成员，睡着的成员全部叫醒并把计时器清零。
   只在"一个醒着的刚体刚碰到休眠岛"的帧上生效，不会每帧清计时器。 */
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
        state[w->islands.root[i]] |= w->bodies[i].sleeping ? 2u : 1u;
    }
    for (int i = 0; i < w->body_count; ++i)
    {
        PCoreBody *b = &w->bodies[i];
        if (!b->active || b->mass <= 0.0 || !b->sleeping)
            continue;
        if ((state[w->islands.root[i]] & 1u) == 0)
            continue; /* 整岛都睡着，继续保持 */
        b->sleeping = false;
        b->sleep_timer = 0.0;
    }
}

/* ---------- 积分器策略表 ---------- */

static void integrator_uniform_field_step(PCoreWorld *w, double dt)
{
    /* 匀强重力在单刚体闭式解里处理，阶段 A 什么都不做 */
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
    /* 匀强重力已经被阶段 A 的四阶辛格式算进去了，这里必须归零，否则算两遍 */
    (void)w;
    return 0.0;
}

static bool integrator_smooth_advance(const PCoreWorld *w)
{
    /* 位置由辛格式的 drift 负责，闭式解只更新动量 */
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
    false, /* 轨道运动禁止睡眠 */
};

void pcore_integrator_select(PCoreWorld *w)
{
    if (!w)
        return;
    /* 只认"活跃且 mu != 0"的源：remove_body 把跟随源停用之后，
       这里必须切回均匀重力，刚体才能恢复休眠能力（幽灵引力也算这一条）。 */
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
    /* 持久流形池与持久 SAP 的初始状态 */
    w->contacts.manifolds = w->contacts.pool;
    w->contacts.count = 0;
    memset(w->contacts.seen, 0, sizeof(w->contacts.seen));
    memset(w->contacts.meta, 0, sizeof(w->contacts.meta));
    memset(w->contacts.hash, 0xFF, sizeof(w->contacts.hash));
    memset(&w->stats, 0, sizeof(w->stats));
    memset(w->sap.member, 0, sizeof(w->sap.member));
    w->sap.count = 0;
    /* 分离轴缓存与模拟岛全部失效（槽位会被重新分配） */
    sep_cache_clear_all(w);
    /* DBVT 整棵树清空（刚体槽位会被重新分配，叶下标全部作废） */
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
    /* 睡眠接地审计状态 */
    memset(w->islands.sleep_rooted, 0, sizeof(w->islands.sleep_rooted));
    w->islands.sleep_audit_dirty = true; /* 首次必然要审一次 */
    w->islands.step_tick = 0;
    w->islands.sleep_audit_stamp = -1;
    /* 积分器策略回到默认（匀强重力） */
    pcore_integrator_select(w);
    /* 重置世界时把共享形状与调试棱表也放掉，否则反复切场景会把 128 个形状槽位漏光。
       注意：allocator / clock_hook / clock_ctx 三个平台字段**不重置**，
       那是世界创建时配置的，重置内容不该把它们抹掉。 */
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
    // 自动摘除所有连接在此刚体上的关节并回收关节槽位
    for (int j = 0; j < w->joint_count; ++j)
    {
        if (w->joints[j].active && (w->joints[j].body_a == body_id || w->joints[j].body_b == body_id))
        {
            pcore_world_remove_joint(w, j);
        }
    }
    /* 从查询树里摘掉（异步到下一步也行，但这里是 O(log N)，不值得延后） */
    pcore_world_dbvt_remove_body_hook(w, body_id);
    /* 摘掉所有涉及该刚体的持久流形：不然槽位被复用时会带着旧冲量串号 */
    manifold_remove_body(w, body_id);
    /* 删掉一个刚体可能正好弄断了某个睡眠岛的唯一接地通路（叠罗汉抽底球），
       置脏让下一帧的接地审计立刻把它唤醒。 */
    w->islands.sleep_audit_dirty = true;
    /* 分离轴缓存里涉及该刚体的条目同样必须失效 */
    sep_cache_clear_body(w, body_id);
    /* 跟随这个刚体的引力源必须立刻停用：槽位复用后它会变成"幽灵引力"，
       把一个完全无关的新刚体吸走。停用后重选积分器策略（可能恢复允许睡眠）。 */
    for (int gs = 0; gs < w->gravity_source_count; ++gs)
    {
        if (w->gravity_sources[gs].active && w->gravity_sources[gs].body_id == body_id)
        {
            w->gravity_sources[gs].active = false;
            w->gravity_sources[gs].mu = 0.0;
            w->gravity_sources[gs].body_id = -1;
        }
    }
    pcore_integrator_select(w);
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
    /* 自己连自己是永远解不出来的约束（零力臂、零有效质量），
       而且在岛并查集里会造出自环。直接拒绝。 */
    if (body_a == body_b)
        return false;
    /* 双静态体之间的关节不会产生任何运动，只会白烧求解时间 */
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
    /* 参考正交基：用与世界轴 {0,1,0} 不平行的那个方向补齐。
       单端滑块的 3 自由度旋转锁定全靠这组轴（只锁 rail 一根会留两个自由转动）。 */
    {
        double len = v3_len(axis_b);
        Vec3 n = (len > PCORE_MIN_DIST_EPS) ? v3_scale(axis_b, 1.0 / len) : (Vec3){1.0, 0.0, 0.0};
        Vec3 up = (fabs(n.y) < 0.9) ? (Vec3){0.0, 1.0, 0.0} : (Vec3){1.0, 0.0, 0.0};
        Vec3 t1 = v3_cross(n, up);
        t1 = (v3_len(t1) > PCORE_MIN_DIST_EPS) ? v3_scale(t1, 1.0 / v3_len(t1)) : (Vec3){1.0, 0.0, 0.0};
        Vec3 t2 = v3_cross(n, t1);
        j->data.slider.local_ref_b = t1;
        /* 父体一侧的同名参考轴：把同一组世界基转向 body_a 的体坐标系 */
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
    /* 关节是支撑拓扑的一部分：拆掉吊着某个睡眠岛的关节，它就没有根了 */
    w->islands.sleep_audit_dirty = true;
    return true;
}
/* 关节属性被人从外面改了：把还醒着的动态侧唤醒并清零计时器。
   单端关节（另一端是静态或 body_b == -1）没有岛内邻居可以帮忙唤醒，
   不在这里叫醒它就会一直挂着旧约束继续睡。 */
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
/* 关节限位/电机的"启用状态翻转"清零：只有边界动了，旧累计冲量才失效。
   平时不清零，累计冲量要跨帧带着走（热启动）。 */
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
        joint_zero_limit_acc(j); /* 启用状态翻转：旧限位冲量对新边界没有意义 */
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
    /* 开关一变，之前被跳过的这对可能立刻需要建流形（或反过来），把两侧叫醒重算 */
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
void pcore_world_set_mass(PCoreWorld *w, int body_id, double mass)
{
    if (!w || body_id < 0 || body_id >= w->body_count || !w->bodies[body_id].active)
        return;
    PCoreBody *b = &w->bodies[body_id];
    /* 策略：三角网格永远是静态表面，拒绝改质量（不是形状分派，是语义约束） */
    if (b->shape == PCORE_SHAPE_MESH)
        return;
    if (mass != b->mass)
    {
        /* 质量突变会改惯量与重力响应，必须唤醒；0 -> 正 的转变尤其致命
           （静态变动态，支撑它的上层还在睡就会悬空）。 */
        b->sleeping = false;
        b->sleep_timer = 0.0;
    }
    b->mass = mass;
    pcore_shape_update_inertia(b);
    /* 静态/动态状态切换会改"谁是根"，整张支撑图都要重审 */
    w->islands.sleep_audit_dirty = true;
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
    pcore_shape_update_aabb(b);
    /* 外部突变必须唤醒：睡着的身子被摆到新朝向上，旧接触锚点是按旧朝向记的，
       下一帧 point_refresh 会解出虚假穿透并灌进热启动冲量。
       直接把涉及它的流形摘掉（下一帧窄相自然会重建干净的一份）。 */
    b->sleeping = false;
    b->sleep_timer = 0.0;
    manifold_remove_body(w, body_id);
    /* 把一块支撑面转走，上面的睡眠岛就失去接地通路了 */
    w->islands.sleep_audit_dirty = true;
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
/* 关节连接的两颗刚体之间要不要**跳过碰撞**：
   只有明确把 collide_connected 关掉（默认）的关节才跳过。
   以前这里是硬编码"只要有活跃关节就跳过"，想给链条/布娃娃开口子只能改源码。 */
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
    /* CCD 的等效核心半径：盒没有 radius，用最短半轴；其余形状用 radius。
       这是一个派生量的取法，不属于形状行为分派。 */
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
/* 平方反比引力：把每个源对刚体的吸引力累加到 force 上（每步清空）。
   质量为零的刚体不参与（静态体当锚点用）。 */

/* 七阶段剖析上下文：拆分后每个阶段函数各自给自己那段打标记。
   关闭时只多一次结构体传参，开销可以忽略。 */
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

    /* 当前积分器策略：匀强重力（默认）或平滑保守力场。
       引力子系统增删源时会切换策略表，主循环不再特判 gravity_source_count。 */
    const PCoreIntegratorOps *ops = w->integration ? w->integration : &pcore_integrator_uniform_ops;

    /* 阶段 A：光滑保守力场单独用四阶辛格式推进（算子分裂）；匀强重力策略是空实现 */
    ops->field_step(w, dt);
    prof_mark(w, pc, &w->stats.t_gravity);
    /* 策略查询是循环不变量，提到循环外（每帧只算一次，不在每体上做间接调用） */
    const double uniform_g = ops->uniform_g(w);
    const bool advance_pos = ops->advance_position(w);
    /* 阶段 B：匀强重力 / 外力 / 阻尼 / 旋转 / CCD / 碰撞与约束 */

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
            /* 迎风面积按形状策略在这里算（积分器只吃一个标量，不再反向依赖 pcore_shape） */
            Vec3 step_axes[AX_DIM];
            pcore_single_quat_axes(b->rot, step_axes);
            double s_proj = pcore_shape_projected_area(b, step_axes);
            pcore_single_step(b, &w->materials[b->mat_id], dt, uniform_g, w->medium_density, s_proj, advance_pos);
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

    /* 持久化 SAP 集合：先剔除失效项，再把新激活的追加到尾部。
       上一帧的数组基本有序，所以接下来的插入排序接近 O(N)。 */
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
    /* SAP 数组在上一个阶段已经排好序（插入排序吃帧间连贯性），这里只读 */
    const int *sap_indices = w->sap.indices;
    const int sap_count = w->sap.count;

    /* 窄相不再是"清空重建"：检测结果先进 scratch，再由 manifold_merge 并进持久池 */
    PCoreManifold scratch;
    for (int i = 0; i < w->body_count; ++i)
    {
        const PCoreBody *b = &w->bodies[i];
        if (!b->active || b->mass <= 0.0)
            continue;
        if (b->sleeping)
        {
            /* 整岛睡着：不重算，但必须把上帧的流形标记为"见过"，否则会被压实掉 */
            for (int p = 0; p < w->plane_count; ++p)
                manifold_mark_seen(w, i, -1, p);
            continue;
        }
        for (int p = 0; p < w->plane_count; ++p)
        {
            PCorePairProp prop = query_pair(w, b->mat_id, w->planes[p].mat_id);
            if (pcore_pair_detect_plane(b, i, &w->planes[p], p, prop, &scratch))
                manifold_merge(w, &scratch);
        }
    }
    w->contacts.sep_stamp++;
    const PCoreBody *bodies = w->bodies; /* 循环不变量：别在双层循环里反复算 w->bodies */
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
            /* 红线：休眠对必须先 mark_seen 再跳过，否则休眠高塔的流形会被
               frame-end 的 manifold_compact 当成"本帧没命中"直接删掉。 */
            if (b1->sleeping && b2->sleeping)
            {
                manifold_mark_seen(w, lo, hi, -1);
                continue;
            }
            if ((b1->category_bits & b2->mask_bits) == 0 || (b2->category_bits & b1->mask_bits) == 0)
                continue;
            if (are_bodies_collision_disabled(w, lo, hi))
                continue;
            /* 分离轴缓存早退：上一帧的最小穿透轴如果本帧已经分开，
               就不必再跑完整 15 轴 SAT / GJK+EPA */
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
    /* 只保留这一帧被命中的流形；没命中的直接回收，哈希重建 */
    manifold_compact(w);
    prof_mark(w, pc, &w->stats.t_narrowphase);
}

/* ---------- step_build_islands ---------- */
static void step_build_islands(PCoreWorld *w, int solver_iterations)
{
    /* 关节累计器**不再**每帧清零：累计冲量要跨帧带着走，靠 pcore_joint_warm_start
       衰减后重新施加。限位/电机的边界变化由 set_joint_limit / set_joint_motor 负责清零。 */

    /* 建层 -> 建岛 -> 整岛唤醒 -> 求解顺序（低层优先，只含清醒流形） */
    build_layers(w);

    /* ---- 睡眠接地审计的门禁 ----
       常态（没有睡眠体、没有临近入睡的岛、外部无变更）整趟 O(V+E) BFS 直接跳过。 */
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
            build_sleep_support(w); /* 填 sleep_rooted */
            sleep_support_wake(w);  /* 悬空睡眠岛当帧唤醒 + 清掉冻结冲量 */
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
    /* 世界逆惯量缓存 + 接触点预计算：速度迭代与冲击传播共用，位置迭代不需要 */
    build_solver_inertia(w);
    build_contact_cache(w);
    /* 步首最大有效穿透：有深穿透的岛不许早退（位置求解还没机会动手） */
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
    /* 热启动：接触与关节都在速度迭代之前把上帧冲量衰减后施加回去 */
    for (int si = 0; si < w->islands.solve_count; ++si)
    {
        pcore_pair_warm_start(w->bodies, &w->contacts.manifolds[w->islands.solve_order[si]]);
    }
    for (int j = 0; j < w->joint_count; ++j)
    {
        if (w->joints[j].active)
            pcore_joint_warm_start(w->bodies, &w->joints[j], dt);
    }
    /* 弹性阈值要有下限：gravity == 0（太空 / 纯中心引力场）时下面那项会归零，
       微小的接触接近速度会一直触发恢复系数，物体在接触面上无限微弹。 */
    double restitution_slop = fmax(PCORE_RESTITUTION_SLOP_MIN,
                                   PCORE_RESTITUTION_SLOP_G_MULT * fabs(w->gravity) * dt);

    for (int iter = 0; iter < solver_iterations; ++iter)
    {
        /* 每轮清零各岛残差，然后接触 + 关节统一归集 */
        for (int ri = 0; ri < w->islands.root_count; ++ri)
            w->islands.max_delta[w->islands.roots[ri]] = 0.0;
        for (int si = 0; si < w->islands.solve_count; ++si)
        {
            if (iter >= (int)w->islands.solve_iter[si])
                continue; /* 小岛降低迭代轮数 */
            if (w->islands.converged[w->islands.solve_root[si]])
            {
                w->islands.skip_manifold_solves++; /* 该岛已收敛：本步后续轮次全部跳过 */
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
                continue; /* 已收敛的岛，关节也不动 */
            double d = pcore_joint_solve_velocity(w->bodies, &w->joints[j], dt);
            if (root >= 0 && d > w->islands.max_delta[root])
                w->islands.max_delta[root] = d;
        }

        /* ---- 按岛残差早退的三重门禁（绝不用全局标量） ----
           1) 最低轮数：至少完整跑满 PCORE_SOLVER_EARLY_EXIT_MIN_ITER 轮，
              让热启动冲量有时间在多体链条与高塔里传开；
           2) 连续 PCORE_SOLVER_EARLY_EXIT_QUIET 轮 max|Δimpulse| 低于阈值
              （带软弹簧/活跃电机的岛用更严的阈值）；
           3) 该岛无超过 (系数 × 位置死区) 的残留穿透。
           三条同时满足才置 converged，之后跳过该岛剩余轮次。 */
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

    /* 冲击传播：自底向上单向扫掠，把下层的支撑力继续往上推。
       沿用并累加原有 acc_jn / acc_jt1 / acc_jt2，不清零重算。
       遍数按岛的最大拓扑层数自适应：浅岛 2 遍，高层堆叠岛最多 8 遍。 */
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

    /* 位置求解：Split Impulse。多轮累加伪速度，最后统一积分一次位姿，
       不再像以前那样每个流形直接改 pos（那会把位置能量直接注入系统）。 */
    for (int it = 0; it < PCORE_POSITION_ITERATIONS; ++it)
    {
        for (int si = 0; si < w->islands.solve_count; ++si)
        {
            /* 位置层也自底向上单向推开，但只给一半步长：
               单向锁会把"两个刚体分摊"的纠偏全压到上层，等质量的小堆叠
               （3 层塔）会被推开约 2 倍距离而弹起来；乘 0.5 正好还原成
               双体分摊的量级。20 层塔需要这个单向性才能不震荡。 */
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
    /* prev_manifolds 已经在步首指向本帧这块缓冲，不需要再整块 memcpy */
    /* 位姿已定，把越出胖盒的刚体增量重插。静止/微动刚体在这里只花 6 次比较。 */
    pcore_world_dbvt_sync(w);
    prof_mark(w, pc, &w->stats.t_pos_solver);
}

/* ---------- step_update_sleep ---------- */
static void step_update_sleep(PCoreWorld *w, double dt, PCoreProfCtx *pc)
{
    /* allow_sleep 是积分器策略标记（轨道运动不许睡），只在这一段用到 */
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
        if (!has_support[i])
        {
            b->sleep_timer = 0.0;
            w->islands.sleep_ok[root] = 0;
            continue;
        }
        /* 不接地的悬空岛严禁入睡。只在"本帧做过审计"时用 sleep_rooted 判，
           否则会死锁：审计不跑 → 标志陈旧 → 复位计时器 → 永远 near_sleep 不到 → 审计永不跑。 */
        if (w->islands.sleep_audit_stamp == w->islands.step_tick && !w->islands.sleep_rooted[i])
        {
            b->sleep_timer = 0.0;
            w->islands.sleep_ok[root] = 0;
            continue;
        }
        Vec3 axes[AX_DIM];
        pcore_single_quat_axes(b->rot, axes);
        Vec3 w_vec = pcore_single_ang_vel(b, axes);
        double lin_v = sqrt(b->mom.x * b->mom.x + b->mom.y * b->mom.y + b->mom.z * b->mom.z) / b->mass;
        double ang_v = sqrt(w_vec.x * w_vec.x + w_vec.y * w_vec.y + w_vec.z * w_vec.z);
        /* allow_sleep 是策略标记：轨道运动不允许睡眠，远地点一睡轨道就冻死了 */
        if (ops->allow_sleep && lin_v < PCORE_SLEEP_LIN_VEL_THRESH && ang_v < PCORE_SLEEP_ANG_VEL_THRESH)
        {
            b->sleep_timer += dt;
            if (b->sleep_timer <= PCORE_SLEEP_TIME_THRESH)
                w->islands.sleep_ok[root] = 0; /* 还没攒够，整岛继续等 */
        }
        else
        {
            b->sleep_timer = 0.0;
            w->islands.sleep_ok[root] = 0;
        }
    }
    /* 整岛同步入睡：岛内全体都达标才一起睡。
       逐个刚体各自入睡再被邻居唤醒是 20 层塔睡不着的原因——
       成员跨阈值的帧次天然错开，先睡下的那个下一帧就被邻居的"唤醒规则"清零。 */
    for (int i = 0; i < w->body_count; ++i)
    {
        PCoreBody *b = &w->bodies[i];
        if (!b->active || b->mass <= 0.0 || b->sleeping)
            continue;
        int root = w->islands.root[i];
        if (!w->islands.sleep_ok[root] || b->sleep_timer <= PCORE_SLEEP_TIME_THRESH)
            continue;
        b->sleeping = true;
        b->mom = (Vec3){0.0, 0.0, 0.0};
        b->ang_mom = (Vec3){0.0, 0.0, 0.0};
    }
    prof_mark(w, pc, &w->stats.t_sleep);
    /* 外力/力矩每步清零（原先这行在 #undef PCORE_PROF_MARK 之后，
       拆函数时差点被一起删掉——analytic 套件立刻用"恒力矩转角大 670 倍"抓到了）。 */
    pcore_world_clear_forces(w);
}

/* ============================================================================
   单步主流程：按职责拆成七个 static 子函数（原先是 460 行的上帝函数）。
   执行顺序与拆分前逐条等价，所以物理轨迹必须逐位一致（§5.4 的 traj --check 卡这条）。

     1 step_integrate      阶段 A 光滑保守力场（四阶辛）+ 阶段 B 单刚体闭式积分 / CCD / AABB
     2 step_broadphase     持久化 SAP 维护与配对筛选
     3 step_narrowphase    窄相检测 + 持久流形刷新/剪枝/压实
     4 step_build_islands  睡眠接地审计 -> 建层 -> 建岛 -> 整岛唤醒 -> 求解顺序
     5 step_solve_velocity 逆惯量/接触分母缓存 -> 热启动 -> 迭代 -> 冲击传播
     6 step_solve_position Split Impulse 位置迭代 + 关节位置 + 伪速度积分
     7 step_update_sleep   支撑图 -> 睡眠门禁 -> 整岛入睡 -> 清外力

   剖析器的七段耗时标记仍分别落在对应子函数里（prof_mark），所以分段账不变。
   ============================================================================ */
void pcore_world_step(PCoreWorld *w, double dt, int solver_iterations)
{
    if (!w || dt <= 0.0)
        return;
    if (solver_iterations < PCORE_MIN_SOLVER_ITERS)
        solver_iterations = PCORE_MIN_SOLVER_ITERS;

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
