/* Phase 5 step 2: fine-grained profiling + 60/30/15 FPS breakpoint probing
   build: see the bench section of tests/README.md
*/
#include "pcore_api.h"
#include "pcore_em_api.h"
#include "pcore_optics_api.h"
#include "pcore_shape.h"
#include "pcore_world.h"
#include "pcore_world.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>

#define TERRAIN_GRID 33 /* 32x32x2 = 2048 terrain triangles */

static double now_ms(void) { return (double)clock() * 1000.0 / CLOCKS_PER_SEC; }

static PCoreVec3 v3(double x, double y, double z)
{
    PCoreVec3 v = {x, y, z};
    return v;
}

/* Build a "densely active" scene: BVH terrain floor + four walls + mixed pile + weak periodic forcing */
static PCoreWorld *build_scene(int n_bodies)
{
    static PCoreVec3 verts[TERRAIN_GRID * TERRAIN_GRID];
    static int indices[(TERRAIN_GRID - 1) * (TERRAIN_GRID - 1) * 6];

    PCoreWorld *w = pcore_sdk_create_world(9.8, 0.0);
    pcore_sdk_init_tables(w);
    pcore_sdk_register_material(w, 0, 0.15, 0.8, 0.0, 0.0, 0.02);
    pcore_sdk_register_material(w, 1, 0.30, 0.5, 0.0, 0.0, 0.02);

    for (int z = 0; z < TERRAIN_GRID; ++z)
    {
        for (int x = 0; x < TERRAIN_GRID; ++x)
        {
            double fx = (double)x - TERRAIN_GRID / 2;
            double fz = (double)z - TERRAIN_GRID / 2;
            verts[z * TERRAIN_GRID + x] = v3(fx, 0.25 * sin(fx * 0.5) * cos(fz * 0.5), fz);
        }
    }
    int ni = 0;
    for (int z = 0; z < TERRAIN_GRID - 1; ++z)
    {
        for (int x = 0; x < TERRAIN_GRID - 1; ++x)
        {
            int i0 = z * TERRAIN_GRID + x, i1 = i0 + 1, i2 = i0 + TERRAIN_GRID, i3 = i2 + 1;
            indices[ni++] = i0;
            indices[ni++] = i2;
            indices[ni++] = i1;
            indices[ni++] = i1;
            indices[ni++] = i2;
            indices[ni++] = i3;
        }
    }
    int ms = pcore_sdk_create_mesh_shape(w, verts, TERRAIN_GRID * TERRAIN_GRID, indices, ni);
    pcore_sdk_add_body_with_shape(w, ms, v3(0, 0, 0), 0.0, 0);

    /* Four walls: confine the pile to the middle so it does not all slide apart */
    pcore_sdk_add_box(w, v3(0, 4, -3.4), v3(3.4, 4, 0.3), 0.0, 0);
    pcore_sdk_add_box(w, v3(0, 4, 3.4), v3(3.4, 4, 0.3), 0.0, 0);
    pcore_sdk_add_box(w, v3(-3.4, 4, 0), v3(0.3, 4, 3.4), 0.0, 0);
    pcore_sdk_add_box(w, v3(3.4, 4, 0), v3(0.3, 4, 3.4), 0.0, 0);

    /* Mixed shapes: box / sphere / capsule / small hull, laid out as a multi-layer grid */
    PCoreVec3 oct[6] = {{0.28, 0, 0}, {-0.28, 0, 0}, {0, 0.28, 0}, {0, -0.28, 0}, {0, 0, 0.28}, {0, 0, -0.28}};
    int hull = pcore_sdk_create_convex_shape(w, oct, 6);
    int i = 0;
    const int side = 10;      /* 10x10 = 100 per layer, tight packing */
    const double spacing = 0.60;
    int per_layer = side * side;
    while (i < n_bodies)
    {
        int layer = i / per_layer;
        int slot = i % per_layer;
        double gx = (slot % side) * spacing - 0.5 * (side - 1) * spacing;
        double gz = (slot / side) * spacing - 0.5 * (side - 1) * spacing;
        PCoreVec3 p = v3(gx, 1.0 + layer * 0.62, gz);
        int kind = i % 4;
        if (kind == 0)
            pcore_sdk_add_box(w, p, v3(0.28, 0.28, 0.28), 1.0, i % 2);
        else if (kind == 1)
            pcore_sdk_add_sphere(w, p, 0.26, 1.0, i % 2);
        else if (kind == 2)
            pcore_sdk_add_capsule(w, p, 0.18, 0.22, 1.0, i % 2);
        else
            pcore_sdk_add_body_with_shape(w, hull, p, 1.0, i % 2);
        i++;
    }
    return w;
}

typedef struct
{
    int n;
    double avg_ms;
    double fps;
    PCoreStepStatsInfo st;
    int contact_bodies;
    int manifolds;
    int islands;
    int solve_count;
    int asleep;
    long skips;
} Row;

static Row run_scale(int n_bodies, int frames)
{
    Row r;
    r.n = n_bodies;
    PCoreWorld *w = build_scene(n_bodies);
    pcore_sdk_set_step_profiling(w, 1);

    /* run 60 frames first so the pile settles into contact */
    for (int f = 0; f < 60; ++f)
        pcore_sdk_step(w, 1.0 / 120.0, 1, 8);

    double sum[7];
    for (int i = 0; i < 7; ++i)
        sum[i] = 0.0;

    double t0 = now_ms();
    for (int f = 0; f < frames; ++f)
    {
        /* weak periodic forcing: keep the vast majority of bodies continuously contact-active */
        for (int b = 0; b < n_bodies; b += 7)
            pcore_sdk_apply_force(w, b, v3(0.6 * sin(f * 0.1 + b), 0.0, 0.6 * cos(f * 0.13 + b)), v3(0, 0, 0));
        pcore_sdk_step(w, 1.0 / 120.0, 1, 8);
        pcore_sdk_get_step_stats(w, &r.st);
        sum[0] += r.st.t_gravity;
        sum[1] += r.st.t_integrate;
        sum[2] += r.st.t_broadphase;
        sum[3] += r.st.t_narrowphase;
        sum[4] += r.st.t_vel_solver;
        sum[5] += r.st.t_pos_solver;
        sum[6] += r.st.t_sleep;
    }
    double elapsed = now_ms() - t0;
    r.avg_ms = elapsed / (double)frames;
    r.fps = (r.avg_ms > 0.0) ? (1000.0 / r.avg_ms) : 0.0;
    r.st.t_gravity = sum[0] / frames;
    r.st.t_integrate = sum[1] / frames;
    r.st.t_broadphase = sum[2] / frames;
    r.st.t_narrowphase = sum[3] / frames;
    r.st.t_vel_solver = sum[4] / frames;
    r.st.t_pos_solver = sum[5] / frames;
    r.st.t_sleep = sum[6] / frames;

    /* count bodies currently in contact */
    int touched[PCORE_MAX_BODIES] = {0};
    int cnt = 0;
    for (int m = 0; m < w->contacts.count; ++m)
    {
        int a = w->contacts.manifolds[m].body_a, b = w->contacts.manifolds[m].body_b;
        if (a >= 0 && a < PCORE_MAX_BODIES && !touched[a])
        {
            touched[a] = 1;
            cnt++;
        }
        if (b >= 0 && b < PCORE_MAX_BODIES && !touched[b])
        {
            touched[b] = 1;
            cnt++;
        }
    }
    r.contact_bodies = cnt;
    r.manifolds = w->contacts.count;
    r.islands = w->islands.island_count;
    r.islands = w->islands.island_count;
    r.solve_count = w->islands.solve_count;
    r.skips = w->islands.skip_manifold_solves;
    r.asleep = 0;
    for (int i = 0; i < w->body_count; ++i)
        if (w->bodies[i].active && w->bodies[i].mass > 0.0 && w->bodies[i].sleeping)
            r.asleep++;
    pcore_sdk_destroy_world(w);
    return r;
}

static inline Vec3 iv3(double x, double y, double z)
{
    Vec3 v = {x, y, z};
    return v;
}

/* Query benchmark: same ray batch through DBVT traversal vs brute-force full scan.
   Usage: ./bench --queries --n 2000 --frames 20000 (frames doubles as the ray count) */
static void bench_queries(int n_bodies, int n_rays)
{
    PCoreWorld *w = build_scene(n_bodies);
    for (int s = 0; s < 60; ++s)
        pcore_sdk_step(w, 1.0 / 120.0, 1, 8); /* let the tree build and the bodies settle */

    double t0 = now_ms();
    int hits_tree = 0;
    unsigned seed = 7u;
    for (int k = 0; k < n_rays; ++k)
    {
        seed = seed * 1664525u + 1013904223u;
        double a = ((double)((seed >> 8) & 0xFFFF) / 65535.0) * 6.283185307179586;
        seed = seed * 1664525u + 1013904223u;
        double h = ((double)((seed >> 8) & 0xFFFF) / 65535.0) * 2.0 - 1.0;
        PCoreVec3 o = v3(20.0 * cos(a) * sqrt(1.0 - h * h), 12.0 + 6.0 * h, 20.0 * sin(a) * sqrt(1.0 - h * h));
        PCoreVec3 d = v3(-o.x, -o.y, -o.z);
        PCoreRayHitInfo hit;
        if (pcore_sdk_raycast(w, o, d, 60.0, 0xFFFFFFFFu, &hit) && hit.body_id >= 0)
            hits_tree++;
    }
    double ms_tree = now_ms() - t0;

    /* brute-force reference: same rays, shape raycast per body */
    t0 = now_ms();
    int hits_brute = 0;
    seed = 7u;
    for (int k = 0; k < n_rays; ++k)
    {
        seed = seed * 1664525u + 1013904223u;
        double a = ((double)((seed >> 8) & 0xFFFF) / 65535.0) * 6.283185307179586;
        seed = seed * 1664525u + 1013904223u;
        double h = ((double)((seed >> 8) & 0xFFFF) / 65535.0) * 2.0 - 1.0;
        Vec3 o = iv3(20.0 * cos(a) * sqrt(1.0 - h * h), 12.0 + 6.0 * h, 20.0 * sin(a) * sqrt(1.0 - h * h));
        Vec3 dv = iv3(-o.x, -o.y, -o.z);
        double dl = sqrt(dv.x * dv.x + dv.y * dv.y + dv.z * dv.z);
        /* Must use the SAME normalisation as pcore_world_raycast (multiply by the reciprocal,
           not divide), otherwise a 1 ulp difference flips the hit when a ray runs along a mesh edge. */
        double inv_dl = 1.0 / dl;
        Vec3 nd = iv3(dv.x * inv_dl, dv.y * inv_dl, dv.z * inv_dl);
        double best = 60.0;
        int found = 0;
        for (int i = 0; i < w->body_count; ++i)
        {
            const PCoreBody *b = &w->bodies[i];
            if (!b->active)
                continue;
            double t = 0.0;
            Vec3 nn = iv3(0, 1, 0);
            if (pcore_shape_raycast(b, o, nd, best, &t, &nn) && t < best)
            {
                best = t;
                found = 1;
            }
        }
        if (found)
            hits_brute++;
    }
    double ms_brute = now_ms() - t0;

    printf("DBVT      %8.2f ms  (%.2f us/ray)  hits %d\n", ms_tree,
           ms_tree * 1000.0 / (double)n_rays, hits_tree);
    printf("brute     %8.2f ms  (%.2f us/ray)  hits %d\n", ms_brute,
           ms_brute * 1000.0 / (double)n_rays, hits_brute);
    printf("speedup   %.2fx   hits match %s\n", ms_brute / (ms_tree > 1e-9 ? ms_tree : 1e-9),
           (hits_tree == hits_brute) ? "yes" : "NO(!)");
    pcore_sdk_destroy_world(w);
}


/* ============================================================================
   Extension A/B benchmark: (A) the plain rigid scene above vs (B) the same
   body count on an analytic wavy terrain with an inequality domain clip,
   four custom 3D force fields and a heavy ray-query load.
   Usage: ./bench --ext [--n 2000] [--frames 60] [--rays 20000]
   ============================================================================ */

typedef struct
{
    double amp;
    double om;
    double clip; /* |x| + |z| < clip  (a diamond clip: a real domain_fn, not an AABB) */
} ExtWave;

static double ext_height(double x, double z, void *ctx)
{
    const ExtWave *c = (const ExtWave *)ctx;
    return c->amp * sin(c->om * x) * cos(c->om * z);
}

static bool ext_domain(double x, double z, void *ctx)
{
    const ExtWave *c = (const ExtWave *)ctx;
    return (fabs(x) + fabs(z)) < c->clip;
}

/* 1) tangential swirl about +Y, scaled by mass so light and heavy bodies follow the same path */
static PCoreVec3 ext_field_swirl(int id, PCoreVec3 p, PCoreVec3 v, double m, double t, void *ctx)
{
    (void)id;
    (void)v;
    (void)t;
    (void)ctx;
    PCoreVec3 f = {-0.35 * m * p.z, 0.0, 0.35 * m * p.x};
    return f;
}

/* 2) horizontal centripetal pull: keeps the pile from being spun off the terrain */
static PCoreVec3 ext_field_spring(int id, PCoreVec3 p, PCoreVec3 v, double m, double t, void *ctx)
{
    (void)id;
    (void)v;
    (void)t;
    (void)ctx;
    PCoreVec3 f = {-1.10 * m * p.x, 0.0, -1.10 * m * p.z};
    return f;
}

/* 3) layer-restricted vertical breathing (only bodies whose category has bit 0x2) */
static PCoreVec3 ext_field_lift(int id, PCoreVec3 p, PCoreVec3 v, double m, double t, void *ctx)
{
    (void)id;
    (void)p;
    (void)v;
    (void)ctx;
    PCoreVec3 f = {0.0, 0.9 * m * sin(1.7 * t), 0.0};
    return f;
}

/* 4) layer-restricted travelling ripple (only bodies whose category has bit 0x4) */
static PCoreVec3 ext_field_ripple(int id, PCoreVec3 p, PCoreVec3 v, double m, double t, void *ctx)
{
    (void)id;
    (void)v;
    (void)ctx;
    PCoreVec3 f = {0.25 * m * sin(2.1 * p.x + 1.3 * t), 0.0, 0.25 * m * cos(2.1 * p.z + 1.1 * t)};
    return f;
}

typedef struct
{
    int n;
    double step_ms; /* pcore_sdk_step only */
    double ray_ms;  /* the ray batch only */
    double avg_ms;  /* step + rays per frame */
    PCoreStepStatsInfo st;
    int manifolds;
    int contact_bodies;
    int asleep;
    int islands;
    long ray_hits;
} ExtRow;

static PCoreWorld *build_ext_scene(int n_bodies, const ExtWave *wave)
{
    PCoreWorld *w = pcore_sdk_create_world(9.8, 0.0);
    pcore_sdk_init_tables(w);
    pcore_sdk_register_material(w, 0, 0.15, 0.8, 0.0, 0.0, 0.02);
    pcore_sdk_register_material(w, 1, 0.30, 0.5, 0.0, 0.0, 0.02);

    /* One analytic height-field terrain: one body, one shape slot, zero mesh memory. */
    int shape = pcore_sdk_create_func_surface_shape(w, ext_height, NULL, ext_domain, (void *)wave,
                                                   v3(-11.5, -0.5, -11.5), v3(11.5, 0.5, 11.5));
    pcore_sdk_add_body_with_shape(w, shape, v3(0, 0, 0), 0.0, 0);

    /* Four custom fields; two of them restricted to a collision layer. */
    pcore_sdk_add_force_field(w, ext_field_swirl, NULL, 0xFFFFFFFFu);
    pcore_sdk_add_force_field(w, ext_field_spring, NULL, 0xFFFFFFFFu);
    pcore_sdk_add_force_field(w, ext_field_lift, NULL, 0x2u);
    pcore_sdk_add_force_field(w, ext_field_ripple, NULL, 0x4u);

    PCoreVec3 oct[6] = {{0.28, 0, 0}, {-0.28, 0, 0}, {0, 0.28, 0}, {0, -0.28, 0}, {0, 0, 0.28}, {0, 0, -0.28}};
    int hull = pcore_sdk_create_convex_shape(w, oct, 6);
    const int side = 34;
    const double spacing = 0.60;
    int per_layer = side * side;
    int cats[4] = {0x1, 0x2, 0x4, 0x8};
    for (int i = 0; i < n_bodies; ++i)
    {
        int layer = i / per_layer;
        int slot = i % per_layer;
        double gx = (double)(slot % side) * spacing - 0.5 * (double)(side - 1) * spacing;
        double gz = (double)(slot / side) * spacing - 0.5 * (double)(side - 1) * spacing;
        PCoreVec3 p = v3(gx, 1.2 + 0.62 * (double)layer, gz);
        int kind = i % 4;
        int id;
        if (kind == 0)
            id = pcore_sdk_add_box(w, p, v3(0.28, 0.28, 0.28), 1.0, i % 2);
        else if (kind == 1)
            id = pcore_sdk_add_sphere(w, p, 0.26, 1.0, i % 2);
        else if (kind == 2)
            id = pcore_sdk_add_capsule(w, p, 0.18, 0.22, 1.0, i % 2);
        else
            id = pcore_sdk_add_body_with_shape(w, hull, p, 1.0, i % 2);
        if (id >= 0)
            pcore_sdk_set_collision_filter(w, id, (uint32_t)cats[i & 3], 0xFFFFFFFFu);
    }
    return w;
}

/* defined below; run_ext needs it before its definition */
static double ray_batch(PCoreWorld *w, int n_rays, unsigned int *seed, long *hits);

static ExtRow run_ext(int n_bodies, int frames, int rays_per_frame)
{
    ExtRow r;
    memset(&r, 0, sizeof(r));
    ExtWave wave = {0.45, 0.55, 19.5};
    PCoreWorld *w = build_ext_scene(n_bodies, &wave);
    r.n = pcore_sdk_get_body_count(w) - 1; /* minus the terrain body */
    pcore_sdk_set_step_profiling(w, 1);

    for (int f = 0; f < 60; ++f)
        pcore_sdk_step(w, 1.0 / 120.0, 1, 8);

    double sum[7];
    for (int i = 0; i < 7; ++i)
        sum[i] = 0.0;

    double t_step = 0.0;
    double t_ray = 0.0;
    unsigned int seed = 12345u;
    for (int f = 0; f < frames; ++f)
    {
        /* identical forcing to the baseline scene, so the only difference is terrain + fields */
        for (int b = 0; b < r.n; b += 7)
            pcore_sdk_apply_force(w, b, v3(0.6 * sin(f * 0.1 + b), 0.0, 0.6 * cos(f * 0.13 + b)), v3(0, 0, 0));

        double t0 = now_ms();
        pcore_sdk_step(w, 1.0 / 120.0, 1, 8);
        double t1 = now_ms();
        pcore_sdk_get_step_stats(w, &r.st);
        sum[0] += r.st.t_gravity;
        sum[1] += r.st.t_integrate;
        sum[2] += r.st.t_broadphase;
        sum[3] += r.st.t_narrowphase;
        sum[4] += r.st.t_vel_solver;
        sum[5] += r.st.t_pos_solver;
        sum[6] += r.st.t_sleep;

        double t_rays = ray_batch(w, rays_per_frame, &seed, &r.ray_hits);
        t_step += t1 - t0;
        t_ray += t_rays;
    }
    r.step_ms = t_step / (double)frames;
    r.ray_ms = t_ray / (double)frames;
    r.avg_ms = r.step_ms + r.ray_ms;
    r.st.t_gravity = sum[0] / frames;
    r.st.t_integrate = sum[1] / frames;
    r.st.t_broadphase = sum[2] / frames;
    r.st.t_narrowphase = sum[3] / frames;
    r.st.t_vel_solver = sum[4] / frames;
    r.st.t_pos_solver = sum[5] / frames;
    r.st.t_sleep = sum[6] / frames;

    int touched[PCORE_MAX_BODIES];
    memset(touched, 0, sizeof(touched));
    int cnt = 0;
    for (int m = 0; m < w->contacts.count; ++m)
    {
        int a = w->contacts.manifolds[m].body_a, b = w->contacts.manifolds[m].body_b;
        if (a >= 0 && a < PCORE_MAX_BODIES && !touched[a])
        {
            touched[a] = 1;
            cnt++;
        }
        if (b >= 0 && b < PCORE_MAX_BODIES && !touched[b])
        {
            touched[b] = 1;
            cnt++;
        }
    }
    r.contact_bodies = cnt;
    r.manifolds = w->contacts.count;
    r.islands = w->islands.island_count;
    int asleep = 0;
    for (int i = 0; i < w->body_count; ++i)
        if (w->bodies[i].active && w->bodies[i].mass > 0.0 && w->bodies[i].sleeping)
            asleep++;
    r.asleep = asleep;
    pcore_sdk_destroy_world(w);
    return r;
}

/* Seven-stage microseconds + share table for one scenario, plus the hotspot verdict. */
static void print_stage_table(const char *title, const ExtRow *r)
{
    const char *names[7] = {"gravity", "integrate", "broadphase", "narrowphase", "vel_solver", "pos_solver", "sleep"};
    double vals[7] = {r->st.t_gravity,   r->st.t_integrate,  r->st.t_broadphase, r->st.t_narrowphase,
                      r->st.t_vel_solver, r->st.t_pos_solver, r->st.t_sleep};
    double tot = 0.0;
    int hot = 0;
    for (int k = 0; k < 7; ++k)
    {
        tot += vals[k];
        if (vals[k] > vals[hot])
            hot = k;
    }
    printf("\n---- seven-stage breakdown: %s (%d bodies, %d manifolds) ----\n", title, r->n, r->manifolds);
    printf("  %-12s %12s %9s\n", "stage", "us/frame", "share");
    for (int k = 0; k < 7; ++k)
        printf("  %-12s %12.2f %8.2f%%%s\n", names[k], vals[k], (tot > 0.0) ? (100.0 * vals[k] / tot) : 0.0,
               (k == hot) ? "   <== hotspot" : "");
    printf("  %-12s %12.2f\n", "stage total", tot);
    printf("  %-12s %12.2f (unaccounted %.2f us)\n", "step total", r->step_ms * 1000.0,
           r->step_ms * 1000.0 - tot);
}


/* One ray batch, identical for both scenes: same origin grid, same direction, same max_dist.
   Returns the elapsed milliseconds and accumulates the hit count. */
static double ray_batch(PCoreWorld *w, int n_rays, unsigned int *seed, long *hits)
{
    double t0 = now_ms();
    for (int k = 0; k < n_rays; ++k)
    {
        *seed = *seed * 1664525u + 1013904223u;
        double x = ((double)((*seed >> 8) & 0xFFFF) / 65535.0) * 22.0 - 11.0;
        *seed = *seed * 1664525u + 1013904223u;
        double z = ((double)((*seed >> 8) & 0xFFFF) / 65535.0) * 22.0 - 11.0;
        PCoreRayHitInfo hit;
        if (pcore_sdk_raycast(w, v3(x, 8.0, z), v3(0, -1, 0), 30.0, 0xFFFFFFFFu, &hit))
            (*hits)++;
    }
    return now_ms() - t0;
}

/* Ray cost on the plain scene (A): build it, settle it, then measure the same batch. */
static double measure_rays_plain(int n_bodies, int frames, int n_rays, long *out_hits)
{
    PCoreWorld *w = build_scene(n_bodies);
    for (int s = 0; s < 60; ++s)
        pcore_sdk_step(w, 1.0 / 120.0, 1, 8);
    unsigned int seed = 12345u;
    long hits = 0;
    double acc = 0.0;
    for (int f = 0; f < frames; ++f)
        acc += ray_batch(w, n_rays, &seed, &hits);
    if (out_hits)
        *out_hits = hits / (frames > 0 ? frames : 1);
    pcore_sdk_destroy_world(w);
    return acc / (double)frames;
}

static void bench_ext(int n_bodies, int frames, int n_rays)
{
    int wanted = n_bodies;
    if (wanted > PCORE_MAX_BODIES - 2)
    {
        wanted = PCORE_MAX_BODIES - 2; /* one slot for the terrain body, one for safety */
        printf("[note] PCORE_MAX_BODIES=%d: clamping N to %d (rebuild with "
               "-DPCORE_MAX_BODIES=4096 for the 2000-body run)\n\n",
               PCORE_MAX_BODIES, wanted);
    }

    printf("==== extension A/B benchmark (%d frames, %d rays/frame, dt = 1/120, 8 solver iterations) ====\n\n",
           frames, n_rays);
    Row a = run_scale(wanted, frames);
    long a_ray_hits = 0;
    double a_ray_ms = measure_rays_plain(wanted, frames, n_rays, &a_ray_hits);
    ExtRow b = run_ext(wanted, frames, n_rays);

    printf("%-40s %12s %10s\n", "scenario", "ms/frame", "FPS");
    printf("%-40s %12.3f %10.2f\n", "(A) plain rigid scene, no extensions", a.avg_ms, a.fps);
    printf("%-40s %12.3f %10.2f\n", "(B) terrain + 4 fields, step only", b.step_ms,
           1000.0 / (b.step_ms > 1e-9 ? b.step_ms : 1e-9));
    printf("%-40s %12.3f %10.2f\n", "(A) ray batch only (same batch)", a_ray_ms,
           1000.0 / (a_ray_ms > 1e-9 ? a_ray_ms : 1e-9));
    printf("%-40s %12.3f %10.2f\n", "(B) ray batch only", b.ray_ms, 1000.0 / (b.ray_ms > 1e-9 ? b.ray_ms : 1e-9));
    printf("%-40s %12.3f %10.2f\n", "(B) terrain + 4 fields + rays", b.avg_ms,
           1000.0 / (b.avg_ms > 1e-9 ? b.avg_ms : 1e-9));

    double d_step = b.step_ms - a.avg_ms;
    double d_all = b.avg_ms - a.avg_ms;
    printf("\n%-40s %12s\n", "delta / ratio vs (A)", "");
    printf("%-40s %+12.3f ms  (%.2fx)  %+.1f%%\n", "step only (terrain + fields)", d_step,
           b.step_ms / (a.avg_ms > 1e-9 ? a.avg_ms : 1e-9), 100.0 * d_step / (a.avg_ms > 1e-9 ? a.avg_ms : 1e-9));
    printf("%-40s %+12.3f ms  (%.2fx)  %+.1f%%\n", "step + ray queries", d_all,
           b.avg_ms / (a.avg_ms > 1e-9 ? a.avg_ms : 1e-9), 100.0 * d_all / (a.avg_ms > 1e-9 ? a.avg_ms : 1e-9));
    printf("%-40s %12.3f us/ray  (%d rays, %ld hits)\n", "ray cost (A plain scene)",
           a_ray_ms * 1000.0 / (double)(n_rays > 0 ? n_rays : 1), n_rays, a_ray_hits);
    printf("%-40s %12.3f us/ray  (%d rays, %ld hits)\n", "ray cost (B terrain + fields)",
           b.ray_ms * 1000.0 / (double)(n_rays > 0 ? n_rays : 1), n_rays, b.ray_hits);

    printf("\n%-40s %12d %12d\n", "contact bodies A / B", a.contact_bodies, b.contact_bodies);
    printf("%-40s %12d %12d\n", "manifolds A / B", a.manifolds, b.manifolds);
    printf("%-40s %12d %12d\n", "islands A / B", a.islands, b.islands);
    printf("%-40s %12d %12d\n", "asleep A / B", a.asleep, b.asleep);

    ExtRow a_stats;
    memset(&a_stats, 0, sizeof(a_stats));
    a_stats.n = a.n;
    a_stats.st = a.st;
    a_stats.manifolds = a.manifolds;
    a_stats.step_ms = a.avg_ms;
    print_stage_table("(A) plain rigid scene", &a_stats);
    print_stage_table("(B) analytic terrain + 4 custom fields", &b);

    /* The ray batch runs outside pcore_world_step, so it is deliberately NOT part of the seven
       stages (it would silently vanish from the table otherwise). Say so explicitly. */
    printf("\n[note] the seven stages cover pcore_world_step only; the %d ray queries/frame run outside it "
           "and cost %.2f us each (%.2f ms/frame, %.1f%% of the (B) frame).\n",
           n_rays, b.ray_ms * 1000.0 / (double)(n_rays > 0 ? n_rays : 1), b.ray_ms,
           100.0 * b.ray_ms / (b.avg_ms > 1e-9 ? b.avg_ms : 1e-9));
}


/* ============================================================================
   "One kernel, four wings" combined stress: N charged / magnetic bodies driven
   by addons/em, plus 200 multi-bounce beams traced through addons/optics.
   Usage: ./bench --wings [--n 500] [--frames 60] [--beams 200]
   ============================================================================ */

typedef struct
{
    int n_bodies;
    int n_beams;
    double em_step_ms;   /* pcore_em_step only */
    double kernel_ms;    /* pcore_sdk_step only */
    double optics_ms;    /* the beam batch only */
    double total_ms;
    PCoreStepStatsInfo st;
    int manifolds;
    long segments;
    int charges;
    int magnets;
} WingsRow;

/* A damped centripetal well, so 500 mutually repelling charges stay inside the arena */
static PCoreVec3 wings_em_confine(int id, PCoreVec3 p, PCoreVec3 v, double m, double t, void *ctx)
{
    (void)id;
    (void)v;
    (void)t;
    (void)ctx;
    double k = 1.2 * m;
    return (PCoreVec3){-k * p.x, -k * (p.y - 3.0), -k * p.z};
}

static WingsRow run_wings(int n_bodies, int frames, int n_beams)
{
    WingsRow r;
    memset(&r, 0, sizeof(r));
    r.n_bodies = 0;
    r.n_beams = n_beams;

    PCoreWorld *w = pcore_sdk_create_world(0.0, 0.0);
    pcore_sdk_init_tables(w);
    pcore_sdk_register_material(w, 0, 0.0, 0.35, 0.0, 0.0, 0.02);

    /* One glass slab and one mirror plane as optical furniture */
    pcore_sdk_register_material(w, 1, 0.0, 0.0, 0.0, 0.0, 0.0); /* mirror */
    pcore_sdk_register_material(w, 2, 0.0, 0.0, 0.0, 0.0, 0.0); /* glass   */
    pcore_sdk_add_plane(w, v3(0, 9, 0), v3(0, -1, 0), 1);
    PCoreVec3 prismv[6] = {{-2, 7.6, -2}, {2, 7.6, -2}, {0, 8.6, -2}, {-2, 7.6, 2}, {2, 7.6, 2}, {0, 8.6, 2}};
    int pshape = pcore_sdk_create_convex_shape(w, prismv, 6);
    pcore_sdk_add_body_with_shape(w, pshape, v3(0, 0, 0), 0.0, 2);

    /* The body swarm: alternating charges and magnets, in a shell of radius 5 */
    int maxn = n_bodies;
    if (maxn > PCORE_MAX_BODIES - 2)
        maxn = PCORE_MAX_BODIES - 2;
    for (int i = 0; i < maxn; ++i)
    {
        double a = 2.399963229728653 * (double)i; /* golden angle spiral */
        double rad = 2.6 * sqrt(((double)i + 0.5) / (double)maxn);
        PCoreVec3 p = v3(rad * cos(a), 2.2 + 0.8 * ((double)(i % 5) / 5.0), rad * sin(a));
        int kind = i % 4;
        int id;
        if (kind == 0)
            id = pcore_sdk_add_box(w, p, v3(0.22, 0.22, 0.22), 1.0, 0);
        else if (kind == 1)
            id = pcore_sdk_add_sphere(w, p, 0.22, 1.0, 0);
        else if (kind == 2)
            id = pcore_sdk_add_capsule(w, p, 0.15, 0.18, 1.0, 0);
        else
            id = pcore_sdk_add_sphere(w, p, 0.2, 1.0, 0);
        if (id < 0)
            continue;
        r.n_bodies++;
    }

    PCoreEMContext *em = pcore_em_create(NULL, NULL, NULL);
    pcore_em_bind_world(em, w);
    pcore_em_set_constants(em, 40.0, 20.0, 0.15);
    pcore_em_set_uniform_field(em, v3(0, 0, 0), v3(0, 0, 40.0), v3(0, 3, 0));
    pcore_em_set_b_dot(em, v3(0, 0, 0), false);
    for (int i = 0; i < r.n_bodies; ++i)
    {
        if (i % 3 == 0)
        {
            pcore_em_set_body_charge(em, i, (i % 2) ? 0.05 : -0.05);
            r.charges++;
        }
        else if (i % 3 == 1)
        {
            pcore_em_set_body_magnetic_moment(em, i, v3(0, 0.02 * ((i % 2) ? 1.0 : -1.0), 0));
            r.magnets++;
        }
        else
        {
            pcore_em_set_body_current(em, i, v3(0.02, 0.0, 0.0));
        }
    }
    /* one extra field so the lazy-skip gate has more than one entry to walk */
    pcore_sdk_add_force_field(w, wings_em_confine, NULL, 0xFFFFFFFFu);
    pcore_sdk_set_step_profiling(w, 1);

    PCoreOpticsContext *op = pcore_optics_create(NULL, NULL, NULL);
    pcore_optics_set_material(op, 1, OPTICS_MAT_MIRROR, 0.95, 1.0, 0.0, v3(0, 0, 0));
    pcore_optics_set_material(op, 2, OPTICS_MAT_DIELECTRIC, 0.0, 1.52, 0.004, v3(0, 0, 0));

    for (int f = 0; f < 20; ++f)
    {
        pcore_em_step(em, 1.0 / 120.0);
        pcore_sdk_step(w, 1.0 / 120.0, 1, 8);
    }

    double sum[7];
    for (int i = 0; i < 7; ++i)
        sum[i] = 0.0;
    double t_em = 0.0, t_kernel = 0.0, t_opt = 0.0;
    PCoreOpticsRaySeg segbuf[64];
    unsigned int seed = 2024u;
    for (int f = 0; f < frames; ++f)
    {
        double t0 = now_ms();
        pcore_em_step(em, 1.0 / 120.0);
        double t1 = now_ms();
        pcore_sdk_step(w, 1.0 / 120.0, 1, 8);
        double t2 = now_ms();
        pcore_sdk_get_step_stats(w, &r.st);
        sum[0] += r.st.t_gravity;
        sum[1] += r.st.t_integrate;
        sum[2] += r.st.t_broadphase;
        sum[3] += r.st.t_narrowphase;
        sum[4] += r.st.t_vel_solver;
        sum[5] += r.st.t_pos_solver;
        sum[6] += r.st.t_sleep;

        for (int k = 0; k < n_beams; ++k)
        {
            seed = seed * 1664525u + 1013904223u;
            double x = ((double)((seed >> 8) & 0xFFFF) / 65535.0) * 8.0 - 4.0;
            seed = seed * 1664525u + 1013904223u;
            double z = ((double)((seed >> 8) & 0xFFFF) / 65535.0) * 8.0 - 4.0;
            r.segments += pcore_optics_trace_beam(op, w, v3(x, 12.0, z), v3(0.05, -1.0, 0.03), 550.0, 1.0,
                                                  v3(1, 0, 0), 8, segbuf, 64);
        }
        double t3 = now_ms();
        t_em += t1 - t0;
        t_kernel += t2 - t1;
        t_opt += t3 - t2;
    }
    r.em_step_ms = t_em / (double)frames;
    r.kernel_ms = t_kernel / (double)frames;
    r.optics_ms = t_opt / (double)frames;
    r.total_ms = (t_em + t_kernel + t_opt) / (double)frames;
    r.st.t_gravity = sum[0] / frames;
    r.st.t_integrate = sum[1] / frames;
    r.st.t_broadphase = sum[2] / frames;
    r.st.t_narrowphase = sum[3] / frames;
    r.st.t_vel_solver = sum[4] / frames;
    r.st.t_pos_solver = sum[5] / frames;
    r.st.t_sleep = sum[6] / frames;
    r.manifolds = w->contacts.count;

    pcore_optics_destroy(op);
    pcore_em_destroy(em);
    pcore_sdk_destroy_world(w);
    return r;
}

static void bench_wings(int n_bodies, int frames, int n_beams)
{
    printf("==== one kernel, four wings: combined stress (%d frames, dt = 1/120, 8 solver iterations) ====\n\n", frames);
    WingsRow r = run_wings(n_bodies, frames, n_beams);

    printf("%-42s %12s\n", "component", "ms/frame");
    printf("%-42s %12.3f\n", "addons/em  pcore_em_step (N^2 field snapshot + torque)", r.em_step_ms);
    printf("%-42s %12.3f\n", "core       pcore_sdk_step (incl. em force callback)", r.kernel_ms);
    printf("%-42s %12.3f\n", "addons/optics  beam batch", r.optics_ms);
    printf("%-42s %12.3f\n", "total", r.total_ms);
    printf("\n%-42s %12d\n", "bodies", r.n_bodies);
    printf("%-42s %12d / %d\n", "charged / magnetic", r.charges, r.magnets);
    printf("%-42s %12d\n", "beams per frame", r.n_beams);
    printf("%-42s %12.1f (%.2f per beam per frame)\n", "segments per frame",
           (double)r.segments / (double)(frames > 0 ? frames : 1),
           (double)r.segments / (double)((frames > 0 ? frames : 1) * (r.n_beams > 0 ? r.n_beams : 1)));
    printf("%-42s %12d\n", "manifolds", r.manifolds);

    ExtRow fake;
    memset(&fake, 0, sizeof(fake));
    fake.n = r.n_bodies;
    fake.st = r.st;
    fake.manifolds = r.manifolds;
    fake.step_ms = r.kernel_ms;
    print_stage_table("(wings) kernel step only; em and optics run outside it", &fake);
    printf("\n[note] pcore_em_step and the beam batch run outside pcore_world_step, so the seven stages\n"
           "       above account for the kernel step alone (%.2f of %.2f ms).\n",
           r.kernel_ms, r.total_ms);
}

int main(int argc, char **argv)
{
    int scales[16] = {100, 200, 500, 1000, 1500, 2000, 3000, 4000};
    int n_scales = 8;
    int FRAMES = 120;
    int queries_mode = 0;
    int ext_mode = 0;
    int wings_mode = 0;
    int n_beams = 200;
    int n_rays = 20000;
    /* optional args: --n <scale list...> --frames <frame count>
       Large-N runs are noisy (same source, 5 runs can differ by 20%); for A/B comparison
       pin a few scales and take the minimum over several runs. */
    for (int a = 1; a < argc; ++a)
    {
        if (!strcmp(argv[a], "--frames") && a + 1 < argc)
        {
            FRAMES = atoi(argv[++a]);
            if (FRAMES < 1)
                FRAMES = 1;
        }
        else if (!strcmp(argv[a], "--queries"))
            queries_mode = 1;
        else if (!strcmp(argv[a], "--ext"))
            ext_mode = 1;
        else if (!strcmp(argv[a], "--wings"))
            wings_mode = 1;
        else if (!strcmp(argv[a], "--beams") && a + 1 < argc)
        {
            n_beams = atoi(argv[++a]);
            if (n_beams < 0)
                n_beams = 0;
        }
        else if (!strcmp(argv[a], "--rays") && a + 1 < argc)
        {
            n_rays = atoi(argv[++a]);
            if (n_rays < 0)
                n_rays = 0;
        }
        else if (!strcmp(argv[a], "--n"))
        {
            n_scales = 0;
            while (a + 1 < argc && argv[a + 1][0] != '-' && n_scales < 16)
                scales[n_scales++] = atoi(argv[++a]);
            if (n_scales == 0)
            {
                scales[0] = 1000;
                n_scales = 1;
            }
        }
        else
        {
            printf("usage: %s [--n 1000 1500 ...] [--frames 120] [--queries] [--ext [--rays 20000]]\n"
                   "       %s [--wings [--beams 200]]\n", argv[0], argv[0]);
            return 1;
        }
    }

    if (wings_mode)
    {
        bench_wings(scales[0], FRAMES, n_beams);
        return 0;
    }

    if (ext_mode)
    {
        bench_ext(scales[0], FRAMES, n_rays);
        return 0;
    }

    if (queries_mode)
    {
        /* --queries: frames doubles as the ray count, only the first scale is used */
        bench_queries(scales[0], FRAMES);
        return 0;
    }

    printf("==== pcore peak throughput profile (-O2, %d frames/scale, 2048-tri BVH terrain + mixed pile) ====\n\n", FRAMES);
    printf("%6s %10s %9s %8s %12s %8s %7s %7s %8s\n", "N", "ms/frame", "FPS", "contact", "active %",
           "manifold", "islands", "solves", "skip %");
    Row rows[16];
    for (int i = 0; i < n_scales; ++i)
    {
        rows[i] = run_scale(scales[i], FRAMES);
        printf("%6d %10.3f %9.2f %8d %11.1f%% %8d %7d %7d %7.1f%%\n", rows[i].n, rows[i].avg_ms,
               rows[i].fps, rows[i].contact_bodies, 100.0 * rows[i].contact_bodies / rows[i].n,
               rows[i].manifolds, rows[i].islands, rows[i].solve_count,
               (rows[i].solve_count > 0) ? (100.0 * (double)rows[i].skips / (double)rows[i].solve_count) : 0.0);
    }

    printf("\n==== 7-substage cost breakdown (µs/frame) ====\n\n");
    printf("%6s %9s %9s %10s %11s %10s %10s %8s\n", "N", "gravity", "integrate", "broadphase", "narrowphase",
           "vel_solver", "pos_solver", "sleep");
    for (int i = 0; i < n_scales; ++i)
    {
        printf("%6d %9.1f %9.1f %10.1f %11.1f %10.1f %10.1f %8.1f\n", rows[i].n, rows[i].st.t_gravity,
               rows[i].st.t_integrate, rows[i].st.t_broadphase, rows[i].st.t_narrowphase, rows[i].st.t_vel_solver,
               rows[i].st.t_pos_solver, rows[i].st.t_sleep);
    }

    /* Stage share: print one block per scale; no longer hardcodes `rows[n_scales - 1]` under an N=1000 title. */
    const char *stage_names[7] = {"gravity", "integrate", "broadphase", "narrowphase", "vel_solver", "pos_solver", "sleep"};
    for (int i = 0; i < n_scales; ++i)
    {
        Row *r = &rows[i];
        double vals[7] = {r->st.t_gravity,   r->st.t_integrate,  r->st.t_broadphase, r->st.t_narrowphase,
                          r->st.t_vel_solver, r->st.t_pos_solver, r->st.t_sleep};
        double tot = 0.0;
        for (int k = 0; k < 7; ++k)
            tot += vals[k];
        printf("\n==== substage share N=%d (%d manifolds, %%) ====\n", r->n, r->manifolds);
        for (int k = 0; k < 7; ++k)
            printf("  %-12s %9.1f µs  %5.1f%%\n", stage_names[k], vals[k], (tot > 0.0) ? (100.0 * vals[k] / tot) : 0.0);
        printf("  %-12s %9.1f µs\n", "total (prof)", tot);
        printf("  %-12s %9.1f µs (incl. detect/cache overhead)\n", "frame total", r->avg_ms * 1000.0);
    }

    printf("\n==== FPS breakpoint ====\n");
    const double limits[3] = {16.67, 33.33, 66.67};
    const char *labels[3] = {"60 FPS", "30 FPS", "15 FPS"};
    for (int k = 0; k < 3; ++k)
    {
        int best = 0;
        for (int i = 0; i < n_scales; ++i)
            if (rows[i].avg_ms <= limits[k])
                best = rows[i].n;
        if (best == 0)
            printf("  %-7s <= %6.2f ms/frame: even N=100 exceeds it (measured %.2f ms)\n", labels[k], limits[k], rows[0].avg_ms);
        else if (best == n_scales - 1 && rows[n_scales - 1].avg_ms <= limits[k])
            printf("  %-7s <= %6.2f ms/frame: >= N=%d (largest measured scale %.2f ms, not saturated)\n", labels[k], limits[k], best,
                   rows[n_scales - 1].avg_ms);
        else
            printf("  %-7s <= %6.2f ms/frame: max sustainable N~%d\n", labels[k], limits[k], best);
    }
    return 0;
}
