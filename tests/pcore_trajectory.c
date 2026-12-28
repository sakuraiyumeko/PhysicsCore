/* Section 5.4 physics trajectory self-check probe (zero-drift ruler)
 *
 * Why it exists: timings / manifold counts / sleep counts only prove "it did not crash", not
 * "the physics is right". The acceptance bar for a pure refactor (split functions, move structs,
 * dedupe) is "bit-for-bit identical", and that must be compared on the **body state itself**,
 * never on frame timings.
 *
 * Three scenes (covering the three groups required by Section 5.4):
 *   1) tower   20-layer box tower (0.3 + i*0.6, half 0.3), 1000 steps / 14 iterations,
 *              sampled at frames 1 / 60 / 300 / 600 / 1000;
 *   2) spheres 15-sphere pyramid dropped from 6 m, piling and toppling (top sphere gets
 *              2 kg*m/s lateral momentum), 600 steps, one sample every 30 frames;
 *   3) chain   8-link ball-joint chain (static top box + 8 dynamic boxes), 600 steps / 14 iter,
 *              one sample every 50 frames.
 *
 * Two output views:
 *   --dump            machine-readable lines (%.17g, lossless double round trip) -> baseline file
 *   --check <file>    compare against the baseline line by line, token by token; report the first
 *                     mismatch plus the global max deviation
 *   (no arguments)    human view: pos / |mom| / mom direction / |w| / manifold / sleeping
 *
 * Build (from the repo root):
 *   gcc -O2 -std=c11 -Wall -Wextra tests/pcore_trajectory.c sdk/pcore/<all>.c \
 *       -Iinclude -Isdk/pcore -lm -o build/traj.exe
 *
 * Usage:
 *   ./build/traj.exe                                  # eyeball one pass
 *   ./build/traj.exe --dump > /tmp/t.txt              # full-precision snapshot
 *   ./build/traj.exe --check tests/baselines/trajectory_baseline.txt
 */
#include "pcore_api.h"
#include "pcore_math.h"
#include "pcore_single.h"
#include "pcore_world.h"

#include <math.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

typedef enum
{
    VIEW_HUMAN = 0,
    VIEW_DUMP = 1,
    VIEW_CHECK = 2
} ViewMode;

static ViewMode g_mode = VIEW_HUMAN;

/* ---------- baseline comparison state ---------- */
static FILE *g_base = NULL;
static long g_base_line = 0;
static long g_mismatch_lines = 0;
static long g_compared_lines = 0;
static long g_first_bad_line = -1;
static char g_first_bad_detail[1024];
static double g_max_dev = 0.0;

static PCoreVec3 v3(double x, double y, double z)
{
    PCoreVec3 v = {x, y, z};
    return v;
}

static PCoreWorld *mk_world(double g)
{
    PCoreWorld *w = pcore_sdk_create_world(g, 0.0);
    pcore_sdk_init_tables(w);
    return w;
}

static int body_manifold_count(const PCoreWorld *w, int id)
{
    int c = 0;
    for (int m = 0; m < w->contacts.count; ++m)
    {
        const PCoreManifold *mf = &w->contacts.manifolds[m];
        if (mf->body_a == id || mf->body_b == id)
            c++;
    }
    return c;
}

/* ---------- compare one line, token by token ---------- */
static void compare_line(const char *got)
{
    char base[1024];
    if (!g_base || !fgets(base, (int)sizeof(base), g_base))
    {
        if (g_first_bad_line < 0)
        {
            g_first_bad_line = g_base_line + 1;
            snprintf(g_first_bad_detail, sizeof(g_first_bad_detail), "baseline ends early (this line missing)");
        }
        g_mismatch_lines++;
        g_base_line++;
        return;
    }
    g_base_line++;
    g_compared_lines++;

    size_t blen = strlen(base);
    while (blen > 0 && (base[blen - 1] == '\n' || base[blen - 1] == '\r'))
        base[--blen] = '\0';

    const char *p = base;
    const char *q = got;
    for (;;)
    {
        while (*p == ' ')
            p++;
        while (*q == ' ')
            q++;
        if (*p == '\0' || *q == '\0')
        {
            if (*p != *q)
            {
                g_mismatch_lines++;
                if (g_first_bad_line < 0)
                {
                    g_first_bad_line = g_base_line;
                    snprintf(g_first_bad_detail, sizeof(g_first_bad_detail),
                             "token count differs\n  baseline: %.300s\n  current: %.300s", base, got);
                }
            }
            return;
        }
        const char *pe = p;
        while (*pe && *pe != ' ')
            pe++;
        const char *qe = q;
        while (*qe && *qe != ' ')
            qe++;
        size_t plen = (size_t)(pe - p), qlen = (size_t)(qe - q);
        if (plen != qlen || memcmp(p, q, plen) != 0)
        {
            /* numeric token: compute the deviation; a grammar token mismatch is just recorded */
            char pb[64], qb[64];
            if (plen < sizeof(pb) && qlen < sizeof(qb))
            {
                memcpy(pb, p, plen);
                pb[plen] = '\0';
                memcpy(qb, q, qlen);
                qb[qlen] = '\0';
                double x = strtod(pb, NULL), y = strtod(qb, NULL);
                double dev = fabs(x - y);
                if (dev > g_max_dev)
                    g_max_dev = dev;
            }
            g_mismatch_lines++;
            if (g_first_bad_line < 0)
            {
                g_first_bad_line = g_base_line;
                snprintf(g_first_bad_detail, sizeof(g_first_bad_detail),
                         "token '%.*s' != '%.*s'\n  baseline: %.300s\n  current: %.300s", (int)plen, p, (int)qlen, q, base, got);
            }
        }
        p = pe;
        q = qe;
    }
}

static void emit(const char *fmt, ...)
{
    char line[1024];
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(line, sizeof(line), fmt, ap);
    va_end(ap);
    if (g_mode == VIEW_DUMP)
        printf("%s\n", line);
    else if (g_mode == VIEW_CHECK)
        compare_line(line);
}

/* ---------- energy: tells "energy injection" apart from "the pile is collapsing" ---------- */
static double total_kinetic(const PCoreWorld *w, const int *ids, int n)
{
    double ke = 0.0;
    for (int k = 0; k < n; ++k)
    {
        const PCoreBody *b = &w->bodies[ids[k]];
        if (b->mass <= 0.0)
            continue;
        ke += 0.5 * v3_dot(b->mom, b->mom) / b->mass;
        Vec3 axes[3];
        pcore_single_quat_axes(b->rot, axes);
        Vec3 om = pcore_single_ang_vel(b, axes);
        ke += 0.5 * v3_dot(om, b->ang_mom);
    }
    return ke;
}

/* Gravitational PE (datum y = 0). The absolute value is meaningless; only check that PE falls
   as KE rises. */
static double total_potential(const PCoreWorld *w, const int *ids, int n)
{
    double pe = 0.0;
    for (int k = 0; k < n; ++k)
    {
        const PCoreBody *b = &w->bodies[ids[k]];
        if (b->mass <= 0.0)
            continue;
        pe += b->mass * w->gravity * b->pos.y;
    }
    return pe;
}

/* ---------- human view ---------- */
/* Column scenes only: print two extra "contact impulse" columns. Why:
   pos alone only says "it did not fall over", not whether the solver is working or the body is
   frozen, and not who is carrying whose weight. */
static int g_show_impulse = 0;

/* Contact impulse this body received this step and the resulting vertical force.
   Convention: manifold.normal runs strictly from body_a to body_b, so the normal impulse acting on
   A is along -normal. Impulse over one step divided by dt is the mean force (N); comparing that
   against m*g shows how many layers it carries. */
static void body_impulse(const PCoreWorld *w, int id, double dt, double *out_jn, double *out_jt, double *out_fy,
                         int *out_pts)
{
    double jn = 0.0, jt = 0.0, fy = 0.0;
    int pts = 0;
    for (int m = 0; m < w->contacts.count; ++m)
    {
        const PCoreManifold *mf = &w->contacts.manifolds[m];
        double sign;
        if (mf->body_a == id)
            sign = -1.0;
        else if (mf->body_b == id)
            sign = +1.0;
        else
            continue;
        for (int p = 0; p < mf->point_count; ++p)
        {
            const PCoreContactPoint *cp = &mf->points[p];
            jn += fabs(cp->acc_jn);
            jt += sqrt(cp->acc_jt1 * cp->acc_jt1 + cp->acc_jt2 * cp->acc_jt2);
            fy += sign * (cp->acc_jn * mf->normal.y + cp->acc_jt1 * mf->tangent1.y +
                          cp->acc_jt2 * mf->tangent2.y);
            pts++;
        }
    }
    *out_jn = jn;
    *out_jt = jt;
    *out_fy = (dt > 0.0) ? fy / dt : 0.0;
    *out_pts = pts;
}

static void human_header(const char *scene, int frame, const PCoreWorld *w, const int *ids, int n)
{
    if (g_mode != VIEW_HUMAN)
        return;
    double ke = total_kinetic(w, ids, n), pe = total_potential(w, ids, n);
    printf("\n=== %s | frame %d | manifolds %d | bodies %d | KE %.6f PE %.3f E %.6f ===\n", scene, frame,
           w->contacts.count, n, ke, pe, ke + pe);
    if (g_show_impulse)
        printf("  id  slp man        pos(x,y,z)                  |mom|    |w|    mom_hat(u)      Fy(N)  m*g    Jn    |Jt|  pts\n");
    else
        printf("  id  slp man        pos(x,y,z)                  |mom|    |w|    mom_hat(u)\n");
}

static void human_body(const PCoreWorld *w, int id)
{
    if (g_mode != VIEW_HUMAN)
        return;
    const PCoreBody *b = &w->bodies[id];
    Vec3 axes[3];
    pcore_single_quat_axes(b->rot, axes);
    Vec3 om = pcore_single_ang_vel(b, axes);
    double pm = v3_len(b->mom), om_mag = v3_len(om);
    double ux = 0, uy = 0, uz = 0;
    if (pm > 1e-12)
    {
        ux = b->mom.x / pm;
        uy = b->mom.y / pm;
        uz = b->mom.z / pm;
    }
    if (g_show_impulse)
    {
        double jn, jt, fy;
        int pts;
        body_impulse(w, id, 1.0 / 120.0, &jn, &jt, &fy, &pts);
        printf("  %2d   %c   %2d  %10.5f %10.5f %10.5f   %8.4f %7.4f   %6.3f %6.3f %6.3f  %7.2f %5.1f  %6.4f %6.4f  %d\n",
               id, b->sleeping ? 'S' : '.', body_manifold_count(w, id), b->pos.x, b->pos.y, b->pos.z, pm, om_mag, ux,
               uy, uz, fy, b->mass * w->gravity, jn, jt, pts);
        return;
    }
    printf("  %2d   %c   %2d  %10.5f %10.5f %10.5f   %8.4f %7.4f   %6.3f %6.3f %6.3f\n", id,
           b->sleeping ? 'S' : '.', body_manifold_count(w, id), b->pos.x, b->pos.y, b->pos.z, pm, om_mag, ux, uy, uz);
}

/* ---------- one-frame sample: human view + machine line ----------
   ids must be passed explicitly: a scene may park static walls / static anchors on the leading
   body slots, so sampling bodies[0..n-1] would audit a wall as a body and miss the real spheres. */
static void sample(const char *scene, int frame, PCoreWorld *w, const int *ids, int n)
{
    human_header(scene, frame, w, ids, n);
    emit("S %s F %d MAN %d N %d", scene, frame, w->contacts.count, n);
    for (int k = 0; k < n; ++k)
    {
        int id = ids[k];
        const PCoreBody *b = &w->bodies[id];
        human_body(w, id);
        emit("B %d P %.17g %.17g %.17g Q %.17g %.17g %.17g %.17g M %.17g %.17g %.17g L %.17g %.17g %.17g S %d C %d", id,
             b->pos.x, b->pos.y, b->pos.z, b->rot.w, b->rot.x, b->rot.y, b->rot.z, b->mom.x, b->mom.y, b->mom.z,
             b->ang_mom.x, b->ang_mom.y, b->ang_mom.z, b->sleeping ? 1 : 0, body_manifold_count(w, id));
    }
}

static void summary(const char *scene, const PCoreWorld *w, const int *ids, int n)
{
    if (g_mode != VIEW_HUMAN)
        return;
    double max_xz = 0.0, max_pm = 0.0;
    int asleep = 0;
    for (int k = 0; k < n; ++k)
    {
        const PCoreBody *b = &w->bodies[ids[k]];
        double xz = sqrt(b->pos.x * b->pos.x + b->pos.z * b->pos.z);
        if (xz > max_xz)
            max_xz = xz;
        double pm = v3_len(b->mom);
        if (pm > max_pm)
            max_pm = pm;
        if (b->sleeping)
            asleep++;
    }
    printf("  >> %s summary: asleep %d/%d  max|xz| %.5f  max|mom| %.5f  KE %.6g  skip_solves %d\n", scene, asleep, n,
           max_xz, max_pm, total_kinetic(w, ids, n), w->islands.skip_manifold_solves);
}

/* ---------- scene 1: 20-layer tower ---------- */
static void scene_tower(void)
{
    const int layers = 20, iters = 14, steps = 1000;
    const int marks[5] = {1, 60, 300, 600, 1000};
    PCoreWorld *w = mk_world(9.8);
    pcore_sdk_register_material(w, 0, 0.2, 0.7, 0.0, 0.0, 0.02);
    pcore_sdk_add_plane(w, v3(0, 0, 0), v3(0, 1, 0), 0);
    int ids[20];
    for (int i = 0; i < layers; ++i)
        ids[i] = pcore_sdk_add_box(w, v3(0, 0.3 + i * 0.6, 0), v3(0.3, 0.3, 0.3), 1.0, 0);

    int mk = 0;
    for (int s = 1; s <= steps; ++s)
    {
        pcore_sdk_step(w, 1.0 / 120.0, 1, iters);
        if (mk < 5 && s == marks[mk])
        {
            sample("tower", s, w, ids, layers);
            mk++;
        }
    }
    summary("tower", w, ids, layers);
    pcore_sdk_destroy_world(w);
}

/* ---------- scene 2: 15-sphere pyramid dropped from height, piling and toppling (walls contain
   it, so it can really come to rest and sleep) ----------
   Why not a bare floor: medium_density = 0 and no rolling resistance means the spheres roll
   purely on the plane -- friction dissipates nothing -- so physically they roll forever and never
   sleep. Testing "falls asleep one by one" requires walls to eat the horizontal momentum. */
static void scene_spheres(void)
{
    const int rows = 5, steps = 900, stride = 30;
    const double r = 0.2, drop_y = 5.0;
    PCoreWorld *w = mk_world(9.8);
    pcore_sdk_register_material(w, 0, 0.3, 0.5, 0.0, 0.0, 0.02);
    pcore_sdk_add_plane(w, v3(0, 0, 0), v3(0, 1, 0), 0);
    /* four walls: static boxes, confining the pile to |x| < 2.0 / |z| < 1.0 */
    pcore_sdk_add_box(w, v3(-2.2, 1.5, 0), v3(0.2, 1.5, 1.2), 0.0, 0);
    pcore_sdk_add_box(w, v3(2.2, 1.5, 0), v3(0.2, 1.5, 1.2), 0.0, 0);
    pcore_sdk_add_box(w, v3(0, 1.5, -1.2), v3(2.0, 1.5, 0.2), 0.0, 0);
    pcore_sdk_add_box(w, v3(0, 1.5, 1.2), v3(2.0, 1.5, 0.2), 0.0, 0);

    int ids[16], n = 0;
    for (int row = 0; row < rows; ++row)
    {
        int cnt = rows - row;
        for (int k = 0; k < cnt; ++k)
        {
            double x = ((double)k - 0.5 * (double)(cnt - 1)) * 0.42;
            double y = drop_y + (double)row * 0.40;
            ids[n++] = pcore_sdk_add_sphere(w, v3(x, y, 0.0), r, 1.0, 0);
        }
    }
    /* one lateral momentum on the top sphere: a symmetric drop only spreads gently; toppling is
       what shows "moving apart after the collision" */
    pcore_sdk_set_momentum(w, ids[n - 1], v3(2.0, 0.0, 0.0));

    for (int s = 1; s <= steps; ++s)
    {
        pcore_sdk_step(w, 1.0 / 120.0, 1, 8);
        if (s == 1 || s % stride == 0)
            sample("spheres", s, w, ids, n);
    }
    summary("spheres", w, ids, n);
    pcore_sdk_destroy_world(w);
}

/* ---------- scene 3: 8-link ball-joint chain ---------- */
static void scene_chain(void)
{
    const int N = 8, steps = 600, stride = 50, iters = 14;
    const double hy = 0.2;
    /* Segment length = 2*hy: the joints are satisfied from the start. Writing 0.5 would leave 25%
       constraint violation on frame 1, so the "stretch" measured there would be the initial
       placement, not the solver. */
    const double seg = 2.0 * hy;
    PCoreWorld *w = mk_world(9.8);
    pcore_sdk_register_material(w, 0, 0.2, 0.7, 0.0, 0.0, 0.02);

    int top = pcore_sdk_add_box(w, v3(0, 10, 0), v3(0.2, hy, 0.2), 0.0, 0);
    int ids[16], aud[16];
    for (int i = 0; i < N; ++i)
        ids[i] = pcore_sdk_add_box(w, v3(0, 10 - (i + 1) * seg, 0), v3(0.2, hy, 0.2), 1.0, 0);
    pcore_sdk_add_ball_joint(w, top, ids[0], v3(0, -hy, 0), v3(0, hy, 0));
    for (int i = 0; i + 1 < N; ++i)
        pcore_sdk_add_ball_joint(w, ids[i], ids[i + 1], v3(0, -hy, 0), v3(0, hy, 0));
    aud[0] = top; /* the static anchor is audited too: if its pos/rot moves, the joint dragged the static end */
    for (int i = 0; i < N; ++i)
        aud[1 + i] = ids[i];

    for (int s = 1; s <= steps; ++s)
    {
        pcore_sdk_step(w, 1.0 / 120.0, 1, iters);
        if (s == 1 || s % stride == 0)
            sample("chain", s, w, aud, 1 + N);
    }
    /* Segment stretch is the chain's only reliable quantitative gauge: ideal anchor spacing = 2*hy */
    double max_seg = 0.0;
    for (int i = 0; i + 1 < N; ++i)
    {
        const PCoreBody *a = &w->bodies[ids[i]];
        const PCoreBody *b = &w->bodies[ids[i + 1]];
        double dx = a->pos.x - b->pos.x, dy = a->pos.y - b->pos.y, dz = a->pos.z - b->pos.z;
        double d = sqrt(dx * dx + dy * dy + dz * dz);
        if (d > max_seg)
            max_seg = d;
    }
    if (g_mode == VIEW_HUMAN)
        printf("  >> chain max segment %.5f (ideal %.4f, stretch %.2f%%)\n", max_seg, 2 * hy,
               100.0 * (max_seg - 2 * hy) / (2 * hy));
    summary("chain", w, aud, 1 + N);
    pcore_sdk_destroy_world(w);
}

/* Angle (deg) between the contact normal and vertical, taken from the contact carrying the largest
   impulse on that body. Why: the "candied haw" sphere stack works because two sphere centres
   offset laterally by a few centimetres still give a contact normal tilted by only a few degrees,
   so friction carries the tangential load easily and the column looks like one rigid diagonal rod. */
static double body_worst_tilt_deg(const PCoreWorld *w, int id)
{
    double best_jn = -1.0, tilt = 0.0;
    for (int m = 0; m < w->contacts.count; ++m)
    {
        const PCoreManifold *mf = &w->contacts.manifolds[m];
        if (mf->body_a != id && mf->body_b != id)
            continue;
        double jn = 0.0;
        for (int p = 0; p < mf->point_count; ++p)
            jn += fabs(mf->points[p].acc_jn);
        if (jn > best_jn)
        {
            best_jn = jn;
            double h = sqrt(mf->normal.x * mf->normal.x + mf->normal.z * mf->normal.z);
            tilt = atan2(h, fabs(mf->normal.y)) * 180.0 / PCORE_PI;
        }
    }
    return tilt;
}

/* ---------- scene 4a: vertical single column of 8 spheres on the ground + tiny top perturbation
   (the "candied haw" shear mode) ----------
   Why it is required: the 15-sphere pyramid above is "smashed down from height" and scatters once
   built; the real case is a vertical sphere column whose bottom has rolled apart while the whole
   upper string hangs like a rigid diagonal strut. That metastable wedged state only reproduces
   from "stacked at rest + minuscule perturbation", and it takes the contact impulse and normal
   tilt printout to see whether it is being computed or is frozen. */
static void print_contacts(const PCoreWorld *w)
{
    if (g_mode != VIEW_HUMAN)
        return;
    printf("    contacts(bodies: a-b) jn / jt / pen(mm):");
    for (int m = 0; m < w->contacts.count; ++m)
    {
        const PCoreManifold *mf = &w->contacts.manifolds[m];
        double jn = 0.0, jt = 0.0, pen = 0.0;
        for (int p = 0; p < mf->point_count; ++p)
        {
            jn += fabs(mf->points[p].acc_jn);
            jt += sqrt(mf->points[p].acc_jt1 * mf->points[p].acc_jt1 +
                       mf->points[p].acc_jt2 * mf->points[p].acc_jt2);
            if (mf->points[p].penetration > pen)
                pen = mf->points[p].penetration;
        }
        printf(" %d-%d %.4f/%.4f/%.1f", mf->body_a, mf->body_b, jn, jt, pen * 1000.0);
    }
    printf("\n");
}

static PCoreWorld *mk_column(int ids[8], double lateral_step)
{
    const double r = 0.2, gap = 0.3995; /* spacing 0.5 mm under 2r: in contact from the start */
    PCoreWorld *w = mk_world(9.8);
    pcore_sdk_register_material(w, 0, 0.2, 0.7, 0.0, 0.0, 0.02);
    pcore_sdk_add_plane(w, v3(0, 0, 0), v3(0, 1, 0), 0);
    /* lateral_step: a minuscule lateral step per layer. Real spheres are never perfectly centred,
       and a perfectly centred column also re-centres perfectly after impact -- no "spread" would
       show, so only col_knock gets a 0.4 mm step (far below r = 0.2 m, still "almost centred"). */
    for (int i = 0; i < 8; ++i)
        ids[i] = pcore_sdk_add_sphere(w, v3((double)i * lateral_step, r + (double)i * gap, 0), r, 1.0, 0);
    return w;
}

static int count_asleep(const PCoreWorld *w, const int *ids, int n)
{
    int c = 0;
    for (int i = 0; i < n; ++i)
        c += w->bodies[ids[i]].sleeping ? 1 : 0;
    return c;
}

static void column_sample(const char *tag, int s, PCoreWorld *w, const int *ids, int n)
{
    sample(tag, s, w, ids, n);
    if (g_mode == VIEW_HUMAN)
    {
        printf("    tilt(deg):");
        for (int i = 0; i < n; ++i)
            printf(" %4.1f", body_worst_tilt_deg(w, ids[i]));
        printf("\n    island: size=%d layer=%d shock=%d iter=%d  asleep=%d/%d\n", w->islands.size[0], w->islands.max_layer[0],
               w->islands.shock_limit[0], w->islands.iter_limit[0], count_asleep(w, ids, n), n);
        print_contacts(w);
    }
}

/* ---------- scene 4b: settle to sleep first, then remove the bottom sphere (the "hanging in mid
   air" mode) ---------- */
static void scene_column_knock(void)
{
    const int N = 8, settle = 600, after = 600;
    int ids[8];
    PCoreWorld *w = mk_column(ids, 0.0004);

    g_show_impulse = 1;
    for (int s = 1; s <= settle + after; ++s)
    {
        if (s == settle + 1)
        {
            bool ok = pcore_sdk_remove_body(w, ids[0]);
            if (g_mode == VIEW_HUMAN)
                printf("\n\n### frame %d: remove_body(bottom sphere %d) -> %s; the 7 above are all asleep, watch for waking ###\n", s, ids[0],
                       ok ? "ok" : "failed");
        }
        pcore_sdk_step(w, 1.0 / 120.0, 1, 14);
        if (s % 60 == 0 || (s >= settle && s % 10 == 0))
            column_sample("col_knock", s, w, ids + 1, N - 1);
    }
    g_show_impulse = 0;
    summary("col_knock", w, ids + 1, N - 1);
    pcore_sdk_destroy_world(w);
}

/* ---------- scene 4a main body: 0.15 kg*m/s lateral kick on top (watch "shear without collapse") ---------- */
static void scene_column(void)
{
    const int N = 8, steps = 300, iter = 14;
    int ids[8];
    PCoreWorld *w = mk_column(ids, 0.0);
    pcore_sdk_set_momentum(w, ids[N - 1], v3(0.15, 0.0, 0.0));

    g_show_impulse = 1;
    for (int s = 1; s <= steps; ++s)
    {
        pcore_sdk_step(w, 1.0 / 120.0, 1, iter);
        if (s % 10 == 0)
            column_sample("column", s, w, ids, N);
    }
    g_show_impulse = 0;
    summary("column", w, ids, N);
    pcore_sdk_destroy_world(w);
}

/* ---------- scene 5: compounds with local_rot hitting the ground ----------
   Two of the four fixes in commit 4 (child-shape orientation, compound-plane pruning) were not
   touched by any of the five original scenes, so add a dedicated group: three compounds, each made
   of two rods mounted at 45 deg. Any regression in AABB / inertia / raycast / plane pruning changes
   the positions and orientations here. */
static void scene_compound(void)
{
    const int steps = 600, stride = 60;
    PCoreWorld *w = mk_world(9.8);
    pcore_sdk_register_material(w, 0, 0.2, 0.7, 0.0, 0.0, 0.02);
    pcore_sdk_add_plane(w, v3(0, 0, 0), v3(0, 1, 0), 0);
    int rod = pcore_sdk_create_box_shape(w, v3(0.45, 0.05, 0.05));
    /* Quaternions are half angles: 45 deg about z is w=cos(22.5 deg)=0.92388, z=sin(22.5 deg)=0.38268.
       Writing 0.7071/0.7071 means 90 deg -- the rods would stand upright, the AABB would degenerate
       to the unrotated case, and nothing would be measured. */
    const double qc = 0.9238795325112867, qs = 0.3826834323650898;
    PCoreQuat rot[2] = {{qc, 0.0, 0.0, qs}, {qc, 0.0, 0.0, -qs}}; /* +45 / -45 deg about z */
    PCoreVec3 lp[2] = {{-0.12, 0.0, 0.0}, {0.12, 0.0, 0.0}};
    double wt[2] = {1.0, 1.0};
    int kids[2] = {rod, rod};
    int comp = pcore_sdk_create_compound_shape_ex(w, kids, lp, rot, wt, 2);
    int ids[3];
    for (int i = 0; i < 3; ++i)
        ids[i] = pcore_sdk_add_body_with_shape(w, comp, v3(1.5 * (double)(i - 1), 2.0 + 0.5 * (double)i, 0), 1.0, 0);

    for (int s = 1; s <= steps; ++s)
    {
        pcore_sdk_step(w, 1.0 / 120.0, 1, 12);
        if (s % stride == 0)
            sample("compound", s, w, ids, 3);
    }
    summary("compound", w, ids, 3);
    pcore_sdk_destroy_world(w);
}

int main(int argc, char **argv)
{
    if (argc > 1 && strcmp(argv[1], "--dump") == 0)
        g_mode = VIEW_DUMP;
    else if (argc > 2 && strcmp(argv[1], "--check") == 0)
    {
        g_mode = VIEW_CHECK;
        g_base = fopen(argv[2], "r");
        if (!g_base)
        {
            fprintf(stderr, "cannot open baseline file: %s\n", argv[2]);
            return 2;
        }
    }

    scene_tower();
    scene_spheres();
    scene_chain();
    scene_column();
    scene_column_knock();
    scene_compound();

    if (g_mode == VIEW_CHECK)
    {
        char extra[256];
        int tail = 0;
        while (fgets(extra, sizeof(extra), g_base))
        {
            size_t l = strlen(extra);
            while (l > 0 && (extra[l - 1] == '\n' || extra[l - 1] == '\r'))
                extra[--l] = '\0';
            if (l == 0)
                continue;
            tail++;
        }
        fclose(g_base);
        if (tail > 0)
        {
            g_mismatch_lines += tail;
            if (g_first_bad_line < 0)
            {
                g_first_bad_line = g_base_line + 1;
                snprintf(g_first_bad_detail, sizeof(g_first_bad_detail), "baseline has %d extra lines", tail);
            }
        }
        printf("trajectory compare: %ld lines, %ld mismatched, max numeric deviation %.3g\n", g_compared_lines, g_mismatch_lines, g_max_dev);
        if (g_mismatch_lines == 0)
        {
            printf("ZERO-DRIFT PASS (bit-identical)\n");
            return 0;
        }
        printf("ZERO-DRIFT FAIL: first mismatch at line %ld\n  %s\n", g_first_bad_line, g_first_bad_detail);
        return 1;
    }
    return 0;
}
