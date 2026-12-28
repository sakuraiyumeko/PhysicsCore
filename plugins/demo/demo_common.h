#ifndef DEMO_COMMON_H
#define DEMO_COMMON_H

/* ============================================================================
   demo plugin · shared state and helpers.

   Strict isolation: this plugin may only include base_api.h plus the four public
   pcore headers (core + the three wings). It never sees PCoreBody or any kernel
   internal.

   Visualization note (measured from base_api.h): RendererService exposes ONLY
   begin_frame / draw_grid / draw_body / end_frame. There is no line primitive,
   so "draw a line" is implemented as a thin *static capsule* body (or box /
   sphere / hull marker, which the render bridge colours per shape). The same
   happens for the analytic surface wireframe and the laser paths.

   Camera + mouse note: the renderer has no pointer query either, but
   host->player->update_player(0, &cam) hands out the current CameraView, so the
   3D picker casts a real ray down the camera axis and drags the picked body by
   moving an invisible anchor that a soft spring is attached to.
   ============================================================================ */

#include <stdbool.h>

#include "base_api.h"
#include "pcore_api.h"
#include "pcore_em_api.h"
#include "pcore_gravity_api.h"
#include "pcore_optics_api.h"

#define DEMO_MAX_MATS 32
#define DEMO_NAME_LEN 32
#define DEMO_PI 3.14159265358979323846

/* Material ids registered on top of assets/materials.mat (which owns 0..9) */
#define DEMO_MAT_GLASS 10
#define DEMO_MAT_MIRROR 11
#define DEMO_MAT_SAIL 12
#define DEMO_MAT_MAGNET 13

/* Marker pool: every visualized line/dot is one static body. Kept small on purpose. */
#define DEMO_VIZ_MAX 320

/* Which colour channel a marker uses. The render bridge picks the colour from the
   *shape*, so shape choice is colour choice:
     VIZ_RED   sphere  (0.95, 0.30, 0.30)
     VIZ_GREEN capsule (0.40, 0.90, 0.65)
     VIZ_BLUE  convex  (0.35, 0.85, 0.95)
     VIZ_AMBER box     (0.90, 0.70, 0.25) */
typedef enum
{
    DEMO_VIZ_RED = 0,
    DEMO_VIZ_GREEN = 1,
    DEMO_VIZ_BLUE = 2,
    DEMO_VIZ_AMBER = 3
} DemoVizStyle;

typedef struct
{
    char name[DEMO_NAME_LEN];
    char surface_key[DEMO_NAME_LEN];
    double density;
} DemoMatMeta;

/* 3D picker: real camera ray + a soft spring to an invisible anchor. */
typedef struct
{
    bool active;
    int body_id;
    int anchor_id;
    int joint_id;
    double hold_distance; /* metres along the camera axis */
    PCoreVec3 local_hit;  /* hit point in the picked body's frame */
} DemoPicker;

struct DemoContext;
typedef void (*DemoSceneFn)(struct DemoContext *ctx);

typedef struct
{
    const char *name;  /* scene label shown in the HUD */
    const char *hint;  /* one line of controls, logged on activation */
    DemoSceneFn build;                                    /* (re)builds the world; scene switch and R */
    void (*control)(struct DemoContext *ctx, double dt);   /* per-frame gameplay hooks (may be NULL) */
    /* Per-substep hook. Forces are cleared at the end of every physics substep, so a thrust that is
       applied once per frame only feeds 1 of the 4 substeps. Anything that must be a *continuous*
       force belongs here. */
    void (*substep)(struct DemoContext *ctx, double h);
    /* ~1 Hz diagnostic line: print the analytic expectation next to the measurement, so "does this
       scene actually do what it claims" is readable from the console instead of guessed. */
    void (*hud)(struct DemoContext *ctx, double elapsed_s);
} DemoScene;

typedef struct DemoContext
{
    BaseHost *host;
    PCoreWorld *world;
    PCoreEMContext *em;       /* primary em context (charges in scene 8) */
    PCoreEMContext *em2;      /* second, independent one (magnets in scene 8) -- see the note in
                                 demo_scenes_wings.c about why the two halves never share a context */
    PCoreOpticsContext *optics;

    DemoMatMeta mat_meta[DEMO_MAX_MATS];
    int mat_count;

    int scene_index;
    const DemoScene *scene;

    /* --- shared shape handles (released on scene switch, never leaked) --- */
    int shape_ids[16];
    int shape_count;
    int anchor_shape; /* invisible (mesh) shape used by the picker anchor */

    /* --- scene gameplay state --- */
    int tracked_id;
    int rocket_id;
    double rocket_fuel;
    double rocket_elapsed;
    double rocket_log_timer;
    int wheel_motors[4];
    int lift_slider;
    int optics_body; /* body whose material is optically interesting (per scene) */

    /* --- marker pool --- */
    int viz_ids[DEMO_VIZ_MAX];
    int viz_used;    /* markers requested this frame */
    int viz_prev;    /* markers that were live last frame (only that tail needs parking) */
    int viz_octa;    /* shared octahedron shape for the blue markers (created once per scene) */
    int viz_phase;   /* refresh counter for scenes that re-trace every N frames */

    /* --- picker --- */
    DemoPicker pick;

    /* --- scene diagnostic scratch (reset on scene switch; each scene defines its own meaning) --- */
    double diag[16];
    int diag_n;

    /* --- key edges + perf --- */
    bool key_was_down[256];
    double perf_accum_ms;
    int perf_frames;
} DemoContext;

/* Singleton accessor (the plugin owns exactly one context) */
DemoContext *demo_ctx(void);
bool demo_init(BaseHost *host);
void demo_shutdown(BaseHost *host);

/* ---- material / spawn helpers ---- */
int demo_find_mat(DemoContext *ctx, const char *name);
int demo_spawn_sphere(DemoContext *ctx, PCoreVec3 pos, double radius, int mat_id, bool is_static);
int demo_spawn_box(DemoContext *ctx, PCoreVec3 pos, PCoreVec3 half, int mat_id, bool is_static);
int demo_spawn_capsule(DemoContext *ctx, PCoreVec3 pos, double radius, double half_height, int mat_id, bool is_static);
/* Register a shape handle so the next scene switch releases it */
int demo_keep_shape(DemoContext *ctx, int shape_id);

/* ---- world lifecycle for one scene ---- */
void demo_scene_begin(DemoContext *ctx, double gravity, double medium_density);
void demo_scene_activate(DemoContext *ctx, int index);

/* ---- stepping: installed into host->pcore->step by the demo ---- */
void demo_step(double dt);

/* ---- key edge helper: true exactly once per press ---- */
bool demo_key_pressed_once(DemoContext *ctx, int vk);

/* ---- logging ---- */
void demo_log(DemoContext *ctx, const char *tag, const char *fmt, ...);

/* ---- camera + picker ---- */
bool demo_camera(DemoContext *ctx, CameraView *out_cam);
void demo_picker_toggle(DemoContext *ctx);  /* G: grab / release */
void demo_picker_update(DemoContext *ctx);  /* follow the camera every frame while held */
void demo_picker_release(DemoContext *ctx);

/* ---- marker ("line") pool ---- */
void demo_viz_clear(DemoContext *ctx); /* remove every marker body (needed when a re-trace changes count) */
void demo_viz_begin(DemoContext *ctx); /* start a new pass of markers */
void demo_viz_end(DemoContext *ctx);   /* parks the unused markers far below the scene */
void demo_viz_line(DemoContext *ctx, PCoreVec3 a, PCoreVec3 b, double radius, DemoVizStyle style);
void demo_viz_dot(DemoContext *ctx, PCoreVec3 p, double radius, DemoVizStyle style);
/* Sample an analytic surface y = f(x,z) on a [n x n] grid over the given square and draw it */
typedef double (*DemoHeightFn)(double x, double z, void *ctx);
void demo_viz_surface_grid(DemoContext *ctx, DemoHeightFn f, void *fctx, double half_extent, int n, DemoVizStyle style);

/* ---- optics helper: trace a beam and draw its segments into the marker pool ---- */
/* Returns the number of segments drawn. The optional wavelength tint overrides the style. */
int demo_viz_beam(DemoContext *ctx, PCoreOpticsContext *opt, PCoreWorld *w, PCoreVec3 origin, PCoreVec3 dir,
                  double wavelength_nm, double intensity, DemoVizStyle style);

/* ---- scene tables: five classic core scenes and five wing scenes ----
   Kept as two accessors instead of one aggregate table so each module can keep its scene
   functions static (no cross-module extern function soup). */
const DemoScene *demo_scenes_core_table(void);
const DemoScene *demo_scenes_wings_table(void);
/* index 0..9 -> scene descriptor (0..4 core, 5..9 wings), NULL when out of range */
const DemoScene *demo_scene_at(int index);

#endif
