#ifndef FACTORY_HEATMAP_RENDER_H
#define FACTORY_HEATMAP_RENDER_H

/*
 * OpenGL floor overlay for the traffic heat map (feature 7). The grid is
 * uploaded to a single-channel float texture only when it changed, at most
 * every HEATMAP_UPLOAD_INTERVAL_S, and drawn as one alpha-blended,
 * depth-tested quad slightly above the floor inside the scene pass.
 */

#include <stdbool.h>

#include "heatmap.h"
#include "matrix.h"

#define HEATMAP_UPLOAD_INTERVAL_S 0.25 /* at most four uploads per second */
#define HEATMAP_OVERLAY_HEIGHT 0.03f   /* metres above y = 0 */
#define HEATMAP_MIN_NORMALISER 5.0f    /* seconds: a nearly empty map stays dark */
#define HEATMAP_ALPHA 0.70f
#define HEATMAP_FADE_T 0.12f           /* normalised level where cells become fully visible */
#define HEATMAP_TEXTURE_UNIT 3         /* units 0-2, 5 and 7 belong to the renderer */
#define HEATMAP_RAMP_STOPS 4

/* Colour ramp (sRGB), shared by the shader and the UI legend. */
extern const float HEATMAP_RAMP[HEATMAP_RAMP_STOPS][3];

typedef struct HeatmapOverlay {
    unsigned prog, vao, tex;
    int loc_vp, loc_rect, loc_height, loc_grid, loc_scale, loc_alpha, loc_threshold, loc_ramp;
    int tex_w, tex_h;
    unsigned uploaded_revision;
    bool has_data;
    double last_upload;
    float normaliser; /* presence (s) shown at the top of the ramp */
    float rect[4];    /* min x, min z, max x, max z */
} HeatmapOverlay;

bool heatmap_render_init(HeatmapOverlay *o, const char *root_dir);
void heatmap_render_shutdown(HeatmapOverlay *o);
/* Uploads the grid when it changed and the upload interval has passed (`now` in seconds). */
void heatmap_render_update(HeatmapOverlay *o, const Heatmap *hm, double now);
/* Draws into the bound scene target; called by renderer_draw. */
void heatmap_render_draw(const HeatmapOverlay *o, Mat4 view_projection);
void heatmap_ramp_color(float t, float rgb[3]); /* CPU copy of the shader ramp (legend) */

#endif
