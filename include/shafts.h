#ifndef FACTORY_SHAFTS_H
#define FACTORY_SHAFTS_H

/*
 * Sun light in the hall (feature 11), application side:
 *  - applies a DaylightState to the renderer's lights, the sky and the emissive
 *    lamp and skylight materials;
 *  - volumetric light shafts: one sheared box per roof skylight strip, extruded
 *    along the sun direction to the floor, ray-marched in shaders/shafts.frag
 *    against the whole-hall shadow map (cascade 1), drawn additively into the
 *    HDR scene target after the transparent pass;
 *  - the day/night controls of the Algorithms Depth/Light page.
 */

#include <stdbool.h>

#include "collision.h"
#include "daylight.h"
#include "model_loader.h"
#include "ui.h"

#define SHAFTS_MAX_STRIPS 8
#define SHAFTS_CAPTURE_SUNSET_HOURS 18.5f /* --screenshots view at sunset */

struct Renderer;

typedef struct {
    unsigned prog, vao, vbo;
    unsigned noise_tex; /* tileable 3D value-noise lattice for the drifting dust */
    int u_box, u_box_inverse, u_view_projection, u_camera_pos, u_sun_dir, u_sun_color, u_light_vp, u_shadow_map,
        u_hall_min, u_hall_max, u_time, u_strength, u_roof_map, u_noise;
    AABB strips[SHAFTS_MAX_STRIPS]; /* skylight glass, GL world */
    int strip_count;
    AABB hall;

    DaylightState day;              /* applied this frame */
    Vec3 lamp_color_base;
    Material *lamp_material, *glass_material;
    float lamp_emissive_base[3];
} Shafts;

bool shafts_init(Shafts *s, const char *root_dir);
void shafts_shutdown(Shafts *s);
/* Skylight_NN markers of the factory model (required) and the emissive materials. */
bool shafts_bind_scene(Shafts *s, Model *factory, AABB hall, Vec3 lamp_color);
/* Lights, sky and emissive materials for this time of day. */
void shafts_apply_daylight(Shafts *s, struct Renderer *r, float hours);
/* Inside renderer_draw: HDR target bound, after the transparent pass. */
void shafts_draw(const Shafts *s, const struct Renderer *r);
/* Depth/Light page controls; `y` advances past them. */
void shafts_ui(UI *ui, DaylightClock *clock, struct Renderer *r, float x, float *y, float w);

#endif
