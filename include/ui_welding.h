#ifndef FACTORY_UI_WELDING_H
#define FACTORY_UI_WELDING_H

/*
 * Welding cell, application side (src/ui_welding.c): binds Robot03, the
 * positioner, clamps and shuttle; reads the Spot_Weld_* markers, the frame
 * template and the cell obstacles into the WeldingLayout; poses the nodes;
 * submits the frames and the cooling weld beads; drives the arc light and
 * the spark particles (drawn in the renderer's HDR blend pass with
 * shaders/particles.*); and draws the welding panel on the Production screen.
 */

#include "factory_scene.h"
#include "particles.h"
#include "ui.h"

#define WELD_ZONE_NAME "Robotic Welding Cell"
#define WELD_ZONE_PREFIX "Weld_"

struct Application;

typedef struct {
    ParticleSystem sparks;
    unsigned prog, vao, vbo;
    float *verts;            /* CPU streak vertices, PARTICLE_CAPACITY * 6 */
    int vert_count;
    float flicker;           /* arc brightness this frame */
} WeldingView;

bool welding_scene_bind(FactoryScene *s);                               /* scene_load: required nodes */
bool welding_scene_layout(const FactoryScene *s, WeldingLayout *out);   /* scene_build_layout */
void welding_scene_apply(FactoryScene *s, const Simulation *sim, float time); /* scene_apply */

bool ui_welding_init(struct Application *app);                          /* after the renderer and the scene */
void ui_welding_shutdown(struct Application *app);
void ui_welding_frame(struct Application *app, float dt);   /* before renderer_begin: sparks, arc light */
void ui_welding_submit(struct Application *app);            /* after renderer_begin: frames and beads */

bool ui_welding_is_zone(const FactoryScene *s, int zone);
int ui_welding_zone(const FactoryScene *s);
void ui_welding_panel(struct Application *app, Rect r);

#endif
