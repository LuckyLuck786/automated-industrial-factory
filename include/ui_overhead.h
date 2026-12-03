#ifndef FACTORY_UI_OVERHEAD_H
#define FACTORY_UI_OVERHEAD_H

/*
 * Overhead conveyor application side (src/ui_overhead.c): binds carrier,
 * frame and fan nodes, reads the Path_OH_* and Spot_OH_* markers into the
 * OverheadLayout, poses the nodes from the simulation and draws the
 * finishing-line panel on the Production screen.
 */

#include "factory_scene.h"
#include "ui.h"

#define OVERHEAD_ZONE_NAME "Finishing Line"
#define OVERHEAD_ZONE_PREFIX "Overhead_"

struct Application;

bool overhead_scene_bind(FactoryScene *s);                              /* scene_load: required nodes */
bool overhead_scene_layout(const FactoryScene *s, OverheadLayout *out); /* scene_build_layout: markers */
void overhead_scene_apply(FactoryScene *s, const Simulation *sim);      /* scene_apply */
bool ui_overhead_is_zone(const FactoryScene *s, int zone);
int ui_overhead_zone(const FactoryScene *s); /* zone index, -1 if absent */
void ui_overhead_panel(struct Application *app, Rect r);

#endif
