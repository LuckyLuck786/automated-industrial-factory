#ifndef FACTORY_UI_ASRS_H
#define FACTORY_UI_ASRS_H

/*
 * AS/RS application side (src/ui_asrs.c): binds the crane, bin and lane nodes,
 * reads the Spot_ASRS_* markers into the AsrsLayout, poses the nodes from the
 * simulation and draws the AS/RS panel on the Production screen.
 */

#include "factory_scene.h"
#include "ui.h"

#define ASRS_ZONE_NAME "AS/RS High-Bay Store"
#define ASRS_ZONE_PREFIX "ASRS_"

struct Application;

bool asrs_scene_bind(FactoryScene *s);                               /* scene_load: required nodes */
bool asrs_scene_layout(const FactoryScene *s, AsrsLayout *out);      /* scene_build_layout: markers */
void asrs_scene_apply(FactoryScene *s, const Simulation *sim, float time); /* scene_apply */
bool ui_asrs_is_zone(const FactoryScene *s, int zone);
int ui_asrs_zone(const FactoryScene *s);                             /* zone index, -1 if absent */
void ui_asrs_panel(struct Application *app, Rect r);

#endif
