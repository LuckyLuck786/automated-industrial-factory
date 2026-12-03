#ifndef FACTORY_AGV_SCENE_H
#define FACTORY_AGV_SCENE_H

/*
 * AGV fleet <-> exported models: reads the roadmap markers into the layout,
 * poses the vehicles, lift decks, status lights and load pools each frame,
 * draws carried cartons, the debug overlay (lanes, reservations, scanner
 * fields) and the fleet panel.
 */

#include <stdbool.h>

#include "agv.h"

#define AGV_ZONE_NAME "AGV Fleet"
#define AGV_ZONE_PREFIX "AGV0" /* zone bounds: the vehicles AGV01_.., AGV02_.., AGV03_.. */

typedef struct {
    int model, node;
} AgvRef;

typedef struct {
    AgvRef body[AGV_COUNT], deck[AGV_COUNT], light[AGV_COUNT], battery[AGV_COUNT];
    float deck_travel;
    AgvRef pallet[AGV_PALLET_POOL], bin[AGV_BIN_POOL];
} AgvSceneNodes;

struct FactoryScene;
struct FactoryLayout;
struct Simulation;
struct Renderer;

bool agv_scene_bind(struct FactoryScene *s);                                     /* in scene_load */
bool agv_scene_layout(const struct FactoryScene *s, struct FactoryLayout *L);    /* in scene_build_layout */
void agv_scene_apply(struct FactoryScene *s, const struct Simulation *sim, float time);
void agv_scene_submit(const struct FactoryScene *s, const struct Simulation *sim, struct Renderer *r);
void agv_scene_debug(const struct Simulation *sim, struct Renderer *r);          /* G overlay */
void agv_state_rgb(AgvState st, float time, float out[3]);

#endif
