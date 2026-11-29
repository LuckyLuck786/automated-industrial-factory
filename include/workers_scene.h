#ifndef FACTORY_WORKERS_SCENE_H
#define FACTORY_WORKERS_SCENE_H

/*
 * Binds the worker models (machines.glb) and the Spot_Worker_* markers
 * (factory.glb) to the workers simulation: node lookup, walkway layout and
 * per-frame posing of the joint hierarchy (forward kinematics).
 */

#include "model_loader.h"
#include "workers.h"

struct FactoryLayout;

typedef struct {
    int count;
    int node[WORKER_COUNT][WP_COUNT];
    int curtain[WORKER_CELLS]; /* LightCurtainNN_Beams */
} WorkerRig;

bool worker_rig_bind(WorkerRig *rig, const Model *machines);
/* Needs the obstacles already in `L` (robot cells, clearance check). */
bool worker_rig_build_layout(const WorkerRig *rig, const Model *factory, const Model *machines,
                             struct FactoryLayout *L);
void worker_rig_apply(const WorkerRig *rig, Model *machines, const Workers *ws, float time);

#endif
