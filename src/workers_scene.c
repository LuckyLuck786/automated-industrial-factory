/*
 * workers_scene.c - worker models and markers <-> workers simulation.
 */
#include "workers_scene.h"

#include <math.h>
#include <stdio.h>

#include "simulation.h"

#define CURTAIN_CLEAR_GLOW 0.9f /* red beams, steady */
#define CURTAIN_TRIP_GLOW 2.2f  /* interrupted: bright and blinking */
#define CURTAIN_DIM_GLOW 0.2f
#define CURTAIN_BLINK_HZ 3.0f

static int require_node(const Model *m, const char *name, bool *ok)
{
    int n = model_find_node(m, name);
    if (n < 0) {
        fprintf(stderr, "[scene] required node '%s' not found in the exported models\n", name);
        *ok = false;
    }
    return n;
}

bool worker_rig_bind(WorkerRig *rig, const Model *m)
{
    bool ok = true;
    rig->count = WORKER_COUNT;
    for (int i = 0; i < WORKER_COUNT; ++i)
        for (int p = 0; p < WP_COUNT; ++p) {
            char name[64];
            snprintf(name, sizeof(name), "Worker%02d_%s", i + 1, worker_part_name((WorkerPart)p));
            rig->node[i][p] = require_node(m, name, &ok);
        }
    for (int c = 0; c < WORKER_CELLS; ++c) {
        char name[64];
        snprintf(name, sizeof(name), "LightCurtain%02d_Beams", c + 1);
        rig->curtain[c] = require_node(m, name, &ok);
    }
    return ok;
}

static bool factory_marker(void *ctx, const char *name, Vec3 *out)
{
    const Model *m = ctx;
    int n = model_find_node(m, name);
    if (n < 0) return false;
    *out = mat4_get_translation(m->nodes[n].world);
    return true;
}

static float rest_drop(const Model *m, int node) { return -mat4_get_translation(m->nodes[node].rest_local).y; }

bool worker_rig_build_layout(const WorkerRig *rig, const Model *factory, const Model *machines, FactoryLayout *L)
{
    const int *n = rig->node[0];
    WorkerBody body;
    body.hip_drop = rest_drop(machines, n[WP_THIGH_L]);
    body.thigh = rest_drop(machines, n[WP_SHIN_L]);
    body.shin = rest_drop(machines, n[WP_FOOT_L]);
    float pelvis_y = mat4_get_translation(machines->nodes[n[WP_PELVIS]].rest_local).y;
    body.ankle_height = pelvis_y - body.hip_drop - body.thigh - body.shin;
    bool ok = workers_build_layout(&L->workers, factory_marker, (void *)factory, L->obstacles,
                                   (const char (*)[32])L->obstacle_name, L->obstacle_count, body);
    if (ok)
        printf("[scene] workers: %d people, %d walkway nodes, leg %.2f + %.2f m\n", L->workers.worker_count,
               L->workers.node_count, body.thigh, body.shin);
    return ok;
}

void worker_rig_apply(const WorkerRig *rig, Model *m, const Workers *ws, float time)
{
    for (int i = 0; i < rig->count; ++i) {
        const Worker *w = &ws->w[i];
        bool present = i < ws->count;
        for (int p = 0; p < WP_COUNT; ++p) {
            ModelNode *node = &m->nodes[rig->node[i][p]];
            node->visible = present && (p != WP_TABLET || w->tablet_visible);
            if (!present) continue;
            node->local = p == WP_PELVIS ? worker_root_transform(w)
                                         : mat4_multiply(node->rest_local, worker_part_rotation(w->q, (WorkerPart)p));
        }
    }
    bool blink = fmodf(time * CURTAIN_BLINK_HZ, 1.0f) < 0.5f;
    for (int c = 0; c < WORKER_CELLS; ++c) {
        ModelNode *beams = &m->nodes[rig->curtain[c]];
        float g = ws->curtain_blocked[c] ? (blink ? CURTAIN_TRIP_GLOW : CURTAIN_DIM_GLOW) : CURTAIN_CLEAR_GLOW;
        beams->emissive_set = true;
        beams->emissive[0] = g;
        beams->emissive[1] = 0.04f * g;
        beams->emissive[2] = 0.03f * g;
    }
}
