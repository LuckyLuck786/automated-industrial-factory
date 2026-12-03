/*
 * heatmap.c - floor traffic heat map grid (feature 7). See include/heatmap.h.
 */
#include "heatmap.h"

#include <math.h>
#include <string.h>

#include "floor_body.h"
#include "simulation.h"

#define HEATMAP_MAX_BODIES 32

bool heatmap_init(Heatmap *hm, float min_x, float min_z, float max_x, float max_z, float cell)
{
    memset(hm, 0, sizeof(*hm));
    if (!(cell > 0.0f) || !(max_x > min_x) || !(max_z > min_z)) return false;
    int w = (int)ceilf((max_x - min_x) / cell), h = (int)ceilf((max_z - min_z) / cell);
    if (w > HEATMAP_MAX_W || h > HEATMAP_MAX_H) return false;
    hm->valid = true;
    hm->min_x = min_x;
    hm->min_z = min_z;
    hm->cell = cell;
    hm->w = w;
    hm->h = h;
    return true;
}

void heatmap_clear(Heatmap *hm)
{
    memset(hm->value, 0, sizeof(hm->value));
    hm->revision++;
}

void heatmap_decay(Heatmap *hm, float dt)
{
    if (!hm->valid || dt <= 0.0f) return;
    float f = exp2f(-dt / HEATMAP_HALF_LIFE_S);
    int n = hm->w * hm->h;
    for (int i = 0; i < n; ++i) hm->value[i] *= f;
    hm->revision++;
}

/* Cell-centre coordinates: cell (i, k) has its centre at min + (i + 0.5) * cell. */
static void grid_coords(const Heatmap *hm, Vec3 p, float *gx, float *gz)
{
    *gx = (p.x - hm->min_x) / hm->cell - 0.5f;
    *gz = (p.z - hm->min_z) / hm->cell - 0.5f;
}

void heatmap_add_presence(Heatmap *hm, Vec3 world_pos, float weight, float dt)
{
    if (!hm->valid) return;
    float gx, gz;
    grid_coords(hm, world_pos, &gx, &gz);
    if (gx < -0.5f || gz < -0.5f || gx > (float)hm->w - 0.5f || gz > (float)hm->h - 0.5f) return;
    int x0 = (int)floorf(gx), z0 = (int)floorf(gz);
    float fx = gx - (float)x0, fz = gz - (float)z0;
    float amount = weight * dt;
    const float wts[4] = {(1 - fx) * (1 - fz), fx * (1 - fz), (1 - fx) * fz, fx * fz};
    const int dx[4] = {0, 1, 0, 1}, dz[4] = {0, 0, 1, 1};
    for (int k = 0; k < 4; ++k) {
        int x = x0 + dx[k], z = z0 + dz[k];
        /* Edge cells keep the share that would fall outside the grid. */
        x = x < 0 ? 0 : (x >= hm->w ? hm->w - 1 : x);
        z = z < 0 ? 0 : (z >= hm->h ? hm->h - 1 : z);
        hm->value[z * hm->w + x] += amount * wts[k];
    }
    hm->revision++;
}

static float cell_at(const Heatmap *hm, int x, int z)
{
    x = x < 0 ? 0 : (x >= hm->w ? hm->w - 1 : x);
    z = z < 0 ? 0 : (z >= hm->h ? hm->h - 1 : z);
    return hm->value[z * hm->w + x];
}

float heatmap_value_at(const Heatmap *hm, Vec3 p)
{
    if (!hm->valid) return 0.0f;
    float gx, gz;
    grid_coords(hm, p, &gx, &gz);
    int x0 = (int)floorf(gx), z0 = (int)floorf(gz);
    float fx = gx - (float)x0, fz = gz - (float)z0;
    float a = cell_at(hm, x0, z0) * (1 - fx) + cell_at(hm, x0 + 1, z0) * fx;
    float b = cell_at(hm, x0, z0 + 1) * (1 - fx) + cell_at(hm, x0 + 1, z0 + 1) * fx;
    return a * (1 - fz) + b * fz;
}

float heatmap_max(const Heatmap *hm)
{
    float m = 0.0f;
    int n = hm->valid ? hm->w * hm->h : 0;
    for (int i = 0; i < n; ++i) m = fmaxf(m, hm->value[i]);
    return m;
}

void heatmap_sample_simulation(Heatmap *hm, const Simulation *s, float dt)
{
    if (!hm->valid) return;
    heatmap_decay(hm, dt);
    for (int i = 0; i < SIM_MAX_PRODUCTS; ++i) {
        const Product *p = &s->products[i];
        if (!p->active) continue;
        bool transport = p->holder == HOLDER_CONVEYOR || p->holder == HOLDER_ROBOT || p->holder == HOLDER_TRANSFER ||
                         p->holder == HOLDER_GANTRY;
        if (transport) heatmap_add_presence(hm, mat4_get_translation(p->transform), HEATMAP_PRODUCT_WEIGHT, dt);
    }
    for (int r = 0; r < ROBOT_COUNT; ++r) {
        const Robot *rb = &s->robots[r];
        if (rb->step == ROBOT_STEP_IDLE) continue; /* parked: not traffic */
        heatmap_add_presence(hm, mat4_get_translation(rb->frames[KIN_DOF]), HEATMAP_ROBOT_WEIGHT, dt);
    }
    FloorBody bodies[HEATMAP_MAX_BODIES];
    int n = workers_floor_bodies(&s->workers, bodies, HEATMAP_MAX_BODIES);
    for (int i = 0; i < n; ++i) heatmap_add_presence(hm, bodies[i].position, HEATMAP_WORKER_WEIGHT, dt);
}
