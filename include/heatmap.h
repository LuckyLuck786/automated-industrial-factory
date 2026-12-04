#ifndef FACTORY_HEATMAP_H
#define FACTORY_HEATMAP_H

/*
 * Floor traffic heat map (feature 7): a grid of 0.5 m cells over the hall
 * floor (OpenGL x, z) that accumulates the presence of moving things
 * (products in transport, robot tool points, workers) and forgets it with an
 * exponential decay of half-life HEATMAP_HALF_LIFE_S.
 *
 *   H <- H * 2^(-dt / T_half)          every step, every cell
 *   H <- H + w * dt                    at the position, splatted bilinearly
 *
 * A cell value is weighted presence in seconds; a spot occupied all the time
 * converges to w * T_half / ln 2. No OpenGL: part of factory_core.
 */

#include <stdbool.h>

#include "matrix.h"

#define HEATMAP_CELL_M 0.5f
#define HEATMAP_MAX_W 128          /* cells along x: 64 m */
#define HEATMAP_MAX_H 96           /* cells along z: 48 m */
#define HEATMAP_HALF_LIFE_S 120.0f
#define HEATMAP_PRODUCT_WEIGHT 1.0f
#define HEATMAP_ROBOT_WEIGHT 1.0f
#define HEATMAP_WORKER_WEIGHT 1.0f
#define HEATMAP_AGV_WEIGHT 1.0f

typedef struct Heatmap {
    bool valid;
    float min_x, min_z, cell;
    int w, h;
    unsigned revision; /* changes whenever the grid changes (the renderer re-uploads) */
    float value[HEATMAP_MAX_W * HEATMAP_MAX_H];
} Heatmap;

struct Simulation;

/* Covers [min_x, max_x] x [min_z, max_z]. Returns false (grid disabled) for an
 * empty extent or one larger than HEATMAP_MAX_W x HEATMAP_MAX_H cells. */
bool heatmap_init(Heatmap *hm, float min_x, float min_z, float max_x, float max_z, float cell);
void heatmap_clear(Heatmap *hm);
void heatmap_decay(Heatmap *hm, float dt);
/* Adds weight * dt of presence at a world position (y ignored). Outside the grid: ignored. */
void heatmap_add_presence(Heatmap *hm, Vec3 world_pos, float weight, float dt);
float heatmap_value_at(const Heatmap *hm, Vec3 world_pos); /* bilinear */
float heatmap_max(const Heatmap *hm);
/* One simulation step: decay, then products in transport, moving robot tool
 * points and workers. */
void heatmap_sample_simulation(Heatmap *hm, const struct Simulation *s, float dt);

#endif
