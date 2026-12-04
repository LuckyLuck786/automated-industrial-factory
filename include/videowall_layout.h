#ifndef FACTORY_VIDEOWALL_LAYOUT_H
#define FACTORY_VIDEOWALL_LAYOUT_H

/*
 * Feature 12: pure layout logic of the control-room video wall and the andon
 * board (no OpenGL). The drawing itself lives in src/video_wall.c.
 *
 *  - update scheduling: the screens are re-rendered at a fixed low rate, not
 *    every frame;
 *  - andon state: machine state plus line run state -> one of four lamp colours;
 *  - mimic map: plan positions of the stations (read from the layout markers)
 *    -> points in the mimic diagram rectangle;
 *  - line figures: first-pass yield, station cycle time, throughput series.
 */

#include <stdbool.h>

#include "simulation.h"

/* Fixed-rate refresh. `due` returns true at most once per period and never
 * queues a backlog after a long frame. */
typedef struct {
    double period; /* seconds between refreshes */
    double next;   /* time of the next refresh */
    bool started;
} VwSchedule;

void vw_schedule_init(VwSchedule *s, float rate_hz);
bool vw_schedule_due(VwSchedule *s, double now);

/* Andon lamp colours: green running, amber waiting, red fault, blue stopped. */
typedef enum { ANDON_RUNNING, ANDON_WAITING, ANDON_FAULT, ANDON_STOPPED, ANDON_STATE_COUNT } AndonState;

AndonState andon_state(MachineState machine, SimRunState run);
const char *andon_state_name(AndonState state);

/* Affine map from the floor plan (GL x east, z south) to a screen rectangle in
 * points (x right, y down: north is up). The axes are scaled independently so
 * the long, flat line fills the diagram: a schematic, not a scale drawing. */
typedef struct {
    float min_x, min_z; /* plan bounding box corner */
    float sx, sz;       /* points per metre on each axis */
    float ox, oy;       /* screen position of (min_x, min_z) */
} MimicMap;

MimicMap mimic_fit(const Vec3 *points, int count, float rx, float ry, float rw, float rh, float margin);
void mimic_map_point(const MimicMap *m, Vec3 p, float *x, float *y);

/* Plan position of every station from the layout markers (STATION_CONVEYORS: C2 start). */
void mimic_station_points(const FactoryLayout *layout, Vec3 out[STATION_COUNT]);

/* Passed / inspected, or -1 before the first inspection. */
float vw_first_pass_yield(const SimCounters *c);
/* Mean working time per completed cycle in seconds, 0 before the first cycle. */
float vw_station_cycle_time(const StationStatus *st);
/* Throughput bins oldest first (the newest, still filling bin last); returns the peak. */
int vw_throughput_series(const SimCounters *c, int out[SIM_THROUGHPUT_BINS]);

#endif
