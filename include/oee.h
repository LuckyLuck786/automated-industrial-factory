#ifndef FACTORY_OEE_H
#define FACTORY_OEE_H

/*
 * Overall Equipment Effectiveness per station and for the whole line.
 *
 *   Availability A = run time / planned production time
 *   Performance  P = (ideal cycle time x total count) / run time
 *   Quality      Q = good count / total count
 *   OEE          = A x P x Q
 *
 * Planned production time is time spent RUNNING or in EMERGENCY STOP
 * (paused and ready are not planned). Downtime is booked by reason from the
 * station state each step: IDLE = starved, WAITING = blocked, FAULT = fault,
 * MAINTENANCE = maintenance, STOPPED or e-stop = emergency stop. Figures are
 * kept since reset and for a rolling 10 minute window (60 buckets of 10 s).
 */

#include <stdbool.h>

#include "maintenance.h"

#define OEE_STATIONS 10          /* == STATION_COUNT (checked in oee.c) */
#define OEE_BUCKET_SECONDS 10.0f
#define OEE_WINDOW_BUCKETS 60    /* 60 x 10 s = 10 minutes */

typedef enum { DOWN_STARVED, DOWN_BLOCKED, DOWN_FAULT, DOWN_MAINTENANCE, DOWN_ESTOP, DOWN_SETUP, DOWN_REASON_COUNT } DowntimeReason;

typedef struct {
    double planned, run;
    double down[DOWN_REASON_COUNT];
    double total, good; /* counts */
} OeeAccum;

typedef struct {
    float availability, performance, quality, oee;
} OeeFigures;

typedef struct {
    OeeAccum station[OEE_STATIONS];
    OeeAccum line;
} OeeSet;

typedef struct Oee {
    OeeSet total;                        /* since reset */
    OeeSet bucket[OEE_WINDOW_BUCKETS];   /* ring, head = current bucket */
    int head;
    float bucket_time;
    int prev_cycles[OEE_STATIONS];
    int prev_completed, prev_rejected;
    int prev_state[OEE_STATIONS];
    int failures[OEE_STATIONS];          /* entries into FAULT */
    double repair_time[OEE_STATIONS];    /* time in FAULT */
    bool line_was_faulted;
    int line_failures;
} Oee;

/* The feature's single field in Simulation. */
typedef struct DigitalTwin {
    Oee oee;
    Maintenance maint;
} DigitalTwin;

struct Simulation;

/* Pure arithmetic (unit-tested). ideal_cycle in seconds; P is capped at 1. */
OeeFigures oee_compute(const OeeAccum *a, float ideal_cycle);
float oee_station_ideal_cycle(int station);   /* nameplate s per cycle, 0 = not cycle based */
float oee_line_ideal_cycle(const struct Simulation *s);
const char *oee_downtime_name(DowntimeReason r);

void oee_reset(Oee *o);
void oee_step(struct Simulation *s, float dt); /* after the station states are updated */

/* Reports. window = true for the rolling 10 minutes. */
OeeAccum oee_station_accum(const struct Simulation *s, int station, bool window);
OeeAccum oee_line_accum(const struct Simulation *s, bool window);
OeeFigures oee_station(const struct Simulation *s, int station, bool window);
OeeFigures oee_line(const struct Simulation *s, bool window);
float oee_mtbf(const struct Simulation *s, int station); /* s, negative without failures */
float oee_mttr(const struct Simulation *s, int station); /* s, negative without failures */

#endif
