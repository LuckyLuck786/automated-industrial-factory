/*
 * oee.c - OEE bookkeeping per station and for the line. See include/oee.h.
 */
#include "oee.h"

#include <string.h>

#include "simulation.h"

_Static_assert(OEE_STATIONS == STATION_COUNT, "OEE_STATIONS must match STATION_COUNT");

#define OEE_MAX_PERFORMANCE 1.0f /* running faster than nameplate counts as 100 % */

/* Nameplate cycle times (s per counted cycle) measured on the unconstrained
 * station at commissioning settings. Raw storage and the conveyor network are
 * not cycle based (0). */
static const float IDEAL_CYCLE[OEE_STATIONS] = {
    0.0f,  /* raw storage: release point, not cycle based */
    7.0f,  /* robot 01: one pick-and-place */
    16.0f, /* CNC: robot load, door, 5 s machining, door, robot unload */
    6.0f,  /* robot 02: one pick-and-place (3 per part) */
    14.5f, /* assembly: load, cap fit, unload */
    2.9f,  /* inspection: scan 2.2 s + result 0.7 s */
    0.3f,  /* sorter: read result (pass) */
    3.0f,  /* packaging: carton 1.4 s + seal 1.6 s */
    6.4f,  /* palletiser: pick, place, return */
    0.0f,  /* conveyor network: continuous */
};

static const char *DOWN_NAMES[DOWN_REASON_COUNT] = {"Starved", "Blocked", "Fault", "Maintenance", "Emergency stop", "Setup"};

const char *oee_downtime_name(DowntimeReason r) { return (r >= 0 && r < DOWN_REASON_COUNT) ? DOWN_NAMES[r] : "?"; }

float oee_station_ideal_cycle(int station)
{
    return (station >= 0 && station < OEE_STATIONS) ? IDEAL_CYCLE[station] : 0.0f;
}

/* The line cannot run faster than its slowest station or the planned release
 * interval of raw parts. */
float oee_line_ideal_cycle(const Simulation *s)
{
    float c = s->settings.spawn_interval;
    for (int i = 0; i < OEE_STATIONS; ++i)
        if (IDEAL_CYCLE[i] > c) c = IDEAL_CYCLE[i];
    return c;
}

OeeFigures oee_compute(const OeeAccum *a, float ideal_cycle)
{
    OeeFigures f = {0.0f, 0.0f, 0.0f, 0.0f};
    if (a->planned > 0.0) f.availability = (float)(a->run / a->planned);
    if (a->run > 0.0) {
        f.performance = (float)((double)ideal_cycle * a->total / a->run);
        if (f.performance > OEE_MAX_PERFORMANCE) f.performance = OEE_MAX_PERFORMANCE;
    }
    f.quality = a->total > 0.0 ? (float)(a->good / a->total) : 1.0f;
    f.oee = f.availability * f.performance * f.quality;
    return f;
}

void oee_reset(Oee *o)
{
    memset(o, 0, sizeof(*o));
    for (int i = 0; i < OEE_STATIONS; ++i) o->prev_state[i] = MACHINE_IDLE;
}

static void add(OeeAccum *dst, const OeeAccum *src)
{
    dst->planned += src->planned;
    dst->run += src->run;
    for (int r = 0; r < DOWN_REASON_COUNT; ++r) dst->down[r] += src->down[r];
    dst->total += src->total;
    dst->good += src->good;
}

static int reason_of(MachineState st)
{
    switch (st) {
    case MACHINE_WORKING: return -1;
    case MACHINE_WAITING: return DOWN_BLOCKED;
    case MACHINE_FAULT: return DOWN_FAULT;
    case MACHINE_MAINTENANCE: return DOWN_MAINTENANCE;
    case MACHINE_STOPPED: return DOWN_ESTOP;
    case MACHINE_SETUP: return DOWN_SETUP; /* feature 08: changeover */
    default: return DOWN_STARVED;
    }
}

void oee_step(Simulation *s, float dt)
{
    Oee *o = &s->twin.oee;
    if (s->run != SIM_RUNNING && s->run != SIM_ESTOP) return; /* not planned */

    o->bucket_time += dt;
    if (o->bucket_time >= OEE_BUCKET_SECONDS) {
        o->bucket_time -= OEE_BUCKET_SECONDS;
        o->head = (o->head + 1) % OEE_WINDOW_BUCKETS;
        memset(&o->bucket[o->head], 0, sizeof(o->bucket[o->head]));
    }
    OeeSet d;
    memset(&d, 0, sizeof(d));
    bool estop = s->run == SIM_ESTOP;
    bool any_fault = false, any_maint = false;

    for (int i = 0; i < OEE_STATIONS; ++i) {
        const StationStatus *st = &s->station[i];
        OeeAccum *a = &d.station[i];
        a->planned = dt;
        int reason = estop ? DOWN_ESTOP : reason_of(st->state);
        if (reason < 0) a->run = dt;
        else a->down[reason] = dt;
        any_fault |= st->state == MACHINE_FAULT;
        any_maint |= st->state == MACHINE_MAINTENANCE;

        if (st->state == MACHINE_FAULT) {
            o->repair_time[i] += dt;
            if (o->prev_state[i] != MACHINE_FAULT) o->failures[i]++;
        }
        o->prev_state[i] = (int)st->state;

        int cycles = st->cycles - o->prev_cycles[i];
        if (cycles > 0) {
            a->total = cycles;
            a->good = cycles;
            /* Quality losses are booked where the defect is made: the CNC. */
            if (i == STATION_CNC && st->product >= 0 && s->products[st->product].defect) a->good -= 1.0;
        }
        o->prev_cycles[i] = st->cycles;
    }

    OeeAccum *L = &d.line;
    L->planned = dt;
    if (estop) L->down[DOWN_ESTOP] = dt;
    else if (any_fault) L->down[DOWN_FAULT] = dt;
    else if (any_maint) L->down[DOWN_MAINTENANCE] = dt;
    else L->run = dt;
    if (any_fault && !o->line_was_faulted) o->line_failures++;
    o->line_was_faulted = any_fault;
    int done = s->counters.completed - o->prev_completed, rej = s->counters.rejected - o->prev_rejected;
    L->total = done + rej;
    L->good = done;
    o->prev_completed = s->counters.completed;
    o->prev_rejected = s->counters.rejected;

    for (int i = 0; i < OEE_STATIONS; ++i) {
        add(&o->total.station[i], &d.station[i]);
        add(&o->bucket[o->head].station[i], &d.station[i]);
    }
    add(&o->total.line, L);
    add(&o->bucket[o->head].line, L);
}

OeeAccum oee_station_accum(const Simulation *s, int station, bool window)
{
    const Oee *o = &s->twin.oee;
    if (!window) return o->total.station[station];
    OeeAccum a;
    memset(&a, 0, sizeof(a));
    for (int b = 0; b < OEE_WINDOW_BUCKETS; ++b) add(&a, &o->bucket[b].station[station]);
    return a;
}

OeeAccum oee_line_accum(const Simulation *s, bool window)
{
    const Oee *o = &s->twin.oee;
    if (!window) return o->total.line;
    OeeAccum a;
    memset(&a, 0, sizeof(a));
    for (int b = 0; b < OEE_WINDOW_BUCKETS; ++b) add(&a, &o->bucket[b].line);
    return a;
}

OeeFigures oee_station(const Simulation *s, int station, bool window)
{
    OeeAccum a = oee_station_accum(s, station, window);
    return oee_compute(&a, oee_station_ideal_cycle(station));
}

OeeFigures oee_line(const Simulation *s, bool window)
{
    OeeAccum a = oee_line_accum(s, window);
    return oee_compute(&a, oee_line_ideal_cycle(s));
}

float oee_mtbf(const Simulation *s, int station)
{
    const Oee *o = &s->twin.oee;
    return o->failures[station] > 0 ? (float)(o->total.station[station].run / o->failures[station]) : -1.0f;
}

float oee_mttr(const Simulation *s, int station)
{
    const Oee *o = &s->twin.oee;
    return o->failures[station] > 0 ? (float)(o->repair_time[station] / o->failures[station]) : -1.0f;
}
