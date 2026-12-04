/*
 * videowall_layout.c - pure layout logic of the video wall and andon board (feature 12).
 */
#include "videowall_layout.h"

#include <float.h>

#define MIMIC_MIN_EXTENT 1e-3f /* metres: a degenerate axis is centred, not divided by zero */

void vw_schedule_init(VwSchedule *s, float rate_hz)
{
    s->period = rate_hz > 0.0f ? 1.0 / (double)rate_hz : 0.0;
    s->next = 0.0;
    s->started = false;
}

bool vw_schedule_due(VwSchedule *s, double now)
{
    if (s->started && now < s->next) return false;
    /* Keep a steady cadence; after a stall restart from now instead of catching up. */
    s->next = s->started ? s->next + s->period : now + s->period;
    if (s->next <= now) s->next = now + s->period;
    s->started = true;
    return true;
}

AndonState andon_state(MachineState machine, SimRunState run)
{
    if (run == SIM_ESTOP) return ANDON_FAULT;
    if (run != SIM_RUNNING) return ANDON_STOPPED;
    switch (machine) {
    case MACHINE_WORKING: return ANDON_RUNNING;
    case MACHINE_FAULT: return ANDON_FAULT;
    case MACHINE_STOPPED: return ANDON_STOPPED;
    case MACHINE_IDLE:
    case MACHINE_WAITING:
    case MACHINE_SETUP: /* feature 08: changeover, the station is not producing */
    default: return ANDON_WAITING;
    }
}

const char *andon_state_name(AndonState state)
{
    static const char *names[ANDON_STATE_COUNT] = {"RUNNING", "WAITING", "FAULT", "STOPPED"};
    return (state >= 0 && state < ANDON_STATE_COUNT) ? names[state] : "?";
}

MimicMap mimic_fit(const Vec3 *pts, int n, float rx, float ry, float rw, float rh, float margin)
{
    float x0 = FLT_MAX, z0 = FLT_MAX, x1 = -FLT_MAX, z1 = -FLT_MAX;
    for (int i = 0; i < n; ++i) {
        if (pts[i].x < x0) x0 = pts[i].x;
        if (pts[i].x > x1) x1 = pts[i].x;
        if (pts[i].z < z0) z0 = pts[i].z;
        if (pts[i].z > z1) z1 = pts[i].z;
    }
    MimicMap m;
    float w = rw - 2.0f * margin, h = rh - 2.0f * margin;
    float ex = x1 - x0, ez = z1 - z0;
    m.min_x = x0;
    m.min_z = z0;
    m.sx = ex > MIMIC_MIN_EXTENT ? w / ex : 0.0f;
    m.sz = ez > MIMIC_MIN_EXTENT ? h / ez : 0.0f;
    m.ox = rx + margin + (m.sx == 0.0f ? w * 0.5f : 0.0f);
    m.oy = ry + margin + (m.sz == 0.0f ? h * 0.5f : 0.0f);
    return m;
}

void mimic_map_point(const MimicMap *m, Vec3 p, float *x, float *y)
{
    *x = m->ox + (p.x - m->min_x) * m->sx;
    *y = m->oy + (p.z - m->min_z) * m->sz;
}

void mimic_station_points(const FactoryLayout *L, Vec3 out[STATION_COUNT])
{
    out[STATION_RAW_STORAGE] = L->conveyor_start[CONV_C1];
    out[STATION_ROBOT01] = mat4_get_translation(L->robot_base[ROBOT_01]);
    out[STATION_CNC] = L->cnc_fixture;
    out[STATION_ROBOT02] = mat4_get_translation(L->robot_base[ROBOT_02]);
    out[STATION_ASSEMBLY] = L->asm_fixture;
    out[STATION_INSPECTION] = L->inspect_point;
    out[STATION_SORTER] = L->sorter_point;
    out[STATION_PACKAGING] = L->package_point;
    out[STATION_PALLETIZER] = L->pallet_origin;
    out[STATION_CONVEYORS] = L->conveyor_start[CONV_C2];
}

float vw_first_pass_yield(const SimCounters *c)
{
    int inspected = c->passed + c->failed;
    return inspected > 0 ? (float)c->passed / (float)inspected : -1.0f;
}

float vw_station_cycle_time(const StationStatus *st)
{
    return st->cycles > 0 ? (float)(st->busy_time / (double)st->cycles) : 0.0f;
}

int vw_throughput_series(const SimCounters *c, int out[SIM_THROUGHPUT_BINS])
{
    int peak = 0;
    for (int i = 0; i < SIM_THROUGHPUT_BINS; ++i) {
        out[i] = c->throughput[(c->throughput_head + 1 + i) % SIM_THROUGHPUT_BINS];
        if (out[i] > peak) peak = out[i];
    }
    return peak;
}
