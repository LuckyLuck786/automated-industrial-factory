/*
 * maintenance.c - predictive maintenance: wear, condition sensors, trend fit,
 * remaining useful life and work orders. See include/maintenance.h.
 */
#include "maintenance.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

#include "simulation.h"

_Static_assert(MAINT_ROBOTS == ROBOT_COUNT, "MAINT_ROBOTS must match ROBOT_COUNT");

/* ---- thresholds and timing ---- */
#define MAINT_RUL_HORIZON 240.0f     /* s: raise a work order below this RUL */
#define MAINT_FORCE_RUL 45.0f        /* s: start an open order even if the asset is busy */
#define MAINT_PLANNED_DURATION 8.0f  /* s of MAINTENANCE state for a planned service */
#define MAINT_REPAIR_DURATION 45.0f  /* s of FAULT state after a breakdown */
#define MAINT_MIN_FIT_SAMPLES 20     /* samples before the trend is trusted */
#define MAINT_NOISE_TERMS 3          /* uniform draws summed for near-Gaussian noise */
#define MAINT_RESIDUAL_WEAR 0.0f     /* wear after a service */

/* ---- sensors ---- */
#define AMBIENT_C 24.0f
#define BEARING_CAPACITY 1800.0f    /* J/K */
#define BEARING_CONDUCTANCE 15.0f   /* W/K: time constant C/h = 120 s */
#define WEAR_FRICTION_GAIN 0.6f     /* heat input grows with wear */
#define SPINDLE_RATED_RPM 8000.0f   /* CNC spindle at full load */
#define ROBOT_RATED_JOINT_SPEED 3.0f /* rad/s summed over joints = full load */
#define PUSHER_STROKE_DETECT 0.05f  /* m of pusher travel that counts as a stroke */
#define PUSHER_RATED_SPEED 1.0f     /* m/s = full load */

/* ISO 10816-1: class I small machines (up to 15 kW), class II medium (15-75 kW). */
static const IsoZones ISO_CLASS_I = {0.71f, 1.8f, 4.5f};
static const IsoZones ISO_CLASS_II = {1.12f, 2.8f, 7.1f};

typedef struct {
    const char *name;
    int station;
    const IsoZones *zones;
    float base_vibration;   /* mm/s RMS of a new asset */
    float noise_sigma;      /* mm/s */
    float life;             /* load units from new to failure */
    float initial_wear;     /* condition at the start of the shift */
    float heat_power;       /* W at full load */
} AssetSpec;

/* Load units: spindle seconds at rated speed, robot joint radians, belt
 * seconds, pusher strokes. Initial wear values put one asset (the spindle)
 * close to its service interval so a 15 minute shift shows one service. */
static const AssetSpec SPECS[ASSET_COUNT] = {
    {"CNC spindle", STATION_CNC, &ISO_CLASS_II, 0.9f, 0.05f, 420.0f, 0.55f, 420.0f},
    {"Robot 01 drives", STATION_ROBOT01, &ISO_CLASS_I, 0.45f, 0.03f, 9000.0f, 0.22f, 300.0f},
    {"Robot 02 drives", STATION_ROBOT02, &ISO_CLASS_I, 0.45f, 0.03f, 9000.0f, 0.30f, 300.0f},
    {"C1 infeed drive", STATION_CONVEYORS, &ISO_CLASS_I, 0.40f, 0.03f, 7200.0f, 0.18f, 210.0f},
    {"C2 transfer drive", STATION_CONVEYORS, &ISO_CLASS_I, 0.40f, 0.03f, 7200.0f, 0.12f, 210.0f},
    {"C3/C4 outfeed drive", STATION_CONVEYORS, &ISO_CLASS_I, 0.40f, 0.03f, 7200.0f, 0.25f, 240.0f},
    {"Sorter pusher", STATION_SORTER, &ISO_CLASS_I, 0.50f, 0.03f, 400.0f, 0.20f, 180.0f},
};

static const char *ZONE_NAMES[] = {"A", "B", "C", "D"};
static const char *ORDER_NAMES[] = {"OPEN", "IN PROGRESS", "DONE"};

const char *maint_asset_name(AssetId a) { return (a >= 0 && a < ASSET_COUNT) ? SPECS[a].name : "?"; }
int maint_asset_station(AssetId a) { return (a >= 0 && a < ASSET_COUNT) ? SPECS[a].station : -1; }
const IsoZones *maint_asset_zones(AssetId a) { return SPECS[a].zones; }
const char *maint_zone_name(VibrationZone z) { return ZONE_NAMES[z]; }
const char *maint_order_status_name(OrderStatus s) { return ORDER_NAMES[s]; }

/* ------------------------------------------------------------------ */
/* Pure models                                                          */
/* ------------------------------------------------------------------ */

LinearFit maint_fit_line(const float *t, const float *v, int n)
{
    LinearFit f = {0.0, 0.0, false};
    if (n < 2) return f;
    double tm = 0.0, vm = 0.0;
    for (int i = 0; i < n; ++i) { tm += t[i]; vm += v[i]; }
    tm /= n;
    vm /= n;
    double sxx = 0.0, sxy = 0.0;
    for (int i = 0; i < n; ++i) {
        double dt = t[i] - tm;
        sxx += dt * dt;
        sxy += dt * (v[i] - vm);
    }
    if (sxx <= 0.0) return f;
    f.slope = sxy / sxx;
    f.intercept = vm - f.slope * tm;
    f.valid = true;
    return f;
}

float maint_rul(LinearFit fit, double now, float limit)
{
    if (!fit.valid) return MAINT_RUL_INFINITE;
    double v_now = fit.intercept + fit.slope * now;
    if (v_now >= limit) return 0.0f;
    if (fit.slope <= 0.0) return MAINT_RUL_INFINITE;
    double rul = (limit - v_now) / fit.slope;
    return rul > MAINT_RUL_INFINITE ? MAINT_RUL_INFINITE : (float)rul;
}

/* C dT/dt = P - h (T - T_amb), integrated exactly over dt (stable for any dt). */
float maint_thermal_step(float temp, float ambient, float heat_in, float capacity, float conductance, float dt)
{
    float steady = ambient + heat_in / conductance;
    float decay = expf(-dt * conductance / capacity);
    return steady + (temp - steady) * decay;
}

VibrationZone maint_zone(const IsoZones *z, float v)
{
    if (v < z->ab) return VIB_ZONE_A;
    if (v < z->bc) return VIB_ZONE_B;
    if (v < z->cd) return VIB_ZONE_C;
    return VIB_ZONE_D;
}

/* Wear 1 reaches the zone C/D boundary: v = base + (cd - base) * wear^2. */
float maint_vibration_model(AssetId a, float wear)
{
    const AssetSpec *sp = &SPECS[a];
    return sp->base_vibration + (sp->zones->cd - sp->base_vibration) * wear * wear;
}

/* ------------------------------------------------------------------ */
/* Simulation coupling                                                  */
/* ------------------------------------------------------------------ */

static float noise(Simulation *s)
{
    float sum = 0.0f;
    for (int i = 0; i < MAINT_NOISE_TERMS; ++i) sum += sim_random(s);
    /* Irwin-Hall: mean n/2, variance n/12 -> scaled to unit variance. */
    return (sum - 0.5f * MAINT_NOISE_TERMS) / sqrtf((float)MAINT_NOISE_TERMS / 12.0f);
}

static void clear_samples(AssetHealth *h)
{
    h->sample_head = h->sample_count = 0;
    h->fit.valid = false;
    h->rul = MAINT_RUL_INFINITE;
}

static void conveyor_members(AssetId a, int out[CONV_COUNT], int *n)
{
    *n = 0;
    if (a == ASSET_CONV_INFEED) out[(*n)++] = CONV_C1;
    else if (a == ASSET_CONV_TRANSFER) out[(*n)++] = CONV_C2;
    else if (a == ASSET_CONV_OUTFEED) { out[(*n)++] = CONV_C3; out[(*n)++] = CONV_CV; out[(*n)++] = CONV_C4; }
}

static void set_conveyors_running(Simulation *s, AssetId a, bool running)
{
    int m[CONV_COUNT], n;
    conveyor_members(a, m, &n);
    for (int i = 0; i < n; ++i) s->conveyors[m[i]].running = running;
}

void maint_reset(Simulation *s)
{
    Maintenance *m = &s->twin.maint;
    memset(m, 0, sizeof(*m));
    m->auto_dispatch = true;
    for (int a = 0; a < ASSET_COUNT; ++a) {
        AssetHealth *h = &m->asset[a];
        h->wear = SPECS[a].initial_wear;
        h->load = h->wear * SPECS[a].life;
        h->vibration = maint_vibration_model((AssetId)a, h->wear);
        h->temperature = AMBIENT_C;
        h->order = -1;
        clear_samples(h);
    }
    for (int r = 0; r < MAINT_ROBOTS; ++r) memcpy(m->prev_q[r], s->robots[r].q, sizeof(m->prev_q[r]));
}

static bool asset_halted(const Maintenance *m, AssetId a) { return m->asset[a].mode != ASSET_RUNNING; }

bool maint_station_halted(const Simulation *s, int station)
{
    const Maintenance *m = &s->twin.maint;
    for (int a = 0; a < ASSET_COUNT; ++a)
        if (SPECS[a].station == station && asset_halted(m, (AssetId)a)) return true;
    return false;
}

/* The asset may be stopped without interrupting a part in progress. */
static bool asset_idle(const Simulation *s, AssetId a)
{
    switch (a) {
    case ASSET_CNC_SPINDLE: return s->station[STATION_CNC].state == MACHINE_IDLE;
    case ASSET_ROBOT01:
    case ASSET_ROBOT02: {
        int r = a == ASSET_ROBOT01 ? ROBOT_01 : ROBOT_02;
        return s->robot_task[r] == TASK_NONE && !s->robot_holding[r] && robot_is_idle(&s->robots[r]);
    }
    case ASSET_PUSHER: return s->station[STATION_SORTER].state == MACHINE_IDLE;
    default: {
        int mem[CONV_COUNT], n;
        conveyor_members(a, mem, &n);
        for (int i = 0; i < n; ++i)
            if (sim_conveyor_count(s, (ConveyorId)mem[i]) > 0) return false;
        return true;
    }
    }
}

static WorkOrder *order_by_id(Maintenance *m, int id)
{
    if (id < 1 || id > m->order_count || id <= m->order_count - MAINT_MAX_ORDERS) return NULL;
    return &m->orders[(id - 1) % MAINT_MAX_ORDERS];
}

const WorkOrder *maint_order(const Simulation *s, int id)
{
    return order_by_id((Maintenance *)&s->twin.maint, id);
}

static int raise_order(Simulation *s, AssetId a, OrderKind kind)
{
    Maintenance *m = &s->twin.maint;
    int id = ++m->order_count;
    WorkOrder *o = &m->orders[(id - 1) % MAINT_MAX_ORDERS];
    memset(o, 0, sizeof(*o));
    o->id = id;
    o->asset = a;
    o->kind = kind;
    o->status = ORDER_OPEN;
    o->raised = s->time;
    o->rul_at_raise = m->asset[a].rul;
    m->asset[a].order = id;
    /* Send the technician to the asset (feature 2, when the layout has one). */
    if (s->workers.count > 0) o->technician_called = workers_dispatch_technician(&s->workers, SPECS[a].station);
    return id;
}

int maint_next_order(const Simulation *s)
{
    const Maintenance *m = &s->twin.maint;
    int first = m->order_count - MAINT_MAX_ORDERS + 1;
    for (int id = first < 1 ? 1 : first; id <= m->order_count; ++id)
        if (m->orders[(id - 1) % MAINT_MAX_ORDERS].status == ORDER_OPEN) return id;
    return -1;
}

bool maint_start_order(Simulation *s, int id)
{
    Maintenance *m = &s->twin.maint;
    WorkOrder *o = order_by_id(m, id);
    if (!o || o->status != ORDER_OPEN) {
        fprintf(stderr, "[maint] work order %d is not open\n", id);
        return false;
    }
    AssetHealth *h = &m->asset[o->asset];
    if (h->mode == ASSET_RUNNING && !asset_idle(s, o->asset) && h->rul > MAINT_FORCE_RUL) return false;
    o->status = ORDER_IN_PROGRESS;
    o->started = s->time;
    if (h->mode == ASSET_RUNNING) {
        h->mode = ASSET_IN_MAINTENANCE;
        h->mode_timer = MAINT_PLANNED_DURATION;
    }
    set_conveyors_running(s, o->asset, false);
    sim_log(s, EVENT_INFO, "WO-%04d started: %s service", o->id, SPECS[o->asset].name);
    return true;
}

bool maint_complete_order(Simulation *s, int id)
{
    Maintenance *m = &s->twin.maint;
    WorkOrder *o = order_by_id(m, id);
    if (!o || o->status != ORDER_IN_PROGRESS) {
        fprintf(stderr, "[maint] work order %d is not in progress\n", id);
        return false;
    }
    AssetHealth *h = &m->asset[o->asset];
    o->status = ORDER_DONE;
    o->finished = s->time;
    if (h->mode == ASSET_BROKEN) h->breakdowns++;
    else h->services++;
    h->mode = ASSET_RUNNING;
    h->mode_timer = 0.0f;
    h->order = -1;
    h->wear = MAINT_RESIDUAL_WEAR;
    h->load = 0.0f;
    clear_samples(h);
    set_conveyors_running(s, o->asset, true);
    sim_log(s, EVENT_INFO, "WO-%04d done: %s back in service", o->id, SPECS[o->asset].name);
    return true;
}

Vec3 maint_asset_position(const Simulation *s, AssetId a)
{
    const FactoryLayout *L = &s->layout;
    switch (a) {
    case ASSET_CNC_SPINDLE: return L->cnc_fixture;
    case ASSET_ROBOT01: return s->robots[ROBOT_01].base_position;
    case ASSET_ROBOT02: return s->robots[ROBOT_02].base_position;
    case ASSET_PUSHER: return L->pusher_rest;
    default: {
        int mem[CONV_COUNT], n;
        conveyor_members(a, mem, &n);
        const Conveyor *c = &s->conveyors[mem[0]];
        return conveyor_point(c, 0.5f * c->length);
    }
    }
}

/* Load added this step (load units) and the current load ratio 0..1. */
static float asset_load(Simulation *s, AssetId a, float dt, float *ratio)
{
    Maintenance *m = &s->twin.maint;
    switch (a) {
    case ASSET_CNC_SPINDLE: {
        float f = s->anim.cnc_spindle_rpm / SPINDLE_RATED_RPM;
        *ratio = f;
        return f * dt;
    }
    case ASSET_ROBOT01:
    case ASSET_ROBOT02: {
        int r = a == ASSET_ROBOT01 ? ROBOT_01 : ROBOT_02;
        float travel = 0.0f;
        for (int j = 0; j < KIN_DOF; ++j) {
            travel += fabsf(s->robots[r].q[j] - m->prev_q[r][j]);
            m->prev_q[r][j] = s->robots[r].q[j];
        }
        *ratio = fminf(1.0f, travel / (dt * ROBOT_RATED_JOINT_SPEED));
        return travel;
    }
    case ASSET_PUSHER: {
        float p = s->anim.pusher_offset;
        float strokes = (p > PUSHER_STROKE_DETECT && m->prev_pusher <= PUSHER_STROKE_DETECT) ? 1.0f : 0.0f;
        *ratio = fminf(1.0f, fabsf(p - m->prev_pusher) / (dt * PUSHER_RATED_SPEED));
        m->prev_pusher = p;
        return strokes;
    }
    default: {
        int mem[CONV_COUNT], n;
        conveyor_members(a, mem, &n);
        bool running = s->conveyors[mem[0]].running;
        *ratio = running ? 1.0f : 0.0f;
        return running ? dt : 0.0f;
    }
    }
}

static void sample_sensor(Simulation *s, AssetId a)
{
    AssetHealth *h = &s->twin.maint.asset[a];
    h->vibration = fmaxf(0.0f, maint_vibration_model(a, h->wear) + SPECS[a].noise_sigma * noise(s));
    h->samples[h->sample_head] = h->vibration;
    h->sample_time[h->sample_head] = (float)s->time;
    h->sample_head = (h->sample_head + 1) % MAINT_HISTORY;
    if (h->sample_count < MAINT_HISTORY) h->sample_count++;

    int n = h->sample_count < MAINT_FIT_WINDOW ? h->sample_count : MAINT_FIT_WINDOW;
    float t[MAINT_FIT_WINDOW], v[MAINT_FIT_WINDOW];
    for (int i = 0; i < n; ++i) {
        int k = (h->sample_head - n + i + MAINT_HISTORY) % MAINT_HISTORY;
        t[i] = h->sample_time[k];
        v[i] = h->samples[k];
    }
    if (n >= MAINT_MIN_FIT_SAMPLES) {
        h->fit = maint_fit_line(t, v, n);
        h->rul = maint_rul(h->fit, s->time, SPECS[a].zones->cd);
    } else {
        h->fit.valid = false;
        h->rul = MAINT_RUL_INFINITE;
    }
}

void maint_step(Simulation *s, float dt)
{
    Maintenance *m = &s->twin.maint;
    bool sample = false;
    m->sample_timer += dt;
    if (m->sample_timer >= MAINT_SAMPLE_PERIOD) {
        m->sample_timer -= MAINT_SAMPLE_PERIOD;
        sample = true;
    }
    for (int i = 0; i < ASSET_COUNT; ++i) {
        AssetId a = (AssetId)i;
        AssetHealth *h = &m->asset[a];
        float ratio = 0.0f;
        float load = asset_load(s, a, dt, &ratio);
        if (h->mode != ASSET_RUNNING) { load = 0.0f; ratio = 0.0f; }
        h->inst_load = ratio;
        h->load += load;
        h->wear = fminf(1.0f, h->load / SPECS[a].life);
        float heat = SPECS[a].heat_power * ratio * (1.0f + WEAR_FRICTION_GAIN * h->wear);
        h->temperature = maint_thermal_step(h->temperature, AMBIENT_C, heat, BEARING_CAPACITY, BEARING_CONDUCTANCE, dt);
        if (sample && h->mode == ASSET_RUNNING) sample_sensor(s, a);

        switch (h->mode) {
        case ASSET_RUNNING:
            if (h->wear >= 1.0f) {
                WorkOrder *o = order_by_id(m, h->order);
                if (!o || o->status == ORDER_DONE) o = order_by_id(m, raise_order(s, a, ORDER_BREAKDOWN));
                o->kind = ORDER_BREAKDOWN;
                o->status = ORDER_IN_PROGRESS;
                o->started = s->time;
                h->mode = ASSET_BROKEN;
                h->mode_timer = MAINT_REPAIR_DURATION;
                set_conveyors_running(s, a, false);
                sim_log(s, EVENT_ALARM, "%s breakdown: vibration %.1f mm/s, WO-%04d repair", SPECS[a].name,
                        h->vibration, o->id);
            } else if (h->order < 0 && h->rul < MAINT_RUL_HORIZON) {
                int id = raise_order(s, a, ORDER_PLANNED);
                sim_log(s, EVENT_WARNING, "WO-%04d raised: %s RUL %.0f s (%.2f mm/s)", id, SPECS[a].name, h->rul,
                        h->vibration);
            } else if (h->order > 0 && m->auto_dispatch) {
                const WorkOrder *o = order_by_id(m, h->order);
                if (o && o->status == ORDER_OPEN) maint_start_order(s, h->order);
            }
            break;
        case ASSET_IN_MAINTENANCE:
        case ASSET_BROKEN:
            h->mode_timer -= dt;
            if (h->mode_timer <= 0.0f && (m->auto_dispatch || h->mode == ASSET_BROKEN)) maint_complete_order(s, h->order);
            break;
        }
    }
}

void maint_apply_status(Simulation *s)
{
    const Maintenance *m = &s->twin.maint;
    for (int a = 0; a < ASSET_COUNT; ++a) {
        const AssetHealth *h = &m->asset[a];
        if (h->mode == ASSET_RUNNING) continue;
        StationStatus *st = &s->station[SPECS[a].station];
        if (h->mode == ASSET_BROKEN) {
            st->state = MACHINE_FAULT;
            snprintf(st->detail, sizeof(st->detail), "Breakdown: %s, repair %.0f s", SPECS[a].name, h->mode_timer);
        } else if (st->state != MACHINE_FAULT) {
            st->state = MACHINE_MAINTENANCE;
            snprintf(st->detail, sizeof(st->detail), "Service: %s, %.0f s left", SPECS[a].name, h->mode_timer);
        }
    }
}
