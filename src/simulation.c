/*
 * simulation.c - the production line: spawner, conveyors with gates, two
 * robot cells, CNC, assembly, inspection, sorting, packaging, palletising.
 *
 * Product flow and the station that owns each step:
 *   raw storage -> C1 -> Robot01 -> CNC01 -> Robot01 -> C2 -> Robot02
 *   -> assembly fixture (+ cap from feeder) -> Robot02 -> C3 -> inspection gate
 *   -> sorter gate -> (FAIL: pusher -> chute -> reject bin)
 *   -> (PASS: CV curve -> C4 -> packaging gate -> palletiser -> pallet)
 */
#include "simulation.h"

#include <math.h>
#include <stdarg.h>
#include <stdio.h>
#include <string.h>

#include "bezier.h"
#include "transformations.h"

/* ---- timing (seconds) and geometry constants ---- */
#define DOOR_TIME 1.0f
#define SCAN_TIME 2.2f
#define RESULT_TIME 0.7f
#define SORT_EVALUATE_TIME 0.3f
#define SORT_PUSH_TIME 0.65f
#define SORT_CHUTE_TIME 0.9f
#define BIN_EXCHANGE_TIME 8.0f
#define BOX_FORM_TIME 1.4f
#define SEAL_TIME 1.6f
#define CAP_REFILL_TIME 1.5f
#define PALLET_EXCHANGE_TIME 6.0f
#define DROP_S 0.42f          /* where robots set parts down on an outfeed belt */
#define SPINDLE_RPM 8000.0f
#define SPINDLE_TRAVEL 0.33f  /* spindle head plunge towards the part */

enum { CNC_EMPTY, CNC_RESERVED, CNC_LOADED, CNC_DOOR_CLOSING, CNC_MACHINING, CNC_DOOR_OPENING, CNC_DONE, CNC_UNLOADING, CNC_SETUP };
enum { ASM_EMPTY, ASM_RESERVED, ASM_LOADED, ASM_CAPPING, ASM_ASSEMBLED, ASM_UNLOADING };
enum { INSP_IDLE, INSP_SCANNING, INSP_RESULT };
enum { SORT_IDLE, SORT_EVALUATE, SORT_PUSH, SORT_CHUTE };
enum { PACK_IDLE, PACK_FORMING, PACK_SEALING };
enum {
    PAL_IDLE, PAL_MOVE_PICK, PAL_DOWN_PICK, PAL_GRIP, PAL_UP_PICK, PAL_MOVE_SLOT,
    PAL_DOWN_SLOT, PAL_RELEASE, PAL_UP_SLOT, PAL_RETURN, PAL_EXCHANGE
};
static const float PAL_TIMES[] = {0, 1.0f, 0.6f, 0.3f, 0.5f, 1.5f, 0.7f, 0.3f, 0.5f, 1.0f, PALLET_EXCHANGE_TIME};

static const char *STATION_NAMES[STATION_COUNT] = {
    "Raw Material Storage", "Robot 01 (Picking)", "CNC Machining 01", "Robot 02 (Assembly)",
    "Assembly Station", "Quality Inspection", "Automated Sorting", "Packaging", "Palletiser", "Conveyor Network",
};
static const char *RUN_NAMES[] = {"READY", "RUNNING", "PAUSED", "EMERGENCY STOP"};
static const char *MACHINE_NAMES[] = {"IDLE", "WORKING", "WAITING", "FAULT", "STOPPED", "MAINTENANCE", "SETUP"};
static const char *ALARM_NAMES[ALARM_COUNT] = {
    "Emergency stop active", "Reject bin full", "Robot 01 collision", "Robot 02 collision",
    "Robot 01 IK target unreachable", "Robot 02 IK target unreachable", "Infeed conveyor backlog",
    "Pallet exchange in progress",
};

const char *sim_station_name(StationId id) { return (id >= 0 && id < STATION_COUNT) ? STATION_NAMES[id] : "?"; }
const char *sim_run_state_name(SimRunState st) { return RUN_NAMES[st]; }
const char *sim_machine_state_name(MachineState st) { return MACHINE_NAMES[st]; }

const char *sim_alarm_name(unsigned alarm_bit)
{
    for (int i = 0; i < ALARM_COUNT; ++i)
        if (alarm_bit == (1u << i)) return ALARM_NAMES[i];
    return "?";
}

/* ------------------------------------------------------------------ */
/* Helpers                                                              */
/* ------------------------------------------------------------------ */

static float rng_float(Simulation *s)
{
    uint32_t x = s->rng; /* xorshift32 */
    x ^= x << 13;
    x ^= x >> 17;
    x ^= x << 5;
    s->rng = x;
    return (float)(x >> 8) / 16777216.0f;
}

static float clamp01(float t) { return t < 0.0f ? 0.0f : (t > 1.0f ? 1.0f : t); }

static float product_half_length(const Simulation *s, const Product *p)
{
    return 0.5f * (p->look == LOOK_BOXED ? s->layout.box_size.x : s->layout.product_size.x);
}

static float pitch(const Simulation *s)
{
    return fmaxf(s->layout.product_size.x, s->layout.box_size.x) + 0.14f;
}

static float end_stop(const Simulation *s, const Conveyor *c, const Product *p)
{
    return c->length - product_half_length(s, p) - 0.03f;
}

static float yaw_of(Mat4 m)
{
    Vec3 x = mat4_get_column3(m, 0);
    return atan2f(-x.z, x.x);
}

/* Upright pose at height y keeping the heading of m (removes any IK tilt). */
static Mat4 level_pose(Mat4 m, float y)
{
    Vec3 p = mat4_get_translation(m);
    p.y = y;
    return mat4_multiply(transform_translation_v(p), transform_rotation_y(yaw_of(m)));
}

static Mat4 pose(Vec3 p, float yaw) { return mat4_multiply(transform_translation_v(p), transform_rotation_y(yaw)); }

static OBB product_obb(const Simulation *s, const Product *p)
{
    Vec3 size = p->look == LOOK_BOXED ? s->layout.box_size : s->layout.product_size;
    return obb_from_transform(p->transform, vec3(0, size.y * 0.5f, 0), vec3_scale(size, 0.5f));
}

static const char *pid(const Product *p)
{
    static char buf[4][16];
    static int slot = 0;
    slot = (slot + 1) % 4;
    snprintf(buf[slot], sizeof(buf[slot]), "P-%04d", p->id);
    return buf[slot];
}

float sim_random(Simulation *s) { return rng_float(s); }

void sim_log(Simulation *s, EventSeverity severity, const char *fmt, ...)
{
    SimEvent *e = &s->events[s->event_head];
    e->time = s->time;
    e->severity = severity;
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(e->text, sizeof(e->text), fmt, ap);
    va_end(ap);
    s->event_head = (s->event_head + 1) % SIM_EVENT_CAPACITY;
    if (s->event_count < SIM_EVENT_CAPACITY) s->event_count++;
}

const SimEvent *sim_event(const Simulation *s, int newest_index)
{
    if (newest_index < 0 || newest_index >= s->event_count) return NULL;
    int i = (s->event_head - 1 - newest_index + SIM_EVENT_CAPACITY * 2) % SIM_EVENT_CAPACITY;
    return &s->events[i];
}

static int alloc_product(Simulation *s)
{
    for (int i = 0; i < SIM_MAX_PRODUCTS; ++i)
        if (!s->products[i].active) return i;
    return -1;
}

int sim_conveyor_count(const Simulation *s, ConveyorId c)
{
    int n = 0;
    for (int i = 0; i < SIM_MAX_PRODUCTS; ++i) {
        const Product *p = &s->products[i];
        if (p->active && p->holder == HOLDER_CONVEYOR && p->holder_index == (int)c) n++;
    }
    return n;
}

/* Product waiting at the end stop of a conveyor without a downstream link. */
static int ready_at_end(const Simulation *s, ConveyorId c)
{
    for (int i = 0; i < SIM_MAX_PRODUCTS; ++i) {
        const Product *p = &s->products[i];
        if (p->active && p->holder == HOLDER_CONVEYOR && p->holder_index == (int)c &&
            p->s >= end_stop(s, &s->conveyors[c], p) - 0.002f)
            return i;
    }
    return -1;
}

static bool entry_clear(const Simulation *s, ConveyorId c, float s0)
{
    for (int i = 0; i < SIM_MAX_PRODUCTS; ++i) {
        const Product *p = &s->products[i];
        if (p->active && p->holder == HOLDER_CONVEYOR && p->holder_index == (int)c && p->s < s0 + pitch(s))
            return false;
    }
    return true;
}

/* Product held at a conveyor gate (not yet released by its station). */
static int at_gate(const Simulation *s, ConveyorId c, int gate_index)
{
    const Conveyor *cv = &s->conveyors[c];
    for (int i = 0; i < SIM_MAX_PRODUCTS; ++i) {
        const Product *p = &s->products[i];
        if (p->active && p->holder == HOLDER_CONVEYOR && p->holder_index == (int)c &&
            !(p->gates_passed & (1u << cv->gate_id[gate_index])) && p->s >= cv->gate_s[gate_index] - 1e-3f)
            return i;
    }
    return -1;
}

static void place_on_conveyor(Simulation *s, Product *p, ConveyorId c, Vec3 at)
{
    p->holder = HOLDER_CONVEYOR;
    p->holder_index = (int)c;
    p->s = conveyor_project(&s->conveyors[c], at);
    p->transform = conveyor_product_transform(&s->conveyors[c], p->s);
}

Vec3 sim_pallet_slot(const Simulation *s, int k)
{
    int layer = k / (PALLET_GRID * PALLET_GRID);
    int idx = k % (PALLET_GRID * PALLET_GRID);
    float ix = (float)(idx % PALLET_GRID) - 1.0f;
    float iz = (float)(idx / PALLET_GRID) - 1.0f;
    Vec3 b = s->layout.box_size;
    return vec3_add(s->layout.pallet_origin, vec3(ix * (b.x + 0.01f), (float)layer * b.y, iz * (b.z + 0.01f)));
}

/* ------------------------------------------------------------------ */
/* Life cycle                                                           */
/* ------------------------------------------------------------------ */

SimSettings sim_default_settings(void)
{
    SimSettings st;
    st.conveyor_speed = 0.35f;
    st.spawn_interval = 20.0f;
    st.defect_rate = 0.15f;
    st.robot_speed = 1.25f;
    st.machining_time = 5.0f;
    st.seed = 20261129u;
    return st;
}

void sim_init(Simulation *s, const FactoryLayout *layout, const SimSettings *settings)
{
    memset(s, 0, sizeof(*s));
    s->layout = *layout;
    s->settings = *settings;
    sim_reset(s);
}

void sim_apply_settings(Simulation *s)
{
    for (int c = 0; c < CONV_COUNT; ++c) s->conveyors[c].speed = s->settings.conveyor_speed;
    for (int r = 0; r < ROBOT_COUNT; ++r) s->robots[r].speed_scale = s->settings.robot_speed;
}

void sim_reset(Simulation *s)
{
    FactoryLayout layout = s->layout;
    SimSettings settings = s->settings;
    OrderPolicy dispatch = s->orders.policy; /* the dispatch choice survives Reset like the settings */
    memset(s, 0, sizeof(*s));
    s->layout = layout;
    s->settings = settings;
    s->rng = settings.seed ? settings.seed : 1u;
    s->run = SIM_READY;
    s->next_id = 1001;
    orders_reset(&s->orders, settings.seed, dispatch);

    const FactoryLayout *L = &s->layout;
    const char *names[CONV_COUNT] = {"C1", "C2", "C3", "CV", "C4"};
    for (int c = 0; c < CONV_COUNT; ++c) {
        if (c == CONV_CV) conveyor_init_curve(&s->conveyors[c], names[c], L->curve, settings.conveyor_speed);
        else conveyor_init_line(&s->conveyors[c], names[c], L->conveyor_start[c], L->conveyor_end[c], settings.conveyor_speed);
    }
    s->conveyors[CONV_C3].next = CONV_CV;
    s->conveyors[CONV_CV].next = CONV_C4;
    conveyor_add_gate(&s->conveyors[CONV_C3], GATE_INSPECT, conveyor_project(&s->conveyors[CONV_C3], L->inspect_point));
    conveyor_add_gate(&s->conveyors[CONV_C3], GATE_SORT, conveyor_project(&s->conveyors[CONV_C3], L->sorter_point));
    conveyor_add_gate(&s->conveyors[CONV_C4], GATE_PACK, conveyor_project(&s->conveyors[CONV_C4], L->package_point));

    const char *rnames[ROBOT_COUNT] = {"Robot01", "Robot02"};
    for (int r = 0; r < ROBOT_COUNT; ++r) {
        robot_init(&s->robots[r], rnames[r], &L->robot_geometry[r], L->robot_base[r], L->robot_gripper[r]);
        if (L->has_link_boxes) memcpy(s->robots[r].link_box, L->robot_link_box[r], sizeof(s->robots[r].link_box));
        s->robot_product[r] = -1;
    }
    sim_apply_settings(s);

    for (int i = 0; i < STATION_COUNT; ++i) s->station[i].product = -1;
    s->anim.cnc_door = 1.0f;
    s->anim.gantry_tcp = L->gantry_home;
    s->cap_ready = true;
    s->anim.cap_transform = transform_translation_v(L->cap_feeder);
    s->spawn_timer = settings.spawn_interval - 1.0f;

    Vec3 d = vec3_sub(L->reject_chute, L->sorter_point);
    d.y = 0.0f;
    s->push_dir = vec3_normalize(d);
    float plate_to_part = vec3_dot(vec3_sub(L->sorter_point, L->pusher_rest), s->push_dir);
    s->push_gap = plate_to_part - 0.5f * L->product_size.z - 0.0125f;
    s->push_stroke = s->push_gap + vec3_length(d);

    s->counters.throughput_head = 0;
    workers_reset(&s->workers, &L->workers);
    asrs_init(&s->asrs, &L->asrs);
    energy_reset(&s->energy);
    if (!heatmap_init(&s->heatmap, L->hall.min.x, L->hall.min.z, L->hall.max.x, L->hall.max.z, HEATMAP_CELL_M))
        sim_log(s, EVENT_WARNING, "Heat map disabled: layout hall extent missing or too large");
    welding_reset(&s->welding, &L->welding, false);
    oee_reset(&s->twin.oee);
    maint_reset(s);
    if (!overhead_init(&s->overhead, &L->overhead)) sim_log(s, EVENT_ALARM, "Overhead conveyor layout invalid");
    /* Welding hands finished frames to the overhead conveyor when both exist. */
    if (L->welding.present && L->overhead.segment_count > 0) {
        welding_set_external_pickup(&s->welding, true);
        s->overhead.auto_feed = false;
    }
    sim_log(s, EVENT_INFO, "System reset: seed %u, conveyor %.2f m/s", settings.seed, settings.conveyor_speed);
    const float agv_battery[AGV_COUNT] = AGV_INITIAL_BATTERY;
    if (!agv_fleet_reset(&s->agv, &L->agv_map, agv_battery)) sim_log(s, EVENT_ALARM, "AGV fleet disabled: invalid roadmap");
    LoaderLayout loader = L->loader;
    loader.present = loader.present && s->agv.active && L->asrs.present; /* totes come from the AS/RS by AGV */
    loader_reset(&s->loader, &loader);
    if (loader.present) {
        s->asrs.external_pickup = true;
        agv_manage_stand(&s->agv, LOADER_TOTE_CASTINGS);
        agv_set_raw_source_point(&s->agv, L->asrs.out_end);
    }
}

static void update_alarms(Simulation *s);

void sim_command(Simulation *s, SimCommand cmd)
{
    switch (cmd) {
    case SIM_CMD_START:
        if (s->run == SIM_READY || s->run == SIM_PAUSED) {
            s->run = SIM_RUNNING;
            sim_log(s, EVENT_INFO, "Production started");
        }
        break;
    case SIM_CMD_PAUSE:
        if (s->run == SIM_RUNNING) {
            s->run = SIM_PAUSED;
            sim_log(s, EVENT_INFO, "Production paused");
        }
        break;
    case SIM_CMD_RESUME:
        if (s->run == SIM_PAUSED) {
            s->run = SIM_RUNNING;
            sim_log(s, EVENT_INFO, "Production resumed");
        }
        break;
    case SIM_CMD_TOGGLE:
        if (s->run == SIM_RUNNING) sim_command(s, SIM_CMD_PAUSE);
        else if (s->run == SIM_READY || s->run == SIM_PAUSED) sim_command(s, SIM_CMD_START);
        break;
    case SIM_CMD_RESET:
        sim_reset(s);
        break;
    case SIM_CMD_ESTOP:
        if (s->run != SIM_ESTOP) {
            s->run = SIM_ESTOP;
            sim_log(s, EVENT_ALARM, "EMERGENCY STOP pressed: all drives halted");
        }
        break;
    case SIM_CMD_ESTOP_RELEASE:
        if (s->run == SIM_ESTOP) {
            s->run = SIM_PAUSED;
            sim_log(s, EVENT_WARNING, "Emergency stop released: press Resume to continue");
        }
        break;
    }
    update_alarms(s);
}

/* ------------------------------------------------------------------ */
/* Spawner and conveyors                                                */
/* ------------------------------------------------------------------ */

/* True when the next raw part may start its way onto C1. */
static bool release_due(const Simulation *s)
{
    if (s->spawn_timer < s->settings.spawn_interval) return false;
    if (sim_conveyor_count(s, CONV_C1) >= INFEED_MAX_QUEUE) return false;
    return entry_clear(s, CONV_C1, 0.5f * s->layout.product_size.x + 0.05f);
}

/* Creates the raw part of the next scheduled order; -1 if no order needs one. */
static int release_product(Simulation *s)
{
    int order = orders_next_release(&s->orders);
    if (order < 0) return -1;
    int i = alloc_product(s);
    if (i < 0) return -1;
    Product *p = &s->products[i];
    int id = s->next_id++;
    const Variant *v = variant_get(s->orders.book[order].variant);
    product_init(p, id, v->housing, s->time);
    orders_on_release(&s->orders, order, i, s->time);
    s->counters.spawned++;
    s->spawn_timer = 0.0f;
    sim_log(s, EVENT_INFO, "%s %s for order %d released from raw storage", pid(p), v->sku, s->orders.book[order].id);
    return i;
}

static void put_on_infeed(Simulation *s, int i)
{
    Product *p = &s->products[i];
    p->holder = HOLDER_CONVEYOR;
    p->holder_index = CONV_C1;
    p->s = 0.5f * s->layout.product_size.x + 0.05f;
    p->transform = conveyor_product_transform(&s->conveyors[CONV_C1], p->s);
}

/* Without a loader (unit-test fixtures) parts appear at the start of C1. */
static void update_spawner(Simulation *s, float dt)
{
    s->spawn_timer += dt;
    if (s->loader.layout.present || !release_due(s)) return;
    int i = release_product(s);
    if (i < 0) return;
    put_on_infeed(s, i);
    agv_request_raw_run(&s->agv);
}

/* ------------------------------------------------------------------ */
/* Infeed loader: tote on the drop stand -> C1                          */
/* ------------------------------------------------------------------ */

#define EMPTY_TOTE_NEST 0.17f /* height added by each nested empty tote */

static Vec3 casting_top(const Simulation *s, const AgvLoadItem *tote, int k)
{
    Vec3 p = mat4_get_translation(agv_casting_pose(tote, k, s->layout.product_size));
    p.y += s->loader.layout.casting_top;
    return p;
}

static Vec3 tote_floor(const AgvLoadItem *tote)
{
    Vec3 p = mat4_get_translation(tote->pose);
    p.y += AGV_BIN_FLOOR;
    return p;
}

static void loader_next(Simulation *s)
{
    InfeedLoader *l = &s->loader;
    if (l->stand_item < 0 && s->agv.drop_bin >= 0) {
        l->stand_item = s->agv.drop_bin;
        l->castings = s->agv.bins[l->stand_item].castings;
        l->requested = false;
    }
    if (l->stand_item < 0) {
        l->phase = LOADER_WAIT_TOTE;
        return;
    }
    const AgvLoadItem *tote = &s->agv.bins[l->stand_item];
    if (l->castings > 0)
        loader_move(l, LOADER_TO_PART, casting_top(s, tote, l->castings - 1), LOADER_EMPTY_MOVE_TIME, 0.0f);
    else if (l->stack_count < LOADER_STACK_MAX)
        loader_move(l, LOADER_TO_TOTE, tote_floor(tote), LOADER_EMPTY_MOVE_TIME, 0.0f);
    else
        l->phase = LOADER_WAIT_TOTE; /* stack full: wait until it is collected */
}

static void order_next_tote(Simulation *s)
{
    InfeedLoader *l = &s->loader;
    if (l->requested || l->castings > LOADER_REORDER_AT) return;
    l->requested = true;
    asrs_request_retrieval(&s->asrs);
    agv_request_raw_run(&s->agv);
}

static void update_loader(Simulation *s, float dt)
{
    InfeedLoader *l = &s->loader;
    if (!l->layout.present) return;
    if (l->stack_count == LOADER_STACK_MAX && (l->stack_timer += dt) >= LOADER_CLEAR_TIME) {
        for (int i = 0; i < l->stack_count; ++i) agv_free_bin(&s->agv, l->stack_item[i]);
        l->stack_count = 0;
        sim_log(s, EVENT_INFO, "Empty totes collected from the infeed loader");
    }
    bool done = loader_step(l, dt);
    const Conveyor *c1 = &s->conveyors[CONV_C1];
    switch (l->phase) {
    case LOADER_WAIT_TOTE:
        if (l->stand_item >= 0 || s->agv.drop_bin >= 0) loader_next(s);
        break;
    case LOADER_TO_PART:
        if (done) l->phase = LOADER_READY;
        break;
    case LOADER_READY:
        if (!release_due(s) || (l->product = release_product(s)) < 0) break;
        l->castings--;
        s->agv.bins[l->stand_item].castings = l->castings;
        s->products[l->product].holder = HOLDER_LOADER;
        s->products[l->product].transform =
            agv_casting_pose(&s->agv.bins[l->stand_item], l->castings, s->layout.product_size);
        loader_dwell(l, LOADER_GRIP_PART, LOADER_GRIP_TIME);
        order_next_tote(s);
        break;
    case LOADER_GRIP_PART: {
        if (!done) break;
        Vec3 to = conveyor_point(c1, 0.5f * s->layout.product_size.x + 0.05f);
        to.y += l->layout.casting_top;
        loader_move(l, LOADER_CARRY_PART, to, LOADER_PART_MOVE_TIME, c1->running ? c1->speed : 0.0f);
        break;
    }
    case LOADER_CARRY_PART: {
        /* Origin at the bottom centre: the casting hangs under the tool face. */
        Mat4 *m = &s->products[l->product].transform;
        m->m[12] = l->tool.x;
        m->m[13] = l->tool.y - l->layout.casting_top;
        m->m[14] = l->tool.z;
        if (!done) break;
        put_on_infeed(s, l->product);
        l->product = -1;
        l->parts_loaded++;
        /* Magnet off while the tool keeps pace with the belt. */
        l->from = l->tool;
        loader_dwell(l, LOADER_RELEASE_PART, 0.0f);
        break;
    }
    case LOADER_RELEASE_PART:
        loader_next(s);
        break;
    case LOADER_TO_TOTE:
        if (done) loader_dwell(l, LOADER_GRIP_TOTE, LOADER_GRIP_TIME);
        break;
    case LOADER_GRIP_TOTE: {
        if (!done) break;
        Vec3 to = l->layout.stack;
        to.y += (float)l->stack_count * EMPTY_TOTE_NEST + AGV_BIN_FLOOR;
        loader_move(l, LOADER_CARRY_TOTE, to, LOADER_TOTE_MOVE_TIME, 0.0f);
        agv_take_stand_bin(&s->agv);
        break;
    }
    case LOADER_CARRY_TOTE: {
        Mat4 *m = &s->agv.bins[l->stand_item].pose;
        m->m[12] = l->tool.x;
        m->m[13] = l->tool.y - AGV_BIN_FLOOR;
        m->m[14] = l->tool.z;
        if (!done) break;
        l->stack_item[l->stack_count++] = l->stand_item;
        l->stack_timer = 0.0f;
        l->stand_item = -1;
        l->totes_emptied++;
        loader_dwell(l, LOADER_RELEASE_TOTE, LOADER_GRIP_TIME);
        break;
    }
    case LOADER_RELEASE_TOTE:
        if (done) loader_move(l, LOADER_TO_REST, l->layout.tool_rest, LOADER_EMPTY_MOVE_TIME, 0.0f);
        break;
    case LOADER_TO_REST:
        if (done) loader_next(s);
        break;
    }
}

static void update_conveyors(Simulation *s, float dt)
{
    static const ConveyorId order[CONV_COUNT] = {CONV_C4, CONV_CV, CONV_C3, CONV_C2, CONV_C1};
    const float gap = pitch(s);
    for (int oi = 0; oi < CONV_COUNT; ++oi) {
        ConveyorId cid = order[oi];
        Conveyor *c = &s->conveyors[cid];
        if (!c->running) continue;
        c->travel += c->speed * dt;

        /* Products on this conveyor, front (largest s) first. */
        int idx[SIM_MAX_PRODUCTS], n = 0;
        for (int i = 0; i < SIM_MAX_PRODUCTS; ++i) {
            Product *p = &s->products[i];
            if (p->active && p->holder == HOLDER_CONVEYOR && p->holder_index == (int)cid) {
                int k = n++;
                while (k > 0 && s->products[idx[k - 1]].s < p->s) { idx[k] = idx[k - 1]; --k; }
                idx[k] = i;
            }
        }

        float prev_s = 1e30f;
        for (int k = 0; k < n; ++k) {
            Product *p = &s->products[idx[k]];
            float limit = c->next >= 0 ? 1e30f : end_stop(s, c, p);
            if (k == 0 && c->next >= 0) {
                /* Keep spacing to the last product already on the next conveyor. */
                float min_next = 1e30f;
                for (int j = 0; j < SIM_MAX_PRODUCTS; ++j) {
                    Product *q = &s->products[j];
                    if (q->active && q->holder == HOLDER_CONVEYOR && q->holder_index == c->next && q->s < min_next)
                        min_next = q->s;
                }
                if (min_next < 1e29f) limit = fminf(limit, c->length + min_next - gap);
            }
            if (k > 0) limit = fminf(limit, prev_s - gap);
            for (int g = 0; g < c->gate_count; ++g)
                if (!(p->gates_passed & (1u << c->gate_id[g])) && p->s <= c->gate_s[g] + 1e-4f)
                    limit = fminf(limit, c->gate_s[g]);

            float ns = p->s + c->speed * dt;
            if (ns > limit) ns = fmaxf(p->s, limit);
            p->s = ns;
            prev_s = p->s;
            if (c->next >= 0 && p->s >= c->length) {
                p->s -= c->length;
                p->holder_index = c->next;
            }
            p->transform = conveyor_product_transform(&s->conveyors[p->holder_index], p->s);
        }
    }
}

/* ------------------------------------------------------------------ */
/* Robot cells                                                          */
/* ------------------------------------------------------------------ */

static GraspTarget grasp_product(const Simulation *s, const Product *p)
{
    GraspTarget g;
    Vec3 pos = mat4_get_translation(p->transform);
    g.position = vec3(pos.x, pos.y + 0.5f * s->layout.product_size.y, pos.z);
    g.yaw = yaw_of(p->transform);
    g.width = s->layout.product_size.z;
    return g;
}

static GraspTarget place_target(const Simulation *s, Vec3 surface, float yaw)
{
    GraspTarget g;
    g.position = vec3(surface.x, surface.y + 0.5f * s->layout.product_size.y, surface.z);
    g.yaw = yaw;
    g.width = s->layout.product_size.z;
    return g;
}

static void assign(Simulation *s, int r, RobotTask task, int product, GraspTarget pick, GraspTarget place)
{
    s->robot_task[r] = task;
    s->robot_product[r] = product;
    robot_begin_pick_place(&s->robots[r], pick, place);
}

static void schedule_robots(Simulation *s)
{
    StationStatus *cnc = &s->station[STATION_CNC];
    StationStatus *as = &s->station[STATION_ASSEMBLY];
    const Conveyor *c2 = &s->conveyors[CONV_C2], *c3 = &s->conveyors[CONV_C3];

    if (robot_is_idle(&s->robots[ROBOT_01]) && s->robot_task[ROBOT_01] == TASK_NONE &&
        !maint_station_halted(s, STATION_ROBOT01)) {
        if (cnc->phase == CNC_DONE && entry_clear(s, CONV_C2, DROP_S)) {
            Product *p = &s->products[cnc->product];
            float yaw = transform_yaw_from_direction(conveyor_direction(c2, DROP_S));
            assign(s, ROBOT_01, TASK_UNLOAD_CNC, cnc->product, grasp_product(s, p),
                   place_target(s, conveyor_point(c2, DROP_S), yaw));
            cnc->phase = CNC_UNLOADING;
        } else if (cnc->phase == CNC_EMPTY && !maint_station_halted(s, STATION_CNC)) {
            int i = ready_at_end(s, CONV_C1);
            if (i >= 0) {
                assign(s, ROBOT_01, TASK_LOAD_CNC, i, grasp_product(s, &s->products[i]),
                       place_target(s, s->layout.cnc_fixture, 0.0f));
                cnc->phase = CNC_RESERVED;
            }
        }
    }

    if (robot_is_idle(&s->robots[ROBOT_02]) && s->robot_task[ROBOT_02] == TASK_NONE &&
        !maint_station_halted(s, STATION_ROBOT02)) {
        if (as->phase == ASM_ASSEMBLED && entry_clear(s, CONV_C3, DROP_S)) {
            Product *p = &s->products[as->product];
            float yaw = transform_yaw_from_direction(conveyor_direction(c3, DROP_S));
            assign(s, ROBOT_02, TASK_UNLOAD_ASSEMBLY, as->product, grasp_product(s, p),
                   place_target(s, conveyor_point(c3, DROP_S), yaw));
            as->phase = ASM_UNLOADING;
        } else if (as->phase == ASM_LOADED && s->cap_ready) {
            /* Caps are round: grip them with the jaws east-west, away from the magazine. */
            Vec3 cs = s->layout.cap_size;
            GraspTarget pick = {vec3_add(s->layout.cap_feeder, vec3(0, cs.y * 0.5f, 0)), MATH_PI * 0.5f, cs.z};
            Vec3 top = vec3_add(mat4_get_translation(s->products[as->product].transform),
                                vec3(0, s->layout.product_size.y + cs.y * 0.5f, 0));
            GraspTarget place = {top, MATH_PI * 0.5f, cs.z};
            assign(s, ROBOT_02, TASK_FETCH_CAP, as->product, pick, place);
            as->phase = ASM_CAPPING;
        } else if (as->phase == ASM_EMPTY) {
            int i = ready_at_end(s, CONV_C2);
            if (i >= 0) {
                assign(s, ROBOT_02, TASK_LOAD_ASSEMBLY, i, grasp_product(s, &s->products[i]),
                       place_target(s, s->layout.asm_fixture, 0.0f));
                as->phase = ASM_RESERVED;
            }
        }
    }
}

static void on_grasp(Simulation *s, int r)
{
    Mat4 inv;
    mat4_inverse(s->robots[r].frames[KIN_DOF], &inv);
    RobotTask task = s->robot_task[r];
    if (task == TASK_FETCH_CAP) {
        s->cap_ready = false;
        s->cap_held = true;
        s->cap_refill_timer = CAP_REFILL_TIME;
        s->grasp_offset[r] = mat4_multiply(inv, s->anim.cap_transform);
        s->robot_holding[r] = true;
        return;
    }
    Product *p = &s->products[s->robot_product[r]];
    p->holder = HOLDER_ROBOT;
    p->holder_index = r;
    s->grasp_offset[r] = mat4_multiply(inv, p->transform);
    s->robot_holding[r] = true;
    switch (task) {
    case TASK_LOAD_CNC:
        product_transition(p, STAGE_PICKING);
        sim_log(s, EVENT_INFO, "Robot 01 picked %s from infeed C1", pid(p));
        break;
    case TASK_UNLOAD_CNC:
        s->station[STATION_CNC].product = -1;
        s->station[STATION_CNC].phase = CNC_EMPTY;
        break;
    case TASK_LOAD_ASSEMBLY:
        product_transition(p, STAGE_ASSEMBLY);
        break;
    case TASK_UNLOAD_ASSEMBLY:
        s->station[STATION_ASSEMBLY].product = -1;
        s->station[STATION_ASSEMBLY].phase = ASM_EMPTY;
        break;
    default: break;
    }
}

static void on_grasp_failed(Simulation *s, int r)
{
    sim_log(s, EVENT_ALARM, "Robot %02d grasp failed: no jaw contact detected", r + 1);
    switch (s->robot_task[r]) {
    case TASK_LOAD_CNC: s->station[STATION_CNC].phase = CNC_EMPTY; break;
    case TASK_UNLOAD_CNC: s->station[STATION_CNC].phase = CNC_DONE; break;
    case TASK_LOAD_ASSEMBLY: s->station[STATION_ASSEMBLY].phase = ASM_EMPTY; break;
    case TASK_FETCH_CAP: s->station[STATION_ASSEMBLY].phase = ASM_LOADED; break;
    case TASK_UNLOAD_ASSEMBLY: s->station[STATION_ASSEMBLY].phase = ASM_ASSEMBLED; break;
    default: break;
    }
    s->robot_task[r] = TASK_NONE;
    s->robot_holding[r] = false;
}

static void on_release(Simulation *s, int r)
{
    RobotTask task = s->robot_task[r];
    if (task == TASK_NONE || !s->robot_holding[r]) return;
    Mat4 held = mat4_multiply(s->robots[r].frames[KIN_DOF], s->grasp_offset[r]);
    s->robot_holding[r] = false;
    StationStatus *as = &s->station[STATION_ASSEMBLY];

    if (task == TASK_FETCH_CAP) {
        Product *p = &s->products[as->product];
        p->has_cap = true;
        p->look = LOOK_ASSEMBLED;
        s->cap_held = false;
        as->phase = ASM_ASSEMBLED;
        as->cycles++;
        sim_log(s, EVENT_INFO, "Robot 02 fitted cap to %s", pid(p));
        return;
    }
    Product *p = &s->products[s->robot_product[r]];
    switch (task) {
    case TASK_LOAD_CNC:
        p->holder = HOLDER_FIXTURE;
        p->transform = level_pose(held, s->layout.cnc_fixture.y);
        product_transition(p, STAGE_MACHINING);
        s->station[STATION_CNC].product = s->robot_product[r];
        s->station[STATION_CNC].phase = CNC_LOADED;
        break;
    case TASK_UNLOAD_CNC:
        place_on_conveyor(s, p, CONV_C2, mat4_get_translation(held));
        break;
    case TASK_LOAD_ASSEMBLY:
        p->holder = HOLDER_FIXTURE;
        p->transform = level_pose(held, s->layout.asm_fixture.y);
        as->product = s->robot_product[r];
        as->phase = ASM_LOADED;
        break;
    case TASK_UNLOAD_ASSEMBLY:
        place_on_conveyor(s, p, CONV_C3, mat4_get_translation(held));
        break;
    default: break;
    }
}

static void update_robots(Simulation *s, float dt)
{
    for (int r = 0; r < ROBOT_COUNT; ++r) {
        Robot *rb = &s->robots[r];
        OBB target;
        const OBB *object = NULL;
        if (rb->step == ROBOT_STEP_CLOSE) {
            if (s->robot_task[r] == TASK_FETCH_CAP) {
                Vec3 cs = s->layout.cap_size;
                target = obb_from_transform(s->anim.cap_transform, vec3(0, cs.y * 0.5f, 0), vec3_scale(cs, 0.5f));
                object = &target;
            } else if (s->robot_task[r] != TASK_NONE && s->robot_product[r] >= 0) {
                target = product_obb(s, &s->products[s->robot_product[r]]);
                object = &target;
            }
        }
        float rdt = dt * workers_speed_scale(&s->workers, r);
        if (rdt <= 0.0f) continue; /* protective stop: the robot holds its pose */
        if (maint_station_halted(s, r == 0 ? STATION_ROBOT01 : STATION_ROBOT02)) continue; /* serviced */
        unsigned ev = robot_update(rb, rdt, object, s->layout.obstacles, s->layout.obstacle_count);
        if (ev & ROBOT_EVENT_GRASPED) on_grasp(s, r);
        if (ev & ROBOT_EVENT_GRASP_FAILED) on_grasp_failed(s, r);
        if (ev & ROBOT_EVENT_RELEASED) on_release(s, r);
        if (ev & ROBOT_EVENT_TASK_DONE) s->robot_task[r] = TASK_NONE;

        if (s->robot_holding[r]) {
            Mat4 m = mat4_multiply(rb->frames[KIN_DOF], s->grasp_offset[r]);
            if (s->robot_task[r] == TASK_FETCH_CAP) s->anim.cap_transform = m;
            else s->products[s->robot_product[r]].transform = m;
        }
    }
}

/* ------------------------------------------------------------------ */
/* Machines                                                             */
/* ------------------------------------------------------------------ */

static bool robot01_clear_of_cnc(const Simulation *s)
{
    if (s->robot_task[ROBOT_01] == TASK_LOAD_CNC || s->robot_task[ROBOT_01] == TASK_UNLOAD_CNC) return false;
    Vec3 tcp = mat4_get_translation(s->robots[ROBOT_01].frames[KIN_DOF]);
    Vec3 f = s->layout.cnc_fixture;
    float dx = tcp.x - f.x, dz = tcp.z - f.z;
    return sqrtf(dx * dx + dz * dz) > 0.65f;
}

static void update_cnc(Simulation *s, float dt)
{
    StationStatus *c = &s->station[STATION_CNC];
    MachineAnimation *a = &s->anim;
    c->timer += dt;
    float target_rpm = 0.0f;
    switch (c->phase) {
    case CNC_LOADED:
        if (robot01_clear_of_cnc(s)) {
            bool change = orders_cnc_setup_begin(&s->orders, orders_part_variant(&s->orders, c->product), s->time);
            if (change) sim_log(s, EVENT_INFO, "CNC01 tool change for %s", pid(&s->products[c->product]));
            c->phase = change ? CNC_SETUP : CNC_DOOR_CLOSING;
            c->timer = 0.0f;
        }
        break;
    case CNC_SETUP:
        if (orders_cnc_setup_update(&s->orders, c->timer, s->layout.cnc_tool_pocket, &a->cnc_head_offset, s->time)) {
            c->phase = CNC_DOOR_CLOSING;
            c->timer = 0.0f;
        }
        break;
    case CNC_DOOR_CLOSING:
        a->cnc_door = 1.0f - clamp01(c->timer / DOOR_TIME);
        if (c->timer >= DOOR_TIME) {
            c->phase = CNC_MACHINING;
            c->timer = 0.0f;
            orders_gantt_begin(&s->orders, GANTT_CNC, GANTT_RUN, orders_part_variant(&s->orders, c->product), s->time);
            sim_log(s, EVENT_INFO, "CNC01 machining %s", pid(&s->products[c->product]));
        }
        break;
    case CNC_MACHINING: {
        float T = orders_machining_time(&s->orders, c->product, s->settings.machining_time);
        float t = clamp01(c->timer / T);
        float plunge = ease_smoothstep(t / 0.12f) * (1.0f - ease_smoothstep((t - 0.88f) / 0.12f));
        float u = clamp01((t - 0.12f) / 0.76f) * 2.0f * MATH_PI * 2.0f;
        a->cnc_head_offset = vec3(0.10f * sinf(u) * plunge, -SPINDLE_TRAVEL * plunge, 0.07f * sinf(u * 0.5f) * plunge);
        target_rpm = SPINDLE_RPM;
        if (c->timer >= T) {
            Product *p = &s->products[c->product];
            p->look = LOOK_MACHINED;
            p->defect = rng_float(s) < orders_defect_rate(&s->orders, c->product, s->settings.defect_rate);
            orders_gantt_end(&s->orders, GANTT_CNC, s->time);
            c->phase = CNC_DOOR_OPENING;
            c->timer = 0.0f;
            c->cycles++;
            a->cnc_head_offset = vec3(0, 0, 0);
        }
        break;
    }
    case CNC_DOOR_OPENING:
        a->cnc_door = clamp01(c->timer / DOOR_TIME);
        if (c->timer >= DOOR_TIME) c->phase = CNC_DONE;
        break;
    default: break;
    }
    /* Spindle spins up and down smoothly. */
    a->cnc_spindle_rpm += (target_rpm - a->cnc_spindle_rpm) * clamp01(dt * 2.5f);
    a->cnc_spindle_angle = fmodf(a->cnc_spindle_angle + a->cnc_spindle_rpm / 60.0f * 2.0f * MATH_PI * dt,
                                 2.0f * MATH_PI);
}

static void update_cap_feeder(Simulation *s, float dt)
{
    if (!s->cap_ready && !s->cap_held) {
        s->cap_refill_timer -= dt;
        if (s->cap_refill_timer <= 0.0f) {
            s->cap_ready = true;
            s->anim.cap_transform = transform_translation_v(s->layout.cap_feeder);
        }
    }
    orders_cap_feeder_step(s, dt);
    s->anim.cap_visible = s->cap_ready || s->cap_held;
}

static void update_inspection(Simulation *s, float dt)
{
    StationStatus *st = &s->station[STATION_INSPECTION];
    st->timer += dt;
    switch (st->phase) {
    case INSP_IDLE: {
        int i = at_gate(s, CONV_C3, 0);
        if (i >= 0) {
            product_transition(&s->products[i], STAGE_INSPECTION);
            st->product = i;
            st->phase = INSP_SCANNING;
            st->timer = 0.0f;
        }
        s->anim.scan_offset *= 0.9f;
        break;
    }
    case INSP_SCANNING:
        s->anim.scan_offset = 0.32f * sinf(2.0f * MATH_PI * st->timer / 1.1f);
        if (st->timer >= SCAN_TIME) {
            Product *p = &s->products[st->product];
            p->inspected = true;
            p->passed = !p->defect;
            s->anim.inspect_result = p->passed ? 1 : 2;
            if (p->passed) {
                s->counters.passed++;
                sim_log(s, EVENT_INFO, "Inspection PASS %s", pid(p));
            } else {
                s->counters.failed++;
                sim_log(s, EVENT_WARNING, "Inspection FAIL %s: surface defect detected", pid(p));
            }
            st->phase = INSP_RESULT;
            st->timer = 0.0f;
            st->cycles++;
        }
        break;
    case INSP_RESULT:
        if (st->timer >= RESULT_TIME) {
            s->products[st->product].gates_passed |= 1u << GATE_INSPECT;
            s->anim.inspect_result = 0;
            st->product = -1;
            st->phase = INSP_IDLE;
        }
        break;
    default: break;
    }
}

static void update_sorter(Simulation *s, float dt)
{
    StationStatus *st = &s->station[STATION_SORTER];
    st->timer += dt;
    switch (st->phase) {
    case SORT_IDLE: {
        int i = at_gate(s, CONV_C3, 1);
        if (i >= 0) {
            product_transition(&s->products[i], STAGE_SORTING);
            st->product = i;
            st->phase = SORT_EVALUATE;
            st->timer = 0.0f;
        }
        break;
    }
    case SORT_EVALUATE:
        if (st->timer < SORT_EVALUATE_TIME) break;
        if (s->products[st->product].passed) {
            Product *p = &s->products[st->product];
            product_transition(p, STAGE_PACKAGING);
            p->gates_passed |= 1u << GATE_SORT;
            st->product = -1;
            st->phase = SORT_IDLE;
            st->cycles++;
        } else if (s->reject_count < REJECT_BIN_CAPACITY) {
            Product *p = &s->products[st->product];
            p->holder = HOLDER_TRANSFER;
            st->phase = SORT_PUSH;
            st->timer = 0.0f;
        }
        break;
    case SORT_PUSH: {
        float t = clamp01(st->timer / SORT_PUSH_TIME);
        s->anim.pusher_offset = s->push_stroke * ease_smoothstep(t);
        Product *p = &s->products[st->product];
        float moved = fmaxf(0.0f, s->anim.pusher_offset - s->push_gap);
        Vec3 base = s->layout.sorter_point;
        p->transform = pose(vec3_add(base, vec3_scale(s->push_dir, moved)), yaw_of(p->transform));
        if (t >= 1.0f) {
            int k = s->reject_count;
            float dx = (float)(k % 3 - 1) * 0.27f, dz = ((float)((k / 3) % 2) - 0.5f) * 0.30f;
            float dy = (float)(k / 6) * s->layout.product_size.y * 0.9f;
            Vec3 land = vec3_add(s->layout.reject_bin, vec3(dx, dy, dz));
            Vec3 p0 = mat4_get_translation(p->transform);
            s->chute_curve = bezier_make(p0, vec3_add(p0, vec3_scale(s->push_dir, 0.25f)),
                                         vec3_add(land, vec3(0, 0.3f, 0)), land);
            st->phase = SORT_CHUTE;
            st->timer = 0.0f;
        }
        break;
    }
    case SORT_CHUTE: {
        float t = clamp01(st->timer / SORT_CHUTE_TIME);
        s->anim.pusher_offset = s->push_stroke * (1.0f - ease_smoothstep(t));
        Product *p = &s->products[st->product];
        float yaw = yaw_of(p->transform) + dt * 1.2f;
        p->transform = pose(bezier_eval(&s->chute_curve, t * t), yaw);
        if (t >= 1.0f) {
            p->holder = HOLDER_BIN;
            p->finished_at = s->time;
            product_transition(p, STAGE_REJECTED);
            s->reject_count++;
            s->counters.rejected++;
            orders_sim_part_rejected(s, st->product);
            sim_log(s, EVENT_WARNING, "%s diverted to reject bin (%d/%d)", pid(p), s->reject_count, REJECT_BIN_CAPACITY);
            st->product = -1;
            st->phase = SORT_IDLE;
            st->cycles++;
            s->anim.pusher_offset = 0.0f;
        }
        break;
    }
    default: break;
    }

    /* A full bin is swapped by an operator; parts in it leave the system. */
    if (s->reject_count >= REJECT_BIN_CAPACITY) {
        s->bin_exchange_timer += dt;
        if (s->bin_exchange_timer >= BIN_EXCHANGE_TIME) {
            for (int i = 0; i < SIM_MAX_PRODUCTS; ++i)
                if (s->products[i].active && s->products[i].holder == HOLDER_BIN) s->products[i].active = false;
            s->reject_count = 0;
            s->bin_exchange_timer = 0.0f;
            sim_log(s, EVENT_INFO, "Reject bin exchanged by operator");
        }
    }
}

static void update_packaging(Simulation *s, float dt)
{
    StationStatus *st = &s->station[STATION_PACKAGING];
    st->timer += dt;
    switch (st->phase) {
    case PACK_IDLE: {
        int i = at_gate(s, CONV_C4, 0);
        if (i >= 0) {
            st->product = i;
            st->phase = PACK_FORMING;
            st->timer = 0.0f;
        }
        s->anim.sealer_offset = 0.0f;
        break;
    }
    case PACK_FORMING: {
        Product *p = &s->products[st->product];
        p->box_scale = ease_smoothstep(st->timer / BOX_FORM_TIME);
        if (st->timer >= BOX_FORM_TIME) {
            p->box_scale = 1.0f;
            st->phase = PACK_SEALING;
            st->timer = 0.0f;
        }
        break;
    }
    case PACK_SEALING: {
        float t = clamp01(st->timer / SEAL_TIME);
        s->anim.sealer_offset = -0.30f * sinf(MATH_PI * t);
        Product *p = &s->products[st->product];
        if (t >= 0.5f && p->look != LOOK_BOXED) p->look = LOOK_BOXED;
        if (t >= 1.0f) {
            p->gates_passed |= 1u << GATE_PACK;
            sim_log(s, EVENT_INFO, "%s packed and sealed", pid(p));
            st->product = -1;
            st->phase = PACK_IDLE;
            st->cycles++;
        }
        break;
    }
    default: break;
    }
}

static void gantry_begin(Simulation *s, int phase, Vec3 to, float lift)
{
    StationStatus *st = &s->station[STATION_PALLETIZER];
    st->phase = phase;
    st->timer = 0.0f;
    s->gantry_from = s->anim.gantry_tcp;
    s->gantry_to = to;
    s->gantry_lift = lift;
}

static void update_palletizer(Simulation *s, float dt)
{
    StationStatus *st = &s->station[STATION_PALLETIZER];
    st->timer += dt;
    float T = PAL_TIMES[st->phase];
    float t = T > 0.0f ? clamp01(st->timer / T) : 1.0f;
    float bh = s->layout.box_size.y;

    if (st->phase != PAL_IDLE && st->phase != PAL_GRIP && st->phase != PAL_RELEASE && st->phase != PAL_EXCHANGE) {
        if (s->gantry_lift > 0.0f) {
            Bezier3 b = bezier_lifted_arc(s->gantry_from, s->gantry_to, vec3(0, 1, 0), s->gantry_lift);
            s->anim.gantry_tcp = bezier_eval(&b, ease_smoothstep(t));
        } else {
            s->anim.gantry_tcp = vec3_lerp(s->gantry_from, s->gantry_to, ease_smootherstep(t));
        }
    }
    if (st->product >= 0 && s->products[st->product].holder == HOLDER_GANTRY) {
        Product *p = &s->products[st->product];
        p->transform = pose(vec3_sub(s->anim.gantry_tcp, s->gantry_grip_offset), yaw_of(p->transform));
    }
    if (t < 1.0f && st->phase != PAL_IDLE) return;

    Vec3 slot = sim_pallet_slot(s, s->pallet_fill);
    Vec3 slot_top = vec3_add(slot, vec3(0, bh, 0));
    switch (st->phase) {
    case PAL_IDLE: {
        int i = ready_at_end(s, CONV_C4);
        if (i >= 0 && s->products[i].look == LOOK_BOXED) {
            st->product = i;
            Vec3 top = vec3_add(mat4_get_translation(s->products[i].transform), vec3(0, bh, 0));
            gantry_begin(s, PAL_MOVE_PICK, vec3_add(top, vec3(0, 0.3f, 0)), 0.0f);
        }
        break;
    }
    case PAL_MOVE_PICK: {
        Vec3 top = vec3_add(mat4_get_translation(s->products[st->product].transform), vec3(0, bh, 0));
        gantry_begin(s, PAL_DOWN_PICK, top, 0.0f);
        break;
    }
    case PAL_DOWN_PICK:
        st->phase = PAL_GRIP;
        st->timer = 0.0f;
        break;
    case PAL_GRIP: {
        Product *p = &s->products[st->product];
        p->holder = HOLDER_GANTRY;
        s->gantry_grip_offset = vec3_sub(s->anim.gantry_tcp, mat4_get_translation(p->transform));
        gantry_begin(s, PAL_UP_PICK, vec3_add(s->anim.gantry_tcp, vec3(0, 0.35f, 0)), 0.0f);
        break;
    }
    case PAL_UP_PICK:
        gantry_begin(s, PAL_MOVE_SLOT, vec3_add(slot_top, vec3(0, 0.3f, 0)), 0.25f);
        break;
    case PAL_MOVE_SLOT:
        gantry_begin(s, PAL_DOWN_SLOT, vec3_add(slot_top, s->gantry_grip_offset), 0.0f);
        s->gantry_to = vec3_add(slot, s->gantry_grip_offset);
        break;
    case PAL_DOWN_SLOT:
        st->phase = PAL_RELEASE;
        st->timer = 0.0f;
        break;
    case PAL_RELEASE: {
        Product *p = &s->products[st->product];
        p->holder = HOLDER_PALLET;
        p->transform = pose(slot, 0.0f);
        p->finished_at = s->time;
        product_transition(p, STAGE_COMPLETED);
        s->counters.completed++;
        orders_sim_part_good(s, st->product);
        s->counters.completed_by_category[p->category]++;
        s->counters.cycle_time_sum += p->finished_at - p->created_at;
        s->counters.throughput[s->counters.throughput_head]++;
        s->counters.recent[s->counters.recent_count % SIM_RECENT_COMPLETIONS] = s->time;
        s->counters.recent_count++;
        sim_log(s, EVENT_INFO, "%s completed: pallet slot %d/%d (cycle %.0f s)", pid(p), s->pallet_fill + 1,
                PALLET_CAPACITY, p->finished_at - p->created_at);
        s->pallet_fill++;
        st->product = -1;
        st->cycles++;
        gantry_begin(s, PAL_UP_SLOT, vec3_add(s->anim.gantry_tcp, vec3(0, 0.35f, 0)), 0.0f);
        break;
    }
    case PAL_UP_SLOT:
        gantry_begin(s, PAL_RETURN, s->layout.gantry_home, 0.0f);
        break;
    case PAL_RETURN:
        if (s->pallet_fill >= PALLET_CAPACITY) {
            st->phase = PAL_EXCHANGE;
            st->timer = 0.0f;
            sim_log(s, EVENT_INFO, "Pallet full: exchanging pallet");
            agv_pallet_full(&s->agv, s->pallet_fill);
        } else {
            st->phase = PAL_IDLE;
        }
        break;
    case PAL_EXCHANGE:
        /* With AGVs the full pallet leaves when an AGV lifts it; the next pallet
         * starts once the spot is clear and an empty pallet is on the stand. */
        if (s->agv.active && s->pallet_fill == 0) {
            if (agv_pallet_spot(&s->agv) == AGV_SPOT_FILLING) st->phase = PAL_IDLE;
            break;
        }
        if (s->agv.active && agv_pallet_spot(&s->agv) == AGV_SPOT_FULL) break;
        for (int i = 0; i < SIM_MAX_PRODUCTS; ++i)
            if (s->products[i].active && s->products[i].holder == HOLDER_PALLET) s->products[i].active = false;
        s->pallet_fill = 0;
        s->counters.pallets_shipped++;
        sim_log(s, EVENT_INFO, "Pallet %d shipped to finished goods", s->counters.pallets_shipped);
        if (!s->agv.active) st->phase = PAL_IDLE;
        break;
    default: break;
    }
}

/* ------------------------------------------------------------------ */
/* Status, alarms and counters                                          */
/* ------------------------------------------------------------------ */

static void set_status(StationStatus *st, MachineState state, const char *fmt, ...)
{
    st->state = state;
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(st->detail, sizeof(st->detail), fmt, ap);
    va_end(ap);
}

static void update_status(Simulation *s, float dt)
{
    StationStatus *S = s->station;
    if (s->run == SIM_ESTOP) {
        for (int i = 0; i < STATION_COUNT; ++i) set_status(&S[i], MACHINE_STOPPED, "Emergency stop");
        return;
    }
    if (s->run != SIM_RUNNING) {
        for (int i = 0; i < STATION_COUNT; ++i)
            set_status(&S[i], MACHINE_IDLE, s->run == SIM_PAUSED ? "Paused" : "Ready");
        return;
    }
    int queue = sim_conveyor_count(s, CONV_C1);
    if (queue >= INFEED_MAX_QUEUE) set_status(&S[STATION_RAW_STORAGE], MACHINE_WAITING, "Infeed full (%d parts)", queue);
    else if (orders_next_release(&s->orders) < 0) set_status(&S[STATION_RAW_STORAGE], MACHINE_IDLE, "No open orders");
    else if (s->loader.layout.present && s->loader.stand_item < 0)
        set_status(&S[STATION_RAW_STORAGE], MACHINE_WAITING, "Waiting for a tote");
    else set_status(&S[STATION_RAW_STORAGE], MACHINE_WORKING, "Next release in %.0f s",
                    fmaxf(0.0f, s->settings.spawn_interval - s->spawn_timer));

    static const char *TASKS[] = {"", "load CNC", "unload CNC", "load fixture", "fit cap", "unload fixture"};
    for (int r = 0; r < ROBOT_COUNT; ++r) {
        StationStatus *st = &S[r == 0 ? STATION_ROBOT01 : STATION_ROBOT02];
        const Robot *rb = &s->robots[r];
        if (rb->collision) set_status(st, MACHINE_FAULT, "Collision detected");
        else if (s->robot_task[r] != TASK_NONE) set_status(st, MACHINE_WORKING, "%s: %s", TASKS[s->robot_task[r]],
                                                           robot_step_name(rb->step));
        else set_status(st, MACHINE_IDLE, "%s", rb->step == ROBOT_STEP_HOME ? "Returning home" : "Waiting for part");
        st->product = s->robot_task[r] != TASK_NONE ? s->robot_product[r] : -1;
        st->cycles = rb->cycles;
    }

    static const char *CNC[] = {"Empty, door open", "Robot loading", "Part loaded", "Closing door", "Machining",
                                "Opening door", "Done, awaiting unload", "Robot unloading", "Tool change"};
    StationStatus *c = &S[STATION_CNC];
    MachineState cs = (c->phase == CNC_SETUP) ? MACHINE_SETUP : (c->phase == CNC_EMPTY) ? MACHINE_IDLE
                    : (c->phase == CNC_DONE || c->phase == CNC_LOADED) ? MACHINE_WAITING : MACHINE_WORKING;
    set_status(c, cs, "%s", CNC[c->phase]);

    static const char *ASM[] = {"Empty", "Robot loading", "Waiting for cap", "Fitting cap", "Assembled, awaiting unload",
                                "Robot unloading"};
    StationStatus *a = &S[STATION_ASSEMBLY];
    set_status(a, a->phase == ASM_EMPTY ? MACHINE_IDLE : a->phase == ASM_ASSEMBLED ? MACHINE_WAITING : MACHINE_WORKING,
               "%s", ASM[a->phase]);
    if (s->orders.cap_purging) set_status(a, MACHINE_SETUP, "Cap colour change");

    StationStatus *in = &S[STATION_INSPECTION];
    set_status(in, in->phase == INSP_IDLE ? MACHINE_IDLE : MACHINE_WORKING, "%s",
               in->phase == INSP_SCANNING ? "Scanning" : in->phase == INSP_RESULT ? (s->anim.inspect_result == 1 ? "Result: PASS" : "Result: FAIL")
                                                                                  : "Waiting for part");
    StationStatus *so = &S[STATION_SORTER];
    if (s->reject_count >= REJECT_BIN_CAPACITY) set_status(so, MACHINE_WAITING, "Reject bin full");
    else set_status(so, so->phase == SORT_IDLE ? MACHINE_IDLE : MACHINE_WORKING, "%s",
                    so->phase == SORT_PUSH || so->phase == SORT_CHUTE ? "Diverting reject" : so->phase == SORT_EVALUATE ? "Reading result" : "Waiting for part");
    StationStatus *pk = &S[STATION_PACKAGING];
    set_status(pk, pk->phase == PACK_IDLE ? MACHINE_IDLE : MACHINE_WORKING, "%s",
               pk->phase == PACK_FORMING ? "Erecting carton" : pk->phase == PACK_SEALING ? "Sealing" : "Waiting for part");
    StationStatus *pl = &S[STATION_PALLETIZER];
    if (pl->phase == PAL_EXCHANGE) set_status(pl, MACHINE_WAITING, "Pallet exchange");
    else set_status(pl, pl->phase == PAL_IDLE ? MACHINE_IDLE : MACHINE_WORKING, "Pallet %d/%d", s->pallet_fill, PALLET_CAPACITY);
    set_status(&S[STATION_CONVEYORS], MACHINE_WORKING, "%.2f m/s", s->settings.conveyor_speed);

    maint_apply_status(s);
    for (int i = 0; i < STATION_COUNT; ++i)
        if (S[i].state == MACHINE_WORKING) S[i].busy_time += dt;
}

static void update_alarms(Simulation *s)
{
    unsigned a = 0;
    if (s->run == SIM_ESTOP) a |= ALARM_ESTOP;
    if (s->reject_count >= REJECT_BIN_CAPACITY) a |= ALARM_BIN_FULL;
    if (s->robots[0].collision) a |= ALARM_R1_COLLISION;
    if (s->robots[1].collision) a |= ALARM_R2_COLLISION;
    for (int r = 0; r < ROBOT_COUNT; ++r) {
        const Robot *rb = &s->robots[r];
        if (rb->step != ROBOT_STEP_IDLE && rb->step != ROBOT_STEP_HOME && rb->last_ik.position_error > 0.01f)
            a |= r == 0 ? ALARM_R1_IK : ALARM_R2_IK;
    }
    if (sim_conveyor_count(s, CONV_C1) >= INFEED_MAX_QUEUE) a |= ALARM_INFEED_FULL;
    if (s->station[STATION_PALLETIZER].phase == PAL_EXCHANGE) a |= ALARM_PALLET_EXCHANGE;

    unsigned raised = a & ~s->alarms;
    for (int i = 0; i < ALARM_COUNT; ++i) {
        unsigned bit = 1u << i;
        if (!(raised & bit) || bit == ALARM_ESTOP) continue;
        EventSeverity sev = (bit == ALARM_INFEED_FULL || bit == ALARM_PALLET_EXCHANGE) ? EVENT_INFO
                          : (bit == ALARM_BIN_FULL) ? EVENT_WARNING : EVENT_ALARM;
        sim_log(s, sev, "Alarm raised: %s", sim_alarm_name(bit));
    }
    s->alarms = a;
}

/* Grid power of equipment the energy model does not estimate itself: the AGV
 * chargers, the welding cell and the overhead conveyor (energy external loads). */
#define EXT_AGV_CHARGER_W 1500.0f       /* per dock while charging */
#define EXT_WELD_ARC_W 7000.0f          /* MIG source at about 250 A x 24 V, 85 percent efficient */
#define EXT_WELD_STANDBY_W 250.0f       /* power source, wire feeder and Robot03 controller idle */
#define EXT_WELD_FUME_EXTRACTION_W 1100.0f
#define EXT_OVERHEAD_DRIVE_W 1500.0f    /* chain drive motor while the line runs */
#define EXT_OVERHEAD_BOOTH_W 1900.0f    /* two booth exhaust fans and booth lighting */
enum { EXT_LOAD_AGV_CHARGER = 100, EXT_LOAD_WELDING = 110, EXT_LOAD_OVERHEAD = 111 };

static void feed_external_loads(Simulation *s)
{
    if (s->layout.agv_map.node_count > 0)
        for (int i = 0; i < AGV_COUNT; ++i) {
            char name[32];
            snprintf(name, sizeof(name), "AGV charger %d", i + 1);
            energy_add_external_load(&s->energy, EXT_LOAD_AGV_CHARGER + i, name,
                                     s->agv.agv[i].charging ? EXT_AGV_CHARGER_W : 0.0f);
        }
    if (s->layout.welding.present)
        energy_add_external_load(&s->energy, EXT_LOAD_WELDING, "Welding cell",
                                 EXT_WELD_STANDBY_W + EXT_WELD_FUME_EXTRACTION_W +
                                     (s->welding.arc_on ? EXT_WELD_ARC_W : 0.0f));
    if (s->layout.overhead.segment_count > 0)
        energy_add_external_load(&s->energy, EXT_LOAD_OVERHEAD, "Overhead conveyor",
                                 (s->run == SIM_RUNNING ? EXT_OVERHEAD_DRIVE_W : 0.0f) + EXT_OVERHEAD_BOOTH_W);
}

void sim_step(Simulation *s, float dt)
{
    if (s->run == SIM_RUNNING) {
        s->time += dt;
        s->run_time += dt;
        int released = s->counters.spawned;
        orders_sim_step(s);
        update_spawner(s, dt);
        update_loader(s, dt);
        if (!s->loader.layout.present && s->counters.spawned > released) asrs_request_retrieval(&s->asrs);
        asrs_step(&s->asrs, dt);
        welding_step(&s->welding, dt);
        if (!s->overhead.auto_feed && welding_frame_ready(&s->welding) && overhead_load_station_free(&s->overhead) &&
            welding_take_frame(&s->welding))
            overhead_load_frame(&s->overhead);
        overhead_step(&s->overhead, dt);
        update_conveyors(s, dt);
        maint_step(s, dt);
        if (!maint_station_halted(s, STATION_CNC)) update_cnc(s, dt);
        update_cap_feeder(s, dt);
        workers_step(&s->workers, s, dt);
        schedule_robots(s);
        update_robots(s, dt);
        update_inspection(s, dt);
        if (!maint_station_halted(s, STATION_SORTER)) update_sorter(s, dt);
        update_packaging(s, dt);
        update_palletizer(s, dt);
        FloorBody people[AGV_MAX_EXTERNAL];
        agv_set_external_bodies(&s->agv, people, workers_floor_bodies(&s->workers, people, AGV_MAX_EXTERNAL));
        agv_set_raw_source(&s->agv, s->layout.asrs.present, asrs_bin_ready(&s->asrs));
        agv_step(&s->agv, dt);
        for (int n = agv_take_raw_pickups(&s->agv); n > 0; --n)
            if (!asrs_take_bin(&s->asrs)) sim_log(s, EVENT_ALARM, "AGV lifted a raw bin the AS/RS did not have");
        AgvEvent ev;
        while (agv_pop_event(&s->agv, &ev)) sim_log(s, (EventSeverity)ev.severity, "%s", ev.text);
        FloorBody vehicles[AGV_COUNT];
        int nv = agv_floor_bodies(&s->agv, vehicles, AGV_COUNT);
        for (int i = 0; i < nv; ++i) heatmap_add_presence(&s->heatmap, vehicles[i].position, HEATMAP_AGV_WEIGHT, dt);
        heatmap_sample_simulation(&s->heatmap, s, dt);

        SimCounters *c = &s->counters;
        c->bin_timer += dt;
        if (c->bin_timer >= SIM_THROUGHPUT_BIN_SECONDS) {
            c->bin_timer -= SIM_THROUGHPUT_BIN_SECONDS;
            c->throughput_head = (c->throughput_head + 1) % SIM_THROUGHPUT_BINS;
            c->throughput[c->throughput_head] = 0;
        }
    }
    update_status(s, dt);
    update_alarms(s);
    feed_external_loads(s);
    energy_step(&s->energy, s, dt);
    oee_step(s, dt);
}

/* ------------------------------------------------------------------ */
/* Reporting                                                            */
/* ------------------------------------------------------------------ */

int sim_products_in_process(const Simulation *s)
{
    int n = 0;
    for (int i = 0; i < SIM_MAX_PRODUCTS; ++i) {
        const Product *p = &s->products[i];
        if (p->active && p->stage != STAGE_COMPLETED && p->stage != STAGE_REJECTED) n++;
    }
    return n;
}

float sim_production_rate(const Simulation *s)
{
    const SimCounters *c = &s->counters;
    int n = c->recent_count < SIM_RECENT_COMPLETIONS ? c->recent_count : SIM_RECENT_COMPLETIONS;
    double window = s->time < 120.0 ? (s->time > 1.0 ? s->time : 1.0) : 120.0;
    int count = 0;
    for (int i = 0; i < n; ++i)
        if (c->recent[i] >= s->time - window) count++;
    return (float)(count * 60.0 / window);
}

float sim_average_cycle_time(const Simulation *s)
{
    return s->counters.completed > 0 ? (float)(s->counters.cycle_time_sum / s->counters.completed) : 0.0f;
}

float sim_utilisation(const Simulation *s, StationId id)
{
    return s->run_time > 0.0 ? (float)(s->station[id].busy_time / s->run_time) : 0.0f;
}
