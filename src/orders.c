/*
 * orders.c - variants, customer orders, dispatch rules and changeovers.
 *
 * Order flow:
 *   generator -> QUEUED -> (dispatch rule picks it) -> IN_PRODUCTION
 *   -> COMPLETED when `quantity` good parts reached the pallet.
 *   LATE is any open order past its due time. A rejected part lowers the
 *   order's work in process without adding a good part, so the order asks
 *   the spawner for a replacement.
 */
#include "orders.h"

#include <math.h>
#include <string.h>

#include "bezier.h"
#include "simulation.h"
#include "transformations.h"

_Static_assert(ORDER_PART_SLOTS == SIM_MAX_PRODUCTS, "one order tag per product slot");

/* ---- order generator ---- */
#define ORDER_SEED_SALT 0x9E3779B9u /* separates the order stream from the defect stream */
#define ORDER_FIRST_ID 5001
#define ORDER_INITIAL_BACKLOG 6
#define ORDER_GAP_MIN 50.0  /* s between arrivals */
#define ORDER_GAP_MAX 130.0
#define ORDER_QTY_MIN 2
#define ORDER_QTY_MAX 5
#define ORDER_CUSTOMERS 12
#define ORDER_PRIORITIES 3
#define ORDER_DUE_BASE 420.0     /* s: about one line lead time plus allowance */
#define ORDER_DUE_PER_PART 45.0  /* s per ordered part */
#define ORDER_DUE_JITTER 240.0   /* s of random extra slack */
static const double PRIORITY_SLACK[ORDER_PRIORITIES] = {0.75, 1.0, 1.3};

/* ---- tool change motion (fractions of CNC_SETUP_TIME) ---- */
#define TOOL_CLEARANCE 0.08f /* m the spindle travels above the tool holders */
#define MAGAZINE_TURN_START 0.40f
#define MAGAZINE_TURN_END 0.62f
enum { AT_HOME, AT_POCKET };     /* xz of a key */
enum { Y_REST, Y_CLEAR, Y_SEAT }; /* height of a key */
static const struct { float t; int xz, y; } TOOL_KEYS[] = {
    {0.00f, AT_HOME, Y_REST},   {0.10f, AT_HOME, Y_CLEAR},   {0.25f, AT_POCKET, Y_CLEAR},
    {0.33f, AT_POCKET, Y_SEAT}, {0.40f, AT_POCKET, Y_CLEAR}, {0.62f, AT_POCKET, Y_CLEAR},
    {0.70f, AT_POCKET, Y_SEAT}, {0.77f, AT_POCKET, Y_CLEAR}, {0.92f, AT_HOME, Y_CLEAR},
    {1.00f, AT_HOME, Y_REST},
};
#define TOOL_KEY_COUNT ((int)(sizeof(TOOL_KEYS) / sizeof(TOOL_KEYS[0])))

static const Variant VARIANTS[VARIANT_COUNT] = {
    {"HSG-A-BL", "Housing A, blue cap", 0, CAP_BLUE, 5.0f, 0.05f, 0},
    {"HSG-B-OR", "Housing B, orange cap", 1, CAP_ORANGE, 6.5f, 0.04f, 2},
    {"HSG-C-GN", "Housing C, green cap", 2, CAP_GREEN, 4.0f, 0.08f, 4},
    {"HSG-A-RD", "Housing A, red cap, fine finish", 0, CAP_RED, 6.0f, 0.03f, 6},
};
static const float CAP_RGBA[CAP_COLOUR_COUNT][4] = {
    {0.12f, 0.36f, 0.85f, 1}, {0.95f, 0.42f, 0.06f, 1}, {0.16f, 0.62f, 0.28f, 1}, {0.80f, 0.13f, 0.11f, 1},
};
static const char *CAP_NAMES[CAP_COLOUR_COUNT] = {"blue", "orange", "green", "red"};
static const char *RULE_NAMES[DISPATCH_RULE_COUNT] = {"FIFO", "EDD", "SPT"};
static const char *STATE_NAMES[ORDER_STATE_COUNT] = {"QUEUED", "IN PRODUCTION", "COMPLETED", "LATE"};

const Variant *variant_get(int v) { return (v >= 0 && v < VARIANT_COUNT) ? &VARIANTS[v] : NULL; }

void cap_colour_rgba(int colour, float out[4])
{
    memcpy(out, CAP_RGBA[(colour % CAP_COLOUR_COUNT + CAP_COLOUR_COUNT) % CAP_COLOUR_COUNT], sizeof(float) * 4);
}

const char *cap_colour_name(int c) { return (c >= 0 && c < CAP_COLOUR_COUNT) ? CAP_NAMES[c] : "?"; }
const char *dispatch_rule_name(DispatchRule r) { return (r >= 0 && r < DISPATCH_RULE_COUNT) ? RULE_NAMES[r] : "?"; }
const char *order_state_name(OrderState s) { return (s >= 0 && s < ORDER_STATE_COUNT) ? STATE_NAMES[s] : "?"; }

static float pocket_angle(int variant) { return (float)VARIANTS[variant].tool_pocket * 2.0f * MATH_PI / TOOL_POCKETS; }

/* ------------------------------------------------------------------ */
/* Order book                                                          */
/* ------------------------------------------------------------------ */

static uint32_t next_random(OrderSystem *o)
{
    uint32_t x = o->rng; /* xorshift32 */
    x ^= x << 13;
    x ^= x >> 17;
    x ^= x << 5;
    o->rng = x;
    return x;
}

static double uniform01(OrderSystem *o) { return (double)(next_random(o) >> 8) / 16777216.0; }
static int uniform_int(OrderSystem *o, int n) { return (int)(uniform01(o) * n); }

void orders_clear(OrderSystem *o, OrderPolicy policy)
{
    memset(o, 0, sizeof(*o));
    o->policy = policy;
    o->next_id = ORDER_FIRST_ID;
    o->current = -1;
    o->last_variant = -1;
    for (int i = 0; i < ORDER_PART_SLOTS; ++i) o->part[i].order = o->part[i].variant = -1;
    for (int r = 0; r < GANTT_RESOURCE_COUNT; ++r) o->gantt_open[r] = -1;
    o->cnc_variant = o->cnc_from_variant = 0;
    o->magazine_angle = o->magazine_from = pocket_angle(0);
    o->cap_colour = VARIANTS[0].cap_colour;
    o->cap_target_variant = -1;
}

static bool generate_one(OrderSystem *o, double arrival)
{
    int variant = uniform_int(o, VARIANT_COUNT);
    int qty = ORDER_QTY_MIN + uniform_int(o, ORDER_QTY_MAX - ORDER_QTY_MIN + 1);
    int customer = 1 + uniform_int(o, ORDER_CUSTOMERS);
    int priority = 1 + uniform_int(o, ORDER_PRIORITIES);
    double slack = (ORDER_DUE_BASE + qty * ORDER_DUE_PER_PART + uniform01(o) * ORDER_DUE_JITTER) *
                   PRIORITY_SLACK[priority - 1];
    return orders_add(o, customer, variant, qty, priority, arrival, arrival + slack) >= 0;
}

void orders_reset(OrderSystem *o, uint32_t seed, OrderPolicy policy)
{
    orders_clear(o, policy);
    o->rng = (seed ^ ORDER_SEED_SALT) ? (seed ^ ORDER_SEED_SALT) : 1u;
    for (int i = 0; i < ORDER_INITIAL_BACKLOG; ++i) generate_one(o, 0.0);
    o->next_arrival = ORDER_GAP_MIN + uniform01(o) * (ORDER_GAP_MAX - ORDER_GAP_MIN);
}

int orders_add(OrderSystem *o, int customer, int variant, int quantity, int priority, double arrival, double due)
{
    if (!variant_get(variant) || quantity <= 0) return -1;
    int slot = -1;
    for (int i = 0; i < ORDER_CAPACITY && slot < 0; ++i)
        if (!o->book[i].used) slot = i;
    if (slot < 0) { /* recycle the oldest completed order; its KPIs are already in the totals */
        for (int i = 0; i < ORDER_CAPACITY; ++i)
            if (o->book[i].finished >= 0.0 && (slot < 0 || o->book[i].finished < o->book[slot].finished)) slot = i;
    }
    if (slot < 0) return -1;
    Order *ord = &o->book[slot];
    memset(ord, 0, sizeof(*ord));
    ord->used = true;
    ord->id = o->next_id++;
    ord->customer = customer;
    ord->variant = variant;
    ord->quantity = quantity;
    ord->priority = priority;
    ord->arrival = arrival;
    ord->due = due;
    ord->started = ord->finished = -1.0;
    return slot;
}

int orders_generate(OrderSystem *o, double now)
{
    int refused = 0;
    while (now >= o->next_arrival) {
        if (!generate_one(o, o->next_arrival)) refused++;
        o->next_arrival += ORDER_GAP_MIN + uniform01(o) * (ORDER_GAP_MAX - ORDER_GAP_MIN);
    }
    o->refused += refused;
    return refused;
}

OrderState order_state(const Order *ord, double now)
{
    if (ord->finished >= 0.0) return ORDER_COMPLETED;
    if (now > ord->due) return ORDER_LATE;
    return ord->released > 0 ? ORDER_IN_PRODUCTION : ORDER_QUEUED;
}

int order_wip(const Order *ord) { return ord->released - ord->good - ord->rejected; }
int order_parts_needed(const Order *ord) { return ord->quantity - ord->released + ord->rejected; }

static double rule_key(const OrderSystem *o, const Order *ord)
{
    switch (o->policy.rule) {
    case DISPATCH_EDD: return ord->due;
    case DISPATCH_SPT: return ord->quantity * (double)VARIANTS[ord->variant].program_time;
    default: return ord->arrival;
    }
}

/* Dispatch order: rule key, then arrival, then order id. */
static bool dispatch_before(const OrderSystem *o, const Order *a, const Order *b)
{
    double ka = rule_key(o, a), kb = rule_key(o, b);
    if (ka != kb) return ka < kb;
    if (a->arrival != b->arrival) return a->arrival < b->arrival;
    return a->id < b->id;
}

static bool not_started(const Order *ord) { return ord->used && ord->started < 0.0; }

int orders_next_release(const OrderSystem *o)
{
    /* 1. Finish releasing the order on the line. */
    if (o->current >= 0 && order_parts_needed(&o->book[o->current]) > 0) return o->current;
    /* 2. Replacements for rejected parts of started orders, oldest start first. */
    int best = -1;
    for (int i = 0; i < ORDER_CAPACITY; ++i) {
        const Order *ord = &o->book[i];
        if (!ord->used || ord->started < 0.0 || ord->finished >= 0.0 || order_parts_needed(ord) <= 0) continue;
        if (best < 0 || ord->started < o->book[best].started) best = i;
    }
    if (best >= 0) return best;
    /* 3. A new order chosen by the dispatch rule; batching keeps the current variant if it can. */
    bool batch = false;
    if (o->policy.batching && o->last_variant >= 0 && o->batch_run < BATCH_MAX_ORDERS)
        for (int i = 0; i < ORDER_CAPACITY && !batch; ++i)
            batch = not_started(&o->book[i]) && o->book[i].variant == o->last_variant;
    for (int i = 0; i < ORDER_CAPACITY; ++i) {
        const Order *ord = &o->book[i];
        if (!not_started(ord) || (batch && ord->variant != o->last_variant)) continue;
        if (best < 0 || dispatch_before(o, ord, &o->book[best])) best = i;
    }
    return best;
}

void orders_on_release(OrderSystem *o, int order, int part_slot, double now)
{
    Order *ord = &o->book[order];
    if (ord->started < 0.0) { /* a new order starts */
        ord->started = now;
        o->batch_run = ord->variant == o->last_variant ? o->batch_run + 1 : 1;
        o->current = order;
    }
    ord->released++;
    o->last_variant = ord->variant;
    o->part[part_slot].order = order;
    o->part[part_slot].variant = ord->variant;
}

int orders_on_part_good(OrderSystem *o, int part_slot, double now)
{
    int k = o->part[part_slot].order;
    if (k < 0) return -1;
    o->part[part_slot].order = -1;
    Order *ord = &o->book[k];
    ord->good++;
    if (ord->good < ord->quantity) return -1;
    ord->finished = now;
    o->orders_completed++;
    o->lead_time_sum += now - ord->arrival;
    if (now <= ord->due) o->orders_on_time++;
    else o->tardiness_sum += now - ord->due;
    if (o->current == k) o->current = -1;
    return k;
}

int orders_on_part_rejected(OrderSystem *o, int part_slot)
{
    int k = o->part[part_slot].order;
    if (k < 0) return -1;
    o->part[part_slot].order = -1;
    o->book[k].rejected++;
    return k;
}

int orders_part_variant(const OrderSystem *o, int part_slot)
{
    return (part_slot >= 0 && part_slot < ORDER_PART_SLOTS) ? o->part[part_slot].variant : -1;
}

int orders_queue(const OrderSystem *o, int *out, int max)
{
    int n = 0;
    for (int i = 0; i < ORDER_CAPACITY && n < max; ++i) {
        if (!not_started(&o->book[i])) continue;
        int k = n++;
        while (k > 0 && dispatch_before(o, &o->book[i], &o->book[out[k - 1]])) { out[k] = out[k - 1]; --k; }
        out[k] = i;
    }
    return n;
}

static double open_seconds(const OrderSystem *o, int resource, int kind, double now)
{
    int k = o->gantt_open[resource];
    return (k >= 0 && o->gantt[k].kind == kind) ? now - o->gantt[k].start : 0.0;
}

void orders_kpis(const OrderSystem *o, double now, double elapsed, OrderKpis *out)
{
    memset(out, 0, sizeof(*out));
    for (int i = 0; i < ORDER_CAPACITY; ++i) {
        const Order *ord = &o->book[i];
        if (!ord->used || ord->finished >= 0.0) continue;
        out->open++;
        if (now > ord->due) out->late_open++;
        out->wip += order_wip(ord);
    }
    int n = o->orders_completed;
    out->completed = n;
    out->on_time_pct = n ? 100.0f * (float)o->orders_on_time / (float)n : 0.0f;
    out->avg_lead_time = n ? (float)(o->lead_time_sum / n) : 0.0f;
    out->avg_tardiness = n ? (float)(o->tardiness_sum / n) : 0.0f;
    double setup = o->setup_seconds[GANTT_CNC] + open_seconds(o, GANTT_CNC, GANTT_SETUP, now);
    out->setup_share = elapsed > 0.0 ? (float)(100.0 * setup / elapsed) : 0.0f;
    out->cnc_changeovers = o->cnc_changeovers;
    out->cap_changeovers = o->cap_changeovers;
}

/* ------------------------------------------------------------------ */
/* Process parameters                                                   */
/* ------------------------------------------------------------------ */

float orders_machining_time(const OrderSystem *o, int part_slot, float base_time)
{
    const Variant *v = variant_get(orders_part_variant(o, part_slot));
    return v ? base_time * v->program_time / VARIANT_REFERENCE_PROGRAM_TIME : base_time;
}

float orders_defect_rate(const OrderSystem *o, int part_slot, float base_rate)
{
    const Variant *v = variant_get(orders_part_variant(o, part_slot));
    float p = v ? base_rate * VARIANT_NOMINAL_TOLERANCE_MM / v->tolerance_mm : base_rate;
    return p > 1.0f ? 1.0f : p;
}

/* ------------------------------------------------------------------ */
/* Changeovers and Gantt log                                            */
/* ------------------------------------------------------------------ */

void orders_gantt_begin(OrderSystem *o, int resource, int kind, int variant, double now)
{
    orders_gantt_end(o, resource, now);
    GanttBlock *b = &o->gantt[o->gantt_head];
    b->start = now;
    b->end = -1.0;
    b->resource = resource;
    b->kind = kind;
    b->variant = variant;
    o->gantt_open[resource] = o->gantt_head;
    o->gantt_head = (o->gantt_head + 1) % GANTT_CAPACITY;
    if (o->gantt_count < GANTT_CAPACITY) o->gantt_count++;
}

void orders_gantt_end(OrderSystem *o, int resource, double now)
{
    int k = o->gantt_open[resource];
    if (k < 0) return;
    GanttBlock *b = &o->gantt[k];
    b->end = now;
    if (b->kind == GANTT_SETUP) o->setup_seconds[resource] += now - b->start;
    else o->run_seconds[resource] += now - b->start;
    o->gantt_open[resource] = -1;
}

const GanttBlock *orders_gantt_block(const OrderSystem *o, int newest_index)
{
    if (newest_index < 0 || newest_index >= o->gantt_count) return NULL;
    return &o->gantt[(o->gantt_head - 1 - newest_index + 2 * GANTT_CAPACITY) % GANTT_CAPACITY];
}

bool orders_cnc_setup_begin(OrderSystem *o, int variant, double now)
{
    if (!variant_get(variant) || variant == o->cnc_variant) return false;
    o->cnc_from_variant = o->cnc_variant;
    o->cnc_variant = variant;
    o->magazine_from = o->magazine_angle;
    o->cnc_changeovers++;
    orders_gantt_begin(o, GANTT_CNC, GANTT_SETUP, variant, now);
    return true;
}

static Vec3 tool_key(int k, Vec3 pocket)
{
    float clear = fmaxf(0.0f, pocket.y) + TOOL_CLEARANCE;
    float y = TOOL_KEYS[k].y == Y_REST ? 0.0f : TOOL_KEYS[k].y == Y_CLEAR ? clear : pocket.y;
    return TOOL_KEYS[k].xz == AT_POCKET ? vec3(pocket.x, y, pocket.z) : vec3(0.0f, y, 0.0f);
}

bool orders_cnc_setup_update(OrderSystem *o, float timer, Vec3 pocket, Vec3 *head, double now)
{
    float t = timer / CNC_SETUP_TIME;
    t = t < 0.0f ? 0.0f : (t > 1.0f ? 1.0f : t);
    int k = 0;
    while (k < TOOL_KEY_COUNT - 2 && t > TOOL_KEYS[k + 1].t) ++k;
    float u = (t - TOOL_KEYS[k].t) / (TOOL_KEYS[k + 1].t - TOOL_KEYS[k].t);
    *head = vec3_lerp(tool_key(k, pocket), tool_key(k + 1, pocket), ease_smoothstep(u));

    /* Magazine turns the short way from the old tool's pocket to the new one. */
    float target = pocket_angle(o->cnc_variant);
    float delta = remainderf(target - o->magazine_from, 2.0f * MATH_PI);
    float turn = ease_smoothstep((t - MAGAZINE_TURN_START) / (MAGAZINE_TURN_END - MAGAZINE_TURN_START));
    o->magazine_angle = o->magazine_from + delta * turn;
    if (t < 1.0f) return false;
    o->magazine_angle = target;
    *head = vec3(0.0f, 0.0f, 0.0f);
    orders_gantt_end(o, GANTT_CNC, now);
    return true;
}

/* ------------------------------------------------------------------ */
/* Simulation glue                                                      */
/* ------------------------------------------------------------------ */

void orders_sim_step(Simulation *s)
{
    if (orders_generate(&s->orders, s->time) > 0)
        sim_log(s, EVENT_WARNING, "Order book full: new customer order refused");
}

void orders_sim_part_good(Simulation *s, int part_slot)
{
    int k = orders_on_part_good(&s->orders, part_slot, s->time);
    if (k < 0) return;
    const Order *ord = &s->orders.book[k];
    if (ord->finished <= ord->due)
        sim_log(s, EVENT_INFO, "Order %d complete on time (lead %.0f s)", ord->id, ord->finished - ord->arrival);
    else
        sim_log(s, EVENT_WARNING, "Order %d complete %.0f s late", ord->id, ord->finished - ord->due);
}

void orders_sim_part_rejected(Simulation *s, int part_slot)
{
    int k = orders_on_part_rejected(&s->orders, part_slot);
    if (k >= 0) sim_log(s, EVENT_INFO, "Order %d needs a replacement part", s->orders.book[k].id);
}

static int variant_of_product(const Simulation *s, int slot) { return slot >= 0 ? orders_part_variant(&s->orders, slot) : -1; }

/* Variant whose cap the assembly fits next: the uncapped part on the fixture,
 * else the part Robot02 carries there, else the next part on C2, else the
 * part Robot01 brings to C2, else the part in the CNC. */
static int cap_demand(const Simulation *s)
{
    int fixture = s->station[STATION_ASSEMBLY].product;
    if (fixture >= 0 && !s->products[fixture].has_cap) return variant_of_product(s, fixture);
    if (s->robot_task[ROBOT_02] == TASK_LOAD_ASSEMBLY) return variant_of_product(s, s->robot_product[ROBOT_02]);
    int front = -1;
    for (int i = 0; i < SIM_MAX_PRODUCTS; ++i) {
        const Product *p = &s->products[i];
        if (p->active && p->holder == HOLDER_CONVEYOR && p->holder_index == CONV_C2 &&
            (front < 0 || p->s > s->products[front].s))
            front = i;
    }
    if (front >= 0) return variant_of_product(s, front);
    if (s->robot_task[ROBOT_01] == TASK_UNLOAD_CNC) return variant_of_product(s, s->robot_product[ROBOT_01]);
    return variant_of_product(s, s->station[STATION_CNC].product);
}

void orders_cap_feeder_step(Simulation *s, float dt)
{
    OrderSystem *o = &s->orders;
    if (o->cap_purging) {
        o->cap_timer += dt;
        s->cap_ready = false;
        if (o->cap_timer < CAP_PURGE_TIME) return;
        o->cap_purging = false;
        o->cap_colour = VARIANTS[o->cap_target_variant].cap_colour;
        s->cap_ready = true;
        s->anim.cap_transform = transform_translation_v(s->layout.cap_feeder);
        orders_gantt_end(o, GANTT_CAP, s->time);
        sim_log(s, EVENT_INFO, "Cap feeder loaded with %s caps", cap_colour_name(o->cap_colour));
        return;
    }
    if (s->cap_held) return;
    int want = cap_demand(s);
    if (want < 0 || VARIANTS[want].cap_colour == o->cap_colour) return;
    o->cap_purging = true;
    o->cap_target_variant = want;
    o->cap_timer = 0.0f;
    s->cap_ready = false;
    o->cap_changeovers++;
    orders_gantt_begin(o, GANTT_CAP, GANTT_SETUP, want, s->time);
    sim_log(s, EVENT_INFO, "Cap feeder purging: %s to %s", cap_colour_name(o->cap_colour),
            cap_colour_name(VARIANTS[want].cap_colour));
}
