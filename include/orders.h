#ifndef FACTORY_ORDERS_H
#define FACTORY_ORDERS_H

/*
 * Customer orders, product variants and changeovers (feature 8).
 *
 * A variant (SKU) fixes the housing type, the cap colour, the CNC program
 * time, the inspection tolerance and the CNC tool pocket. A deterministic
 * generator creates customer orders; a dispatch rule (FIFO, EDD, SPT, with an
 * optional same-variant batching preference) decides which order the raw
 * part spawner serves next. When the variant changes the CNC changes its tool
 * (setup) and the assembly cap feeder purges to the new colour (setup).
 *
 * The pure order-book functions work on an OrderSystem alone (unit tested);
 * the orders_sim_* / orders_cap_feeder_step functions are the glue called
 * from the simulation's hooks.
 */

#include <stdbool.h>
#include <stdint.h>

#include "matrix.h"

struct Simulation;

#define VARIANT_COUNT 4
#define CAP_COLOUR_COUNT 4
#define TOOL_POCKETS 8
#define ORDER_CAPACITY 40
#define ORDER_PART_SLOTS 96 /* one tag per product slot; equals SIM_MAX_PRODUCTS (checked in orders.c) */
#define GANTT_CAPACITY 96
#define GANTT_WINDOW_SECONDS 300.0
#define VARIANT_REFERENCE_PROGRAM_TIME 5.0f /* s: program time that equals the machining-time setting */
#define VARIANT_NOMINAL_TOLERANCE_MM 0.05f  /* tolerance at which the defect rate equals the setting */
#define CNC_SETUP_TIME 9.0f                 /* s: automatic tool change, retract to return */
#define CAP_PURGE_TIME 6.0f                 /* s: cap feeder purge and colour switch */
#define BATCH_MAX_ORDERS 4                  /* batching never chains more same-variant orders than this */

/* Demand model of the order generator (about 80 % of the line's good-part capacity) */
#define ORDER_INITIAL_BACKLOG 6  /* orders booked at t = 0 */
#define ORDER_GAP_MIN 100.0      /* s between arrivals, uniform */
#define ORDER_GAP_MAX 190.0
#define ORDER_QTY_MIN 2
#define ORDER_QTY_MAX 5
#define ORDER_CUSTOMERS 12
#define ORDER_PRIORITIES 3       /* 1 = urgent (tighter due date) .. 3 = normal */
#define ORDER_DUE_BASE 420.0     /* s: about one line lead time plus allowance */
#define ORDER_DUE_PER_PART 45.0  /* s per ordered part */
#define ORDER_DUE_JITTER 240.0   /* s of random extra slack */

typedef enum { CAP_BLUE, CAP_ORANGE, CAP_GREEN, CAP_RED } CapColour;

typedef struct {
    const char *sku;
    const char *name;
    int housing;        /* product category 0..2 (Housing A/B/C) */
    int cap_colour;     /* CapColour */
    float program_time; /* s at the reference machining time */
    float tolerance_mm; /* inspection tolerance (+/-) */
    int tool_pocket;    /* CNC magazine pocket of the variant's tool */
} Variant;

typedef enum { ORDER_QUEUED, ORDER_IN_PRODUCTION, ORDER_COMPLETED, ORDER_LATE, ORDER_STATE_COUNT } OrderState;
typedef enum { DISPATCH_FIFO, DISPATCH_EDD, DISPATCH_SPT, DISPATCH_RULE_COUNT } DispatchRule;

typedef struct {
    DispatchRule rule;
    bool batching; /* prefer queued orders of the variant now on the line */
} OrderPolicy;

typedef struct {
    bool used;
    int id, customer, variant, quantity, priority; /* priority 1 = urgent .. 3 = normal */
    double arrival, due;
    double started, finished; /* -1 until the first release / the last good part */
    int released, good, rejected;
} Order;

typedef struct {
    int order;   /* book slot, -1 = untagged */
    int variant;
} OrderPart;

typedef enum { GANTT_CNC, GANTT_CAP, GANTT_RESOURCE_COUNT } GanttResource;
typedef enum { GANTT_RUN, GANTT_SETUP } GanttKind;

typedef struct {
    double start, end; /* end < 0: still open */
    int resource, kind, variant;
} GanttBlock;

typedef struct {
    OrderPolicy policy;
    Order book[ORDER_CAPACITY];
    OrderPart part[ORDER_PART_SLOTS];
    uint32_t rng; /* order stream: own xorshift32 seeded from the simulation seed */
    int next_id;
    double next_arrival;
    int refused; /* arrivals not booked because the book was full of open orders */

    int current;      /* order being released, -1 none */
    int last_variant; /* variant of the last released part */
    int batch_run;    /* consecutive orders started with last_variant */

    int cnc_variant;      /* tool in the spindle */
    int cnc_from_variant; /* tool before the running change */
    float magazine_angle, magazine_from;

    int cap_colour; /* colour loaded in the cap feeder */
    int cap_target_variant;
    bool cap_purging;
    float cap_timer;

    GanttBlock gantt[GANTT_CAPACITY];
    int gantt_head, gantt_count;
    int gantt_open[GANTT_RESOURCE_COUNT];

    int orders_completed, orders_on_time;
    double lead_time_sum, tardiness_sum;
    int cnc_changeovers, cap_changeovers;
    double setup_seconds[GANTT_RESOURCE_COUNT], run_seconds[GANTT_RESOURCE_COUNT];
} OrderSystem;

typedef struct {
    int open, late_open, completed, wip;
    float on_time_pct, avg_lead_time, avg_tardiness, setup_share;
    int cnc_changeovers, cap_changeovers;
} OrderKpis;

const Variant *variant_get(int v);
void cap_colour_rgba(int colour, float out[4]);
const char *cap_colour_name(int colour);
const char *dispatch_rule_name(DispatchRule rule);
const char *order_state_name(OrderState state);

/* Order book (pure) */
void orders_clear(OrderSystem *o, OrderPolicy policy); /* empty book, tool and cap of variant 0 */
void orders_reset(OrderSystem *o, uint32_t seed, OrderPolicy policy); /* clear + initial backlog */
int orders_add(OrderSystem *o, int customer, int variant, int quantity, int priority, double arrival, double due);
int orders_generate(OrderSystem *o, double now); /* books arrivals up to now; returns refused count */
OrderState order_state(const Order *ord, double now);
int order_wip(const Order *ord);
int order_parts_needed(const Order *ord); /* parts still to release (replacements included) */
int orders_next_release(const OrderSystem *o); /* book slot that gets the next raw part, -1 none */
void orders_on_release(OrderSystem *o, int order, int part_slot, double now);
int orders_on_part_good(OrderSystem *o, int part_slot, double now); /* returns the slot if the order completed */
int orders_on_part_rejected(OrderSystem *o, int part_slot);       /* returns the order slot */
int orders_part_variant(const OrderSystem *o, int part_slot);
int orders_queue(const OrderSystem *o, int *out, int max); /* not started orders in dispatch order */
void orders_kpis(const OrderSystem *o, double now, double elapsed, OrderKpis *out);

/* Variant-dependent process parameters */
float orders_machining_time(const OrderSystem *o, int part_slot, float base_time);
float orders_defect_rate(const OrderSystem *o, int part_slot, float base_rate);

/* Changeovers and the Gantt log */
bool orders_cnc_setup_begin(OrderSystem *o, int variant, double now); /* true: tool change needed and started */
bool orders_cnc_setup_update(OrderSystem *o, float timer, Vec3 pocket_offset, Vec3 *head_offset, double now);
void orders_gantt_begin(OrderSystem *o, int resource, int kind, int variant, double now);
void orders_gantt_end(OrderSystem *o, int resource, double now);
const GanttBlock *orders_gantt_block(const OrderSystem *o, int newest_index); /* NULL past the end */

/* Simulation glue */
void orders_sim_step(struct Simulation *s);
void orders_sim_part_good(struct Simulation *s, int part_slot);
void orders_sim_part_rejected(struct Simulation *s, int part_slot);
void orders_cap_feeder_step(struct Simulation *s, float dt);

#endif
