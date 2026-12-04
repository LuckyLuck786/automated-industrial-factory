/* Feature 08 tests: variant table, dispatch rules (FIFO, EDD, SPT), batching,
 * order accounting with rejects, the order generator, the tool change motion
 * and determinism of the full line with orders and changeovers. The line
 * fixture is the one in test_production.c (OpenGL coordinates: x east, y up,
 * z south). */
#include <string.h>

#include "orders.h"
#include "simulation.h"
#include "transformations.h"
#include "test_common.h"

static RobotGeometry robot_geometry(void)
{
    RobotGeometry g;
    Vec3 offsets[KIN_DOF] = {{0, 0.37f, 0}, {0.20f, 0.45f, 0}, {0, 0.90f, 0},
                             {0.30f, 0.12f, 0}, {0.62f, 0, 0}, {0.14f, 0, 0}};
    for (int i = 0; i < KIN_DOF; ++i) g.offset[i] = offsets[i];
    g.tcp_offset = vec3(0.26f, 0, 0);
    robot_set_structure(&g);
    return g;
}

static Gripper gripper(void)
{
    Gripper gr;
    AABB jaw = aabb_make(vec3(-0.09f, -0.07f, -0.0175f), vec3(0.09f, 0.07f, 0.0175f));
    gripper_init(&gr, vec3(0.25f, 0, -0.1975f), vec3(0.25f, 0, 0.1975f), jaw, jaw);
    return gr;
}

/* Blender box (x, y, z ranges) converted to an OpenGL AABB. */
static AABB blender_box(float x0, float x1, float y0, float y1, float z0, float z1)
{
    return aabb_make(vec3(x0, z0, -y1), vec3(x1, z1, -y0));
}

static FactoryLayout fixture_layout(void)
{
    FactoryLayout L;
    memset(&L, 0, sizeof(L));
    const float y = 0.9f;
    L.conveyor_start[CONV_C1] = vec3(-17.5f, y, -6.0f);
    L.conveyor_end[CONV_C1] = vec3(-9.15f, y, -6.0f);
    L.conveyor_start[CONV_C2] = vec3(-6.95f, y, -6.0f);
    L.conveyor_end[CONV_C2] = vec3(2.85f, y, -6.0f);
    L.conveyor_start[CONV_C3] = vec3(5.15f, y, -6.0f);
    L.conveyor_end[CONV_C3] = vec3(15.0f, y, -6.0f);
    L.curve = bezier_make(vec3(15.0f, y, -6.0f), vec3(15.8837f, y, -6.0f), vec3(16.6f, y, -5.2837f), vec3(16.6f, y, -4.4f));
    L.conveyor_start[CONV_C4] = vec3(16.6f, y, -4.4f);
    L.conveyor_end[CONV_C4] = vec3(16.6f, y, 7.6f);

    Vec3 bases[ROBOT_COUNT] = {{-8.0f, 0, -6.0f}, {4.0f, 0, -6.0f}};
    for (int r = 0; r < ROBOT_COUNT; ++r) {
        L.robot_base[r] = mat4_multiply(transform_translation_v(bases[r]), transform_rotation_y(DEG2RAD(90.0f)));
        L.robot_geometry[r] = robot_geometry();
        L.robot_gripper[r] = gripper();
    }
    L.cnc_fixture = vec3(-8.0f, 0.9f, -7.45f);
    L.asm_fixture = vec3(4.0f, 0.9f, -7.45f);
    L.cap_feeder = vec3(5.15f, 0.9f, -7.15f);
    L.inspect_point = vec3(9.0f, y, -6.0f);
    L.sorter_point = vec3(12.5f, y, -6.0f);
    L.pusher_rest = vec3(12.5f, 1.0f, -5.61f);
    L.reject_chute = vec3(12.5f, 0.88f, -6.37f);
    L.reject_bin = vec3(12.5f, 0.06f, -7.55f);
    L.package_point = vec3(16.6f, y, 1.0f);
    L.pallet_origin = vec3(18.85f, 0.15f, 7.35f);
    L.gantry_home = vec3(16.6f, 1.35f, 7.35f);
    L.product_size = vec3(0.30f, 0.20f, 0.24f);
    L.box_size = vec3(0.36f, 0.27f, 0.30f);
    L.cap_size = vec3(0.12f, 0.07f, 0.12f);
    L.cnc_tool_pocket = vec3(-0.53f, -0.07f, -0.45f);

    /* CNC enclosure around the robot 01 cell (door opening x -8.85..-7.15, z 0.78..2.14). */
    const float x0 = -9.3f, x1 = -6.7f, y0 = 7.05f, y1 = 9.55f;
    AABB obs[] = {
        blender_box(x0, x0 + 0.08f, y0, y1, 0.12f, 2.3f),
        blender_box(x1 - 0.08f, x1, y0, y1, 0.12f, 2.3f),
        blender_box(x0, x1, y1 - 0.08f, y1, 0.12f, 2.3f),
        blender_box(x0, x1, y0, y1, 2.22f, 2.3f),
        blender_box(x0 + 0.08f, x1 - 0.08f, y0, y0 + 0.08f, 0.12f, 0.78f),
        blender_box(x0 + 0.08f, x1 - 0.08f, y0, y0 + 0.08f, 2.14f, 2.22f),
        blender_box(x0 + 0.08f, -8.85f, y0, y0 + 0.08f, 0.78f, 2.14f),
        blender_box(-7.15f, x1 - 0.08f, y0, y0 + 0.08f, 0.78f, 2.14f),
        blender_box(5.15f - 0.075f, 5.15f + 0.075f, 7.15f + 0.195f, 7.15f + 0.345f, 0.87f, 1.515f), /* cap magazine */
    };
    L.obstacle_count = (int)(sizeof(obs) / sizeof(obs[0]));
    for (int i = 0; i < L.obstacle_count; ++i) {
        L.obstacles[i] = obs[i];
        strcpy(L.obstacle_name[i], "fixture obstacle");
    }
    return L;
}

static const OrderPolicy FIFO = {DISPATCH_FIFO, false};

/* Releases parts one at a time and completes each at once (no rejects);
 * records the order slots in the sequence they were started. */
static int run_book(OrderSystem *o, int *started, int max, int *variant_switches)
{
    int n = 0, switches = 0, last_variant = -1;
    double t = 0.0;
    for (int guard = 0; guard < 1000; ++guard) {
        int k = orders_next_release(o);
        if (k < 0) break;
        if (o->book[k].started < 0.0 && n < max) started[n++] = k;
        if (last_variant >= 0 && o->book[k].variant != last_variant) switches++;
        last_variant = o->book[k].variant;
        orders_on_release(o, k, 0, t);
        t += 20.0;
        orders_on_part_good(o, 0, t);
    }
    if (variant_switches) *variant_switches = switches;
    return n;
}

static void test_variant_table(void)
{
    bool pocket_used[TOOL_POCKETS] = {false}, colour_used[CAP_COLOUR_COUNT] = {false};
    for (int v = 0; v < VARIANT_COUNT; ++v) {
        const Variant *var = variant_get(v);
        CHECK(var != NULL);
        CHECK(var->housing >= 0 && var->housing < PRODUCT_CATEGORY_COUNT);
        CHECK(var->program_time > 0.0f && var->tolerance_mm > 0.0f);
        CHECK(var->tool_pocket >= 0 && var->tool_pocket < TOOL_POCKETS && !pocket_used[var->tool_pocket]);
        CHECK(var->cap_colour >= 0 && var->cap_colour < CAP_COLOUR_COUNT && !colour_used[var->cap_colour]);
        pocket_used[var->tool_pocket] = colour_used[var->cap_colour] = true;
    }
    CHECK(variant_get(VARIANT_COUNT) == NULL && variant_get(-1) == NULL);
}

/* Three orders whose arrival, due and processing orders all differ. */
static void three_orders(OrderSystem *o, OrderPolicy policy)
{
    orders_clear(o, policy);
    orders_add(o, 1, 0, 5, 2, 0.0, 900.0);  /* slot 0: first in, due last, 5 x 5.0 s = 25 s */
    orders_add(o, 2, 1, 3, 2, 10.0, 300.0); /* slot 1: due first, 3 x 6.5 s = 19.5 s */
    orders_add(o, 3, 2, 2, 2, 20.0, 600.0); /* slot 2: shortest, 2 x 4.0 s = 8 s */
}

static void test_dispatch_rules(void)
{
    static OrderSystem o;
    int seq[3];
    three_orders(&o, FIFO);
    CHECK(run_book(&o, seq, 3, NULL) == 3);
    CHECK(seq[0] == 0 && seq[1] == 1 && seq[2] == 2);

    three_orders(&o, (OrderPolicy){DISPATCH_EDD, false});
    CHECK(run_book(&o, seq, 3, NULL) == 3);
    CHECK(seq[0] == 1 && seq[1] == 2 && seq[2] == 0);

    three_orders(&o, (OrderPolicy){DISPATCH_SPT, false});
    CHECK(run_book(&o, seq, 3, NULL) == 3);
    CHECK(seq[0] == 2 && seq[1] == 1 && seq[2] == 0);

    /* The displayed queue uses the same order as the dispatcher. */
    three_orders(&o, (OrderPolicy){DISPATCH_EDD, false});
    int q[ORDER_CAPACITY];
    CHECK(orders_queue(&o, q, ORDER_CAPACITY) == 3);
    CHECK(q[0] == 1 && q[1] == 2 && q[2] == 0);
    CHECK(orders_next_release(&o) == q[0]);

    /* An order keeps the line until all its parts are released. */
    int k = orders_next_release(&o);
    orders_on_release(&o, k, 0, 0.0);
    CHECK(orders_next_release(&o) == k);
    CHECK(order_state(&o.book[k], 0.0) == ORDER_IN_PRODUCTION);
    CHECK(order_state(&o.book[0], 0.0) == ORDER_QUEUED);
    CHECK(order_state(&o.book[0], 1000.0) == ORDER_LATE);
}

/* Alternating variants with close due dates: FIFO changes variant at every order. */
static void alternating_orders(OrderSystem *o, OrderPolicy policy)
{
    orders_clear(o, policy);
    for (int i = 0; i < 8; ++i) orders_add(o, i + 1, i % 2, 2, 2, (double)i, 1000.0 + i);
}

static void test_batching_reduces_changeovers(void)
{
    static OrderSystem o;
    int seq[8], plain = 0, batched = 0;
    alternating_orders(&o, FIFO);
    CHECK(run_book(&o, seq, 8, &plain) == 8);
    alternating_orders(&o, (OrderPolicy){DISPATCH_FIFO, true});
    CHECK(run_book(&o, seq, 8, &batched) == 8);
    printf("    variant switches: FIFO %d, FIFO + batching %d\n", plain, batched);
    CHECK(plain == 7);
    CHECK(batched == 1); /* four orders of each variant, BATCH_MAX_ORDERS = 4 */
    CHECK(o.orders_completed == 8);
}

static void test_completion_with_rejects(void)
{
    static OrderSystem o;
    orders_clear(&o, FIFO);
    int k = orders_add(&o, 7, 3, 3, 1, 0.0, 100.0);
    for (int part = 0; part < 3; ++part) {
        CHECK(orders_next_release(&o) == k);
        orders_on_release(&o, k, part, 1.0 * part);
    }
    CHECK(orders_next_release(&o) == -1); /* all parts released */
    CHECK(order_wip(&o.book[k]) == 3);
    CHECK(orders_on_part_rejected(&o, 1) == k);
    CHECK(order_wip(&o.book[k]) == 2);
    CHECK(orders_next_release(&o) == k); /* replacement part */
    orders_on_release(&o, k, 4, 50.0);
    CHECK(orders_part_variant(&o, 4) == 3);
    CHECK(orders_on_part_good(&o, 0, 90.0) == -1);
    CHECK(orders_on_part_good(&o, 2, 95.0) == -1);
    CHECK(order_state(&o.book[k], 99.0) == ORDER_IN_PRODUCTION);
    CHECK(order_state(&o.book[k], 101.0) == ORDER_LATE);
    CHECK(orders_on_part_good(&o, 4, 130.0) == k);
    const Order *ord = &o.book[k];
    CHECK(ord->released == 4 && ord->good == 3 && ord->rejected == 1 && order_wip(ord) == 0);
    CHECK(order_state(ord, 130.0) == ORDER_COMPLETED);
    OrderKpis kp;
    orders_kpis(&o, 130.0, 130.0, &kp);
    CHECK(kp.completed == 1 && kp.open == 0 && kp.wip == 0);
    CHECK_NEAR(kp.on_time_pct, 0.0, 1e-6);
    CHECK_NEAR(kp.avg_lead_time, 130.0, 1e-4);
    CHECK_NEAR(kp.avg_tardiness, 30.0, 1e-4);
    CHECK(orders_on_part_good(&o, 4, 140.0) == -1); /* untagged slot: no double count */
}

static void test_generator(void)
{
    static OrderSystem a, b, c;
    orders_reset(&a, 42u, FIFO);
    orders_reset(&b, 42u, FIFO);
    orders_reset(&c, 43u, FIFO);
    orders_generate(&a, 1800.0);
    orders_generate(&b, 1800.0);
    orders_generate(&c, 1800.0);
    CHECK(memcmp(a.book, b.book, sizeof(a.book)) == 0);
    CHECK(memcmp(a.book, c.book, sizeof(a.book)) != 0);
    int n = 0;
    double last_arrival = 0.0;
    for (int i = 0; i < ORDER_CAPACITY; ++i) {
        const Order *ord = &a.book[i];
        if (!ord->used) continue;
        n++;
        CHECK(ord->quantity >= ORDER_QTY_MIN && ord->quantity <= ORDER_QTY_MAX);
        CHECK(ord->customer >= 1 && ord->customer <= ORDER_CUSTOMERS);
        CHECK(ord->priority >= 1 && ord->priority <= ORDER_PRIORITIES);
        CHECK(variant_get(ord->variant) != NULL);
        CHECK(ord->due > ord->arrival);
        CHECK(ord->arrival >= last_arrival);
        last_arrival = ord->arrival;
    }
    CHECK(n >= ORDER_INITIAL_BACKLOG + (int)(1800.0 / ORDER_GAP_MAX));
    CHECK(n <= ORDER_INITIAL_BACKLOG + (int)(1800.0 / ORDER_GAP_MIN));
}

static void test_cnc_setup_motion(void)
{
    static OrderSystem o;
    orders_clear(&o, FIFO);
    CHECK(!orders_cnc_setup_begin(&o, 0, 0.0)); /* tool already loaded */
    CHECK(orders_cnc_setup_begin(&o, 2, 0.0));
    Vec3 pocket = vec3(-0.53f, -0.07f, -0.45f), head = vec3(0, 0, 0);
    float lowest = 1.0f, furthest = 0.0f, t = 0.0f;
    bool done = false;
    while (!done && t <= CNC_SETUP_TIME + 0.1f) {
        t += SIM_DT;
        done = orders_cnc_setup_update(&o, t, pocket, &head, t);
        if (head.y < lowest) lowest = head.y;
        if (fabsf(head.x) > fabsf(furthest)) furthest = head.x;
    }
    CHECK(done);
    CHECK_NEAR(t, CNC_SETUP_TIME, 0.02);
    CHECK_NEAR(lowest, pocket.y, 1e-4);   /* spindle seated on the holder */
    CHECK_NEAR(furthest, pocket.x, 1e-4); /* reached the pickup pocket */
    CHECK_VEC3(head, 0, 0, 0, 1e-6);
    CHECK_NEAR(o.magazine_angle, 2.0f * MATH_PI * (float)variant_get(2)->tool_pocket / TOOL_POCKETS, 1e-5);
    CHECK(o.cnc_changeovers == 1);
    CHECK_NEAR(o.setup_seconds[GANTT_CNC], CNC_SETUP_TIME, 0.02);
}

static void run_line(Simulation *s, OrderPolicy policy, float seconds, int *faults)
{
    FactoryLayout L = fixture_layout();
    SimSettings st = sim_default_settings();
    sim_init(s, &L, &st);
    s->orders.policy = policy;
    sim_reset(s); /* the policy survives Reset */
    sim_command(s, SIM_CMD_START);
    *faults = 0;
    for (int i = 0; i < (int)(seconds / SIM_DT); ++i) {
        sim_step(s, SIM_DT);
        if (s->robots[0].collision || s->robots[1].collision || (s->alarms & (ALARM_R1_IK | ALARM_R2_IK)))
            (*faults)++;
    }
}

static void test_line_accounting_and_determinism(void)
{
    static Simulation a, b, c;
    int fa, fb, fc;
    run_line(&a, (OrderPolicy){DISPATCH_EDD, false}, 900.0f, &fa);
    run_line(&b, (OrderPolicy){DISPATCH_EDD, false}, 900.0f, &fb);
    run_line(&c, (OrderPolicy){DISPATCH_EDD, true}, 900.0f, &fc);
    CHECK(a.orders.policy.rule == DISPATCH_EDD && c.orders.policy.batching);
    CHECK(fa == 0 && fb == 0 && fc == 0);

    /* Every released part belongs to an order; good parts and rejects add up. */
    int released = 0, good = 0, rejected = 0, wip = 0;
    for (int i = 0; i < ORDER_CAPACITY; ++i) {
        const Order *ord = &a.orders.book[i];
        if (!ord->used) continue;
        released += ord->released;
        good += ord->good;
        rejected += ord->rejected;
        wip += order_wip(ord);
        CHECK(ord->good <= ord->quantity);
    }
    const SimCounters *k = &a.counters;
    printf("    900 s EDD: spawned %d, completed %d, rejected %d, orders done %d, CNC changes %d, cap purges %d\n",
           k->spawned, k->completed, k->rejected, a.orders.orders_completed, a.orders.cnc_changeovers,
           a.orders.cap_changeovers);
    CHECK(released == k->spawned && good == k->completed && rejected == k->rejected);
    CHECK(wip == sim_products_in_process(&a));
    CHECK(k->completed >= 10 && a.orders.orders_completed >= 2);
    CHECK(a.orders.cnc_changeovers >= 1 && a.orders.cap_changeovers >= 1);

    /* Determinism: same seed and policy give the same book, KPIs and robot pose. */
    CHECK(memcmp(a.orders.book, b.orders.book, sizeof(a.orders.book)) == 0);
    CHECK(a.orders.cnc_changeovers == b.orders.cnc_changeovers && a.counters.completed == b.counters.completed);
    CHECK(memcmp(a.robots[0].q, b.robots[0].q, sizeof(a.robots[0].q)) == 0);

    /* Same order stream with batching: no more tool changes than without. */
    printf("    900 s EDD + batching: CNC changes %d, cap purges %d\n", c.orders.cnc_changeovers,
           c.orders.cap_changeovers);
    CHECK(c.orders.cnc_changeovers <= a.orders.cnc_changeovers);
}

int main(void)
{
    RUN(test_variant_table);
    RUN(test_dispatch_rules);
    RUN(test_batching_reduces_changeovers);
    RUN(test_completion_with_rejects);
    RUN(test_generator);
    RUN(test_cnc_setup_motion);
    RUN(test_line_accounting_and_determinism);
    return test_summary("test_orders");
}
