/*
 * test_asrs.c - AS/RS stacker crane: trapezoidal and triangular velocity
 * profiles, cycle time formula, slot assignment rules, inventory conservation
 * and determinism. The fixture mirrors the exported layout (OpenGL coordinates).
 */
#include <string.h>

#include "asrs.h"
#include "test_common.h"

#define DT (1.0f / 120.0f)
#define BAY_PITCH 0.85f
#define LEVEL0 1.40f
#define LEVEL_PITCH 0.75f
#define LANE_TOP 0.75f
#define AISLE_Z (-13.0f)
#define SOUTH_Z (-11.75f)
#define NORTH_Z (-14.25f)
#define PD_X (-14.5f)
#define IN_X (-15.35f)
#define PD_END_Z (-10.7f)
#define LINE_INTERVAL 40.0f /* s between tote requests: at least twice the real demand (8 castings per tote) */

static AsrsLayout fixture(void)
{
    AsrsLayout L;
    memset(&L, 0, sizeof(L));
    L.present = true;
    for (int side = 0; side < ASRS_SIDES; ++side)
        for (int b = 0; b < ASRS_BAYS; ++b)
            for (int l = 0; l < ASRS_LEVELS; ++l)
                L.slot[asrs_slot_index(side, b, l)] =
                    vec3(PD_X + (float)(b - 3) * BAY_PITCH, LEVEL0 + (float)l * LEVEL_PITCH, side ? NORTH_Z : SOUTH_Z);
    L.home = vec3(PD_X, LANE_TOP, AISLE_Z);
    L.out_drop = vec3(PD_X, LANE_TOP, SOUTH_Z);
    L.out_end = vec3(PD_X, LANE_TOP, PD_END_Z);
    L.in_pick = vec3(IN_X, LANE_TOP, SOUTH_Z);
    L.in_entry = vec3(IN_X, LANE_TOP, PD_END_Z);
    return L;
}

static void test_trapezoid_profile(void)
{
    /* D = 4 m, v = 1.6, a = 1.6: v^2/a = 1.6 < 4, so trapezoid: T = D/v + v/a = 3.5 s. */
    float d = 4.0f, v = 1.6f, a = 1.6f;
    float T = asrs_profile_time(d, v, a);
    CHECK_NEAR(T, 3.5f, 1e-5);
    CHECK_NEAR(asrs_profile_distance(T, d, v, a), d, 1e-5);
    CHECK_NEAR(asrs_profile_distance(0.5f, d, v, a), 0.5f * a * 0.25f, 1e-5); /* accelerating */
    CHECK_NEAR(asrs_profile_velocity(1.75f, d, v, a), v, 1e-5);               /* cruising at vmax */
    CHECK_NEAR(asrs_profile_distance(T * 0.5f, d, v, a), d * 0.5f, 1e-4);    /* symmetric */
    /* Numerical integral of the velocity equals the distance. */
    double s = 0.0;
    for (float t = 0.0f; t < T; t += 1e-4f) s += asrs_profile_velocity(t + 0.5e-4f, d, v, a) * 1e-4;
    CHECK_NEAR(s, d, 2e-3);
}

static void test_triangular_profile(void)
{
    /* D = 1 m, v = 3, a = 2: v^2/a = 4.5 > 1, so triangular: T = 2 sqrt(D/a), vp = sqrt(D a) < v. */
    float d = 1.0f, v = 3.0f, a = 2.0f;
    float T = asrs_profile_time(d, v, a);
    CHECK_NEAR(T, 2.0f * sqrtf(d / a), 1e-5);
    float vp = asrs_profile_velocity(T * 0.5f - 1e-4f, d, v, a);
    CHECK_NEAR(vp, sqrtf(d * a), 1e-3);
    CHECK(vp < v);
    CHECK_NEAR(asrs_profile_distance(T * 0.5f, d, v, a), 0.5f, 1e-5);
    CHECK_NEAR(asrs_profile_distance(T + 1.0f, d, v, a), d, 1e-6);
    CHECK_NEAR(asrs_profile_time(0.0f, v, a), 0.0f, 1e-9);
    /* Boundary D = v^2/a: both formulas agree. */
    float db = v * v / a;
    CHECK_NEAR(2.0f * sqrtf(db / a), db / v + v / a, 1e-5);
}

static void run(Asrs *a, float seconds)
{
    for (int i = 0; i < (int)(seconds / DT); ++i) asrs_step(a, DT);
}

static void test_single_cycle_time(void)
{
    AsrsLayout L = fixture();
    Asrs a;
    asrs_init(&a, &L);
    a.replenishing = false;
    int slot = asrs_retrieval_slot(&a);
    CHECK(slot >= 0);
    asrs_request_retrieval(&a);
    asrs_step(&a, DT); /* plans the cycle */
    CHECK(a.cycle == ASRS_CYCLE_RETRIEVE);
    float predicted = asrs_predicted_cycle_time(&a);
    int guard = 0;
    while (a.cycle != ASRS_CYCLE_NONE && guard++ < 120 * 60) {
        asrs_step(&a, DT);
        /* Interlock: forks are out only while travel and lift are stationary. */
        if (fabsf(a.axis[ASRS_AXIS_FORK].pos) > 1e-4f) CHECK(!a.axis[ASRS_AXIS_TRAVEL].moving);
    }
    CHECK(a.cycles == 1);
    /* Measured time differs from t = sum(max(tx, tz) + fork times) only by step quantisation. */
    CHECK_NEAR(a.last_cycle_time, predicted, 12.0 * DT);
    CHECK(a.slots[slot].bin < 0);
    CHECK(a.out_lane.count == 1);
    run(&a, 4.0f);
    CHECK(asrs_bin_ready(&a));
    CHECK(asrs_take_bin(&a));
    CHECK(!asrs_take_bin(&a));
    CHECK(a.taken == 1);
}

static void test_slot_assignment(void)
{
    AsrsLayout L = fixture();
    Asrs a;
    asrs_init(&a, &L);
    for (int i = 0; i < ASRS_SLOT_COUNT; ++i) a.slots[i].bin = -1;
    /* Empty rack: the closest slot to the inbound pick is the lowest level of the same bay. */
    int s = asrs_storage_slot(&a, L.in_pick.x, L.in_pick.y);
    CHECK(s == asrs_slot_index(0, 2, 0));
    a.slots[s].bin = 99;
    int s2 = asrs_storage_slot(&a, L.in_pick.x, L.in_pick.y);
    CHECK(s2 == asrs_slot_index(1, 2, 0)); /* same bay, north side: same travel time, next index */
    /* FIFO: the oldest storage time wins. */
    a.slots[asrs_slot_index(1, 6, 5)].bin = 7;
    a.slots[asrs_slot_index(1, 6, 5)].stored_at = -50.0;
    a.slots[s].stored_at = -10.0;
    CHECK(asrs_retrieval_slot(&a) == asrs_slot_index(1, 6, 5));
    a.slots[asrs_slot_index(1, 6, 5)].reserved = true;
    CHECK(asrs_retrieval_slot(&a) == s);
    /* Full rack: no storage slot. */
    for (int i = 0; i < ASRS_SLOT_COUNT; ++i) a.slots[i].bin = i;
    CHECK(asrs_storage_slot(&a, L.in_pick.x, L.in_pick.y) == -1);
}

static void test_inventory_conservation(void)
{
    AsrsLayout L = fixture();
    Asrs a;
    asrs_init(&a, &L);
    CHECK(asrs_stock(&a) == ASRS_INITIAL_STOCK);
    float line = 0.0f;
    int max_pending = 0, min_stock = ASRS_SLOT_COUNT, max_stock = 0;
    for (int i = 0; i < (int)(3600.0f / DT); ++i) {
        line += DT;
        if (line >= LINE_INTERVAL) { line -= LINE_INTERVAL; asrs_request_retrieval(&a); }
        asrs_step(&a, DT);
        int total = asrs_bins_in_system(&a) + a.taken + a.expired;
        if (total != a.initial_bins + a.arrived) { CHECK(total == a.initial_bins + a.arrived); break; }
        if (a.pending_retrievals > max_pending) max_pending = a.pending_retrievals;
        int st = asrs_stock(&a);
        if (st < min_stock) min_stock = st;
        if (st > max_stock) max_stock = st;
    }
    CHECK(a.cycles_by_type[ASRS_CYCLE_DUAL] > 0);
    CHECK(a.cycles_by_type[ASRS_CYCLE_RETRIEVE] > 0);
    CHECK(a.arrived > 0);
    CHECK(max_pending <= ASRS_BACKLOG_LIMIT + 1);                        /* the crane keeps up */
    CHECK(a.expired >= a.requests - 3);              /* standalone: retrieved bins time out */
    CHECK(min_stock >= ASRS_REORDER_POINT - 6);      /* (s, S) policy holds the stock band */
    CHECK(max_stock <= ASRS_ORDER_UP_TO + 1);
    printf("  1 h: %d cycles (dual %d), avg %.2f s, stock %d..%d, arrived %d, pending max %d\n", a.cycles,
           a.cycles_by_type[ASRS_CYCLE_DUAL], asrs_average_cycle_time(&a), min_stock, max_stock, a.arrived,
           max_pending);
}

static void test_determinism(void)
{
    AsrsLayout L = fixture();
    static Asrs a, b;
    asrs_init(&a, &L);
    asrs_init(&b, &L);
    for (int i = 0; i < (int)(900.0f / DT); ++i) {
        if (i % (int)(LINE_INTERVAL / DT) == 0) { asrs_request_retrieval(&a); asrs_request_retrieval(&b); }
        asrs_step(&a, DT);
        asrs_step(&b, DT);
    }
    CHECK(memcmp(&a, &b, sizeof(a)) == 0);
    CHECK(a.cycles > 0);
}

static void test_absent_layout(void)
{
    AsrsLayout L;
    memset(&L, 0, sizeof(L));
    Asrs a;
    asrs_init(&a, &L);
    asrs_request_retrieval(&a);
    asrs_step(&a, DT);
    CHECK(a.pending_retrievals == 0);
    CHECK(!asrs_bin_ready(&a));
    CHECK(asrs_bins_in_system(&a) == 0);
}

int main(void)
{
    RUN(test_trapezoid_profile);
    RUN(test_triangular_profile);
    RUN(test_single_cycle_time);
    RUN(test_slot_assignment);
    RUN(test_inventory_conservation);
    RUN(test_determinism);
    RUN(test_absent_layout);
    return test_summary("test_asrs");
}
