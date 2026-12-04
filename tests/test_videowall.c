/* Feature 12: video wall and andon board layout logic. */
#include <string.h>

#include "test_common.h"
#include "transformations.h"
#include "videowall_layout.h"

static void test_schedule_rate(void)
{
    VwSchedule s;
    vw_schedule_init(&s, 8.0f);
    CHECK_NEAR(s.period, 0.125, 1e-9);
    CHECK(vw_schedule_due(&s, 0.0));          /* first frame always draws */
    CHECK(!vw_schedule_due(&s, 0.01));
    CHECK(!vw_schedule_due(&s, 0.124));
    CHECK(vw_schedule_due(&s, 0.125));
    /* 60 fps for 10 s: 80 refreshes at 8 Hz (plus the first). */
    vw_schedule_init(&s, 8.0f);
    int n = 0;
    for (int f = 0; f <= 600; ++f) n += vw_schedule_due(&s, f / 60.0);
    CHECK(n >= 80 && n <= 81);
}

static void test_schedule_no_backlog(void)
{
    VwSchedule s;
    vw_schedule_init(&s, 5.0f);
    CHECK(vw_schedule_due(&s, 0.0));
    CHECK(vw_schedule_due(&s, 3.0));          /* long stall: one refresh ... */
    CHECK(!vw_schedule_due(&s, 3.01));        /* ... and no burst afterwards */
    CHECK_NEAR(s.next, 3.2, 1e-9);
}

static void test_andon_state(void)
{
    CHECK(andon_state(MACHINE_WORKING, SIM_RUNNING) == ANDON_RUNNING);
    CHECK(andon_state(MACHINE_WAITING, SIM_RUNNING) == ANDON_WAITING);
    CHECK(andon_state(MACHINE_IDLE, SIM_RUNNING) == ANDON_WAITING);
    CHECK(andon_state(MACHINE_FAULT, SIM_RUNNING) == ANDON_FAULT);
    CHECK(andon_state(MACHINE_STOPPED, SIM_RUNNING) == ANDON_STOPPED);
    CHECK(andon_state(MACHINE_WORKING, SIM_PAUSED) == ANDON_STOPPED);
    CHECK(andon_state(MACHINE_WORKING, SIM_READY) == ANDON_STOPPED);
    CHECK(andon_state(MACHINE_WORKING, SIM_ESTOP) == ANDON_FAULT);
    CHECK(strcmp(andon_state_name(ANDON_FAULT), "FAULT") == 0);
}

static void test_mimic_fit(void)
{
    Vec3 p[3] = {vec3(-20, 0, -8), vec3(20, 0, -6), vec3(18, 0, 8)};
    MimicMap m = mimic_fit(p, 3, 10, 20, 400, 100, 5);
    float x, y;
    mimic_map_point(&m, vec3(-20, 0, -8), &x, &y);
    CHECK_NEAR(x, 15, 1e-4);
    CHECK_NEAR(y, 25, 1e-4);                   /* north-west corner -> top left */
    mimic_map_point(&m, vec3(20, 0, 8), &x, &y);
    CHECK_NEAR(x, 405, 1e-4);
    CHECK_NEAR(y, 115, 1e-4);                  /* south-east corner -> bottom right */
    mimic_map_point(&m, vec3(0, 0, 0), &x, &y);
    CHECK_NEAR(x, 210, 1e-4);
    CHECK_NEAR(y, 70, 1e-4);
    /* order along the line is preserved */
    float xa, xb, ya;
    mimic_map_point(&m, vec3(-5, 0, -6), &xa, &ya);
    mimic_map_point(&m, vec3(5, 0, -6), &xb, &ya);
    CHECK(xa < xb);
    /* degenerate axis: centred, finite */
    Vec3 q[2] = {vec3(0, 0, 3), vec3(10, 0, 3)};
    m = mimic_fit(q, 2, 0, 0, 100, 50, 0);
    mimic_map_point(&m, vec3(5, 0, 3), &x, &y);
    CHECK_NEAR(x, 50, 1e-4);
    CHECK_NEAR(y, 25, 1e-4);
}

static void test_station_points(void)
{
    FactoryLayout L;
    memset(&L, 0, sizeof(L));
    L.conveyor_start[CONV_C1] = vec3(-17.5f, 0.9f, -6);
    L.robot_base[ROBOT_01] = transform_translation(-8, 0, -6);
    L.robot_base[ROBOT_02] = transform_translation(4, 0, -6);
    L.cnc_fixture = vec3(-8, 0.9f, -7.45f);
    L.pallet_origin = vec3(18.85f, 0.15f, 7.35f);
    Vec3 out[STATION_COUNT];
    mimic_station_points(&L, out);
    CHECK_VEC3(out[STATION_RAW_STORAGE], -17.5, 0.9, -6, 1e-6);
    CHECK_VEC3(out[STATION_ROBOT01], -8, 0, -6, 1e-6);
    CHECK_VEC3(out[STATION_ROBOT02], 4, 0, -6, 1e-6);
    CHECK_VEC3(out[STATION_CNC], -8, 0.9, -7.45, 1e-6);
    CHECK_VEC3(out[STATION_PALLETIZER], 18.85, 0.15, 7.35, 1e-6);
}

static void test_line_figures(void)
{
    SimCounters c;
    memset(&c, 0, sizeof(c));
    CHECK_NEAR(vw_first_pass_yield(&c), -1.0, 1e-9);
    c.passed = 9;
    c.failed = 1;
    CHECK_NEAR(vw_first_pass_yield(&c), 0.9, 1e-6);

    StationStatus st;
    memset(&st, 0, sizeof(st));
    CHECK_NEAR(vw_station_cycle_time(&st), 0.0, 1e-9);
    st.cycles = 4;
    st.busy_time = 50.0;
    CHECK_NEAR(vw_station_cycle_time(&st), 12.5, 1e-6);

    for (int i = 0; i < SIM_THROUGHPUT_BINS; ++i) c.throughput[i] = i;
    c.throughput_head = 4; /* bin 4 is the newest */
    int s[SIM_THROUGHPUT_BINS];
    int peak = vw_throughput_series(&c, s);
    CHECK(peak == SIM_THROUGHPUT_BINS - 1);
    CHECK(s[0] == 5);                          /* oldest */
    CHECK(s[SIM_THROUGHPUT_BINS - 1] == 4);    /* newest last */
}

int main(void)
{
    RUN(test_schedule_rate);
    RUN(test_schedule_no_backlog);
    RUN(test_andon_state);
    RUN(test_mimic_fit);
    RUN(test_station_points);
    RUN(test_line_figures);
    return test_summary("videowall");
}
