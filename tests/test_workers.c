/*
 * test_workers.c - worker gait (forward kinematics inputs), walkway paths,
 * speed and separation monitoring, light curtains, determinism and dispatch.
 */
#include <string.h>

#include "simulation.h"
#include "test_common.h"

#define DT SIM_DT

/* Fixture: the factory walkway nodes (blender/layout.py), Blender (x, y). */
static const struct { const char *name; float x, y; } MARKERS[] = {
    {"Spot_Worker_Op_Door", -16.4f, -10.3f},       {"Spot_Worker_Walk_South", -16.0f, -9.2f},
    {"Spot_Worker_Walk_Junction", -16.0f, -11.3f}, {"Spot_Worker_Aisle_West", -16.0f, 1.1f},
    {"Spot_Worker_Aisle_C1", -13.5f, 1.1f},        {"Spot_Worker_Line_C1", -13.5f, 4.6f},
    {"Spot_Worker_Aisle_Cell01", -8.0f, 1.1f},     {"Spot_Worker_Gate01", -8.0f, 2.9f},
    {"Spot_Worker_Cell01_Work", -8.0f, 4.4f},      {"Spot_Worker_Aisle_Cell02", 4.0f, 1.1f},
    {"Spot_Worker_Gate02", 4.0f, 2.9f},            {"Spot_Worker_Cell02_Work", 4.0f, 4.4f},
    {"Spot_Worker_Aisle_Inspect", 9.0f, 1.1f},     {"Spot_Worker_Inspect", 9.0f, 4.4f},
    {"Spot_Worker_Aisle_Sort", 12.5f, 1.1f},       {"Spot_Worker_Sort", 12.5f, 4.4f},
    {"Spot_Worker_Aisle_East", 14.2f, 1.1f},       {"Spot_Worker_Pack", 14.9f, -1.0f},
    {"Spot_Worker_Pallet_West", 15.0f, -7.4f},     {"Spot_Worker_Maint_South", -6.6f, -11.3f},
    {"Spot_Worker_Maint_Entry", -6.6f, -15.15f},   {"Spot_Worker_Maint_Bench", -4.4f, -15.15f},
    {"Spot_Worker_Curtain01_A", -8.36f, 3.7f},     {"Spot_Worker_Curtain01_B", -7.64f, 3.7f},
    {"Spot_Worker_Curtain02_A", 3.64f, 3.7f},      {"Spot_Worker_Curtain02_B", 4.36f, 3.7f},
};

static bool fixture_marker(void *ctx, const char *name, Vec3 *out)
{
    (void)ctx;
    for (size_t i = 0; i < sizeof(MARKERS) / sizeof(MARKERS[0]); ++i)
        if (strcmp(MARKERS[i].name, name) == 0) {
            *out = vec3(MARKERS[i].x, 0.0f, -MARKERS[i].y); /* Blender -> GL */
            return true;
        }
    return false;
}

static AABB fence(float x0, float x1, float y0, float y1)
{
    return aabb_make(vec3(x0, 0.0f, -y1), vec3(x1, 1.9f, -y0));
}

/* Thin fence panels: south runs with a gate gap, north run. */
static int fixture_obstacles(AABB *ob, char (*names)[32])
{
    const float cells[2][2] = {{-10.5f, -5.5f}, {1.5f, 6.5f}};
    const float north[2] = {9.6f, 8.8f};
    int n = 0;
    for (int c = 0; c < 2; ++c) {
        float cx = 0.5f * (cells[c][0] + cells[c][1]);
        ob[n] = fence(cells[c][0], cx - 0.4f, 3.68f, 3.72f);
        snprintf(names[n++], 32, "Fence_Cell%02d_00", c + 1);
        ob[n] = fence(cx + 0.4f, cells[c][1], 3.68f, 3.72f);
        snprintf(names[n++], 32, "Fence_Cell%02d_01", c + 1);
        ob[n] = fence(cells[c][0], cells[c][1], north[c] - 0.02f, north[c] + 0.02f);
        snprintf(names[n++], 32, "Fence_Cell%02d_02", c + 1);
    }
    return n;
}

static WorkerBody fixture_body(void)
{
    WorkerBody b = {0.04f, 0.44f, 0.40f, 0.06f};
    return b;
}

static bool build(WorkerLayout *L)
{
    AABB ob[8];
    char names[8][32];
    int n = fixture_obstacles(ob, names);
    return workers_build_layout(L, fixture_marker, NULL, ob, (const char (*)[32])names, n, fixture_body());
}

static void setup(Simulation *s)
{
    memset(s, 0, sizeof(*s));
    CHECK(build(&s->layout.workers));
    s->robots[0].base_position = vec3(-8.0f, 0.0f, -6.0f);
    s->robots[1].base_position = vec3(4.0f, 0.0f, -6.0f);
    workers_reset(&s->workers, &s->layout.workers);
}

/* ------------------------------------------------------------------ */

static void test_gait_limits_and_period(void)
{
    float q[WJ_COUNT], q1[WJ_COUNT];
    int outside = 0;
    float max_period_error = 0.0f;
    for (int ai = 1; ai <= 4; ++ai) {
        float a = 0.25f * (float)ai;
        for (int i = 0; i <= 200; ++i) {
            float phase = (float)i / 200.0f;
            worker_gait_pose(phase, a, q);
            worker_gait_pose(phase + 1.0f, a, q1);
            for (int j = 0; j < WJ_COUNT; ++j) {
                const WorkerJointInfo *info = worker_joint_info((WorkerJoint)j);
                if (q[j] < info->min_angle - 1e-5f || q[j] > info->max_angle + 1e-5f) outside++;
                max_period_error = fmaxf(max_period_error, fabsf(q[j] - q1[j]));
            }
        }
    }
    CHECK(outside == 0);
    CHECK(max_period_error < 1e-4f);

    /* Legs alternate: half a cycle later the left leg does what the right did. */
    float a[WJ_COUNT], b[WJ_COUNT];
    worker_gait_pose(0.1f, 1.0f, a);
    worker_gait_pose(0.6f, 1.0f, b);
    CHECK_NEAR(a[WJ_HIP_FLEX_L], b[WJ_HIP_FLEX_R], 1e-4);
    CHECK_NEAR(a[WJ_KNEE_L], b[WJ_KNEE_R], 1e-4);
    /* Opposite arm swing: left arm back while the left leg is forward. */
    worker_gait_pose(0.0f, 1.0f, a);
    CHECK(a[WJ_HIP_FLEX_L] > 0.0f && a[WJ_SHOULDER_FLEX_L] < 0.0f);
    /* Swing knee flexion is the largest of the cycle (about 60 degrees). */
    worker_gait_pose(0.70f, 1.0f, a);
    CHECK(a[WJ_KNEE_L] > DEG2RAD(55.0f));

    outside = 0;
    for (int act = WORK_IDLE; act <= WORK_TABLET; ++act)
        for (int i = 0; i < 100; ++i) {
            worker_work_pose((WorkerActivity)act, 0.1f * (float)i, q);
            for (int j = 0; j < WJ_COUNT; ++j) {
                const WorkerJointInfo *info = worker_joint_info((WorkerJoint)j);
                if (q[j] < info->min_angle - 1e-5f || q[j] > info->max_angle + 1e-5f) outside++;
            }
        }
    CHECK(outside == 0);
    CHECK(worker_stride_length(1.25f) > worker_stride_length(0.5f));
}

static void test_pelvis_height(void)
{
    WorkerBody b = fixture_body();
    float q[WJ_COUNT];
    worker_rest_pose(q);
    q[WJ_KNEE_L] = q[WJ_KNEE_R] = 0.0f;
    CHECK_NEAR(worker_pelvis_height(&b, q), 0.94f, 1e-5);
    /* Mid-stance (one straight leg) is higher than double support (both legs splayed). */
    float lo = 1e9f, hi = 0.0f;
    for (int i = 0; i < 100; ++i) {
        worker_gait_pose((float)i / 100.0f, 1.0f, q);
        float h = worker_pelvis_height(&b, q);
        lo = fminf(lo, h);
        hi = fmaxf(hi, h);
    }
    CHECK(hi - lo > 0.01f && hi - lo < 0.08f); /* a slight bob, a few centimetres */
    CHECK(hi <= 0.94f + 1e-5f);
}

static void test_safety_thresholds_and_ramp(void)
{
    CHECK_NEAR(workers_target_scale(3.5f, false), 1.0f, 1e-6);
    CHECK_NEAR(workers_target_scale(2.1f, false), SAFETY_REDUCED_SCALE, 1e-6);
    CHECK_NEAR(workers_target_scale(3.0f, false), 1.0f, 1e-6);
    CHECK_NEAR(workers_target_scale(1.49f, false), 0.0f, 1e-6);
    CHECK_NEAR(workers_target_scale(10.0f, true), 0.0f, 1e-6);

    float s = 1.0f, t = 0.0f, max_step = 0.0f;
    while (s > 0.0f && t < 5.0f) {
        float n = workers_ramp(s, 0.0f, DT);
        max_step = fmaxf(max_step, s - n);
        s = n;
        t += DT;
    }
    CHECK_NEAR(t, 1.0f / SAFETY_DECEL_RATE, 2.0f * DT); /* full stop in 0.5 s */
    CHECK(max_step <= SAFETY_DECEL_RATE * DT + 1e-6f);   /* smooth: bounded change per tick */
    s = workers_ramp(0.0f, 1.0f, DT);
    CHECK_NEAR(s, SAFETY_ACCEL_RATE * DT, 1e-6);
    CHECK_NEAR(workers_ramp(0.3f, 0.3f, DT), 0.3f, 1e-6);
}

static void test_layout(void)
{
    static WorkerLayout L;
    CHECK(build(&L));
    CHECK(L.node_count == 22);
    CHECK(L.worker_count == WORKER_COUNT);
    CHECK(workers_cell_contains(&L, 0, L.node[workers_find_node(&L, "Cell01_Work")]));
    CHECK(!workers_cell_contains(&L, 0, L.node[workers_find_node(&L, "Gate01")]));
    CHECK(workers_cell_contains(&L, 1, L.node[workers_find_node(&L, "Cell02_Work")]));

    /* A missing marker fails loudly. A blocked walkway fails loudly. */
    AABB ob[9];
    char names[9][32];
    int n = fixture_obstacles(ob, names);
    ob[n] = aabb_make(vec3(-1.0f, 0.0f, -1.5f), vec3(1.0f, 1.0f, -0.8f)); /* box on the aisle at y = 1.1 */
    snprintf(names[n++], 32, "Test_Block");
    fprintf(stderr, "(expected error follows)\n");
    CHECK(!workers_build_layout(&L, fixture_marker, NULL, ob, (const char (*)[32])names, n, fixture_body()));
}

static void test_paths_and_schedules(void)
{
    static Simulation s;
    setup(&s);
    bool visited[WORKER_COUNT][WORKER_MAX_STOPS] = {{false}};
    float max_speed = 0.0f, max_turn = 0.0f, max_stop_error = 0.0f;
    bool on_floor = true;
    for (int i = 0; i < (int)(900.0f / DT); ++i) {
        float before[WORKER_COUNT];
        for (int k = 0; k < WORKER_COUNT; ++k) before[k] = s.workers.w[k].heading;
        workers_step(&s.workers, &s, DT);
        for (int k = 0; k < WORKER_COUNT; ++k) {
            const Worker *w = &s.workers.w[k];
            max_speed = fmaxf(max_speed, w->speed);
            float d = fabsf(w->heading - before[k]);
            if (d > MATH_PI) d = 2.0f * MATH_PI - d;
            max_turn = fmaxf(max_turn, d);
            if (w->state == WORKER_DWELL && !w->job_active) {
                const WorkerRoute *r = &s.layout.workers.routes[k];
                max_stop_error = fmaxf(max_stop_error,
                                       vec3_distance(w->position, s.layout.workers.node[r->stops[w->stop].node]));
                visited[k][w->stop] = true;
            }
            on_floor &= w->position.y == 0.0f && w->pelvis_height > 0.8f && w->pelvis_height < 1.0f;
        }
    }
    for (int k = 0; k < WORKER_COUNT; ++k)
        for (int st = 0; st < s.layout.workers.routes[k].stop_count; ++st) CHECK(visited[k][st]);
    CHECK(max_stop_error < 1e-4f); /* every stop is reached exactly */
    CHECK(max_speed <= 1.25f + 1e-5f);
    CHECK(max_turn <= 3.5f * DT + 1e-4f);
    CHECK(on_floor);
}

static void test_constant_speed_along_path(void)
{
    static Simulation s;
    setup(&s);
    Worker *w = &s.workers.w[3]; /* supervisor, aisle walks */
    while (w->state != WORKER_WALK) workers_step(&s.workers, &s, DT);
    /* Measure step lengths at cruising speed: arc length per tick = v dt. */
    int cruise = 0, bad = 0;
    Vec3 prev = w->position;
    for (int i = 0; i < 2000 && w->state == WORKER_WALK; ++i) {
        workers_step(&s.workers, &s, DT);
        float step = vec3_distance(prev, w->position);
        prev = w->position;
        if (w->speed >= 1.25f - 1e-5f && w->state == WORKER_WALK) {
            cruise++;
            if (fabsf(step - 1.25f * DT) > 0.002f) bad++;
        }
    }
    CHECK(cruise > 100);
    CHECK(bad == 0);
}

static void test_cell_access(void)
{
    static Simulation s;
    setup(&s);
    int ticks_inside = 0, inside_moving = 0, trips_logged = 0, reduced_seen = 0;
    for (int i = 0; i < (int)(900.0f / DT); ++i) {
        workers_step(&s.workers, &s, DT);
        for (int c = 0; c < WORKER_CELLS; ++c) {
            if (s.workers.safety[c] == SAFETY_REDUCED) reduced_seen++;
            for (int k = 0; k < WORKER_COUNT; ++k)
                if (workers_cell_contains(&s.layout.workers, c, s.workers.w[k].position)) {
                    ticks_inside++;
                    /* the robot's time step is dt * scale: zero means it holds still */
                    if (workers_speed_scale(&s.workers, c) > 0.0f) inside_moving++;
                }
        }
    }
    for (int i = 0; i < s.event_count; ++i)
        if (strstr(sim_event(&s, i)->text, "Light curtain Cell")) trips_logged++;
    CHECK(ticks_inside > 0);
    CHECK(inside_moving == 0);
    CHECK(s.workers.curtain_trips[0] > 0 && s.workers.curtain_trips[1] > 0);
    CHECK(trips_logged > 0);
    CHECK(reduced_seen > 0);
}

static void test_determinism(void)
{
    static Simulation a, b;
    setup(&a);
    setup(&b);
    for (int i = 0; i < (int)(300.0f / DT); ++i) {
        workers_step(&a.workers, &a, DT);
        workers_step(&b.workers, &b, DT);
    }
    bool same = true;
    for (int k = 0; k < WORKER_COUNT; ++k) {
        same &= memcmp(&a.workers.w[k].position, &b.workers.w[k].position, sizeof(Vec3)) == 0;
        same &= memcmp(a.workers.w[k].q, b.workers.w[k].q, sizeof(a.workers.w[k].q)) == 0;
    }
    same &= memcmp(a.workers.speed_scale, b.workers.speed_scale, sizeof(a.workers.speed_scale)) == 0;
    CHECK(same);
}

static void test_dispatch_and_floor_bodies(void)
{
    static Simulation s;
    setup(&s);
    fprintf(stderr, "(expected error follows)\n");
    CHECK(!workers_dispatch_technician(&s.workers, 99));
    CHECK(workers_dispatch_technician(&s.workers, STATION_PALLETIZER));
    int target = s.layout.workers.station_node[STATION_PALLETIZER];
    bool arrived = false;
    for (int i = 0; i < (int)(200.0f / DT) && !arrived; ++i) {
        workers_step(&s.workers, &s, DT);
        const Worker *w = &s.workers.w[s.layout.workers.technician];
        arrived = w->state == WORKER_DWELL && w->job_active && w->at_node == target;
    }
    CHECK(arrived);

    FloorBody bodies[8];
    CHECK(workers_floor_bodies(&s.workers, bodies, 8) == WORKER_COUNT);
    CHECK(workers_floor_bodies(&s.workers, bodies, 2) == 2);
    CHECK_NEAR(bodies[0].radius, WORKER_RADIUS, 1e-6);
}

static void test_no_workers_full_speed(void)
{
    static Simulation s;
    memset(&s, 0, sizeof(s));
    workers_reset(&s.workers, &s.layout.workers);
    workers_step(&s.workers, &s, DT);
    CHECK_NEAR(workers_speed_scale(&s.workers, 0), 1.0f, 1e-6);
    CHECK_NEAR(workers_speed_scale(&s.workers, 1), 1.0f, 1e-6);
}

int main(void)
{
    RUN(test_gait_limits_and_period);
    RUN(test_pelvis_height);
    RUN(test_safety_thresholds_and_ramp);
    RUN(test_layout);
    RUN(test_paths_and_schedules);
    RUN(test_constant_speed_along_path);
    RUN(test_cell_access);
    RUN(test_determinism);
    RUN(test_dispatch_and_floor_bodies);
    RUN(test_no_workers_full_speed);
    return test_summary("workers");
}
