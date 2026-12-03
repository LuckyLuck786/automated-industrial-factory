/* Unit tests for feature 6: OEE arithmetic, least-squares trend fit, remaining
 * useful life, the bearing thermal model, maintenance work orders and
 * determinism. The plant fixture is a copy of the one in test_production.c
 * (OpenGL coordinates: x east, y up, z south). */
#include <stdlib.h>
#include <string.h>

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
        blender_box(5.15f - 0.075f, 5.15f + 0.075f, 7.15f + 0.195f, 7.15f + 0.345f, 0.87f, 1.515f),
    };
    L.obstacle_count = (int)(sizeof(obs) / sizeof(obs[0]));
    for (int i = 0; i < L.obstacle_count; ++i) {
        L.obstacles[i] = obs[i];
        strcpy(L.obstacle_name[i], "fixture obstacle");
    }
    return L;
}

static void run_for(Simulation *s, float seconds)
{
    for (int i = 0; i < (int)(seconds / SIM_DT); ++i) sim_step(s, SIM_DT);
}

static Simulation *new_sim(void)
{
    FactoryLayout L = fixture_layout();
    SimSettings st = sim_default_settings();
    Simulation *s = malloc(sizeof(Simulation));
    if (!s) {
        fprintf(stderr, "out of memory\n");
        exit(1);
    }
    sim_init(s, &L, &st);
    sim_command(s, SIM_CMD_START);
    return s;
}

static void test_oee_arithmetic(void)
{
    /* 8 h shift: 480 min planned, 47 min down, 19271 units at 1.0 s ideal, 423 bad. */
    OeeAccum a;
    memset(&a, 0, sizeof(a));
    a.planned = 480.0 * 60.0;
    a.down[DOWN_FAULT] = 47.0 * 60.0;
    a.run = a.planned - a.down[DOWN_FAULT];
    a.total = 19271.0;
    a.good = 19271.0 - 423.0;
    OeeFigures f = oee_compute(&a, 1.0f);
    CHECK_NEAR(f.availability, 433.0 / 480.0, 1e-5);
    CHECK_NEAR(f.performance, 19271.0 / (433.0 * 60.0), 1e-5);
    CHECK_NEAR(f.quality, 18848.0 / 19271.0, 1e-5);
    CHECK_NEAR(f.oee, f.availability * f.performance * f.quality, 1e-6);
    CHECK_NEAR(f.oee, 18848.0 / 28800.0, 1e-4); /* OEE = good x ideal / planned */

    /* Faster than nameplate is capped at 100 %; no production gives 0 and Q 1. */
    a.total = 40000.0;
    a.good = 40000.0;
    CHECK_NEAR(oee_compute(&a, 1.0f).performance, 1.0, 1e-6);
    OeeAccum z;
    memset(&z, 0, sizeof(z));
    OeeFigures e = oee_compute(&z, 5.0f);
    CHECK(e.availability == 0.0f && e.performance == 0.0f && e.quality == 1.0f && e.oee == 0.0f);
}

static void test_least_squares_and_rul(void)
{
    float t[50], v[50];
    for (int i = 0; i < 50; ++i) {
        t[i] = 100.0f + (float)i;
        v[i] = 1.5f + 0.02f * t[i] + ((i % 2) ? 0.05f : -0.05f);
    }
    LinearFit f = maint_fit_line(t, v, 50);
    CHECK(f.valid);
    CHECK_NEAR(f.slope, 0.02, 5e-4);
    CHECK_NEAR(f.intercept, 1.5, 0.02);
    /* v(t) = 1.5 + 0.02 t reaches 7.1 at t = 280: RUL from t = 150 is 130 s. */
    LinearFit exact = {0.02, 1.5, true};
    CHECK_NEAR(maint_rul(exact, 150.0, 7.1f), 130.0, 1e-3);
    CHECK(maint_rul(exact, 300.0, 7.1f) == 0.0f); /* already past the limit */
    LinearFit falling = {-0.01, 3.0, true};
    CHECK(maint_rul(falling, 10.0, 7.1f) == MAINT_RUL_INFINITE);
    CHECK(!maint_fit_line(t, v, 1).valid);
    float same[3] = {5, 5, 5};
    CHECK(!maint_fit_line(same, v, 3).valid); /* zero time spread */
}

static void test_thermal_step_response(void)
{
    const float C = 1800.0f, h = 15.0f, P = 300.0f, amb = 24.0f, tau = C / h;
    float T = amb;
    int steps = (int)(tau / SIM_DT + 0.5f);
    for (int i = 0; i < steps; ++i) T = maint_thermal_step(T, amb, P, C, h, SIM_DT);
    CHECK_NEAR(T - amb, (P / h) * (1.0f - expf(-1.0f)), 0.02); /* 63.2 % after one time constant */
    /* Exact integration: one 10 tau step lands on the same curve (float steps of 1/120 s stall
     * within 0.05 K of steady state because the increment drops below one ulp). */
    T = maint_thermal_step(T, amb, P, C, h, 10.0f * tau);
    CHECK_NEAR(T, amb + P / h, 1e-3);
    CHECK_NEAR(maint_thermal_step(T, amb, 0.0f, C, h, 1e6f), amb, 1e-3); /* stable for a huge step */
}

static void test_vibration_zones(void)
{
    const IsoZones *z = maint_asset_zones(ASSET_CNC_SPINDLE);
    CHECK(z->ab < z->bc && z->bc < z->cd);
    CHECK(maint_zone(z, 0.5f * z->ab) == VIB_ZONE_A);
    CHECK(maint_zone(z, z->cd) == VIB_ZONE_D);
    for (int a = 0; a < ASSET_COUNT; ++a) {
        CHECK_NEAR(maint_vibration_model((AssetId)a, 1.0f), maint_asset_zones((AssetId)a)->cd, 1e-5);
        CHECK(maint_vibration_model((AssetId)a, 0.5f) < maint_vibration_model((AssetId)a, 0.6f));
    }
}

static void test_maintenance_resets_wear(void)
{
    Simulation *s = new_sim();
    AssetHealth *h = &s->twin.maint.asset[ASSET_CNC_SPINDLE];
    float before = h->wear;
    run_for(s, 60.0f);
    CHECK(h->wear > before); /* the spindle wears while it machines */

    /* Drive the spindle close to failure: the trend must raise a planned order. */
    h->load = 0.93f * 420.0f;
    int order = -1;
    bool saw_maintenance = false;
    for (int i = 0; i < (int)(400.0f / SIM_DT); ++i) {
        sim_step(s, SIM_DT);
        if (order < 0) order = maint_next_order(s);
        if (s->station[STATION_CNC].state == MACHINE_MAINTENANCE) saw_maintenance = true;
    }
    CHECK(order > 0);
    const WorkOrder *o = maint_order(s, order > 0 ? order : 1);
    CHECK(o && o->asset == ASSET_CNC_SPINDLE && o->kind == ORDER_PLANNED && o->status == ORDER_DONE);
    CHECK(saw_maintenance);
    CHECK(h->services == 1 && h->breakdowns == 0);
    CHECK(h->wear < 0.5f); /* reset by the service */
    CHECK(s->twin.oee.total.station[STATION_CNC].down[DOWN_MAINTENANCE] > 0.0);
    CHECK(s->counters.completed > 0); /* production kept flowing */

    /* Manual dispatch through the work order API (technician feature). */
    s->twin.maint.auto_dispatch = false;
    AssetHealth *p = &s->twin.maint.asset[ASSET_ROBOT02];
    p->load = 0.97f * 9000.0f;
    int id = -1;
    for (int i = 0; i < (int)(200.0f / SIM_DT) && id < 0; ++i) {
        sim_step(s, SIM_DT);
        id = maint_next_order(s);
    }
    CHECK(id > 0);
    bool started = false;
    for (int i = 0; i < (int)(60.0f / SIM_DT) && !started && id > 0; ++i) {
        sim_step(s, SIM_DT);
        started = maint_start_order(s, id);
    }
    CHECK(started);
    sim_step(s, SIM_DT);
    CHECK(s->station[STATION_ROBOT02].state == MACHINE_MAINTENANCE);
    CHECK(maint_station_halted(s, STATION_ROBOT02));
    CHECK(maint_complete_order(s, id));
    CHECK(!maint_complete_order(s, id)); /* already done: refused with a message */
    CHECK(p->wear == 0.0f && !maint_station_halted(s, STATION_ROBOT02));

    /* Unserviced wear reaching 1 breaks the asset down with a longer repair. */
    AssetHealth *c = &s->twin.maint.asset[ASSET_CONV_TRANSFER];
    c->load = 7200.0f;
    sim_step(s, SIM_DT);
    CHECK(c->mode == ASSET_BROKEN);
    CHECK(s->station[STATION_CONVEYORS].state == MACHINE_FAULT);
    CHECK(!s->conveyors[CONV_C2].running);
    run_for(s, 50.0f);
    CHECK(c->mode == ASSET_RUNNING && c->breakdowns == 1 && s->conveyors[CONV_C2].running);
    CHECK(oee_mtbf(s, STATION_CONVEYORS) > 0.0f && oee_mttr(s, STATION_CONVEYORS) > 40.0f);
    free(s);
}

static void test_oee_in_simulation(void)
{
    Simulation *s = new_sim();
    run_for(s, 300.0f);
    sim_command(s, SIM_CMD_PAUSE);
    run_for(s, 20.0f); /* paused time is not planned */
    OeeAccum line = oee_line_accum(s, false);
    CHECK_NEAR(line.planned, 300.0, 0.05);
    for (int i = 0; i < STATION_COUNT; ++i) {
        OeeAccum a = oee_station_accum(s, i, false);
        double sum = a.run;
        for (int r = 0; r < DOWN_REASON_COUNT; ++r) sum += a.down[r];
        CHECK_NEAR(sum, a.planned, 1e-3); /* every planned second is booked once */
        OeeFigures f = oee_station(s, i, false);
        CHECK(f.oee >= 0.0f && f.oee <= 1.0f);
    }
    CHECK_NEAR(line.good, s->counters.completed, 1e-9);
    CHECK(oee_station_accum(s, STATION_CNC, false).total == s->station[STATION_CNC].cycles);
    OeeAccum w = oee_line_accum(s, true);
    CHECK_NEAR(w.planned, line.planned, 1e-3); /* under 10 min: window equals total */
    sim_command(s, SIM_CMD_RESUME);
    run_for(s, 400.0f);
    CHECK(oee_line_accum(s, true).planned <= 600.0 + OEE_BUCKET_SECONDS);
    sim_command(s, SIM_CMD_ESTOP);
    run_for(s, 5.0f);
    CHECK(oee_line_accum(s, false).down[DOWN_ESTOP] > 4.9);
    free(s);
}

static void test_determinism(void)
{
    Simulation *a = new_sim(), *b = new_sim();
    run_for(a, 240.0f);
    run_for(b, 240.0f);
    CHECK(memcmp(&a->twin, &b->twin, sizeof(a->twin)) == 0);
    CHECK(a->rng == b->rng);
    free(a);
    free(b);
}

int main(void)
{
    RUN(test_oee_arithmetic);
    RUN(test_least_squares_and_rul);
    RUN(test_thermal_step_response);
    RUN(test_vibration_zones);
    RUN(test_maintenance_resets_wear);
    RUN(test_oee_in_simulation);
    RUN(test_determinism);
    return test_summary("oee");
}
