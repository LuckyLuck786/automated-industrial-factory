/* Unit and integration tests: product state transitions, the robot's
 * gripping sequence, the complete production cycle, determinism, emergency
 * stop and reset. The fixture mirrors the exported factory layout (OpenGL
 * coordinates: x east, y up, z south). */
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

static void test_transition_table(void)
{
    Product p;
    product_init(&p, 1, 0, 0.0);
    CHECK(!product_transition(&p, STAGE_MACHINING)); /* cannot skip picking */
    CHECK(product_transition(&p, STAGE_PICKING));
    CHECK(product_transition(&p, STAGE_MACHINING));
    CHECK(product_transition(&p, STAGE_ASSEMBLY));
    CHECK(product_transition(&p, STAGE_INSPECTION));
    CHECK(product_transition(&p, STAGE_SORTING));
    CHECK(product_transition_allowed(STAGE_SORTING, STAGE_REJECTED));
    CHECK(product_transition(&p, STAGE_PACKAGING));
    CHECK(product_transition(&p, STAGE_COMPLETED));
    CHECK(!product_transition(&p, STAGE_RAW_MATERIAL)); /* final state */
    CHECK(p.history_len == 8);
}

static void test_robot_pick_and_place_sequence(void)
{
    FactoryLayout L = fixture_layout();
    Robot r;
    robot_init(&r, "R", &L.robot_geometry[0], L.robot_base[0], L.robot_gripper[0]);
    /* Part on C1 1.32 m west of the robot; place it on the CNC fixture. */
    Mat4 part = transform_translation(-9.32f, 0.9f, -6.0f);
    OBB part_box = obb_from_transform(part, vec3(0, 0.1f, 0), vec3(0.15f, 0.1f, 0.12f));
    GraspTarget pick = {vec3(-9.32f, 1.0f, -6.0f), 0.0f, 0.24f};
    GraspTarget place = {vec3(-8.0f, 1.0f, -7.45f), 0.0f, 0.24f};
    robot_begin_pick_place(&r, pick, place);
    int order = 0, grasped_at = -1, released_at = -1, done_at = -1, collisions = 0;
    float width_at_grasp = 0.0f, worst_ik = 0.0f;
    for (int i = 0; i < 120 * 30 && done_at < 0; ++i) {
        unsigned ev = robot_update(&r, SIM_DT, r.step == ROBOT_STEP_CLOSE ? &part_box : NULL, L.obstacles, L.obstacle_count);
        if (r.step != ROBOT_STEP_IDLE && r.last_ik.position_error > worst_ik) worst_ik = r.last_ik.position_error;
        if (r.collision) collisions++;
        if (ev & ROBOT_EVENT_GRASPED) { grasped_at = order++; width_at_grasp = r.gripper.width; }
        if (ev & ROBOT_EVENT_RELEASED) released_at = order++;
        if (ev & ROBOT_EVENT_TASK_DONE) done_at = order++;
    }
    CHECK(grasped_at == 0 && released_at == 1 && done_at == 2);
    CHECK(r.gripper.contact == false); /* jaws reopened after release */
    CHECK_NEAR(width_at_grasp, 0.24f, 0.01f); /* jaws stopped on the part's faces */
    CHECK(worst_ik < 0.005f);
    CHECK(collisions == 0);
    Vec3 tcp = mat4_get_translation(r.frames[KIN_DOF]);
    CHECK_NEAR(tcp.x, -8.0f, 0.01f);
    CHECK_NEAR(tcp.z, -7.45f, 0.01f);
    CHECK_NEAR(tcp.y, 1.0f + r.hover, 0.01f);
}

static void run_for(Simulation *s, float seconds)
{
    int steps = (int)(seconds / SIM_DT);
    for (int i = 0; i < steps; ++i) sim_step(s, SIM_DT);
}

static void test_complete_production_cycle(void)
{
    FactoryLayout L = fixture_layout();
    SimSettings st = sim_default_settings();
    static Simulation s;
    sim_init(&s, &L, &st);
    sim_command(&s, SIM_CMD_START);

    int collision_ticks = 0, ik_ticks = 0;
    for (int i = 0; i < (int)(900.0f / SIM_DT); ++i) {
        sim_step(&s, SIM_DT);
        if (s.robots[0].collision || s.robots[1].collision) collision_ticks++;
        if (s.alarms & (ALARM_R1_IK | ALARM_R2_IK)) ik_ticks++;
    }
    const SimCounters *c = &s.counters;
    printf("    900 s: spawned %d, completed %d, rejected %d, in process %d, pallets %d, rate %.2f/min\n",
           c->spawned, c->completed, c->rejected, sim_products_in_process(&s), c->pallets_shipped,
           sim_production_rate(&s));
    CHECK(c->completed >= 10);
    CHECK(c->rejected >= 1);
    CHECK(c->spawned == c->completed + c->rejected + sim_products_in_process(&s)); /* nothing lost */
    CHECK(c->passed + c->failed >= c->completed + c->rejected);
    CHECK(collision_ticks == 0);
    CHECK(ik_ticks == 0);

    /* Every finished product went through every station in order. */
    const ProductStage good[] = {STAGE_RAW_MATERIAL, STAGE_PICKING, STAGE_MACHINING, STAGE_ASSEMBLY,
                                 STAGE_INSPECTION, STAGE_SORTING, STAGE_PACKAGING, STAGE_COMPLETED};
    int checked = 0;
    for (int i = 0; i < SIM_MAX_PRODUCTS; ++i) {
        const Product *p = &s.products[i];
        if (!p->active) continue;
        if (p->stage == STAGE_COMPLETED) {
            CHECK(p->history_len == 8);
            for (int k = 0; k < 8 && k < p->history_len; ++k) CHECK(p->history[k] == good[k]);
            CHECK(p->look == LOOK_BOXED && p->has_cap && p->passed);
            checked++;
        } else if (p->stage == STAGE_REJECTED) {
            CHECK(p->defect && !p->passed);
            CHECK(p->history[p->history_len - 2] == STAGE_SORTING);
            checked++;
        }
    }
    CHECK(checked > 0);
}

static void test_determinism(void)
{
    FactoryLayout L = fixture_layout();
    SimSettings st = sim_default_settings();
    static Simulation a, b;
    sim_init(&a, &L, &st);
    sim_init(&b, &L, &st);
    sim_command(&a, SIM_CMD_START);
    sim_command(&b, SIM_CMD_START);
    run_for(&a, 300.0f);
    run_for(&b, 300.0f);
    CHECK(a.counters.completed == b.counters.completed);
    CHECK(a.counters.rejected == b.counters.rejected);
    CHECK(memcmp(a.robots[0].q, b.robots[0].q, sizeof(a.robots[0].q)) == 0);
    for (int i = 0; i < SIM_MAX_PRODUCTS; ++i)
        CHECK(a.products[i].active == b.products[i].active &&
              mat4_near_equal(a.products[i].transform, b.products[i].transform, 0.0f));
}

static void test_emergency_stop_and_reset(void)
{
    FactoryLayout L = fixture_layout();
    SimSettings st = sim_default_settings();
    static Simulation s;
    static Product before[SIM_MAX_PRODUCTS];
    sim_init(&s, &L, &st);
    CHECK(s.run == SIM_READY);
    run_for(&s, 5.0f);
    CHECK(s.time == 0.0); /* nothing runs before Start */
    sim_command(&s, SIM_CMD_START);
    run_for(&s, 120.0f);

    sim_command(&s, SIM_CMD_ESTOP);
    CHECK(s.run == SIM_ESTOP);
    CHECK(s.alarms & ALARM_ESTOP);
    double t = s.time;
    float q[KIN_DOF];
    memcpy(q, s.robots[0].q, sizeof(q));
    memcpy(before, s.products, sizeof(before));
    float travel = s.conveyors[CONV_C1].travel;
    run_for(&s, 10.0f);
    CHECK(s.time == t);
    CHECK(memcmp(q, s.robots[0].q, sizeof(q)) == 0);
    CHECK(memcmp(before, s.products, sizeof(before)) == 0);
    CHECK(s.conveyors[CONV_C1].travel == travel);
    CHECK(s.station[STATION_CNC].state == MACHINE_STOPPED);

    sim_command(&s, SIM_CMD_RESUME); /* refused while the E-stop is latched */
    CHECK(s.run == SIM_ESTOP);
    sim_command(&s, SIM_CMD_ESTOP_RELEASE);
    CHECK(s.run == SIM_PAUSED);
    sim_command(&s, SIM_CMD_RESUME);
    CHECK(s.run == SIM_RUNNING);
    run_for(&s, 1.0f);
    CHECK(s.time > t);

    sim_command(&s, SIM_CMD_RESET);
    CHECK(s.run == SIM_READY);
    CHECK(s.counters.spawned == 0 && s.counters.completed == 0);
    CHECK(sim_products_in_process(&s) == 0);
    CHECK(s.robots[0].step == ROBOT_STEP_IDLE);
}

static void test_pause_and_settings(void)
{
    FactoryLayout L = fixture_layout();
    SimSettings st = sim_default_settings();
    st.defect_rate = 1.0f; /* every part fails inspection */
    static Simulation s;
    sim_init(&s, &L, &st);
    sim_command(&s, SIM_CMD_TOGGLE);
    CHECK(s.run == SIM_RUNNING);
    run_for(&s, 400.0f);
    CHECK(s.counters.completed == 0);
    CHECK(s.counters.rejected >= 1);
    sim_command(&s, SIM_CMD_TOGGLE);
    CHECK(s.run == SIM_PAUSED);
    int spawned = s.counters.spawned;
    run_for(&s, 60.0f);
    CHECK(s.counters.spawned == spawned);
}

int main(void)
{
    RUN(test_transition_table);
    RUN(test_robot_pick_and_place_sequence);
    RUN(test_complete_production_cycle);
    RUN(test_determinism);
    RUN(test_emergency_stop_and_reset);
    RUN(test_pause_and_settings);
    return test_summary("test_production");
}
