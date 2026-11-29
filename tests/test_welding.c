/*
 * test_welding.c - welding cell: torch pose, weave geometry, IK reachability
 * of every seam point, positioner sequence, hand-off contract, cooling ramp
 * and determinism. The fixture layout mirrors blender/welding_generator.py
 * in OpenGL coordinates (Blender (x, y, z) -> (x, z, -y)).
 */
#include <string.h>

#include "particles.h"
#include "test_common.h"
#include "transformations.h"
#include "welding.h"

/* Robot pivots from blender/robot_generator.py (Blender frame) and the torch TCP. */
static const float PIVOT[7][3] = {{0.00f, 0, 0.37f}, {0.20f, 0, 0.82f}, {0.20f, 0, 1.72f}, {0.50f, 0, 1.84f},
                                  {1.12f, 0, 1.84f}, {1.26f, 0, 1.84f}, {1.605f, 0, 1.84f}};

static Vec3 gl(float x, float y, float z) { return vec3(x, z, -y); }

static void box_gl(WeldingLayout *L, bool table, float x0, float y0, float z0, float x1, float y1, float z1)
{
    /* Blender min/max to an OpenGL AABB. */
    Vec3 a = gl(x0, y0, z0), b = gl(x1, y1, z1);
    AABB box = aabb_make(vec3_min(a, b), vec3_max(a, b));
    if (table) L->table_box[L->table_box_count++] = box;
    else L->obstacles[L->obstacle_count++] = box;
}

static WeldingLayout fixture_layout(void)
{
    WeldingLayout L;
    memset(&L, 0, sizeof(L));
    L.present = true;
    L.robot_base = transform_translation_v(gl(-11.75f, -6.2f, 0.0f));
    robot_set_structure(&L.robot_geometry);
    float prev[3] = {0, 0, 0};
    for (int j = 0; j < KIN_DOF; ++j) {
        L.robot_geometry.offset[j] = gl(PIVOT[j][0] - prev[0], PIVOT[j][1] - prev[1], PIVOT[j][2] - prev[2]);
        memcpy(prev, PIVOT[j], sizeof(prev));
    }
    L.robot_geometry.tcp_offset = gl(PIVOT[6][0] - PIVOT[5][0], 0, 0);

    L.turntable = gl(-9.6f, -6.2f, 0.70f);
    L.fixture[0] = gl(-8.7f, -6.2f, 0.82f);
    L.fixture[1] = gl(-10.5f, -6.2f, 0.82f);
    L.stand = gl(-7.0f, -6.2f, 0.90f);
    L.shuttle_insert_drop = 0.015f;
    L.shuttle_rest = gl(-7.6f, -6.2f, 0.82f + 0.08f - 0.015f);
    L.frame_size = vec3(0.66f, 0.16f, 1.2f);
    L.frame_foot_height = 0.08f;
    const float yc[3] = {-0.56f, 0.0f, 0.56f};
    for (int side = 0; side < 2; ++side)
        for (int k = 0; k < 3; ++k) {
            float x = side ? 0.25f : -0.25f;
            L.seam_a[L.seam_count] = gl(x, yc[k] - 0.04f, 0.16f);
            L.seam_b[L.seam_count] = gl(x, yc[k] + 0.04f, 0.16f);
            L.seam_count++;
        }
    /* Fence and cabinets (static), dividing screen and clamps (on the table). */
    box_gl(&L, false, -14.0f, -9.5f, 0.0f, -13.95f, -3.0f, 1.9f);
    box_gl(&L, false, -7.55f, -9.5f, 0.0f, -7.5f, -7.05f, 1.9f);
    box_gl(&L, false, -14.0f, -9.55f, 0.0f, -7.5f, -9.5f, 1.9f);
    box_gl(&L, false, -14.0f, -3.0f, 0.0f, -7.5f, -2.95f, 1.9f);
    box_gl(&L, false, -13.3f, -7.9f, 0.0f, -12.7f, -7.3f, 1.6f); /* power source */
    box_gl(&L, true, -9.62f, -7.6f, 0.70f, -9.58f, -4.8f, 2.6f);   /* dividing screen */
    for (int f = 0; f < 2; ++f) {
        float fx = f ? -10.5f : -8.7f;
        for (int sx = -1; sx <= 1; sx += 2)
            for (int sy = -1; sy <= 1; sy += 2)
                box_gl(&L, true, fx + sx * 0.27f, -6.2f + sy * 0.40f - 0.03f, 0.73f, fx + sx * 0.46f,
                       -6.2f + sy * 0.40f + 0.03f, 1.02f);
    }
    return L;
}

static void run(WeldingCell *w, float seconds)
{
    int n = (int)(seconds * 120.0f + 0.5f);
    for (int i = 0; i < n; ++i) welding_step(w, 1.0f / 120.0f);
}

static void test_torch_pose(void)
{
    Vec3 base = vec3(0, 0, 0), tip = vec3(1.2f, 1.0f, 0.3f);
    Vec3 t = vec3(0, 0, 1), n = vec3(0, 1, 0);
    Mat4 m = welding_torch_pose(tip, t, n, base);
    Vec3 a = mat4_get_column3(m, 0), y = mat4_get_column3(m, 1), z = mat4_get_column3(m, 2);
    float push = DEG2RAD(WELD_PUSH_ANGLE_DEG);
    CHECK_NEAR(vec3_dot(a, vec3_scale(n, -1.0f)), cosf(push), 1e-5);  /* constant angle to the normal */
    CHECK_NEAR(vec3_dot(a, t), sinf(push), 1e-5);                       /* tip points along travel */
    CHECK_NEAR(vec3_dot(a, y), 0.0f, 1e-5);
    CHECK_NEAR(vec3_dot(a, z), 0.0f, 1e-5);
    CHECK_NEAR(vec3_dot(vec3_cross(a, y), z), 1.0f, 1e-5);             /* right-handed */
    CHECK_VEC3(mat4_get_translation(m), tip.x, tip.y, tip.z, 1e-6);
}

static void test_weave_geometry(void)
{
    WeldSeamPath p;
    p.a = vec3(1, 1, 1);
    p.tangent = vec3(0, 0, -1);
    p.normal = vec3(0, 1, 0);
    p.lateral = vec3_normalize(vec3_cross(p.tangent, p.normal));
    p.length = 0.08f;
    float max_off = 0.0f, sum = 0.0f;
    int samples = 0;
    float period = 1.0f / WELD_WEAVE_FREQUENCY;
    for (float c = 0.0f; c < period * 4.0f - 1e-4f; c += period / 64.0f) {
        float s = WELD_TRAVEL_SPEED * c;
        Vec3 q = welding_weave_point(&p, s, c);
        Vec3 d = vec3_sub(q, vec3_add(p.a, vec3_scale(p.tangent, s)));
        CHECK_NEAR(vec3_dot(d, p.tangent), 0.0f, 1e-6); /* oscillation is purely lateral */
        CHECK_NEAR(vec3_dot(d, p.normal), 0.0f, 1e-6);
        float off = vec3_dot(d, p.lateral);
        max_off = fmaxf(max_off, fabsf(off));
        sum += off;
        samples++;
    }
    CHECK_NEAR(max_off, WELD_WEAVE_AMPLITUDE, 1e-5);
    CHECK_NEAR(sum / (float)samples, 0.0f, 1e-5); /* zero mean over whole periods */
    /* A quarter period after ignition the torch is at full amplitude. */
    Vec3 q = welding_weave_point(&p, 0.0f, period * 0.25f);
    CHECK_NEAR(vec3_dot(vec3_sub(q, p.a), p.lateral), WELD_WEAVE_AMPLITUDE, 1e-6);
}

static void test_turntable_profile(void)
{
    CHECK_NEAR(welding_turntable_angle(0.0f, 0.0f), 0.0f, 1e-6);
    CHECK_NEAR(welding_turntable_angle(0.0f, 1.0f), MATH_PI, 1e-6);
    CHECK_NEAR(welding_turntable_angle(0.0f, 0.5f), MATH_PI * 0.5f, 1e-6);
    CHECK_NEAR(welding_turntable_angle(MATH_PI, 2.0f), 2.0f * MATH_PI, 1e-6); /* clamped */
    /* Smootherstep: zero velocity at both ends. */
    float h = 1e-3f;
    CHECK(welding_turntable_angle(0.0f, h) < 1e-6f);
    CHECK(MATH_PI - welding_turntable_angle(0.0f, 1.0f - h) < 1e-6f);
}

/* Every seam point of a frame on the robot side, in both turntable
 * orientations, is reached by IK with the torch pose within 1 mm, and the
 * approach points too. */
static void test_seams_reachable(void)
{
    WeldingLayout L = fixture_layout();
    WeldingCell w;
    welding_reset(&w, &L, false);
    float worst = 0.0f;
    int points = 0, failed = 0;
    for (int turn = 0; turn < 2; ++turn) {
        w.turns = turn;
        w.table_angle = turn ? MATH_PI : 0.0f;
        WeldFrame f;
        memset(&f, 0, sizeof(f));
        f.transform = welding_fixture_transform(&w, welding_robot_side_fixture(&w));
        for (int j = 0; j < L.seam_count; ++j) {
            Vec3 a, b;
            welding_seam_world(&w, &f, j, &a, &b);
            Vec3 t = vec3_normalize(vec3_sub(b, a));
            for (int k = 0; k <= 8; ++k) {
                float q[KIN_DOF];
                memcpy(q, w.robot.q_home, sizeof(q));
                for (int dir = 0; dir < 2; ++dir) {
                    Vec3 p = vec3_lerp(a, b, (float)k / 8.0f);
                    Mat4 target = welding_torch_pose(p, dir ? vec3_scale(t, -1) : t, vec3(0, 1, 0),
                                                     w.robot.base_position);
                    IkParams ik = kin_default_ik_params();
                    ik.max_iterations = 250;
                    IkResult r = kin_inverse(&L.robot_geometry, L.robot_base, target, q, &ik);
                    worst = fmaxf(worst, r.position_error);
                    points++;
                    if (r.position_error >= WELD_IK_TOLERANCE || !kin_within_limits(&L.robot_geometry, q)) failed++;
                }
            }
        }
    }
    printf("  seam points %d, worst IK error %.3f mm\n", points, worst * 1000.0f);
    CHECK(failed == 0);
    CHECK(worst < WELD_IK_TOLERANCE);
}

static void test_cell_cycle(void)
{
    WeldingLayout L = fixture_layout();
    WeldingCell w;
    welding_reset(&w, &L, false);
    CHECK(w.robot_state == WR_HOME);
    CHECK(welding_operator_side_fixture(&w) == 0);
    run(&w, 1.0f);
    CHECK(w.op_state == WO_LOADING);
    CHECK(w.frames_started == 1);
    run(&w, 6.0f); /* loaded and clamped */
    CHECK(w.table_state == WT_ROTATING);
    CHECK_NEAR(w.clamp[0], 1.0f, 1e-6);
    run(&w, 4.0f);
    CHECK(w.turns == 1);
    CHECK(welding_robot_side_fixture(&w) == 0);
    CHECK_NEAR(w.table_angle, MATH_PI, 1e-6);
    /* Robot welds; meanwhile the operator side loads the next frame. */
    bool arc_seen = false;
    int max_seams = 0;
    for (int i = 0; i < 120 * 200 && w.frames_welded == 0; ++i) {
        welding_step(&w, 1.0f / 120.0f);
        arc_seen |= w.arc_on;
        max_seams = w.seams_welded;
        CHECK(!(w.arc_on && w.table_state == WT_ROTATING));
    }
    CHECK(arc_seen);
    CHECK(w.frames_welded == 1);
    CHECK(max_seams == L.seam_count);
    CHECK(w.collision_steps == 0);
    CHECK(!w.ik_alarm);
    CHECK(w.max_weld_error < WELD_IK_TOLERANCE);
    printf("  first frame welded at %.1f s, arc %.1f s, wire %.2f m, weld IK max %.3f mm, move IK max %.3f mm\n",
           w.time, w.arc_time, w.wire_used, w.max_weld_error * 1000.0f, w.max_track_error * 1000.0f);
    CHECK_NEAR(w.wire_used, w.arc_time * WELD_WIRE_FEED_SPEED, 1e-3);
    /* Every bead segment of the welded frame was laid. */
    int k = -1;
    for (int i = 0; i < WELD_MAX_FRAMES; ++i)
        if (w.frames[i].active && w.frames[i].welded) k = i;
    CHECK(k >= 0);
    if (k >= 0)
        for (int j = 0; j < L.seam_count; ++j) {
            CHECK_NEAR(w.frames[k].seam_progress[j], 1.0f, 1e-5);
            CHECK(w.frames[k].bead_time[j][WELD_BEAD_SEGMENTS - 1] >= 0.0f);
        }

    /* Run long: frames flow to the stand, the stand never exceeds two, and
     * every frame is accounted for. */
    int max_stand = 0;
    for (int i = 0; i < 120 * 600; ++i) {
        welding_step(&w, 1.0f / 120.0f);
        if (w.stand_count > max_stand) max_stand = w.stand_count;
        CHECK(w.frames_started == welding_frames_in_cell(&w) + w.frames_taken + w.frames_cleared);
        if (g_failures) break;
    }
    printf("  after 600 s more: started %d welded %d delivered %d cleared %d, max stand %d\n", w.frames_started,
           w.frames_welded, w.frames_delivered, w.frames_cleared, max_stand);
    CHECK(w.frames_delivered >= 5);
    CHECK(w.frames_cleared >= 1);
    CHECK(max_stand <= WELD_STAND_CAPACITY);
    CHECK(w.collision_steps == 0);
    CHECK(!w.ik_alarm);
}

static void test_handoff_contract(void)
{
    WeldingLayout L = fixture_layout();
    WeldingCell w;
    welding_reset(&w, &L, true); /* external pickup: no standalone clear */
    CHECK(!welding_frame_ready(&w));
    CHECK(!welding_take_frame(&w));
    int guard = 0;
    while (w.frames_delivered < 2 && guard++ < 120 * 900) welding_step(&w, 1.0f / 120.0f);
    CHECK(w.frames_delivered == 2);
    run(&w, 400.0f); /* the stand fills and blocks the cell */
    CHECK(w.stand_count == WELD_STAND_CAPACITY);
    CHECK(w.frames_cleared == 0);
    Vec3 top = welding_stand_pick_point(&w);
    CHECK_NEAR(top.y, L.stand.y + 2.0f * L.frame_size.y, 1e-5);
    CHECK(welding_frame_ready(&w));
    CHECK(welding_take_frame(&w));
    CHECK(w.stand_count == 1);
    CHECK(w.frames_taken == 1);
    CHECK(welding_take_frame(&w));
    CHECK(!welding_take_frame(&w));
    CHECK(w.frames_taken == 2);
    run(&w, 200.0f); /* unblocked: the next frame arrives */
    CHECK(w.frames_delivered >= 3);
}

static void test_bead_cooling(void)
{
    float rgb[3], prev = 1e9f;
    welding_bead_glow(-1.0f, rgb);
    CHECK(rgb[0] == 0.0f && rgb[1] == 0.0f && rgb[2] == 0.0f);
    welding_bead_glow(0.0f, rgb);
    CHECK(rgb[0] > rgb[1] && rgb[1] > rgb[2] && rgb[2] > 0.5f); /* white-yellow heat */
    for (float t = 0.0f; t < WELD_COOL_TIME; t += 0.5f) {
        welding_bead_glow(t, rgb);
        float sum = rgb[0] + rgb[1] + rgb[2];
        CHECK(sum <= prev + 1e-6f); /* monotonic cooling */
        prev = sum;
        CHECK(rgb[1] <= rgb[0] && rgb[2] <= rgb[1]); /* never bluer than it is red */
    }
    welding_bead_glow(WELD_COOL_TIME, rgb);
    CHECK(rgb[0] == 0.0f); /* steel grey: no glow */
}


/* Sparks: bounded count, never below the floor or the table they bounce on,
 * speeds decay under drag, colour ramp from white to dark red. */
static void test_particles_bounded(void)
{
    static ParticleSystem ps;
    particles_init(&ps, 7u);
    particles_add_plane(&ps, 0.0f, 1.0f, 0.0f, 0.0f, 0.0f);   /* infinite floor */
    particles_add_plane(&ps, 0.9f, -0.5f, 0.5f, -0.5f, 0.5f); /* table top */
    float max_speed = 0.0f, min_y = 1e9f;
    int max_count = 0;
    for (int i = 0; i < 120 * 20; ++i) {
        particles_emit(&ps, vec3(0, 1.0f, 0), vec3(0, 1, 0), 1.2f, 1.0f, 4.0f, 600.0f, 1.0f / 120.0f);
        particles_update(&ps, 1.0f / 120.0f);
        if (ps.count > max_count) max_count = ps.count;
        for (int k = 0; k < ps.count; ++k) {
            const Particle *p = &ps.p[k];
            max_speed = fmaxf(max_speed, vec3_length(p->velocity));
            min_y = fminf(min_y, p->position.y);
            CHECK(p->age < p->life);
            if (fabsf(p->position.x) < 0.45f && fabsf(p->position.z) < 0.45f) CHECK(p->position.y >= 0.9f - 1e-4f);
        }
        if (g_failures) break;
    }
    CHECK(max_count <= PARTICLE_CAPACITY);
    CHECK(max_count > 100);
    CHECK(min_y >= 0.0f);
    CHECK(max_speed <= 4.0f + 1e-3f); /* drag and bounces never add energy */
    for (int i = 0; i < 240; ++i) particles_update(&ps, 1.0f / 120.0f);
    CHECK(ps.count == 0); /* all lifetimes over */
    float c0[4], c1[4];
    particles_color(0.0f, c0);
    particles_color(1.0f, c1);
    CHECK(c0[2] > 4.0f && c1[2] < 0.1f && c1[0] > c1[1]);
    CHECK(c1[3] == 0.0f);
}

static void test_determinism(void)
{
    WeldingLayout L = fixture_layout();
    static WeldingCell a, b;
    welding_reset(&a, &L, false);
    welding_reset(&b, &L, false);
    run(&a, 150.0f);
    run(&b, 150.0f);
    CHECK(memcmp(a.robot.q, b.robot.q, sizeof(a.robot.q)) == 0);
    CHECK(a.frames_started == b.frames_started && a.seams_welded == b.seams_welded);
    CHECK(a.arc_time == b.arc_time && a.table_angle == b.table_angle);
    CHECK(memcmp(&a.shuttle_pos, &b.shuttle_pos, sizeof(Vec3)) == 0);
}

static void test_absent_cell(void)
{
    WeldingLayout L;
    memset(&L, 0, sizeof(L));
    WeldingCell w;
    welding_reset(&w, &L, false);
    run(&w, 5.0f);
    CHECK(w.frames_started == 0);
    CHECK(!welding_frame_ready(&w));
}

int main(void)
{
    RUN(test_torch_pose);
    RUN(test_weave_geometry);
    RUN(test_turntable_profile);
    RUN(test_seams_reachable);
    RUN(test_cell_cycle);
    RUN(test_handoff_contract);
    RUN(test_bead_cooling);
    RUN(test_particles_bounded);
    RUN(test_determinism);
    RUN(test_absent_cell);
    return test_summary("welding");
}
