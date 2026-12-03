/*
 * welding.c - robotic MIG welding cell: Robot03 seam tracking with weave,
 * two-station rotary positioner, clamps, transfer shuttle and hand-off stand.
 *
 * Motion of Robot03:
 *  - transfer moves are joint-space (PTP): IK is solved once for the target
 *    pose, then every joint follows q(t) = q0 + (q1 - q0) * smootherstep(t);
 *  - descend, weld and depart are Cartesian lines tracked every tick by the
 *    damped-least-squares IK of kinematics.c, warm-started from the last q,
 *    with the torch TCP offset taken from the robot model.
 * While welding the TCP target is
 *     p(s, tau) = a + s * t + A * sin(2 pi f tau) * l
 * with t the seam tangent, l = normalize(t x n) the lateral direction, A the
 * weave amplitude and f its frequency. The torch frame is fixed relative to
 * the seam: its axis leans back by the push angle in the (t, n) plane.
 */
#include "welding.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

#include "bezier.h"
#include "transformations.h"

/* ---- timing (seconds) and motion constants ---- */
#define LOAD_TIME 5.0f           /* operator places a raw frame */
#define LOAD_DROP 0.35f          /* the frame is lowered from this height onto the supports */
#define CLAMP_TIME 0.8f
#define ROTATE_TIME 4.0f         /* half turn of the positioner */
#define PREFLOW_TIME 0.4f
#define CRATER_TIME 0.5f
#define DESCEND_SPEED 0.15f      /* m/s straight-line approach and departure */
#define JOINT_SPEED 1.1f         /* rad/s of the fastest joint in a PTP move */
#define PTP_SETTLE 0.25f         /* extra seconds per PTP move */
#define SHUTTLE_SPEED 0.35f      /* m/s */
#define SHUTTLE_LIFT_SPEED 0.12f /* m/s */
#define SHUTTLE_TRAVEL_CLEARANCE 0.03f /* feet clear the top of a full stack by this much */
#define STAND_CLEAR_TIME 40.0f   /* standalone: top frame removed after this long */
#define IK_PTP_ITERATIONS 250
#define IK_TRACK_ITERATIONS 40
#define IK_ALARM_ERROR 0.01f     /* m, any move */

static const char *ROBOT_STATE_NAMES[WR_COUNT] = {"HOME", "TRANSFER", "APPROACH", "GAS PREFLOW",
                                                  "WELDING", "CRATER FILL", "DEPART", "RETURN HOME"};
static const char *SHUTTLE_NAMES[WS_COUNT] = {"PARKED", "INSERT", "LIFT", "TRAVEL", "LOWER", "RELEASE", "RETURN"};

/* Retracted home: torch high above the robot base, outside the swept circle
 * of the turntable and its dividing screen. */
static const float WELD_HOME_Q[KIN_DOF] = {0.0f, -0.60f, 0.20f, 0.0f, 1.97f, 0.0f};

const char *welding_robot_state_name(WeldRobotState s) { return (s >= 0 && s < WR_COUNT) ? ROBOT_STATE_NAMES[s] : "?"; }
const char *welding_shuttle_state_name(WeldShuttleState s) { return (s >= 0 && s < WS_COUNT) ? SHUTTLE_NAMES[s] : "?"; }

static float clamp01(float t) { return t < 0.0f ? 0.0f : (t > 1.0f ? 1.0f : t); }
static Vec3 up(void) { return vec3(0.0f, 1.0f, 0.0f); }

/* ------------------------------------------------------------------ */
/* Geometry                                                             */
/* ------------------------------------------------------------------ */

Mat4 welding_torch_pose(Vec3 tip, Vec3 tangent, Vec3 normal, Vec3 robot_base)
{
    float push = DEG2RAD(WELD_PUSH_ANGLE_DEG);
    /* Torch axis from torch to work: against the normal, tilted forward. */
    Vec3 a = vec3_normalize(vec3_add(vec3_scale(normal, -cosf(push)), vec3_scale(tangent, sinf(push))));
    /* Roll: keep the tool y axis radial (away from the robot), like the
     * natural wrist pose, so the wrist never flips between seams. */
    Vec3 r = vec3_sub(tip, robot_base);
    r.y = 0.0f;
    r = vec3_normalize(r);
    Vec3 y = vec3_normalize(vec3_sub(r, vec3_scale(a, vec3_dot(r, a))));
    Vec3 z = vec3_cross(a, y);
    return transform_from_basis(a, y, z, tip);
}

Vec3 welding_weave_point(const WeldSeamPath *p, float s, float clock)
{
    float off = WELD_WEAVE_AMPLITUDE * sinf(2.0f * MATH_PI * WELD_WEAVE_FREQUENCY * clock);
    return vec3_add(vec3_add(p->a, vec3_scale(p->tangent, s)), vec3_scale(p->lateral, off));
}

float welding_turntable_angle(float from, float t01) { return from + MATH_PI * ease_smootherstep(clamp01(t01)); }

static Mat4 table_rotation(const WeldingCell *w)
{
    Vec3 c = w->layout.turntable;
    return transform_rotate_about_point(up(), w->table_angle, c);
}

Mat4 welding_fixture_transform(const WeldingCell *w, int fixture)
{
    return mat4_multiply(table_rotation(w), transform_translation_v(w->layout.fixture[fixture]));
}

void welding_seam_world(const WeldingCell *w, const WeldFrame *f, int seam, Vec3 *a, Vec3 *b)
{
    *a = mat4_transform_point(f->transform, w->layout.seam_a[seam]);
    *b = mat4_transform_point(f->transform, w->layout.seam_b[seam]);
}

void welding_bead_glow(float age, float rgb[3])
{
    rgb[0] = rgb[1] = rgb[2] = 0.0f;
    if (age < 0.0f || age >= WELD_COOL_TIME) return;
    /* Newton cooling: temperature falls as exp(-k t); 5 % left at WELD_COOL_TIME. */
    float h = expf(-3.0f * age / WELD_COOL_TIME);
    rgb[0] = 4.0f * h;          /* white-yellow when hot, orange, then dull red */
    rgb[1] = 2.6f * h * h;
    rgb[2] = 1.2f * h * h * h * h;
}

int welding_robot_side_fixture(const WeldingCell *w) { return (w->turns % 2 == 0) ? 1 : 0; }
int welding_operator_side_fixture(const WeldingCell *w) { return (w->turns % 2 == 0) ? 0 : 1; }

static int frame_on_fixture(const WeldingCell *w, int fixture)
{
    for (int i = 0; i < WELD_MAX_FRAMES; ++i)
        if (w->frames[i].active && w->frames[i].holder == WELD_HOLDER_FIXTURE && w->frames[i].slot == fixture) return i;
    return -1;
}

int welding_frames_in_cell(const WeldingCell *w)
{
    int n = 0;
    for (int i = 0; i < WELD_MAX_FRAMES; ++i) n += w->frames[i].active ? 1 : 0;
    return n;
}

static float frame_height(const WeldingCell *w) { return w->layout.frame_size.y; }

/* ------------------------------------------------------------------ */
/* Life cycle                                                           */
/* ------------------------------------------------------------------ */

void welding_reset(WeldingCell *w, const WeldingLayout *layout, bool external_pickup)
{
    memset(w, 0, sizeof(*w));
    w->layout = *layout;
    w->external_pickup = external_pickup;
    w->next_id = 1;
    w->weld_frame = w->shuttle_frame = -1;
    for (int k = 0; k < WELD_STAND_CAPACITY; ++k) w->stand_frame[k] = -1;
    if (!layout->present) return;

    Gripper none;
    memset(&none, 0, sizeof(none));
    robot_init(&w->robot, "Robot03", &layout->robot_geometry, layout->robot_base, none);
    if (layout->has_link_boxes) memcpy(w->robot.link_box, layout->robot_link_box, sizeof(w->robot.link_box));
    memcpy(w->robot.q_home, WELD_HOME_Q, sizeof(WELD_HOME_Q));
    memcpy(w->robot.q, WELD_HOME_Q, sizeof(WELD_HOME_Q));
    w->robot.ik.max_iterations = IK_TRACK_ITERATIONS;
    robot_update_kinematics(&w->robot);
    w->shuttle_pos = layout->shuttle_rest;
    w->robot_state = WR_HOME;
}

void welding_set_external_pickup(WeldingCell *w, bool on) { w->external_pickup = on; }

/* ------------------------------------------------------------------ */
/* Robot03                                                              */
/* ------------------------------------------------------------------ */

static Vec3 tcp(const WeldingCell *w) { return mat4_get_translation(w->robot.frames[KIN_DOF]); }

static void note_error(WeldingCell *w, float err)
{
    if (err > w->max_track_error) w->max_track_error = err;
    if (err > IK_ALARM_ERROR) w->ik_alarm = true;
}

static void track(WeldingCell *w, Mat4 target)
{
    w->robot.last_ik = kin_inverse(&w->robot.geom, w->robot.base, target, w->robot.q, &w->robot.ik);
    note_error(w, w->robot.last_ik.position_error);
}

static Mat4 with_position(Mat4 rot, Vec3 p)
{
    rot.m[12] = p.x;
    rot.m[13] = p.y;
    rot.m[14] = p.z;
    return rot;
}

static void begin_ptp(WeldingCell *w, const float q_to[KIN_DOF], WeldRobotState state)
{
    memcpy(w->q_from, w->robot.q, sizeof(w->q_from));
    memcpy(w->q_to, q_to, sizeof(w->q_to));
    float largest = 0.0f;
    for (int i = 0; i < KIN_DOF; ++i) largest = fmaxf(largest, fabsf(q_to[i] - w->q_from[i]));
    w->robot_state = state;
    w->robot_timer = 0.0f;
    w->robot_duration = largest / JOINT_SPEED + PTP_SETTLE;
}

static void begin_line(WeldingCell *w, Vec3 to, Mat4 rot, WeldRobotState state)
{
    w->line_from = tcp(w);
    w->line_to = to;
    w->line_rot = rot;
    w->robot_state = state;
    w->robot_timer = 0.0f;
    w->robot_duration = fmaxf(0.3f, vec3_distance(w->line_from, to) / DESCEND_SPEED);
}

static Mat4 seam_pose(const WeldingCell *w, const WeldSeamPath *p, Vec3 at)
{
    return welding_torch_pose(at, p->tangent, p->normal, w->robot.base_position);
}

static void begin_transfer(WeldingCell *w)
{
    const WeldSeamPath *p = &w->path[w->seam];
    Mat4 target = seam_pose(w, p, vec3_add(p->a, vec3_scale(p->normal, WELD_APPROACH_HEIGHT)));
    float q[KIN_DOF];
    memcpy(q, w->robot.q, sizeof(q));
    IkParams ik = w->robot.ik;
    ik.max_iterations = IK_PTP_ITERATIONS;
    IkResult r = kin_inverse(&w->robot.geom, w->robot.base, target, q, &ik);
    note_error(w, r.position_error);
    begin_ptp(w, q, WR_TRANSFER);
}

/* Order the seams of the frame on the robot side into a serpentine: the rail
 * nearer the robot first, travelling along the rail axis, then the far rail
 * back. Each seam keeps its own tangent, normal and lateral direction. */
static void plan_seams(WeldingCell *w, int frame)
{
    WeldFrame *f = &w->frames[frame];
    Vec3 centre = mat4_get_translation(f->transform);
    Vec3 axis = vec3_normalize(mat4_get_column3(f->transform, 2));
    Vec3 normal = vec3_normalize(mat4_get_column3(f->transform, 1));
    Vec3 base = w->robot.base_position;
    float dc = hypotf(centre.x - base.x, centre.z - base.z);
    int n = w->layout.seam_count, order[WELD_MAX_SEAMS];
    float key[WELD_MAX_SEAMS];
    bool near[WELD_MAX_SEAMS];
    for (int j = 0; j < n; ++j) {
        Vec3 a, b;
        welding_seam_world(w, f, j, &a, &b);
        Vec3 m = vec3_scale(vec3_add(a, b), 0.5f);
        near[j] = hypotf(m.x - base.x, m.z - base.z) < dc;
        float along = vec3_dot(vec3_sub(m, centre), axis);
        key[j] = near[j] ? along - 100.0f : 100.0f - along; /* near rail first, far rail reversed */
        order[j] = j;
    }
    for (int i = 1; i < n; ++i) /* insertion sort: deterministic and tiny */
        for (int k = i; k > 0 && key[order[k]] < key[order[k - 1]]; --k) {
            int t = order[k]; order[k] = order[k - 1]; order[k - 1] = t;
        }
    for (int i = 0; i < n; ++i) {
        int j = order[i];
        Vec3 a, b;
        welding_seam_world(w, f, j, &a, &b);
        Vec3 dir = near[j] ? axis : vec3_scale(axis, -1.0f);
        f->seam_reversed[j] = vec3_dot(vec3_sub(b, a), dir) < 0.0f;
        if (f->seam_reversed[j]) { Vec3 t = a; a = b; b = t; }
        WeldSeamPath *p = &w->path[i];
        p->a = a;
        p->b = b;
        p->length = vec3_distance(a, b);
        p->tangent = vec3_normalize(vec3_sub(b, a));
        p->normal = normal;
        p->lateral = vec3_normalize(vec3_cross(p->tangent, normal));
        p->index = j;
    }
    w->seam_total = n;
    w->seam = 0;
}

static void lay_bead(WeldingCell *w, float s)
{
    WeldFrame *f = &w->frames[w->weld_frame];
    const WeldSeamPath *p = &w->path[w->seam];
    int j = p->index;
    float prog = clamp01(s / p->length);
    f->seam_progress[j] = prog;
    for (int k = 0; k < WELD_BEAD_SEGMENTS; ++k)
        if (f->bead_time[j][k] < 0.0f && prog >= (float)(k + 1) / WELD_BEAD_SEGMENTS - 1e-4f)
            f->bead_time[j][k] = (float)w->time;
}

static void update_robot(WeldingCell *w, float dt)
{
    w->robot_timer += dt;
    float t = w->robot_duration > 0.0f ? clamp01(w->robot_timer / w->robot_duration) : 1.0f;
    bool done = w->robot_timer >= w->robot_duration;
    WeldSeamPath *p = &w->path[w->seam];

    switch (w->robot_state) {
    case WR_HOME: {
        int f = frame_on_fixture(w, welding_robot_side_fixture(w));
        if (w->table_state == WT_IDLE && f >= 0 && !w->frames[f].welded &&
            w->clamp[welding_robot_side_fixture(w)] >= 1.0f && w->layout.seam_count > 0) {
            w->weld_frame = f;
            plan_seams(w, f);
            begin_transfer(w);
        }
        break;
    }
    case WR_TRANSFER:
    case WR_RETURN: {
        float s = ease_smootherstep(t);
        for (int i = 0; i < KIN_DOF; ++i) w->robot.q[i] = w->q_from[i] + (w->q_to[i] - w->q_from[i]) * s;
        if (done) {
            if (w->robot_state == WR_RETURN) {
                w->robot_state = WR_HOME;
            } else {
                begin_line(w, p->a, seam_pose(w, p, p->a), WR_DESCEND);
            }
        }
        break;
    }
    case WR_DESCEND:
    case WR_DEPART:
        track(w, with_position(w->line_rot, vec3_lerp(w->line_from, w->line_to, ease_smootherstep(t))));
        if (done) {
            if (w->robot_state == WR_DESCEND) {
                w->robot_state = WR_PREFLOW;
                w->robot_timer = 0.0f;
                w->robot_duration = PREFLOW_TIME;
            } else if (++w->seam < w->seam_total) {
                begin_transfer(w);
            } else {
                w->frames[w->weld_frame].welded = true;
                w->frames_welded++;
                w->weld_frame = -1;
                begin_ptp(w, w->robot.q_home, WR_RETURN);
            }
        }
        break;
    case WR_PREFLOW:
        if (done) {
            w->robot_state = WR_WELD;
            w->robot_timer = 0.0f;
            w->robot_duration = p->length / WELD_TRAVEL_SPEED;
            w->weld_s = 0.0f;
            w->weld_clock = 0.0f;
            w->arc_on = true;
        }
        break;
    case WR_WELD: {
        w->weld_s = fminf(p->length, w->weld_s + WELD_TRAVEL_SPEED * dt);
        w->weld_clock += dt;
        Vec3 target = welding_weave_point(p, w->weld_s, w->weld_clock);
        track(w, seam_pose(w, p, target));
        float err = w->robot.last_ik.position_error;
        if (err > w->max_weld_error) w->max_weld_error = err;
        lay_bead(w, w->weld_s);
        if (w->weld_s >= p->length) {
            w->robot_state = WR_CRATER;
            w->robot_timer = 0.0f;
            w->robot_duration = CRATER_TIME;
        }
        break;
    }
    case WR_CRATER:
        if (done) {
            w->arc_on = false;
            w->seams_welded++;
            Mat4 rot = seam_pose(w, p, p->b);
            begin_line(w, vec3_add(p->b, vec3_scale(p->normal, WELD_APPROACH_HEIGHT)), rot, WR_DEPART);
        }
        break;
    default: break;
    }

    if (w->arc_on) {
        w->arc_time += dt;
        w->wire_used += WELD_WIRE_FEED_SPEED * dt;
    }
    robot_update_kinematics(&w->robot);
    w->arc_point = tcp(w);
    w->torch_axis = mat4_get_column3(w->robot.frames[KIN_DOF], 0);
}

static void check_collisions(WeldingCell *w)
{
    AABB boxes[WELD_MAX_OBSTACLES + WELD_MAX_TABLE_BOXES];
    int n = 0;
    for (int i = 0; i < w->layout.obstacle_count; ++i) boxes[n++] = w->layout.obstacles[i];
    /* Table boxes are stored in world coordinates at angle 0; the table
     * rotation T(c) R(angle) T(-c) moves them to the current pose. */
    Mat4 m = table_rotation(w);
    for (int i = 0; i < w->layout.table_box_count; ++i) boxes[n++] = aabb_transform(w->layout.table_box[i], m);
    robot_check_collisions(&w->robot, boxes, n);
    if (w->robot.collision) w->collision_steps++;
}

/* ------------------------------------------------------------------ */
/* Positioner, operator side, shuttle, stand                           */
/* ------------------------------------------------------------------ */

static bool shuttle_clear(const WeldingCell *w)
{
    return w->shuttle_state == WS_PARK || w->shuttle_pos.x >= w->layout.shuttle_rest.x - 1e-3f;
}

static void place_frames_on_fixtures(WeldingCell *w)
{
    for (int i = 0; i < WELD_MAX_FRAMES; ++i) {
        WeldFrame *f = &w->frames[i];
        if (!f->active || f->holder != WELD_HOLDER_FIXTURE) continue;
        Mat4 m = welding_fixture_transform(w, f->slot);
        if (w->op_state == WO_LOADING && f->slot == welding_operator_side_fixture(w) && !f->welded) {
            float drop = LOAD_DROP * (1.0f - ease_smootherstep(clamp01(w->op_timer / LOAD_TIME)));
            m = mat4_multiply(transform_translation(0, drop, 0), m);
        }
        f->transform = m;
    }
}

static void update_table(WeldingCell *w, float dt)
{
    if (w->table_state == WT_ROTATING) {
        w->table_timer += dt;
        float t = w->table_timer / ROTATE_TIME;
        w->table_angle = welding_turntable_angle(w->table_from, t);
        if (t >= 1.0f) {
            w->table_state = WT_IDLE;
            w->turns++;
            w->table_angle = (w->turns % 2) ? MATH_PI : 0.0f;
        }
        return;
    }
    int op = welding_operator_side_fixture(w), rb = welding_robot_side_fixture(w);
    int fo = frame_on_fixture(w, op), fr = frame_on_fixture(w, rb);
    bool op_ready = fo >= 0 && !w->frames[fo].welded && w->clamp[op] >= 1.0f && w->op_state == WO_IDLE;
    bool robot_side_free = fr < 0 || w->frames[fr].welded;
    if (op_ready && robot_side_free && w->robot_state == WR_HOME && shuttle_clear(w)) {
        w->table_state = WT_ROTATING;
        w->table_timer = 0.0f;
        w->table_from = w->table_angle;
    }
}

static int alloc_frame(WeldingCell *w)
{
    for (int i = 0; i < WELD_MAX_FRAMES; ++i)
        if (!w->frames[i].active) return i;
    return -1;
}

static void update_operator(WeldingCell *w, float dt)
{
    int op = welding_operator_side_fixture(w);
    if (w->table_state != WT_IDLE) return;
    w->op_timer += dt;
    switch (w->op_state) {
    case WO_IDLE: {
        int f = frame_on_fixture(w, op);
        if (f >= 0 && w->frames[f].welded && w->clamp[op] > 0.0f) {
            w->op_state = WO_UNCLAMPING;
            w->op_timer = 0.0f;
        } else if (f < 0 && shuttle_clear(w)) {
            int k = alloc_frame(w);
            if (k < 0) break;
            WeldFrame *fr = &w->frames[k];
            memset(fr, 0, sizeof(*fr));
            fr->active = true;
            fr->id = w->next_id++;
            fr->holder = WELD_HOLDER_FIXTURE;
            fr->slot = op;
            for (int j = 0; j < WELD_MAX_SEAMS; ++j)
                for (int s = 0; s < WELD_BEAD_SEGMENTS; ++s) fr->bead_time[j][s] = -1.0f;
            w->frames_started++;
            w->op_state = WO_LOADING;
            w->op_timer = 0.0f;
        }
        break;
    }
    case WO_LOADING:
        if (w->op_timer >= LOAD_TIME) { w->op_state = WO_CLAMPING; w->op_timer = 0.0f; }
        break;
    case WO_CLAMPING:
        w->clamp[op] = clamp01(w->op_timer / CLAMP_TIME);
        if (w->op_timer >= CLAMP_TIME) w->op_state = WO_IDLE;
        break;
    case WO_UNCLAMPING:
        w->clamp[op] = 1.0f - clamp01(w->op_timer / CLAMP_TIME);
        if (w->op_timer >= CLAMP_TIME) w->op_state = WO_IDLE;
        break;
    }
}

static float rail_bottom_offset(const WeldingCell *w) { return w->layout.frame_foot_height; }

static void shuttle_move(WeldingCell *w, WeldShuttleState state, Vec3 to, float speed)
{
    w->shuttle_state = state;
    w->shuttle_from = w->shuttle_pos;
    w->shuttle_to = to;
    w->shuttle_timer = 0.0f;
    w->shuttle_duration = fmaxf(0.3f, vec3_distance(w->shuttle_from, to) / speed);
}

static void carry(WeldingCell *w)
{
    if (w->shuttle_frame < 0) return;
    WeldFrame *f = &w->frames[w->shuttle_frame];
    Vec3 feet = vec3_sub(w->shuttle_pos, vec3(0, rail_bottom_offset(w), 0));
    f->transform = with_position(f->transform, feet);
}

static void update_shuttle(WeldingCell *w, float dt)
{
    const WeldingLayout *L = &w->layout;
    w->shuttle_timer += dt;
    float t = clamp01(w->shuttle_timer / w->shuttle_duration);
    if (w->shuttle_state != WS_PARK)
        w->shuttle_pos = vec3_lerp(w->shuttle_from, w->shuttle_to, ease_smootherstep(t));
    bool done = w->shuttle_state != WS_PARK && w->shuttle_timer >= w->shuttle_duration;
    float fh = frame_height(w), foot = rail_bottom_offset(w);
    float travel_y = L->stand.y + fh * (WELD_STAND_CAPACITY - 1) + SHUTTLE_TRAVEL_CLEARANCE + foot;

    switch (w->shuttle_state) {
    case WS_PARK: {
        int op = welding_operator_side_fixture(w), f = frame_on_fixture(w, op);
        if (w->table_state == WT_IDLE && w->op_state == WO_IDLE && f >= 0 && w->frames[f].welded &&
            w->clamp[op] <= 0.0f && w->stand_count < WELD_STAND_CAPACITY) {
            Vec3 fx = mat4_get_translation(welding_fixture_transform(w, op));
            w->shuttle_frame = f;
            shuttle_move(w, WS_INSERT, vec3(fx.x, L->shuttle_rest.y, fx.z), SHUTTLE_SPEED);
        }
        break;
    }
    case WS_INSERT:
        if (done) {
            WeldFrame *f = &w->frames[w->shuttle_frame];
            f->holder = WELD_HOLDER_SHUTTLE;
            f->slot = 0;
            shuttle_move(w, WS_LIFT, vec3(w->shuttle_pos.x, travel_y, w->shuttle_pos.z), SHUTTLE_LIFT_SPEED);
        }
        break;
    case WS_LIFT:
        carry(w);
        if (done) shuttle_move(w, WS_TRAVEL, vec3(L->stand.x, travel_y, L->stand.z), SHUTTLE_SPEED);
        break;
    case WS_TRAVEL:
        carry(w);
        if (done) {
            float place = L->stand.y + fh * (float)w->stand_count + foot;
            shuttle_move(w, WS_LOWER, vec3(L->stand.x, place, L->stand.z), SHUTTLE_LIFT_SPEED);
        }
        break;
    case WS_LOWER:
        carry(w);
        if (done) {
            WeldFrame *f = &w->frames[w->shuttle_frame];
            f->holder = WELD_HOLDER_STAND;
            f->slot = w->stand_count;
            w->stand_frame[w->stand_count++] = w->shuttle_frame;
            w->shuttle_frame = -1;
            w->frames_delivered++;
            w->stand_timer = 0.0f;
            shuttle_move(w, WS_RELEASE, vec3_sub(w->shuttle_pos, vec3(0, L->shuttle_insert_drop, 0)), SHUTTLE_LIFT_SPEED);
        }
        break;
    case WS_RELEASE:
        if (done) shuttle_move(w, WS_RETURN, L->shuttle_rest, SHUTTLE_SPEED);
        break;
    case WS_RETURN:
        if (done) {
            w->shuttle_state = WS_PARK;
            w->shuttle_pos = L->shuttle_rest;
        }
        break;
    default: break;
    }
}

static void remove_top(WeldingCell *w)
{
    int k = w->stand_frame[--w->stand_count];
    w->stand_frame[w->stand_count] = -1;
    w->frames[k].active = false;
    w->stand_timer = 0.0f;
}

bool welding_frame_ready(const WeldingCell *w)
{
    return w->layout.present && w->stand_count > 0 && w->shuttle_state != WS_LOWER && w->shuttle_state != WS_RELEASE;
}

bool welding_take_frame(WeldingCell *w)
{
    if (!welding_frame_ready(w)) return false;
    remove_top(w);
    w->frames_taken++;
    return true;
}

Vec3 welding_stand_pick_point(const WeldingCell *w)
{
    Vec3 p = w->layout.stand;
    p.y += frame_height(w) * (float)w->stand_count;
    return p;
}

static void update_stand(WeldingCell *w, float dt)
{
    if (w->external_pickup || !welding_frame_ready(w)) return;
    w->stand_timer += dt;
    if (w->stand_timer >= STAND_CLEAR_TIME) {
        remove_top(w);
        w->frames_cleared++;
    }
}

void welding_step(WeldingCell *w, float dt)
{
    if (!w->layout.present) return;
    w->time += dt;
    update_table(w, dt);
    update_operator(w, dt);
    place_frames_on_fixtures(w);
    update_robot(w, dt);
    check_collisions(w);
    update_shuttle(w, dt);
    update_stand(w, dt);
}

const char *welding_status_text(const WeldingCell *w)
{
    if (!w->layout.present) return "NOT INSTALLED";
    if (w->table_state == WT_ROTATING) return "POSITIONER ROTATING";
    if (w->robot_state != WR_HOME) return welding_robot_state_name(w->robot_state);
    switch (w->op_state) {
    case WO_LOADING: return "OPERATOR LOADING";
    case WO_CLAMPING: return "CLAMPS CLOSING";
    case WO_UNCLAMPING: return "CLAMPS OPENING";
    default: break;
    }
    if (w->shuttle_state != WS_PARK) return "SHUTTLE TRANSFER";
    if (w->stand_count >= WELD_STAND_CAPACITY) return "BLOCKED: STAND FULL";
    return "WAITING";
}
