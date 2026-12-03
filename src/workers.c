/*
 * workers.c - human workers (articulated bodies animated by forward
 * kinematics), their walking schedules and the speed and separation
 * monitoring that slows or stops the robots around them.
 */
#include "workers.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

#include "simulation.h"
#include "transformations.h"

_Static_assert(WORKER_CELLS == ROBOT_COUNT, "one guarded cell per robot");
_Static_assert(STATION_COUNT <= 16, "station_node table is too small");

/* ---- walking ---------------------------------------------------------- */
#define WALK_SPEED 1.25f          /* m/s */
#define WALK_ACCEL 1.6f           /* m/s^2, also used to brake into a stop */
#define WALK_MIN_SPEED 0.08f      /* creep speed near the end of a path */
#define TURN_RATE 3.5f            /* rad/s heading change */
#define CORNER_RADIUS 0.7f        /* corner rounding distance from the waypoint */
#define CORNER_MAX_FRACTION 0.45f /* of the shorter adjacent segment */
#define CORNER_HANDLE 0.5523f     /* cubic Bezier handle for a quarter circle */
#define STRIDE_MIN 0.55f          /* m per gait cycle at zero speed */
#define STRIDE_GAIN 0.62f         /* extra stride per m/s */
#define STRIDE_MAX 1.60f
#define WORK_BLEND_RATE 2.0f      /* activity pose weight per second */
#define JOB_DWELL 20.0f           /* seconds of maintenance work per dispatched job */
#define CLEARANCE_STEP 0.1f       /* sample spacing of the walkway clearance check */
#define CLEARANCE_MAX_HEIGHT 1.9f /* obstacles whose bottom is above this are overhead */

/* ---- gait (degrees) ---------------------------------------------------- */
#define HIP_MEAN 10.0f
#define HIP_AMP 20.0f
#define KNEE_REST 3.0f
#define KNEE_STANCE 14.0f
#define KNEE_SWING 60.0f
#define ANKLE_PUSH 14.0f
#define ANKLE_TOE 8.0f
#define ARM_AMP 18.0f
#define ELBOW_REST 10.0f
#define ELBOW_SWING 12.0f
#define PELVIS_SWAY 3.0f
#define PELVIS_TWIST 5.0f
#define CHEST_COUNTER 0.7f
#define WALK_LEAN 3.0f
#define SWAY_SHIFT 0.025f         /* m lateral pelvis shift */
#define ARM_REST_ABD 5.0f

/* ---- work poses ---------------------------------------------------------- */
#define BREATH_PERIOD 4.5f
#define LOOK_PERIOD 9.0f
#define REACH_PERIOD 3.6f
#define TAP_PERIOD 0.8f

#define D(x) DEG2RAD(x)

static const WorkerJointInfo JOINTS[WJ_COUNT] = {
    {"pelvis roll", WP_PELVIS, {1, 0, 0}, D(-8), D(8)},
    {"pelvis twist", WP_PELVIS, {0, 1, 0}, D(-12), D(12)},
    {"spine flexion", WP_SPINE, {0, 0, -1}, D(-10), D(35)},
    {"chest flexion", WP_CHEST, {0, 0, -1}, D(-10), D(30)},
    {"chest twist", WP_CHEST, {0, 1, 0}, D(-20), D(20)},
    {"neck flexion", WP_NECK, {0, 0, -1}, D(-20), D(40)},
    {"head yaw", WP_HEAD, {0, 1, 0}, D(-60), D(60)},
    {"head flexion", WP_HEAD, {0, 0, -1}, D(-20), D(30)},
    {"left clavicle", WP_SHOULDER_L, {0, 1, 0}, D(-15), D(15)},
    {"left shoulder flexion", WP_UPPER_ARM_L, {0, 0, 1}, D(-60), D(170)},
    {"left shoulder abduction", WP_UPPER_ARM_L, {1, 0, 0}, D(0), D(90)},
    {"left elbow", WP_FOREARM_L, {0, 0, 1}, D(0), D(145)},
    {"left wrist", WP_HAND_L, {0, 0, 1}, D(-60), D(60)},
    {"right clavicle", WP_SHOULDER_R, {0, 1, 0}, D(-15), D(15)},
    {"right shoulder flexion", WP_UPPER_ARM_R, {0, 0, 1}, D(-60), D(170)},
    {"right shoulder abduction", WP_UPPER_ARM_R, {-1, 0, 0}, D(0), D(90)},
    {"right elbow", WP_FOREARM_R, {0, 0, 1}, D(0), D(145)},
    {"right wrist", WP_HAND_R, {0, 0, 1}, D(-60), D(60)},
    {"left hip flexion", WP_THIGH_L, {0, 0, 1}, D(-25), D(100)},
    {"left knee", WP_SHIN_L, {0, 0, -1}, D(0), D(140)},
    {"left ankle", WP_FOOT_L, {0, 0, 1}, D(-35), D(25)},
    {"right hip flexion", WP_THIGH_R, {0, 0, 1}, D(-25), D(100)},
    {"right knee", WP_SHIN_R, {0, 0, -1}, D(0), D(140)},
    {"right ankle", WP_FOOT_R, {0, 0, 1}, D(-35), D(25)},
};

static const char *PART_NAMES[WP_COUNT] = {
    "Pelvis", "Spine", "Chest", "Neck", "Head",
    "ShoulderL", "UpperArmL", "ForearmL", "HandL",
    "ShoulderR", "UpperArmR", "ForearmR", "HandR",
    "ThighL", "ShinL", "FootL", "ThighR", "ShinR", "FootR", "Tablet",
};

const WorkerJointInfo *worker_joint_info(WorkerJoint j) { return (j >= 0 && j < WJ_COUNT) ? &JOINTS[j] : NULL; }
const char *worker_part_name(WorkerPart p) { return (p >= 0 && p < WP_COUNT) ? PART_NAMES[p] : "?"; }

const char *worker_activity_name(WorkerActivity a)
{
    static const char *names[] = {"Standing", "Hands-on work", "Tablet check"};
    return (a >= WORK_IDLE && a <= WORK_TABLET) ? names[a] : "?";
}

static float clampf(float v, float lo, float hi) { return v < lo ? lo : (v > hi ? hi : v); }

static float wrap_pi(float a)
{
    while (a > MATH_PI) a -= 2.0f * MATH_PI;
    while (a < -MATH_PI) a += 2.0f * MATH_PI;
    return a;
}

/* Raised-cosine bump of half width w centred at c on the periodic phase circle. */
static float bump(float phase, float c, float w)
{
    float d = fabsf(phase - c);
    d = fmodf(d, 1.0f);
    if (d > 0.5f) d = 1.0f - d;
    return d < w ? 0.5f * (1.0f + cosf(MATH_PI * d / w)) : 0.0f;
}

/* ------------------------------------------------------------------ */
/* Poses                                                                */
/* ------------------------------------------------------------------ */

void worker_rest_pose(float q[WJ_COUNT])
{
    memset(q, 0, sizeof(float) * WJ_COUNT);
    q[WJ_SHOULDER_ABD_L] = q[WJ_SHOULDER_ABD_R] = D(ARM_REST_ABD);
    q[WJ_ELBOW_L] = q[WJ_ELBOW_R] = D(ELBOW_REST);
    q[WJ_KNEE_L] = q[WJ_KNEE_R] = D(KNEE_REST);
}

static void gait_leg(float phase, float a, float *hip, float *knee, float *ankle)
{
    float c = cosf(2.0f * MATH_PI * phase);
    *hip = a * D(HIP_MEAN + HIP_AMP * c);
    *knee = D(KNEE_REST) + a * D(KNEE_STANCE * bump(phase, 0.12f, 0.14f) + KNEE_SWING * bump(phase, 0.70f, 0.22f));
    /* Stance: keep the sole parallel to the floor (ankle = knee - hip); push off
     * before the swing and lift the toes for clearance during it. */
    float stance = bump(phase, 0.25f, 0.35f);
    *ankle = stance * (*knee - *hip) +
             a * D(-ANKLE_PUSH * bump(phase, 0.58f, 0.10f) + ANKLE_TOE * bump(phase, 0.82f, 0.14f));
}

void worker_gait_pose(float phase, float a, float q[WJ_COUNT])
{
    worker_rest_pose(q);
    a = clampf(a, 0.0f, 1.0f);
    float pl = phase - floorf(phase), pr = pl + 0.5f;
    if (pr >= 1.0f) pr -= 1.0f;
    gait_leg(pl, a, &q[WJ_HIP_FLEX_L], &q[WJ_KNEE_L], &q[WJ_ANKLE_L]);
    gait_leg(pr, a, &q[WJ_HIP_FLEX_R], &q[WJ_KNEE_R], &q[WJ_ANKLE_R]);
    /* Arms swing opposite to the leg on the same side. */
    float cl = cosf(2.0f * MATH_PI * pl), cr = cosf(2.0f * MATH_PI * pr);
    q[WJ_SHOULDER_FLEX_L] = -a * D(ARM_AMP) * cl;
    q[WJ_SHOULDER_FLEX_R] = -a * D(ARM_AMP) * cr;
    q[WJ_ELBOW_L] = D(ELBOW_REST) + a * D(ELBOW_SWING) * 0.5f * (1.0f - cl);
    q[WJ_ELBOW_R] = D(ELBOW_REST) + a * D(ELBOW_SWING) * 0.5f * (1.0f - cr);
    q[WJ_PELVIS_ROLL] = a * D(PELVIS_SWAY) * sinf(2.0f * MATH_PI * pl);
    q[WJ_PELVIS_TWIST] = a * D(PELVIS_TWIST) * cl;
    q[WJ_CHEST_TWIST] = -CHEST_COUNTER * q[WJ_PELVIS_TWIST];
    q[WJ_SPINE_FLEX] = a * D(WALK_LEAN);
}

void worker_work_pose(WorkerActivity act, float t, float q[WJ_COUNT])
{
    worker_rest_pose(q);
    float breath = sinf(2.0f * MATH_PI * t / BREATH_PERIOD);
    q[WJ_CHEST_FLEX] = D(1.5f) * breath;
    switch (act) {
    case WORK_IDLE:
        q[WJ_HEAD_YAW] = D(12.0f) * sinf(2.0f * MATH_PI * t / LOOK_PERIOD);
        break;
    case WORK_REACH: {
        float u = 0.5f * (1.0f - cosf(2.0f * MATH_PI * t / REACH_PERIOD));
        q[WJ_SPINE_FLEX] = D(10.0f + 8.0f * u);
        q[WJ_NECK_FLEX] = D(15.0f);
        q[WJ_CLAVICLE_R] = D(-6.0f) * u;
        q[WJ_SHOULDER_FLEX_R] = D(50.0f + 35.0f * u);
        q[WJ_SHOULDER_ABD_R] = D(8.0f);
        q[WJ_ELBOW_R] = D(40.0f - 25.0f * u);
        q[WJ_WRIST_R] = D(-10.0f) * u;
        q[WJ_SHOULDER_FLEX_L] = D(20.0f);
        q[WJ_ELBOW_L] = D(35.0f);
        q[WJ_HIP_FLEX_L] = q[WJ_HIP_FLEX_R] = D(8.0f);
        q[WJ_KNEE_L] = q[WJ_KNEE_R] = D(12.0f);
        q[WJ_ANKLE_L] = q[WJ_ANKLE_R] = D(4.0f); /* knee - hip: soles stay flat */
        break;
    }
    case WORK_TABLET:
        q[WJ_SHOULDER_FLEX_L] = D(30.0f);
        q[WJ_SHOULDER_ABD_L] = D(10.0f);
        q[WJ_ELBOW_L] = D(85.0f);
        q[WJ_SHOULDER_FLEX_R] = D(35.0f + 5.0f * sinf(2.0f * MATH_PI * t / (TAP_PERIOD * 3.0f)));
        q[WJ_SHOULDER_ABD_R] = D(12.0f);
        q[WJ_ELBOW_R] = D(80.0f + 8.0f * sinf(2.0f * MATH_PI * t / TAP_PERIOD));
        q[WJ_NECK_FLEX] = D(25.0f);
        q[WJ_HEAD_FLEX] = D(10.0f);
        q[WJ_HEAD_YAW] = D(8.0f) * sinf(2.0f * MATH_PI * t / LOOK_PERIOD);
        break;
    }
}

float worker_stride_length(float speed) { return clampf(STRIDE_MIN + STRIDE_GAIN * speed, STRIDE_MIN, STRIDE_MAX); }

/* Vertical reach of a leg from the hip joint to the sole (planar FK). */
float worker_leg_drop(const WorkerBody *b, float hip, float knee)
{
    return b->thigh * cosf(hip) + b->shin * cosf(hip - knee) + b->ankle_height;
}

/* The longer leg is the stance leg: it touches the floor, which gives the
 * pelvis bob of the walk without any keyframes. */
float worker_pelvis_height(const WorkerBody *b, const float q[WJ_COUNT])
{
    float l = worker_leg_drop(b, q[WJ_HIP_FLEX_L], q[WJ_KNEE_L]);
    float r = worker_leg_drop(b, q[WJ_HIP_FLEX_R], q[WJ_KNEE_R]);
    return b->hip_drop + fmaxf(l, r);
}

Mat4 worker_part_rotation(const float q[WJ_COUNT], WorkerPart p)
{
    Mat4 m = mat4_identity();
    for (int j = 0; j < WJ_COUNT; ++j)
        if (JOINTS[j].part == p) m = mat4_multiply(m, transform_rotation_axis(JOINTS[j].axis, q[j]));
    return m;
}

Mat4 worker_root_transform(const Worker *w)
{
    Mat4 m = transform_translation(w->position.x, w->pelvis_height, w->position.z);
    m = mat4_multiply(m, transform_rotation_y(w->heading));
    m = mat4_multiply(m, transform_translation(0.0f, 0.0f, w->pelvis_shift));
    return mat4_multiply(m, worker_part_rotation(w->q, WP_PELVIS));
}

/* ------------------------------------------------------------------ */
/* Safety function                                                      */
/* ------------------------------------------------------------------ */

float workers_target_scale(float separation, bool protective_stop)
{
    if (protective_stop || separation < SAFETY_STOP_DISTANCE) return 0.0f;
    if (separation < SAFETY_REDUCED_DISTANCE) return SAFETY_REDUCED_SCALE;
    return 1.0f;
}

float workers_ramp(float scale, float target, float dt)
{
    if (target < scale) return fmaxf(target, scale - SAFETY_DECEL_RATE * dt);
    return fminf(target, scale + SAFETY_ACCEL_RATE * dt);
}

float workers_speed_scale(const Workers *ws, int robot)
{
    return (robot >= 0 && robot < WORKER_CELLS) ? ws->speed_scale[robot] : 1.0f;
}

SafetyState workers_safety_state(const Workers *ws, int robot)
{
    return (robot >= 0 && robot < WORKER_CELLS) ? ws->safety[robot] : SAFETY_FULL;
}

/* ------------------------------------------------------------------ */
/* Factory walkway graph and schedules                                  */
/* ------------------------------------------------------------------ */

/* Positions come from the Spot_Worker_<name> markers (blender/layout.py). */
static const struct { const char *name, *area; } NODES[] = {
    {"Op_Door", "Control room"},       {"Walk_South", "Walkway"},       {"Walk_Junction", "Walkway"},
    {"Aisle_West", "Main aisle"},      {"Aisle_C1", "Main aisle"},      {"Line_C1", "Infeed C1"},
    {"Aisle_Cell01", "Main aisle"},    {"Gate01", "Cell 01 gate"},      {"Cell01_Work", "Robot cell 01"},
    {"Aisle_Cell02", "Main aisle"},    {"Gate02", "Cell 02 gate"},      {"Cell02_Work", "Robot cell 02"},
    {"Aisle_Inspect", "Main aisle"},   {"Inspect", "Inspection"},       {"Aisle_Sort", "Main aisle"},
    {"Sort", "Sorting"},               {"Aisle_East", "Main aisle"},    {"Pack", "Packaging"},
    {"Pallet_West", "Palletiser"},     {"Maint_South", "Walkway"},      {"Maint_Entry", "Maintenance"},
    {"Maint_Bench", "Maintenance"},
};
static const char *EDGES[][2] = {
    {"Op_Door", "Walk_South"},         {"Walk_South", "Walk_Junction"}, {"Walk_Junction", "Maint_South"},
    {"Maint_South", "Maint_Entry"},    {"Maint_Entry", "Maint_Bench"},  {"Walk_South", "Aisle_West"},
    {"Aisle_West", "Aisle_C1"},        {"Aisle_C1", "Line_C1"},         {"Aisle_C1", "Aisle_Cell01"},
    {"Aisle_Cell01", "Gate01"},        {"Gate01", "Cell01_Work"},       {"Aisle_Cell01", "Aisle_Cell02"},
    {"Aisle_Cell02", "Gate02"},        {"Gate02", "Cell02_Work"},       {"Aisle_Cell02", "Aisle_Inspect"},
    {"Aisle_Inspect", "Inspect"},      {"Inspect", "Sort"},             {"Aisle_Inspect", "Aisle_Sort"},
    {"Aisle_Sort", "Sort"},            {"Aisle_Sort", "Aisle_East"},    {"Aisle_East", "Pack"},
    {"Pack", "Pallet_West"},
};

typedef struct {
    const char *node;
    float dwell;
    WorkerActivity activity;
    WorkerFacing facing;
    const char *task;
} StopSpec;

typedef struct {
    const char *name, *role;
    float first_dwell;
    StopSpec stops[WORKER_MAX_STOPS];
} RouteSpec;

/* Robot-cell visits are short and far apart so the line keeps flowing. */
static const RouteSpec ROUTES[WORKER_COUNT] = {
    {"Worker01", "Line operator", 20.0f, {
        {"Op_Door", 45.0f, WORK_TABLET, FACE_WEST, "Monitoring the line"},
        {"Line_C1", 14.0f, WORK_REACH, FACE_NORTH, "Checking infeed C1"},
        {NULL, 0, 0, 0, NULL}}},
    {"Worker02", "Technician", 35.0f, {
        {"Maint_Bench", 60.0f, WORK_REACH, FACE_SOUTH, "Bench repair"},
        {"Cell01_Work", 10.0f, WORK_REACH, FACE_NORTH, "Servicing Robot 01"},
        {"Maint_Bench", 60.0f, WORK_REACH, FACE_SOUTH, "Bench repair"},
        {"Cell02_Work", 10.0f, WORK_REACH, FACE_NORTH, "Servicing Robot 02"},
        {NULL, 0, 0, 0, NULL}}},
    {"Worker03", "Quality inspector", 10.0f, {
        {"Inspect", 25.0f, WORK_TABLET, FACE_NORTH, "Auditing inspection"},
        {"Sort", 20.0f, WORK_TABLET, FACE_NORTH, "Checking rejects"},
        {NULL, 0, 0, 0, NULL}}},
    {"Worker04", "Supervisor", 5.0f, {
        {"Aisle_West", 8.0f, WORK_IDLE, FACE_NORTH, "Walking the floor"},
        {"Aisle_Cell01", 10.0f, WORK_TABLET, FACE_NORTH, "Reviewing Cell 01"},
        {"Aisle_Cell02", 10.0f, WORK_TABLET, FACE_NORTH, "Reviewing Cell 02"},
        {"Aisle_East", 12.0f, WORK_IDLE, FACE_EAST, "Reviewing packaging"},
        {"Aisle_Inspect", 6.0f, WORK_IDLE, FACE_NORTH, "Walking the floor"},
        {"Aisle_C1", 6.0f, WORK_IDLE, FACE_NORTH, "Walking the floor"},
        {NULL, 0, 0, 0, NULL}}},
};
#define TECHNICIAN_WORKER 1

static const struct { int station; const char *node; } JOBS[] = {
    {STATION_RAW_STORAGE, "Line_C1"},  {STATION_ROBOT01, "Cell01_Work"}, {STATION_CNC, "Cell01_Work"},
    {STATION_ROBOT02, "Cell02_Work"},  {STATION_ASSEMBLY, "Cell02_Work"}, {STATION_INSPECTION, "Inspect"},
    {STATION_SORTER, "Sort"},          {STATION_PACKAGING, "Pack"},      {STATION_PALLETIZER, "Pallet_West"},
    {STATION_CONVEYORS, "Line_C1"},
};

int workers_find_node(const WorkerLayout *L, const char *name)
{
    for (int i = 0; i < L->node_count; ++i)
        if (strcmp(L->node_name[i], name) == 0) return i;
    return -1;
}

bool workers_cell_contains(const WorkerLayout *L, int cell, Vec3 p)
{
    const AABB *b = &L->cell[cell];
    return b->min.x < b->max.x && p.x > b->min.x && p.x < b->max.x && p.z > b->min.z && p.z < b->max.z;
}

static int node_cell(const WorkerLayout *L, int node)
{
    for (int c = 0; c < WORKER_CELLS; ++c)
        if (workers_cell_contains(L, c, L->node[node])) return c;
    return -1;
}

/* Floor distance from p to the footprint of an obstacle. */
static float rect_distance(Vec3 p, const AABB *b)
{
    float dx = fmaxf(fmaxf(b->min.x - p.x, 0.0f), p.x - b->max.x);
    float dz = fmaxf(fmaxf(b->min.z - p.z, 0.0f), p.z - b->max.z);
    return sqrtf(dx * dx + dz * dz);
}

static bool check_clearance(const WorkerLayout *L, const AABB *obstacles, const char (*names)[32], int count)
{
    bool ok = true;
    for (int e = 0; e < L->edge_count; ++e) {
        Vec3 a = L->node[L->edge[e][0]], b = L->node[L->edge[e][1]];
        int n = (int)ceilf(vec3_distance(a, b) / CLEARANCE_STEP);
        for (int i = 0; i <= n && ok; ++i) {
            Vec3 p = vec3_lerp(a, b, (float)i / (float)(n > 0 ? n : 1));
            for (int k = 0; k < count; ++k) {
                if (obstacles[k].min.y > CLEARANCE_MAX_HEIGHT) continue;
                if (rect_distance(p, &obstacles[k]) < WORKER_RADIUS) {
                    fprintf(stderr, "[workers] walkway %s - %s blocked by %s at (%.2f, %.2f)\n",
                            L->node_name[L->edge[e][0]], L->node_name[L->edge[e][1]], names[k], p.x, -p.z);
                    ok = false;
                    break;
                }
            }
        }
    }
    return ok;
}

bool workers_build_layout(WorkerLayout *L, WorkerMarkerFn marker, void *ctx, const AABB *obstacles,
                          const char (*obstacle_names)[32], int obstacle_count, WorkerBody body)
{
    memset(L, 0, sizeof(*L));
    bool ok = true;
    if (body.thigh <= 0.0f || body.shin <= 0.0f || body.ankle_height <= 0.0f) {
        fprintf(stderr, "[workers] invalid leg dimensions from the model\n");
        ok = false;
    }
    L->body = body;
    L->node_count = (int)(sizeof(NODES) / sizeof(NODES[0]));
    for (int i = 0; i < L->node_count; ++i) {
        char name[64];
        snprintf(name, sizeof(name), "Spot_Worker_%s", NODES[i].name);
        snprintf(L->node_name[i], WORKER_NAME_MAX, "%s", NODES[i].name);
        snprintf(L->node_area[i], WORKER_NAME_MAX, "%s", NODES[i].area);
        if (!marker(ctx, name, &L->node[i])) {
            fprintf(stderr, "[workers] marker '%s' not found\n", name);
            ok = false;
        }
        L->node[i].y = 0.0f;
    }
    L->edge_count = (int)(sizeof(EDGES) / sizeof(EDGES[0]));
    for (int e = 0; e < L->edge_count; ++e)
        for (int k = 0; k < 2; ++k) L->edge[e][k] = workers_find_node(L, EDGES[e][k]);

    for (int c = 0; c < WORKER_CELLS; ++c) {
        char prefix[32], name[64];
        snprintf(prefix, sizeof(prefix), "Fence_Cell%02d", c + 1);
        AABB box = aabb_empty();
        for (int k = 0; k < obstacle_count; ++k)
            if (strncmp(obstacle_names[k], prefix, strlen(prefix)) == 0) box = aabb_merge(box, obstacles[k]);
        if (!aabb_is_valid(box)) {
            fprintf(stderr, "[workers] no fence obstacles named %s*\n", prefix);
            ok = false;
        }
        L->cell[c] = box;
        snprintf(name, sizeof(name), "Spot_Worker_Curtain%02d_A", c + 1);
        if (!marker(ctx, name, &L->curtain_a[c])) { fprintf(stderr, "[workers] marker '%s' not found\n", name); ok = false; }
        snprintf(name, sizeof(name), "Spot_Worker_Curtain%02d_B", c + 1);
        if (!marker(ctx, name, &L->curtain_b[c])) { fprintf(stderr, "[workers] marker '%s' not found\n", name); ok = false; }
    }

    L->worker_count = WORKER_COUNT;
    for (int w = 0; w < WORKER_COUNT; ++w) {
        WorkerRoute *r = &L->routes[w];
        snprintf(r->name, sizeof(r->name), "%s", ROUTES[w].name);
        snprintf(r->role, sizeof(r->role), "%s", ROUTES[w].role);
        r->first_dwell = ROUTES[w].first_dwell;
        for (int k = 0; k < WORKER_MAX_STOPS && ROUTES[w].stops[k].node; ++k) {
            const StopSpec *sp = &ROUTES[w].stops[k];
            WorkerStop *st = &r->stops[r->stop_count++];
            st->node = workers_find_node(L, sp->node);
            st->dwell = sp->dwell;
            st->activity = sp->activity;
            st->facing = sp->facing;
            snprintf(st->task, sizeof(st->task), "%s", sp->task);
        }
    }
    L->technician = TECHNICIAN_WORKER;
    for (int i = 0; i < 16; ++i) L->station_node[i] = -1;
    for (size_t j = 0; j < sizeof(JOBS) / sizeof(JOBS[0]); ++j) L->station_node[JOBS[j].station] = workers_find_node(L, JOBS[j].node);
    if (ok) ok = check_clearance(L, obstacles, obstacle_names, obstacle_count);
    return ok;
}

/* ------------------------------------------------------------------ */
/* Paths                                                                */
/* ------------------------------------------------------------------ */

/* Dijkstra on the walkway graph (edge cost = length). Returns node count. */
static int shortest_path(const WorkerLayout *L, int from, int to, int *out, int max)
{
    float dist[WORKER_MAX_NODES];
    int prev[WORKER_MAX_NODES];
    bool done[WORKER_MAX_NODES];
    for (int i = 0; i < L->node_count; ++i) { dist[i] = 1e30f; prev[i] = -1; done[i] = false; }
    dist[from] = 0.0f;
    for (;;) {
        int u = -1;
        for (int i = 0; i < L->node_count; ++i)
            if (!done[i] && dist[i] < 1e29f && (u < 0 || dist[i] < dist[u])) u = i;
        if (u < 0 || u == to) break;
        done[u] = true;
        for (int e = 0; e < L->edge_count; ++e) {
            int a = L->edge[e][0], b = L->edge[e][1];
            int v = a == u ? b : (b == u ? a : -1);
            if (v < 0 || done[v]) continue;
            float d = dist[u] + vec3_distance(L->node[u], L->node[v]);
            if (d < dist[v]) { dist[v] = d; prev[v] = u; }
        }
    }
    if (dist[to] > 1e29f) return 0;
    int n = 0, rev[WORKER_MAX_NODES];
    for (int v = to; v >= 0; v = prev[v]) rev[n++] = v;
    if (n > max) return 0;
    for (int i = 0; i < n; ++i) out[i] = rev[n - 1 - i];
    return n;
}

static void add_piece(Worker *w, Bezier3 c)
{
    if (w->piece_count >= WORKER_MAX_PIECES || vec3_distance(c.p[0], c.p[3]) < 1e-4f) return;
    BezierPath *p = &w->pieces[w->piece_count];
    bezier_path_init(p, c);
    w->piece_start[w->piece_count++] = w->path_length;
    w->path_length += p->length;
}

static Bezier3 line_piece(Vec3 a, Vec3 b)
{
    return bezier_make(a, vec3_lerp(a, b, 1.0f / 3.0f), vec3_lerp(a, b, 2.0f / 3.0f), b);
}

/* Polyline through the plan nodes with every corner replaced by a cubic
 * Bezier tangent to both segments. */
static void build_pieces(Worker *w, const WorkerLayout *L)
{
    w->piece_count = 0;
    w->path_length = 0.0f;
    w->path_s = 0.0f;
    Vec3 cursor = L->node[w->plan[0]];
    for (int i = 1; i < w->plan_len; ++i) {
        Vec3 c = L->node[w->plan[i]];
        if (i + 1 < w->plan_len) {
            Vec3 a = L->node[w->plan[i - 1]], n = L->node[w->plan[i + 1]];
            float lin = vec3_distance(a, c), lout = vec3_distance(c, n);
            float r = fminf(CORNER_RADIUS, CORNER_MAX_FRACTION * fminf(lin, lout));
            Vec3 din = vec3_normalize(vec3_sub(c, a)), dout = vec3_normalize(vec3_sub(n, c));
            if (vec3_dot(din, dout) > 0.999f) continue; /* straight through */
            Vec3 enter = vec3_sub(c, vec3_scale(din, r)), leave = vec3_add(c, vec3_scale(dout, r));
            add_piece(w, line_piece(cursor, enter));
            add_piece(w, bezier_make(enter, vec3_lerp(enter, c, CORNER_HANDLE), vec3_lerp(leave, c, CORNER_HANDLE), leave));
            cursor = leave;
        } else {
            add_piece(w, line_piece(cursor, c));
        }
    }
}

static void path_sample(const Worker *w, float s, Vec3 *pos, Vec3 *tangent)
{
    int k = 0;
    while (k + 1 < w->piece_count && s >= w->piece_start[k + 1]) ++k;
    float local = s - w->piece_start[k];
    *pos = bezier_path_point_at_distance(&w->pieces[k], local);
    *tangent = bezier_path_tangent_at_distance(&w->pieces[k], local);
}

/* Plans a walk from the current node to `goal`. A walk that would enter a
 * robot cell (other than `granted`) ends at the gate: the worker requests
 * access there and waits for the robot's protective stop. */
static void plan_walk(Worker *w, const WorkerLayout *L, int goal, int granted)
{
    w->goal_node = goal;
    w->plan_len = shortest_path(L, w->at_node, goal, w->plan, WORKER_MAX_PLAN);
    int pending = -1;
    for (int i = 0; i + 1 < w->plan_len; ++i) {
        int c0 = node_cell(L, w->plan[i]), c1 = node_cell(L, w->plan[i + 1]);
        if (c0 < 0 && c1 >= 0 && c1 != granted) {
            w->plan_len = i + 1;
            pending = c1;
            break;
        }
    }
    w->state = WORKER_WALK;
    w->pending_access = pending;
    build_pieces(w, L);
}

static float facing_yaw(WorkerFacing f, float current)
{
    switch (f) {
    case FACE_EAST: return 0.0f;
    case FACE_NORTH: return 0.5f * MATH_PI;
    case FACE_WEST: return MATH_PI;
    case FACE_SOUTH: return -0.5f * MATH_PI;
    default: return current;
    }
}

static void begin_dwell(Worker *w, const WorkerLayout *L, float dwell)
{
    (void)L;
    w->state = WORKER_DWELL;
    w->timer = dwell;
    w->speed = 0.0f;
    w->work_time = 0.0f;
}

static void depart(Worker *w, const WorkerLayout *L, const WorkerRoute *route)
{
    if (w->job_pending) {
        w->job_pending = false;
        w->job_active = true;
        snprintf(w->task, sizeof(w->task), "Maintenance job: %s", L->node_area[w->job_node]);
        plan_walk(w, L, w->job_node, -1);
        return;
    }
    w->job_active = false;
    w->stop = (w->stop + 1) % route->stop_count;
    snprintf(w->task, sizeof(w->task), "Walking: %s", route->stops[w->stop].task);
    plan_walk(w, L, route->stops[w->stop].node, -1);
}

static void arrive(Worker *w, const WorkerLayout *L, const WorkerRoute *route)
{
    w->at_node = w->plan[w->plan_len - 1];
    w->position = L->node[w->at_node];
    w->speed = 0.0f;
    int pending = w->pending_access;
    w->pending_access = -1;
    if (pending >= 0) {
        w->state = WORKER_WAIT_ACCESS;
        w->access_cell = pending;
        w->entered_cell = false;
        snprintf(w->task, sizeof(w->task), "Waiting: Cell %02d protective stop", pending + 1);
        return;
    }
    if (w->job_active) {
        w->activity = WORK_REACH;
        begin_dwell(w, L, JOB_DWELL);
        return;
    }
    const WorkerStop *st = &route->stops[w->stop];
    w->activity = st->activity;
    snprintf(w->task, sizeof(w->task), "%s", st->task);
    begin_dwell(w, L, st->dwell);
}

/* ------------------------------------------------------------------ */
/* Life cycle                                                           */
/* ------------------------------------------------------------------ */

void workers_reset(Workers *ws, const WorkerLayout *L)
{
    memset(ws, 0, sizeof(*ws));
    for (int c = 0; c < WORKER_CELLS; ++c) {
        ws->speed_scale[c] = ws->target_scale[c] = 1.0f;
        ws->separation[c] = 1e3f;
    }
    ws->technician = L->technician;
    memcpy(ws->station_node, L->station_node, sizeof(ws->station_node));
    ws->count = L->worker_count;
    for (int i = 0; i < ws->count; ++i) {
        Worker *w = &ws->w[i];
        const WorkerRoute *r = &L->routes[i];
        w->stop = 0;
        w->at_node = r->stops[0].node;
        w->position = L->node[w->at_node];
        w->heading = facing_yaw(r->stops[0].facing, 0.0f);
        w->access_cell = -1;
        w->pending_access = -1;
        w->activity = r->stops[0].activity;
        w->work_weight = 1.0f;
        snprintf(w->task, sizeof(w->task), "%s", r->stops[0].task);
        begin_dwell(w, L, r->first_dwell);
        worker_work_pose(w->activity, 0.0f, w->q);
        w->pelvis_height = worker_pelvis_height(&L->body, w->q);
    }
}

bool workers_dispatch_technician(Workers *ws, int station_id)
{
    if (ws->technician < 0 || ws->technician >= ws->count) {
        fprintf(stderr, "[workers] no technician in this layout\n");
        return false;
    }
    if (station_id < 0 || station_id >= 16 || ws->station_node[station_id] < 0) {
        fprintf(stderr, "[workers] station %d has no maintenance spot\n", station_id);
        return false;
    }
    Worker *w = &ws->w[ws->technician];
    w->job_pending = true;
    w->job_node = ws->station_node[station_id];
    if (w->state == WORKER_DWELL) w->timer = 0.0f; /* leave the current stop now */
    return true;
}

static float segment_distance(Vec3 p, Vec3 a, Vec3 b)
{
    float abx = b.x - a.x, abz = b.z - a.z;
    float len2 = abx * abx + abz * abz;
    float t = len2 > 0.0f ? clampf(((p.x - a.x) * abx + (p.z - a.z) * abz) / len2, 0.0f, 1.0f) : 0.0f;
    float dx = p.x - (a.x + abx * t), dz = p.z - (a.z + abz * t);
    return sqrtf(dx * dx + dz * dz);
}

static void step_worker(Worker *w, const WorkerLayout *L, const WorkerRoute *route, const Workers *ws, float dt)
{
    float target_yaw = w->heading;
    switch (w->state) {
    case WORKER_DWELL:
        w->timer -= dt;
        w->work_time += dt;
        target_yaw = w->job_active ? w->heading : facing_yaw(route->stops[w->stop].facing, w->heading);
        if (w->timer <= 0.0f) depart(w, L, route);
        break;
    case WORKER_WAIT_ACCESS:
        if (ws->speed_scale[w->access_cell] <= 0.0f) {
            snprintf(w->task, sizeof(w->task), "Entering Cell %02d", w->access_cell + 1);
            plan_walk(w, L, w->goal_node, w->access_cell);
        }
        break;
    case WORKER_WALK: {
        if (w->piece_count == 0) { arrive(w, L, route); break; }
        float remaining = w->path_length - w->path_s;
        float v = fminf(w->speed + WALK_ACCEL * dt, WALK_SPEED);
        v = fminf(v, sqrtf(2.0f * WALK_ACCEL * remaining));
        w->speed = fmaxf(v, WALK_MIN_SPEED);
        w->path_s += w->speed * dt;
        w->gait_phase = fmodf(w->gait_phase + w->speed / worker_stride_length(w->speed) * dt, 1.0f);
        if (w->path_s >= w->path_length) {
            arrive(w, L, route);
            break;
        }
        Vec3 pos, tan;
        path_sample(w, w->path_s, &pos, &tan);
        w->position = vec3(pos.x, 0.0f, pos.z);
        if (tan.x * tan.x + tan.z * tan.z > 1e-8f) target_yaw = atan2f(-tan.z, tan.x);
        break;
    }
    }
    float dyaw = wrap_pi(target_yaw - w->heading);
    float max_turn = TURN_RATE * dt;
    w->heading = wrap_pi(w->heading + clampf(dyaw, -max_turn, max_turn));

    if (w->state != WORKER_WALK && w->speed > 0.0f) w->speed = 0.0f;
    bool working = w->state == WORKER_DWELL && w->activity != WORK_IDLE;
    w->work_weight = clampf(w->work_weight + (working ? WORK_BLEND_RATE : -WORK_BLEND_RATE) * dt, 0.0f, 1.0f);

    float pose_idle[WJ_COUNT], pose_work[WJ_COUNT], pose_walk[WJ_COUNT];
    worker_work_pose(WORK_IDLE, w->work_time, pose_idle);
    worker_work_pose(w->activity, w->work_time, pose_work);
    worker_gait_pose(w->gait_phase, 1.0f, pose_walk);
    float walk = clampf(w->speed / WALK_SPEED, 0.0f, 1.0f);
    for (int j = 0; j < WJ_COUNT; ++j) {
        float still = pose_idle[j] + (pose_work[j] - pose_idle[j]) * w->work_weight;
        float q = still + (pose_walk[j] - still) * walk;
        w->q[j] = clampf(q, JOINTS[j].min_angle, JOINTS[j].max_angle);
    }
    w->pelvis_height = worker_pelvis_height(&L->body, w->q);
    w->pelvis_shift = SWAY_SHIFT * walk * sinf(2.0f * MATH_PI * w->gait_phase);
    w->tablet_visible = w->activity == WORK_TABLET && w->work_weight > 0.5f;
}

static const char *SAFETY_TEXT[] = {"full speed", "safe speed", "protective stop"};

void workers_step(Workers *ws, Simulation *s, float dt)
{
    const WorkerLayout *L = &s->layout.workers;
    for (int i = 0; i < ws->count; ++i) step_worker(&ws->w[i], L, &L->routes[i], ws, dt);

    for (int c = 0; c < WORKER_CELLS; ++c) {
        Vec3 base = s->robots[c].base_position;
        bool occupied = false, curtain = false, access = false;
        float sep = 1e3f;
        for (int i = 0; i < ws->count; ++i) {
            Worker *w = &ws->w[i];
            bool inside = workers_cell_contains(L, c, w->position);
            occupied |= inside;
            if (w->access_cell == c) {
                if (inside) w->entered_cell = true;
                else if (w->entered_cell) { w->access_cell = -1; w->entered_cell = false; }
            }
            access |= w->access_cell == c;
            curtain |= segment_distance(w->position, L->curtain_a[c], L->curtain_b[c]) < WORKER_RADIUS;
            float dx = w->position.x - base.x, dz = w->position.z - base.z;
            sep = fminf(sep, sqrtf(dx * dx + dz * dz));
        }
        if (curtain && !ws->curtain_blocked[c]) {
            ws->curtain_trips[c]++;
            sim_log(s, EVENT_WARNING, "Light curtain Cell %02d interrupted", c + 1);
        }
        ws->curtain_blocked[c] = curtain;
        ws->occupied[c] = occupied;
        ws->access_request[c] = access;
        ws->separation[c] = sep;
        ws->target_scale[c] = workers_target_scale(sep, occupied || curtain || access);
        ws->speed_scale[c] = workers_ramp(ws->speed_scale[c], ws->target_scale[c], dt);
        SafetyState st = ws->target_scale[c] <= 0.0f ? SAFETY_STOP
                       : ws->target_scale[c] < 1.0f  ? SAFETY_REDUCED : SAFETY_FULL;
        if (st != ws->safety[c]) {
            if (st == SAFETY_STOP)
                sim_log(s, EVENT_WARNING, "Robot %02d %s: %s", c + 1, SAFETY_TEXT[st],
                        occupied ? "person in cell" : access ? "cell access requested" : curtain ? "light curtain"
                                                                                                 : "person within 1.5 m");
            else if (st == SAFETY_REDUCED)
                sim_log(s, EVENT_INFO, "Robot %02d %s %.0f percent: person at %.1f m", c + 1, SAFETY_TEXT[st],
                        SAFETY_REDUCED_SCALE * 100.0f, sep);
            else
                sim_log(s, EVENT_INFO, "Robot %02d %s restored", c + 1, SAFETY_TEXT[st]);
            ws->safety[c] = st;
        }
    }
}

int workers_floor_bodies(const Workers *ws, FloorBody *out, int max)
{
    int n = 0;
    for (int i = 0; i < ws->count && n < max; ++i) {
        out[n].position = ws->w[i].position;
        out[n].radius = WORKER_RADIUS;
        n++;
    }
    return n;
}

const char *workers_location(const Workers *ws, const WorkerLayout *L, int worker)
{
    const Worker *w = &ws->w[worker];
    int node = w->state == WORKER_WALK ? w->goal_node : w->at_node;
    return (node >= 0 && node < L->node_count) ? L->node_area[node] : "?";
}
