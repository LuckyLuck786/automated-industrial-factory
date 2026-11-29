#ifndef FACTORY_WORKERS_H
#define FACTORY_WORKERS_H

/*
 * Human workers on the factory floor and collaborative-robot safety.
 *
 *  - Each worker is an articulated body (pelvis root, spine, chest, neck, head,
 *    shoulders, arms, hands, legs, feet). Joint angles come from forward-
 *    kinematics pose generators: a procedural walk cycle driven by the gait
 *    phase, an idle pose and two work poses (reach, inspect with a tablet).
 *  - Workers follow a schedule of stops over a walkway graph. The route between
 *    stops is the shortest path (Dijkstra); corners are rounded with cubic
 *    Bezier curves and travelled at constant speed by arc length.
 *  - Safety: simplified ISO/TS 15066 speed and separation monitoring. For each
 *    robot the separation is the floor distance from the nearest worker to the
 *    robot base; the robot's time step is multiplied by a ramped speed scale
 *    (full, reduced 30 percent, protective stop). Light curtains at the cell
 *    gates trip when a worker passes; nobody enters a cell before its robot has
 *    reached a protective stop.
 *
 * No OpenGL here. World (OpenGL) coordinates: +Y up, floor y = 0, north = -Z.
 */

#include <stdbool.h>

#include "bezier.h"
#include "collision.h"
#include "floor_body.h"

#define WORKER_COUNT 4
#define WORKER_CELLS 2            /* robot cells guarded by the safety function (= ROBOT_COUNT) */
#define WORKER_MAX_NODES 32
#define WORKER_MAX_EDGES 48
#define WORKER_MAX_STOPS 8
#define WORKER_MAX_PLAN 24        /* graph nodes in one walk */
#define WORKER_MAX_PIECES (2 * WORKER_MAX_PLAN)
#define WORKER_NAME_MAX 24
#define WORKER_TASK_MAX 40
#define WORKER_RADIUS 0.28f       /* footprint radius for scanners and clearance */

/* Speed and separation thresholds (metres) and speed scales. */
#define SAFETY_STOP_DISTANCE 1.5f
#define SAFETY_REDUCED_DISTANCE 3.0f
#define SAFETY_REDUCED_SCALE 0.30f
#define SAFETY_DECEL_RATE 2.0f    /* speed scale per second towards a slower target (1 -> 0 in 0.5 s) */
#define SAFETY_ACCEL_RATE 0.5f    /* speed scale per second back towards full speed */

typedef enum { SAFETY_FULL, SAFETY_REDUCED, SAFETY_STOP } SafetyState;
typedef enum { WORK_IDLE, WORK_REACH, WORK_TABLET } WorkerActivity;
typedef enum { FACE_PATH, FACE_NORTH, FACE_SOUTH, FACE_EAST, FACE_WEST } WorkerFacing;
typedef enum { WORKER_DWELL, WORKER_WALK, WORKER_WAIT_ACCESS } WorkerState;

/* Body parts: one model node each, parents listed before children. */
typedef enum {
    WP_PELVIS, WP_SPINE, WP_CHEST, WP_NECK, WP_HEAD,
    WP_SHOULDER_L, WP_UPPER_ARM_L, WP_FOREARM_L, WP_HAND_L,
    WP_SHOULDER_R, WP_UPPER_ARM_R, WP_FOREARM_R, WP_HAND_R,
    WP_THIGH_L, WP_SHIN_L, WP_FOOT_L,
    WP_THIGH_R, WP_SHIN_R, WP_FOOT_R,
    WP_TABLET,
    WP_COUNT
} WorkerPart;

/* Joint degrees of freedom. Positive values are anatomical flexion (or
 * abduction); each joint has one rotation axis in its part's local frame
 * (the worker faces +X, up +Y, right side +Z). */
typedef enum {
    WJ_PELVIS_ROLL, WJ_PELVIS_TWIST,
    WJ_SPINE_FLEX, WJ_CHEST_FLEX, WJ_CHEST_TWIST,
    WJ_NECK_FLEX, WJ_HEAD_YAW, WJ_HEAD_FLEX,
    WJ_CLAVICLE_L, WJ_SHOULDER_FLEX_L, WJ_SHOULDER_ABD_L, WJ_ELBOW_L, WJ_WRIST_L,
    WJ_CLAVICLE_R, WJ_SHOULDER_FLEX_R, WJ_SHOULDER_ABD_R, WJ_ELBOW_R, WJ_WRIST_R,
    WJ_HIP_FLEX_L, WJ_KNEE_L, WJ_ANKLE_L,
    WJ_HIP_FLEX_R, WJ_KNEE_R, WJ_ANKLE_R,
    WJ_COUNT
} WorkerJoint;

typedef struct {
    const char *name;
    WorkerPart part;
    Vec3 axis;
    float min_angle, max_angle; /* radians */
} WorkerJointInfo;

/* Leg dimensions, read from the model (rest offsets of the joint nodes). */
typedef struct {
    float hip_drop;     /* pelvis origin to hip joint, downwards */
    float thigh, shin;  /* hip to knee, knee to ankle */
    float ankle_height; /* ankle joint above the sole */
} WorkerBody;

typedef struct {
    int node;                 /* walkway graph node */
    float dwell;              /* seconds at the stop */
    WorkerActivity activity;
    WorkerFacing facing;
    char task[WORKER_TASK_MAX];
} WorkerStop;

typedef struct {
    char name[WORKER_NAME_MAX];
    char role[WORKER_NAME_MAX];
    WorkerStop stops[WORKER_MAX_STOPS];
    int stop_count;
    float first_dwell;        /* seconds spent at the first stop after a reset */
} WorkerRoute;

/* Everything the workers need to know about the plant (part of FactoryLayout). */
typedef struct {
    int node_count;
    Vec3 node[WORKER_MAX_NODES];
    char node_name[WORKER_MAX_NODES][WORKER_NAME_MAX];
    char node_area[WORKER_MAX_NODES][WORKER_NAME_MAX];
    int edge_count;
    int edge[WORKER_MAX_EDGES][2];

    int worker_count;
    WorkerRoute routes[WORKER_COUNT];
    int technician;           /* worker index that takes maintenance jobs, -1 = none */
    int station_node[16];     /* StationId -> graph node for maintenance jobs, -1 = none */

    AABB cell[WORKER_CELLS];  /* fenced robot cells on the floor (y ignored) */
    Vec3 curtain_a[WORKER_CELLS], curtain_b[WORKER_CELLS]; /* light curtain across each gate */
    WorkerBody body;
} WorkerLayout;

typedef struct {
    Vec3 position;            /* on the floor */
    float heading;            /* yaw about +Y; 0 faces +X (east) */
    float speed;
    WorkerState state;
    float timer;
    int stop;                 /* route stop being worked at or walked to */
    int at_node;              /* graph node the worker stands at (or last left) */
    int goal_node;
    int access_cell;          /* cell whose access was requested, -1 */
    int pending_access;       /* cell gate the current walk ends at, -1 */
    bool entered_cell;

    int plan[WORKER_MAX_PLAN];
    int plan_len;
    BezierPath pieces[WORKER_MAX_PIECES];
    float piece_start[WORKER_MAX_PIECES];
    int piece_count;
    float path_length, path_s;

    WorkerActivity activity;
    float work_weight;        /* blend 0 idle .. 1 activity pose */
    float work_time;
    float gait_phase;         /* 0..1, left heel strike at 0 */
    bool job_pending, job_active;
    int job_node;
    char task[WORKER_TASK_MAX];

    float q[WJ_COUNT];        /* joint angles (radians) */
    float pelvis_height;
    float pelvis_shift;       /* lateral sway (local +Z) */
    bool tablet_visible;
} Worker;

typedef struct Workers {
    int count;
    Worker w[WORKER_COUNT];
    float speed_scale[WORKER_CELLS];  /* applied to each robot's time step */
    float target_scale[WORKER_CELLS];
    float separation[WORKER_CELLS];   /* nearest worker to the robot base (m) */
    SafetyState safety[WORKER_CELLS];
    bool curtain_blocked[WORKER_CELLS];
    bool access_request[WORKER_CELLS];
    bool occupied[WORKER_CELLS];      /* a worker is inside the fence */
    int curtain_trips[WORKER_CELLS];
    int technician;                   /* copied from the layout at reset */
    int station_node[16];
} Workers;

struct Simulation;

const WorkerJointInfo *worker_joint_info(WorkerJoint j);
const char *worker_part_name(WorkerPart p);     /* "Pelvis", "UpperArmL", ... (node WorkerNN_<name>) */
const char *worker_activity_name(WorkerActivity a);

/* Pose generators (forward kinematics inputs). */
void worker_rest_pose(float q[WJ_COUNT]);
void worker_gait_pose(float phase, float amplitude, float q[WJ_COUNT]); /* amplitude 0..1 */
void worker_work_pose(WorkerActivity a, float t, float q[WJ_COUNT]);
float worker_stride_length(float speed);         /* metres per full gait cycle */
float worker_leg_drop(const WorkerBody *b, float hip, float knee);
float worker_pelvis_height(const WorkerBody *b, const float q[WJ_COUNT]);
Mat4 worker_part_rotation(const float q[WJ_COUNT], WorkerPart p);
Mat4 worker_root_transform(const Worker *w);

/* Safety function: target speed scale for a separation distance. */
float workers_target_scale(float separation, bool protective_stop);
float workers_ramp(float scale, float target, float dt);

/* Layout: resolves the factory routes and graph against marker positions.
 * `marker` returns false when a marker is missing (the build then fails and
 * names it). Obstacles are used to find the robot cells (fences named
 * Fence_Cell01*, Fence_Cell02*) and to check walkway clearance. */
typedef bool (*WorkerMarkerFn)(void *ctx, const char *name, Vec3 *out);
bool workers_build_layout(WorkerLayout *L, WorkerMarkerFn marker, void *ctx, const AABB *obstacles,
                          const char (*obstacle_names)[32], int obstacle_count, WorkerBody body);
int workers_find_node(const WorkerLayout *L, const char *name);
bool workers_cell_contains(const WorkerLayout *L, int cell, Vec3 p);

/* Life cycle, called by the simulation. */
void workers_reset(Workers *ws, const WorkerLayout *L);
void workers_step(Workers *ws, struct Simulation *s, float dt);

/* Interfaces for other features. */
int workers_floor_bodies(const Workers *ws, FloorBody *out, int max);
bool workers_dispatch_technician(Workers *ws, int station_id); /* false (and a message) if not possible */
float workers_speed_scale(const Workers *ws, int robot);
SafetyState workers_safety_state(const Workers *ws, int robot);
const char *workers_location(const Workers *ws, const WorkerLayout *L, int worker);

#endif
