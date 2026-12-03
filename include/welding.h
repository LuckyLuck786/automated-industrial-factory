#ifndef FACTORY_WELDING_H
#define FACTORY_WELDING_H

/*
 * Robotic arc-welding cell: a six-axis robot (Robot03) with a MIG torch, a
 * two-station rotary positioner with a dividing screen, a weld fixture with
 * toggle clamps per station, and a transfer shuttle that carries finished
 * frames to a hand-off stand outside the fence.
 *
 * The cell runs three units side by side, all deterministic (fixed step):
 *  - operator side: load a raw frame, close the clamps; or open the clamps
 *    of a welded frame and wait for the shuttle;
 *  - robot side: approach, arc on, weld each seam with a sinusoidal weave
 *    while the torch keeps a constant angle to the seam, arc off, depart,
 *    then return home;
 *  - turntable: rotate 180 degrees (smootherstep) once the robot is home and
 *    a clamped raw frame waits on the operator side.
 * The shuttle lifts a welded frame off the operator-side fixture and stacks
 * it on the stand (two frames at most, the upper one rests on the feet of
 * the lower). Standalone, the top frame is cleared after a timeout; with
 * external pickup enabled, another module takes frames with
 * welding_take_frame().
 *
 * All positions are OpenGL world coordinates read from the Blender markers
 * (+Y up). Contains no OpenGL code.
 */

#include <stdbool.h>

#include "collision.h"
#include "robot.h"

#define WELD_MAX_SEAMS 8
#define WELD_MAX_FRAMES 6
#define WELD_BEAD_SEGMENTS 12
#define WELD_MAX_OBSTACLES 32   /* static cell obstacles (fence, cabinets, hood, ...) */
#define WELD_MAX_TABLE_BOXES 16 /* obstacles fixed to the turntable (screen, clamps, fixtures) */
#define WELD_FIXTURES 2
#define WELD_STAND_CAPACITY 2
#define WELD_CLAMPS_PER_FIXTURE 4

/* Process parameters (named so the documentation and tests can refer to them). */
#define WELD_TRAVEL_SPEED 0.010f       /* m/s torch travel along the seam (0.6 m/min) */
#define WELD_WEAVE_AMPLITUDE 0.0030f   /* m lateral half-width of the weave */
#define WELD_WEAVE_FREQUENCY 1.5f      /* Hz */
#define WELD_PUSH_ANGLE_DEG 12.0f      /* torch leans back, tip points along travel */
#define WELD_APPROACH_HEIGHT 0.15f     /* m above the seam for approach and departure */
#define WELD_WIRE_FEED_SPEED 0.13f     /* m/s wire feed (7.8 m/min) */
#define WELD_COOL_TIME 14.0f           /* s for a bead to cool from white heat to steel grey */
#define WELD_IK_TOLERANCE 0.001f       /* m: seam points must be reached within 1 mm */

typedef enum { WELD_HOLDER_NONE, WELD_HOLDER_FIXTURE, WELD_HOLDER_SHUTTLE, WELD_HOLDER_STAND } WeldHolder;

typedef enum {
    WR_HOME,     /* robot at home, waiting for a clamped raw frame on the robot side */
    WR_TRANSFER, /* joint-space move to the point above the next seam start */
    WR_DESCEND,  /* straight line down to the seam start */
    WR_PREFLOW,  /* shielding gas pre-flow, arc ignition at the end */
    WR_WELD,     /* arc on, travel along the seam with weave */
    WR_CRATER,   /* crater fill, arc off at the end */
    WR_DEPART,   /* straight line up from the seam end */
    WR_RETURN,   /* joint-space move back home */
    WR_COUNT
} WeldRobotState;

typedef enum { WT_IDLE, WT_ROTATING } WeldTableState;

typedef enum { WO_IDLE, WO_LOADING, WO_CLAMPING, WO_UNCLAMPING } WeldOperatorState;

typedef enum {
    WS_PARK,     /* forks retracted clear of the turntable */
    WS_INSERT,   /* forks slide under the welded frame */
    WS_LIFT,     /* lift the frame off the fixture to travel height */
    WS_TRAVEL,   /* carry the frame to the stand */
    WS_LOWER,    /* set the frame down on the stand (or the frame below) */
    WS_RELEASE,  /* drop the forks clear of the frame */
    WS_RETURN,   /* back to the park position */
    WS_COUNT
} WeldShuttleState;

/* Everything the cell needs to know about the plant (from the Blender markers). */
typedef struct {
    bool present;              /* false: no welding cell in this layout (unit-test fixtures) */
    Mat4 robot_base;
    RobotGeometry robot_geometry;
    AABB robot_link_box[ROBOT_LINK_COUNT];
    bool has_link_boxes;

    Vec3 turntable;            /* rotation centre on the deck top */
    Vec3 fixture[WELD_FIXTURES]; /* support-top centre of each fixture at turntable angle 0;
                                    [0] starts on the operator side, [1] on the robot side */
    Vec3 stand;                /* hand-off stand table-top centre */
    Vec3 shuttle_rest;         /* fork reference (frame feet centre, fork top height) at park */
    float shuttle_insert_drop; /* fork top below the frame rail bottom while sliding in */

    Vec3 frame_size;           /* workpiece extents (x across, y height, z along the rails) */
    float frame_foot_height;   /* height of the feet under the rails */
    int seam_count;
    Vec3 seam_a[WELD_MAX_SEAMS]; /* seam end points in the frame's local frame (feet bottom centre) */
    Vec3 seam_b[WELD_MAX_SEAMS];

    AABB obstacles[WELD_MAX_OBSTACLES]; /* static cell obstacles */
    int obstacle_count;
    AABB table_box[WELD_MAX_TABLE_BOXES]; /* turntable-mounted obstacles, world AABB at angle 0 */
    int table_box_count;
} WeldingLayout;

typedef struct {
    bool active;
    int id;
    WeldHolder holder;
    int slot;                  /* fixture index or stand level */
    bool welded;
    Mat4 transform;            /* feet bottom centre, frame axes */
    float seam_progress[WELD_MAX_SEAMS];                      /* 0..1 welded fraction */
    bool seam_reversed[WELD_MAX_SEAMS];                       /* welded from marker B towards A */
    float bead_time[WELD_MAX_SEAMS][WELD_BEAD_SEGMENTS];      /* sim time each segment was laid, < 0 not yet */
} WeldFrame;

typedef struct {
    Vec3 a, b;                 /* world end points in travel order */
    Vec3 tangent, normal, lateral;
    float length;
    int index;                 /* seam index in the frame */
} WeldSeamPath;

typedef struct WeldingCell {
    WeldingLayout layout;      /* copied from FactoryLayout.welding at reset */
    bool external_pickup;      /* another module takes frames; disables the standalone clear */
    double time;

    Robot robot;               /* Robot03: kinematics, link boxes and collision check reused */
    WeldRobotState robot_state;
    float robot_timer, robot_duration;
    float q_from[KIN_DOF], q_to[KIN_DOF];
    Vec3 line_from, line_to;
    Mat4 line_rot;             /* torch orientation held during a straight line */
    int seam;                  /* seam being worked on, in welding order */
    int seam_total;
    WeldSeamPath path[WELD_MAX_SEAMS];
    int weld_frame;            /* frame on the robot side */
    float weld_s;              /* metres travelled along the current seam */
    float weld_clock;          /* s since arc ignition (weave phase) */

    bool arc_on;
    Vec3 arc_point;            /* TCP while the arc burns */
    Vec3 torch_axis;           /* unit direction from torch to work */

    WeldTableState table_state;
    float table_angle;         /* radians about +Y, multiple of pi at rest */
    float table_from;
    float table_timer;
    int turns;

    WeldOperatorState op_state;
    float op_timer;
    float clamp[WELD_FIXTURES]; /* 0 open .. 1 closed */

    WeldShuttleState shuttle_state;
    float shuttle_timer, shuttle_duration;
    Vec3 shuttle_pos, shuttle_from, shuttle_to; /* fork reference point */
    int shuttle_frame;

    WeldFrame frames[WELD_MAX_FRAMES];
    int next_id;
    int stand_count;
    int stand_frame[WELD_STAND_CAPACITY];
    float stand_timer;

    /* counters */
    int frames_started, frames_welded, frames_delivered, frames_taken, frames_cleared;
    int seams_welded;
    double arc_time;
    double wire_used;          /* metres of filler wire */
    int collision_steps;
    float max_weld_error;      /* worst IK position error while the arc was on, m */
    float max_track_error;     /* worst IK position error of any move, m */
    bool ik_alarm;
} WeldingCell;

/* Reset the cell from its layout (keeps external_pickup). Does nothing harmful
 * when layout->present is false. */
void welding_reset(WeldingCell *w, const WeldingLayout *layout, bool external_pickup);
void welding_step(WeldingCell *w, float dt);

/* Hand-off contract with the overhead conveyor. */
bool welding_frame_ready(const WeldingCell *w);
bool welding_take_frame(WeldingCell *w);   /* removes the top frame of the stand */
void welding_set_external_pickup(WeldingCell *w, bool on);
Vec3 welding_stand_pick_point(const WeldingCell *w); /* top centre of the top frame on the stand */

/* Geometry helpers (exposed for tests). */
Mat4 welding_torch_pose(Vec3 tip, Vec3 tangent, Vec3 normal, Vec3 robot_base);
Vec3 welding_weave_point(const WeldSeamPath *p, float s, float clock);
float welding_turntable_angle(float from, float t01);   /* smootherstep half turn */
Mat4 welding_fixture_transform(const WeldingCell *w, int fixture);
void welding_seam_world(const WeldingCell *w, const WeldFrame *f, int seam, Vec3 *a, Vec3 *b);
void welding_bead_glow(float age, float rgb[3]);        /* emissive colour of a cooling bead */
int welding_frames_in_cell(const WeldingCell *w);      /* frames on fixtures, shuttle or stand */
int welding_robot_side_fixture(const WeldingCell *w);
int welding_operator_side_fixture(const WeldingCell *w);
const char *welding_robot_state_name(WeldRobotState s);
const char *welding_shuttle_state_name(WeldShuttleState s);
const char *welding_status_text(const WeldingCell *w);

#endif
