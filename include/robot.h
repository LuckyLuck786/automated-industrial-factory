#ifndef FACTORY_ROBOT_H
#define FACTORY_ROBOT_H

/*
 * Six-axis robot controller: pick-and-place task sequencer, Cartesian
 * trajectory generation, IK tracking, gripper control and link collision
 * checks against factory obstacles.
 *
 * A pick-and-place task runs these steps (the 12-step gripping sequence):
 *   APPROACH (position above the part) -> DESCEND -> OPEN -> CLOSE -> ATTACH
 *   -> LIFT -> TRANSPORT (rotate and carry) -> LOWER -> RELEASE (open)
 *   -> DETACH -> RETREAT -> [IDLE, then HOME after a short wait]
 */

#include <stdbool.h>

#include "collision.h"
#include "gripper.h"
#include "kinematics.h"

#define ROBOT_LINK_COUNT 5   /* links checked for collisions: joint frames 2..6 */
#define ROBOT_PATH_SAMPLES 48

typedef enum {
    ROBOT_STEP_IDLE,
    ROBOT_STEP_APPROACH,
    ROBOT_STEP_DESCEND,
    ROBOT_STEP_OPEN,
    ROBOT_STEP_CLOSE,
    ROBOT_STEP_ATTACH,
    ROBOT_STEP_LIFT,
    ROBOT_STEP_TRANSPORT,
    ROBOT_STEP_LOWER,
    ROBOT_STEP_RELEASE,
    ROBOT_STEP_DETACH,
    ROBOT_STEP_RETREAT,
    ROBOT_STEP_HOME,
    ROBOT_STEP_COUNT
} RobotStep;

enum {
    ROBOT_EVENT_GRASPED = 1,
    ROBOT_EVENT_RELEASED = 2,
    ROBOT_EVENT_TASK_DONE = 4,
    ROBOT_EVENT_GRASP_FAILED = 8
};

/* Where the TCP must be to hold a part: centre of the part, part heading,
 * and the expected jaw opening (part width). */
typedef struct {
    Vec3 position;
    float yaw;
    float width;
} GraspTarget;

typedef struct {
    char name[16];
    RobotGeometry geom;
    Mat4 base;
    Vec3 base_position;
    float q[KIN_DOF];
    float q_home[KIN_DOF];
    Mat4 frames[KIN_FRAME_COUNT];
    Gripper gripper;

    RobotStep step;
    float step_time;
    float step_duration;
    float idle_time;
    bool at_home;
    float speed_scale;

    /* current motion segment */
    Vec3 seg_from, seg_to;
    float yaw_from, yaw_to;
    float seg_lift;
    float seg_dphi;          /* swing angle about the base axis, direction chosen within J1 limits */
    float q_from[KIN_DOF];

    GraspTarget pick, place;
    float hover;
    IkParams ik;
    IkResult last_ik;

    /* collision boxes of joint frames 2..6 in their local frames */
    AABB link_box[ROBOT_LINK_COUNT];
    OBB link_obb[ROBOT_LINK_COUNT];
    bool collision;
    int collision_link;
    int collision_obstacle;

    Vec3 path_preview[ROBOT_PATH_SAMPLES];
    int path_count;

    int cycles;
    double busy_time;
    unsigned pending_events;  /* events raised while entering steps, returned by robot_update */
    bool close_had_object;    /* the last CLOSE step had a part to detect contact with */
} Robot;

/* Axis directions and joint limits of the factory robot design. */
void robot_set_structure(RobotGeometry *g);
void robot_default_link_boxes(const RobotGeometry *g, AABB boxes[ROBOT_LINK_COUNT]);

void robot_init(Robot *r, const char *name, const RobotGeometry *g, Mat4 base, Gripper gripper);
void robot_begin_pick_place(Robot *r, GraspTarget pick, GraspTarget place);
bool robot_is_idle(const Robot *r); /* IDLE or HOME: ready for a new task */

/* Advances the robot by dt. `object` is the part being gripped (for jaw
 * contact detection) or NULL. Returns a mask of ROBOT_EVENT_* flags. */
unsigned robot_update(Robot *r, float dt, const OBB *object, const AABB *obstacles, int obstacle_count);

void robot_update_kinematics(Robot *r);
void robot_check_collisions(Robot *r, const AABB *obstacles, int obstacle_count);
Mat4 robot_tool_pose(Vec3 position, float yaw); /* gripper pointing straight down */
float robot_tool_yaw(const Robot *r);
const char *robot_step_name(RobotStep step);

#endif
