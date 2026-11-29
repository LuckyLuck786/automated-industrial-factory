/*
 * robot.c - pick-and-place sequencing and Cartesian trajectories for the
 * six-axis robot.
 *
 * Trajectories are generated in Cartesian space and tracked every tick by
 * damped-least-squares IK warm-started from the previous joint angles:
 *  - vertical moves (descend, lift, lower, retreat) interpolate a straight
 *    line with a smootherstep profile;
 *  - carrying moves (approach, transport) swing about the base axis in
 *    cylindrical coordinates: retract to a safe radius, rotate, extend.
 *    The height follows a 1D cubic Bezier that lifts the part mid-move.
 */
#include "robot.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

#include "bezier.h"
#include "transformations.h"

#define ROBOT_SAFE_RADIUS 1.0f /* swing radius that keeps parts clear of machine doors */
#define ROBOT_HOVER 0.28f      /* approach height above a grasp point */
#define ROBOT_LIFT 0.12f       /* extra lift at mid-transport */
#define ROBOT_HOME_DELAY 0.8f  /* idle seconds before returning home */

static const char *STEP_NAMES[ROBOT_STEP_COUNT] = {
    "IDLE", "APPROACH", "DESCEND", "OPEN GRIPPER", "CLOSE JAWS", "ATTACH", "LIFT",
    "TRANSPORT", "LOWER", "OPEN GRIPPER", "RELEASE", "RETREAT", "HOME",
};

const char *robot_step_name(RobotStep step)
{
    return (step >= 0 && step < ROBOT_STEP_COUNT) ? STEP_NAMES[step] : "?";
}

static float clamp01(float t) { return t < 0.0f ? 0.0f : (t > 1.0f ? 1.0f : t); }

static float wrap_pi(float a)
{
    while (a > MATH_PI) a -= 2.0f * MATH_PI;
    while (a < -MATH_PI) a += 2.0f * MATH_PI;
    return a;
}

/* Parts are symmetric under a half turn, so yaw and yaw + pi grip the same way. */
static float nearest_equivalent_yaw(float yaw, float reference)
{
    float a = reference + wrap_pi(yaw - reference);
    float b = reference + wrap_pi(yaw + MATH_PI - reference);
    return fabsf(a - reference) <= fabsf(b - reference) ? a : b;
}

void robot_set_structure(RobotGeometry *g)
{
    const Vec3 axes[KIN_DOF] = {{0, 1, 0}, {0, 0, -1}, {0, 0, -1}, {1, 0, 0}, {0, 0, -1}, {1, 0, 0}};
    const float lo_deg[KIN_DOF] = {-185.0f, -75.0f, -120.0f, -185.0f, -125.0f, -350.0f};
    const float hi_deg[KIN_DOF] = {185.0f, 115.0f, 150.0f, 185.0f, 125.0f, 350.0f};
    for (int i = 0; i < KIN_DOF; ++i) {
        g->axis[i] = axes[i];
        g->min_angle[i] = DEG2RAD(lo_deg[i]);
        g->max_angle[i] = DEG2RAD(hi_deg[i]);
    }
}

void robot_default_link_boxes(const RobotGeometry *g, AABB b[ROBOT_LINK_COUNT])
{
    b[0] = aabb_make(vec3(-0.13f, 0.0f, -0.15f), vec3(0.13f, g->offset[2].y, 0.15f));
    b[1] = aabb_make(vec3(-0.10f, -0.12f, -0.15f), vec3(g->offset[3].x + 0.10f, g->offset[3].y + 0.17f, 0.15f));
    b[2] = aabb_make(vec3(0.05f, -0.10f, -0.10f), vec3(g->offset[4].x, 0.10f, 0.10f));
    b[3] = aabb_make(vec3(-0.06f, -0.07f, -0.07f), vec3(g->offset[5].x, 0.07f, 0.07f));
    b[4] = aabb_make(vec3(0.0f, -0.08f, -0.24f), vec3(0.16f, 0.08f, 0.24f));
}

void robot_init(Robot *r, const char *name, const RobotGeometry *g, Mat4 base, Gripper gripper)
{
    memset(r, 0, sizeof(*r));
    snprintf(r->name, sizeof(r->name), "%s", name);
    r->geom = *g;
    r->base = base;
    r->base_position = mat4_get_translation(base);
    r->gripper = gripper;
    /* Home: upper arm tilted back, forearm pitched down, tool vertical. */
    const float home[KIN_DOF] = {0.0f, -0.35f, 0.80f, 0.0f, MATH_PI * 0.5f - 0.45f, 0.0f};
    memcpy(r->q_home, home, sizeof(home));
    memcpy(r->q, home, sizeof(home));
    r->step = ROBOT_STEP_IDLE;
    r->at_home = true;
    r->speed_scale = 1.0f;
    r->hover = ROBOT_HOVER;
    r->ik = kin_default_ik_params();
    r->ik.max_iterations = 30;
    robot_default_link_boxes(g, r->link_box);
    r->collision_link = -1;
    r->collision_obstacle = -1;
    robot_update_kinematics(r);
}

void robot_update_kinematics(Robot *r) { kin_forward(&r->geom, r->base, r->q, r->frames); }

Mat4 robot_tool_pose(Vec3 position, float yaw)
{
    Vec3 x = vec3(0.0f, -1.0f, 0.0f);              /* approach axis points down */
    Vec3 z = vec3(sinf(yaw), 0.0f, cosf(yaw));     /* jaw axis across the part */
    Vec3 y = vec3_cross(z, x);
    return transform_from_basis(x, y, z, position);
}

float robot_tool_yaw(const Robot *r)
{
    Vec3 z = mat4_get_column3(r->frames[KIN_DOF], 2);
    return atan2f(z.x, z.z);
}

bool robot_is_idle(const Robot *r) { return r->step == ROBOT_STEP_IDLE || r->step == ROBOT_STEP_HOME; }

/* ---- trajectory segments ---------------------------------------------- */

static Vec3 swing_point(const Robot *r, float t, float *yaw)
{
    Vec3 b = r->base_position;
    Vec3 d0 = vec3_sub(r->seg_from, b), d1 = vec3_sub(r->seg_to, b);
    float r0 = sqrtf(d0.x * d0.x + d0.z * d0.z), r1 = sqrtf(d1.x * d1.x + d1.z * d1.z);
    float p0 = atan2f(d0.z, d0.x);
    float dphi = r->seg_dphi;
    float rs = fminf(r0, r1);
    if (fabsf(dphi) > 0.35f) rs = fminf(rs, ROBOT_SAFE_RADIUS);

    float s_retract = ease_smoothstep(t / 0.35f);
    float s_swing = ease_smoothstep((t - 0.2f) / 0.6f);
    float s_extend = ease_smoothstep((t - 0.65f) / 0.35f);
    float rad = r0 + (rs - r0) * s_retract + (r1 - rs) * s_extend;
    float phi = p0 + dphi * s_swing;
    float s = ease_smoothstep(t);
    float y = bezier_eval_1d(r->seg_from.y, r->seg_from.y + r->seg_lift, r->seg_to.y + r->seg_lift, r->seg_to.y, s);
    /* A rigid swing by dphi turns the part by -dphi about +Y; the wrist adds
     * the remaining correction so the part arrives with the target heading. */
    float correction = wrap_pi(r->yaw_to - (r->yaw_from - dphi));
    if (yaw) *yaw = r->yaw_from - (phi - p0) + correction * s;
    return vec3(b.x + rad * cosf(phi), y, b.z + rad * sinf(phi));
}

static void sample_preview(Robot *r, bool swing)
{
    r->path_count = ROBOT_PATH_SAMPLES;
    for (int i = 0; i < ROBOT_PATH_SAMPLES; ++i) {
        float t = (float)i / (float)(ROBOT_PATH_SAMPLES - 1);
        r->path_preview[i] = swing ? swing_point(r, t, NULL) : vec3_lerp(r->seg_from, r->seg_to, t);
    }
}

static Vec3 tcp_position(const Robot *r) { return mat4_get_translation(r->frames[KIN_DOF]); }

static void begin_swing(Robot *r, Vec3 to, float yaw_to)
{
    r->seg_from = tcp_position(r);
    r->seg_to = to;
    r->yaw_from = robot_tool_yaw(r);
    Vec3 b = r->base_position;
    float dphi = wrap_pi(atan2f(to.z - b.z, to.x - b.x) - atan2f(r->seg_from.z - b.z, r->seg_from.x - b.x));
    /* Turning the base by +a about +Y moves the polar angle by -a, so J1 ends
     * near q1 - dphi. If that leaves the joint range, swing the other way. */
    const float margin = 0.15f;
    float j1_end = r->q[0] - dphi;
    if (j1_end < r->geom.min_angle[0] + margin || j1_end > r->geom.max_angle[0] - margin)
        dphi += dphi > 0.0f ? -2.0f * MATH_PI : 2.0f * MATH_PI;
    r->seg_dphi = dphi;
    r->yaw_to = nearest_equivalent_yaw(yaw_to, r->yaw_from - dphi);
    r->seg_lift = ROBOT_LIFT;
    float dr = fabsf(sqrtf((to.x - b.x) * (to.x - b.x) + (to.z - b.z) * (to.z - b.z)) -
                     sqrtf((r->seg_from.x - b.x) * (r->seg_from.x - b.x) + (r->seg_from.z - b.z) * (r->seg_from.z - b.z)));
    r->step_duration = 0.9f + fabsf(dphi) / 1.3f + dr / 1.0f + fabsf(to.y - r->seg_from.y) / 0.9f;
    sample_preview(r, true);
}

static void begin_line(Robot *r, Vec3 to, float duration)
{
    r->seg_dphi = 0.0f;
    r->seg_from = tcp_position(r);
    r->seg_to = to;
    r->yaw_from = r->yaw_to = robot_tool_yaw(r);
    r->step_duration = duration;
    sample_preview(r, false);
}

static Vec3 above(Vec3 p, float h) { return vec3(p.x, p.y + h, p.z); }

static void enter_step(Robot *r, RobotStep step)
{
    r->step = step;
    r->step_time = 0.0f;
    r->step_duration = 0.0f;
    switch (step) {
    case ROBOT_STEP_APPROACH:
        gripper_open(&r->gripper);
        begin_swing(r, above(r->pick.position, r->hover), r->pick.yaw);
        break;
    case ROBOT_STEP_DESCEND: begin_line(r, r->pick.position, 0.7f); break;
    case ROBOT_STEP_OPEN:
        gripper_open(&r->gripper);
        r->step_duration = 0.25f;
        break;
    case ROBOT_STEP_CLOSE:
        gripper_command(&r->gripper, r->pick.width - 0.03f);
        r->close_had_object = false;
        break;
    case ROBOT_STEP_ATTACH:
        r->step_duration = 0.15f;
        r->pending_events |= (r->gripper.contact || !r->close_had_object) ? ROBOT_EVENT_GRASPED : ROBOT_EVENT_GRASP_FAILED;
        break;
    case ROBOT_STEP_LIFT: begin_line(r, above(r->pick.position, r->hover), 0.6f); break;
    case ROBOT_STEP_TRANSPORT: begin_swing(r, above(r->place.position, r->hover), r->place.yaw); break;
    case ROBOT_STEP_LOWER: begin_line(r, r->place.position, 0.7f); break;
    case ROBOT_STEP_RELEASE:
        gripper_open(&r->gripper);
        r->step_duration = 0.3f;
        break;
    case ROBOT_STEP_DETACH:
        r->step_duration = 0.1f;
        r->pending_events |= ROBOT_EVENT_RELEASED;
        break;
    case ROBOT_STEP_RETREAT: begin_line(r, above(r->place.position, r->hover), 0.55f); break;
    case ROBOT_STEP_IDLE:
        r->pending_events |= ROBOT_EVENT_TASK_DONE;
        r->idle_time = 0.0f;
        r->cycles++;
        break;
    case ROBOT_STEP_HOME:
        memcpy(r->q_from, r->q, sizeof(r->q));
        r->step_duration = 1.6f;
        r->path_count = 0;
        break;
    default: break;
    }
}

void robot_begin_pick_place(Robot *r, GraspTarget pick, GraspTarget place)
{
    r->pick = pick;
    r->place = place;
    r->at_home = false;
    enter_step(r, ROBOT_STEP_APPROACH);
}

static void track(Robot *r, Vec3 p, float yaw)
{
    r->last_ik = kin_inverse(&r->geom, r->base, robot_tool_pose(p, yaw), r->q, &r->ik);
}

void robot_check_collisions(Robot *r, const AABB *obstacles, int obstacle_count)
{
    r->collision = false;
    r->collision_link = -1;
    r->collision_obstacle = -1;
    for (int i = 0; i < ROBOT_LINK_COUNT; ++i) {
        r->link_obb[i] = obb_from_transform(r->frames[i + 1], aabb_center(r->link_box[i]), aabb_half(r->link_box[i]));
        for (int k = 0; k < obstacle_count && !r->collision; ++k) {
            OBB o = obb_from_aabb(obstacles[k]);
            if (obb_overlap(&r->link_obb[i], &o)) {
                r->collision = true;
                r->collision_link = i;
                r->collision_obstacle = k;
            }
        }
    }
}

unsigned robot_update(Robot *r, float dt, const OBB *object, const AABB *obstacles, int obstacle_count)
{
    float sdt = dt * r->speed_scale;
    if (r->step == ROBOT_STEP_IDLE) {
        r->idle_time += dt;
        if (!r->at_home && r->idle_time > ROBOT_HOME_DELAY) enter_step(r, ROBOT_STEP_HOME);
    } else {
        r->step_time += sdt;
        if (r->step != ROBOT_STEP_HOME) r->busy_time += dt;
    }
    float t = r->step_duration > 0.0f ? clamp01(r->step_time / r->step_duration) : 1.0f;

    switch (r->step) {
    case ROBOT_STEP_APPROACH:
    case ROBOT_STEP_TRANSPORT: {
        float yaw;
        Vec3 p = swing_point(r, t, &yaw);
        track(r, p, yaw);
        if (t >= 1.0f) enter_step(r, r->step == ROBOT_STEP_APPROACH ? ROBOT_STEP_DESCEND : ROBOT_STEP_LOWER);
        break;
    }
    case ROBOT_STEP_DESCEND:
    case ROBOT_STEP_LIFT:
    case ROBOT_STEP_LOWER:
    case ROBOT_STEP_RETREAT: {
        track(r, vec3_lerp(r->seg_from, r->seg_to, ease_smootherstep(t)), r->yaw_from);
        if (t >= 1.0f) {
            RobotStep next = r->step == ROBOT_STEP_DESCEND ? ROBOT_STEP_OPEN
                           : r->step == ROBOT_STEP_LIFT    ? ROBOT_STEP_TRANSPORT
                           : r->step == ROBOT_STEP_LOWER   ? ROBOT_STEP_RELEASE
                                                           : ROBOT_STEP_IDLE;
            enter_step(r, next);
        }
        break;
    }
    case ROBOT_STEP_OPEN:
        if (t >= 1.0f && gripper_settled(&r->gripper)) enter_step(r, ROBOT_STEP_CLOSE);
        break;
    case ROBOT_STEP_CLOSE:
        if (object) r->close_had_object = true;
        if (r->step_time > 0.05f && gripper_settled(&r->gripper)) enter_step(r, ROBOT_STEP_ATTACH);
        break;
    case ROBOT_STEP_ATTACH:
        if (t >= 1.0f) enter_step(r, ROBOT_STEP_LIFT);
        break;
    case ROBOT_STEP_RELEASE:
        if (t >= 1.0f && gripper_settled(&r->gripper)) enter_step(r, ROBOT_STEP_DETACH);
        break;
    case ROBOT_STEP_DETACH:
        if (t >= 1.0f) enter_step(r, ROBOT_STEP_RETREAT);
        break;
    case ROBOT_STEP_HOME: {
        float s = ease_smootherstep(t);
        for (int i = 0; i < KIN_DOF; ++i) r->q[i] = r->q_from[i] + (r->q_home[i] - r->q_from[i]) * s;
        if (t >= 1.0f) {
            r->step = ROBOT_STEP_IDLE;
            r->at_home = true;
        }
        break;
    }
    default: break;
    }

    robot_update_kinematics(r);
    gripper_update(&r->gripper, sdt, r->frames[KIN_DOF - 1], r->step == ROBOT_STEP_CLOSE ? object : NULL);
    robot_check_collisions(r, obstacles, obstacle_count);

    unsigned events = r->pending_events;
    r->pending_events = 0;
    return events;
}
