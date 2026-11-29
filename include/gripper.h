#ifndef FACTORY_GRIPPER_H
#define FACTORY_GRIPPER_H

/*
 * Two-jaw parallel box gripper mounted on the robot's joint-6 flange.
 *
 * The jaws slide along the flange's local Z axis. Their rest positions (fully
 * open) and contact boxes come from the robot model. While closing, each
 * step tests the jaw boxes (as OBBs) against the object's OBB; the jaws stop
 * at first contact, which is what decides a successful grasp.
 */

#include <stdbool.h>

#include "collision.h"
#include "matrix.h"

typedef struct {
    Vec3 rest[2];      /* jaw origins in the flange frame: [0] left (z < 0), [1] right (z > 0) */
    AABB box[2];       /* jaw contact boxes in each jaw's local frame */
    float open_width;  /* distance between the jaw contact faces at rest */
    float width;       /* current opening */
    float target_width;
    float speed;       /* jaw closing speed, m/s (both jaws together) */
    bool contact;
} Gripper;

void gripper_init(Gripper *g, Vec3 left_rest, Vec3 right_rest, AABB left_box, AABB right_box);
void gripper_command(Gripper *g, float width);
void gripper_open(Gripper *g);

/* Moves the jaws towards the target. With `object` set (closing on a part),
 * motion stops at the first contact. `flange` is the joint-6 world frame. */
void gripper_update(Gripper *g, float dt, Mat4 flange, const OBB *object);

bool gripper_settled(const Gripper *g);
Mat4 gripper_jaw_local(const Gripper *g, int side);
OBB gripper_jaw_obb(const Gripper *g, Mat4 flange, int side);

#endif
