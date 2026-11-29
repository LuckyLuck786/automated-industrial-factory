/*
 * gripper.c - parallel-jaw gripper with collision-based contact detection.
 */
#include "gripper.h"

#include <math.h>

#include "transformations.h"

/* z of a jaw's contact face in the flange frame (the face nearest the axis). */
static float contact_face(Vec3 rest, AABB box)
{
    return rest.z < 0.0f ? rest.z + box.max.z : rest.z + box.min.z;
}

void gripper_init(Gripper *g, Vec3 left_rest, Vec3 right_rest, AABB left_box, AABB right_box)
{
    g->rest[0] = left_rest;
    g->rest[1] = right_rest;
    g->box[0] = left_box;
    g->box[1] = right_box;
    g->open_width = contact_face(right_rest, right_box) - contact_face(left_rest, left_box);
    g->width = g->open_width;
    g->target_width = g->open_width;
    g->speed = 0.30f;
    g->contact = false;
}

void gripper_command(Gripper *g, float width)
{
    if (width > g->open_width) width = g->open_width;
    if (width < 0.0f) width = 0.0f;
    g->target_width = width;
    if (width >= g->width) g->contact = false;
}

void gripper_open(Gripper *g) { gripper_command(g, g->open_width); }

Mat4 gripper_jaw_local(const Gripper *g, int side)
{
    /* Closing by (open - w) moves each jaw half that distance towards the axis. */
    float travel = 0.5f * (g->open_width - g->width);
    Vec3 p = g->rest[side];
    p.z += (p.z < 0.0f) ? travel : -travel;
    return transform_translation_v(p);
}

OBB gripper_jaw_obb(const Gripper *g, Mat4 flange, int side)
{
    Mat4 jaw = mat4_multiply(flange, gripper_jaw_local(g, side));
    return obb_from_transform(jaw, aabb_center(g->box[side]), aabb_half(g->box[side]));
}

void gripper_update(Gripper *g, float dt, Mat4 flange, const OBB *object)
{
    if (g->contact && g->target_width < g->width) return; /* holding: jaws stay put */
    float step = g->speed * dt;
    float diff = g->target_width - g->width;
    if (fabsf(diff) <= step) {
        g->width = g->target_width;
    } else {
        g->width += diff > 0.0f ? step : -step;
    }
    if (object && diff < 0.0f) {
        OBB left = gripper_jaw_obb(g, flange, 0);
        OBB right = gripper_jaw_obb(g, flange, 1);
        if (obb_overlap(&left, object) || obb_overlap(&right, object)) g->contact = true;
    }
}

bool gripper_settled(const Gripper *g)
{
    return g->contact || fabsf(g->width - g->target_width) < 1e-4f;
}
