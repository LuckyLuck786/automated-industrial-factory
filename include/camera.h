#ifndef FACTORY_CAMERA_H
#define FACTORY_CAMERA_H

/*
 * Camera: orbit (target, yaw, pitch, distance) or free (explicit eye and
 * target). The view matrix is our look-at, the projection our perspective
 * or orthographic matrix. Camera moves between views along a cubic Bezier.
 */

#include <stdbool.h>

#include "bezier.h"
#include "matrix.h"

typedef struct {
    Vec3 target;
    float yaw, pitch, distance;
} OrbitPose;

typedef struct {
    OrbitPose orbit;
    bool free_mode; /* eye and target set directly (cinematic, flights) */
    Vec3 eye, look_target;
    float fov_y;    /* radians */
    float znear, zfar;
    bool orthographic;
    float aspect;
    Mat4 view, projection, view_projection, inverse_view_projection;

    /* flight between two poses */
    bool flying;
    float fly_time, fly_duration;
    Bezier3 fly_eye;
    Vec3 fly_target_from, fly_target_to;
    OrbitPose fly_end;
} Camera;

void camera_init(Camera *c);
Vec3 camera_orbit_eye(OrbitPose p);
void camera_set_orbit(Camera *c, OrbitPose p);
void camera_fly_to(Camera *c, OrbitPose p, float duration);
void camera_set_free(Camera *c, Vec3 eye, Vec3 target);
void camera_update(Camera *c, float dt, float aspect);

/* Orbit controls (no effect in free mode or during a flight). */
void camera_rotate(Camera *c, float dyaw, float dpitch);
void camera_zoom(Camera *c, float factor);
void camera_pan(Camera *c, float right, float forward);

/* World-space ray through a normalised device coordinate. */
void camera_ray(const Camera *c, float ndc_x, float ndc_y, Vec3 *origin, Vec3 *dir);

/* World point to window pixels; returns false when behind the camera. */
bool camera_project(const Camera *c, Vec3 p, float vp_w, float vp_h, float *sx, float *sy);

#endif
