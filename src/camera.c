/*
 * camera.c - orbit / free camera, projection and Bezier camera flights.
 */
#include "camera.h"

#include <math.h>

void camera_init(Camera *c)
{
    c->orbit.target = vec3(0.0f, 0.0f, 0.0f);
    c->orbit.yaw = DEG2RAD(35.0f);
    c->orbit.pitch = DEG2RAD(35.264f); /* isometric elevation, atan(1/sqrt(2)) */
    c->orbit.distance = 55.0f;
    c->free_mode = false;
    c->fov_y = DEG2RAD(45.0f);
    c->znear = 0.1f;
    c->zfar = 400.0f;
    c->orthographic = false;
    c->aspect = 16.0f / 9.0f;
    c->flying = false;
}

/* Spherical coordinates around the target: yaw about +Y, pitch above the floor. */
Vec3 camera_orbit_eye(OrbitPose p)
{
    float cp = cosf(p.pitch);
    Vec3 offset = vec3(cp * sinf(p.yaw), sinf(p.pitch), cp * cosf(p.yaw));
    return vec3_add(p.target, vec3_scale(offset, p.distance));
}

void camera_set_orbit(Camera *c, OrbitPose p)
{
    c->orbit = p;
    c->free_mode = false;
    c->flying = false;
}

void camera_set_free(Camera *c, Vec3 eye, Vec3 target)
{
    c->free_mode = true;
    c->flying = false;
    c->eye = eye;
    c->look_target = target;
}

void camera_fly_to(Camera *c, OrbitPose p, float duration)
{
    Vec3 from_eye = c->free_mode ? c->eye : camera_orbit_eye(c->orbit);
    Vec3 from_target = c->free_mode ? c->look_target : c->orbit.target;
    Vec3 to_eye = camera_orbit_eye(p);
    /* Raise both inner control points so long flights arc over the machines. */
    float lift = 0.25f * vec3_distance(from_eye, to_eye);
    c->fly_eye = bezier_make(from_eye, vec3_add(from_eye, vec3(0, lift, 0)), vec3_add(to_eye, vec3(0, lift, 0)), to_eye);
    c->fly_target_from = from_target;
    c->fly_target_to = p.target;
    c->fly_end = p;
    c->fly_time = 0.0f;
    c->fly_duration = duration > 0.01f ? duration : 0.01f;
    c->flying = true;
    c->free_mode = true;
    c->eye = from_eye;
    c->look_target = from_target;
}

void camera_rotate(Camera *c, float dyaw, float dpitch)
{
    if (c->free_mode) return;
    c->orbit.yaw += dyaw;
    c->orbit.pitch += dpitch;
    if (c->orbit.pitch < DEG2RAD(3.0f)) c->orbit.pitch = DEG2RAD(3.0f);
    if (c->orbit.pitch > DEG2RAD(89.0f)) c->orbit.pitch = DEG2RAD(89.0f);
}

void camera_zoom(Camera *c, float factor)
{
    if (c->free_mode) return;
    c->orbit.distance *= factor;
    if (c->orbit.distance < 1.5f) c->orbit.distance = 1.5f;
    if (c->orbit.distance > 140.0f) c->orbit.distance = 140.0f;
}

void camera_pan(Camera *c, float right, float forward)
{
    if (c->free_mode) return;
    Vec3 f = vec3(-sinf(c->orbit.yaw), 0.0f, -cosf(c->orbit.yaw));
    Vec3 r = vec3(cosf(c->orbit.yaw), 0.0f, -sinf(c->orbit.yaw));
    c->orbit.target = vec3_add(c->orbit.target, vec3_add(vec3_scale(r, right), vec3_scale(f, forward)));
}

void camera_update(Camera *c, float dt, float aspect)
{
    c->aspect = aspect > 0.0f ? aspect : 1.0f;
    if (c->flying) {
        c->fly_time += dt;
        float t = ease_smootherstep(c->fly_time / c->fly_duration);
        c->eye = bezier_eval(&c->fly_eye, t);
        c->look_target = vec3_lerp(c->fly_target_from, c->fly_target_to, t);
        if (c->fly_time >= c->fly_duration) camera_set_orbit(c, c->fly_end);
    }
    Vec3 eye = c->free_mode ? c->eye : camera_orbit_eye(c->orbit);
    Vec3 target = c->free_mode ? c->look_target : c->orbit.target;
    if (!c->free_mode) c->eye = eye;
    c->view = mat4_look_at(eye, target, vec3(0.0f, 1.0f, 0.0f));
    if (c->orthographic) {
        float half_h = (c->free_mode ? vec3_distance(eye, target) : c->orbit.distance) * tanf(c->fov_y * 0.5f);
        c->projection = mat4_orthographic(-half_h * c->aspect, half_h * c->aspect, -half_h, half_h, -200.0f, 400.0f);
    } else {
        c->projection = mat4_perspective(c->fov_y, c->aspect, c->znear, c->zfar);
    }
    c->view_projection = mat4_multiply(c->projection, c->view);
    if (!mat4_inverse(c->view_projection, &c->inverse_view_projection)) c->inverse_view_projection = mat4_identity();
}

void camera_ray(const Camera *c, float nx, float ny, Vec3 *origin, Vec3 *dir)
{
    Vec3 a = mat4_project_point(c->inverse_view_projection, vec3(nx, ny, -1.0f));
    Vec3 b = mat4_project_point(c->inverse_view_projection, vec3(nx, ny, 1.0f));
    *origin = a;
    *dir = vec3_normalize(vec3_sub(b, a));
}

bool camera_project(const Camera *c, Vec3 p, float vp_w, float vp_h, float *sx, float *sy)
{
    Vec4 clip = mat4_mul_vec4(c->view_projection, vec4(p.x, p.y, p.z, 1.0f));
    if (clip.w <= 0.01f) return false;
    float nx = clip.x / clip.w, ny = clip.y / clip.w;
    *sx = (nx * 0.5f + 0.5f) * vp_w;
    *sy = (1.0f - (ny * 0.5f + 0.5f)) * vp_h;
    return nx > -1.2f && nx < 1.2f && ny > -1.2f && ny < 1.2f;
}
