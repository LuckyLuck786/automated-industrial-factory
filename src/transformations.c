/*
 * transformations.c - homogeneous 3D transformation matrices.
 *
 * All matrices act on column vectors (p' = M p) and are stored column-major.
 * The written-out matrices below are in normal row/column reading order.
 */
#include "transformations.h"

#include <math.h>

/*
 * Translation by (tx, ty, tz):
 *   | 1 0 0 tx |
 *   | 0 1 0 ty |
 *   | 0 0 1 tz |
 *   | 0 0 0 1  |
 */
Mat4 transform_translation(float tx, float ty, float tz)
{
    Mat4 r = mat4_identity();
    r.m[12] = tx;
    r.m[13] = ty;
    r.m[14] = tz;
    return r;
}

Mat4 transform_translation_v(Vec3 t) { return transform_translation(t.x, t.y, t.z); }

/*
 * Rotation about X by angle a:
 *   | 1  0   0  0 |
 *   | 0  c  -s  0 |
 *   | 0  s   c  0 |
 *   | 0  0   0  1 |
 */
Mat4 transform_rotation_x(float a)
{
    float c = cosf(a), s = sinf(a);
    Mat4 r = mat4_identity();
    r.m[5] = c;  r.m[9] = -s;
    r.m[6] = s;  r.m[10] = c;
    return r;
}

/*
 * Rotation about Y by angle a:
 *   |  c  0  s  0 |
 *   |  0  1  0  0 |
 *   | -s  0  c  0 |
 *   |  0  0  0  1 |
 */
Mat4 transform_rotation_y(float a)
{
    float c = cosf(a), s = sinf(a);
    Mat4 r = mat4_identity();
    r.m[0] = c;   r.m[8] = s;
    r.m[2] = -s;  r.m[10] = c;
    return r;
}

/*
 * Rotation about Z by angle a:
 *   | c  -s  0  0 |
 *   | s   c  0  0 |
 *   | 0   0  1  0 |
 *   | 0   0  0  1 |
 */
Mat4 transform_rotation_z(float a)
{
    float c = cosf(a), s = sinf(a);
    Mat4 r = mat4_identity();
    r.m[0] = c;  r.m[4] = -s;
    r.m[1] = s;  r.m[5] = c;
    return r;
}

/*
 * Rotation about a unit axis k = (x, y, z) by angle a (Rodrigues):
 *   R = cos(a) I + sin(a) [k]x + (1 - cos(a)) k k^T
 */
Mat4 transform_rotation_axis(Vec3 axis, float a)
{
    Vec3 k = vec3_normalize(axis);
    float c = cosf(a), s = sinf(a), t = 1.0f - c;
    float x = k.x, y = k.y, z = k.z;
    Mat4 r = mat4_identity();
    mat4_set(&r, 0, 0, c + x * x * t);
    mat4_set(&r, 0, 1, x * y * t - z * s);
    mat4_set(&r, 0, 2, x * z * t + y * s);
    mat4_set(&r, 1, 0, y * x * t + z * s);
    mat4_set(&r, 1, 1, c + y * y * t);
    mat4_set(&r, 1, 2, y * z * t - x * s);
    mat4_set(&r, 2, 0, z * x * t - y * s);
    mat4_set(&r, 2, 1, z * y * t + x * s);
    mat4_set(&r, 2, 2, c + z * z * t);
    return r;
}

/*
 * Scaling:
 *   | sx 0  0  0 |
 *   | 0  sy 0  0 |
 *   | 0  0  sz 0 |
 *   | 0  0  0  1 |
 */
Mat4 transform_scaling(float sx, float sy, float sz)
{
    Mat4 r = mat4_identity();
    r.m[0] = sx;
    r.m[5] = sy;
    r.m[10] = sz;
    return r;
}

/* Unit quaternion (x, y, z, w) to rotation matrix (glTF stores node rotations this way). */
Mat4 transform_from_quaternion(float x, float y, float z, float w)
{
    Mat4 r = mat4_identity();
    mat4_set(&r, 0, 0, 1.0f - 2.0f * (y * y + z * z));
    mat4_set(&r, 0, 1, 2.0f * (x * y - z * w));
    mat4_set(&r, 0, 2, 2.0f * (x * z + y * w));
    mat4_set(&r, 1, 0, 2.0f * (x * y + z * w));
    mat4_set(&r, 1, 1, 1.0f - 2.0f * (x * x + z * z));
    mat4_set(&r, 1, 2, 2.0f * (y * z - x * w));
    mat4_set(&r, 2, 0, 2.0f * (x * z - y * w));
    mat4_set(&r, 2, 1, 2.0f * (y * z + x * w));
    mat4_set(&r, 2, 2, 1.0f - 2.0f * (x * x + y * y));
    return r;
}

Mat4 transform_trs(Vec3 translation, Mat4 rotation, Vec3 scale)
{
    Mat4 t = transform_translation_v(translation);
    Mat4 s = transform_scaling(scale.x, scale.y, scale.z);
    return mat4_multiply(t, mat4_multiply(rotation, s));
}

Mat4 transform_composite(const Mat4 *mats, int count)
{
    Mat4 r = mat4_identity();
    for (int i = 0; i < count; ++i) r = mat4_multiply(r, mats[i]);
    return r;
}

Mat4 transform_rotate_about_point(Vec3 axis, float radians, Vec3 pivot)
{
    Mat4 steps[3] = {
        transform_translation_v(pivot),               /* 3. move the pivot back   */
        transform_rotation_axis(axis, radians),       /* 2. rotate about origin   */
        transform_translation_v(vec3_scale(pivot, -1)) /* 1. move pivot to origin */
    };
    return transform_composite(steps, 3);
}

Mat4 transform_from_basis(Vec3 x_axis, Vec3 y_axis, Vec3 z_axis, Vec3 origin)
{
    Mat4 r = mat4_identity();
    r.m[0] = x_axis.x; r.m[1] = x_axis.y; r.m[2] = x_axis.z;
    r.m[4] = y_axis.x; r.m[5] = y_axis.y; r.m[6] = y_axis.z;
    r.m[8] = z_axis.x; r.m[9] = z_axis.y; r.m[10] = z_axis.z;
    r.m[12] = origin.x; r.m[13] = origin.y; r.m[14] = origin.z;
    return r;
}

/* R_y(yaw) maps +X to (cos yaw, 0, -sin yaw), so yaw = atan2(-dz, dx). */
float transform_yaw_from_direction(Vec3 d) { return atan2f(-d.z, d.x); }
