#ifndef FACTORY_MATRIX_H
#define FACTORY_MATRIX_H

/*
 * Vector and 4x4 homogeneous matrix algebra, implemented from first principles.
 *
 * Convention: matrices are COLUMN-MAJOR (the OpenGL convention).
 * Element (row r, column c) lives at m[c * 4 + r]. Points are column vectors,
 * so a point is transformed as p' = M * p, and in a composite A * B the
 * transform B is applied first, then A.
 */

#include <stdbool.h>

#define MATH_PI 3.14159265358979323846f
#define DEG2RAD(d) ((d) * (MATH_PI / 180.0f))
#define RAD2DEG(r) ((r) * (180.0f / MATH_PI))

typedef struct { float x, y, z; } Vec3;
typedef struct { float x, y, z, w; } Vec4;
typedef struct { float m[16]; } Mat4;

/* ---- 3D vectors ---- */
Vec3 vec3(float x, float y, float z);
Vec3 vec3_add(Vec3 a, Vec3 b);
Vec3 vec3_sub(Vec3 a, Vec3 b);
Vec3 vec3_scale(Vec3 a, float s);
Vec3 vec3_mul(Vec3 a, Vec3 b);
Vec3 vec3_min(Vec3 a, Vec3 b);
Vec3 vec3_max(Vec3 a, Vec3 b);
float vec3_dot(Vec3 a, Vec3 b);
Vec3 vec3_cross(Vec3 a, Vec3 b);
float vec3_length(Vec3 a);
float vec3_distance(Vec3 a, Vec3 b);
Vec3 vec3_normalize(Vec3 a);
Vec3 vec3_lerp(Vec3 a, Vec3 b, float t);

Vec4 vec4(float x, float y, float z, float w);

/* ---- 4x4 matrices ---- */
float mat4_get(Mat4 m, int row, int col);
void mat4_set(Mat4 *m, int row, int col, float v);
Mat4 mat4_identity(void);
Mat4 mat4_multiply(Mat4 a, Mat4 b);
Vec4 mat4_mul_vec4(Mat4 m, Vec4 v);
Vec3 mat4_transform_point(Mat4 m, Vec3 p);     /* w = 1: rotation, scale and translation */
Vec3 mat4_transform_direction(Mat4 m, Vec3 d); /* w = 0: rotation and scale only */
Vec3 mat4_project_point(Mat4 m, Vec3 p);       /* w = 1 followed by the perspective divide */
Mat4 mat4_transpose(Mat4 m);
bool mat4_inverse(Mat4 m, Mat4 *out);
Mat4 mat4_normal_matrix(Mat4 model);           /* inverse-transpose, used for normals */
Vec3 mat4_get_translation(Mat4 m);
Vec3 mat4_get_column3(Mat4 m, int col);
bool mat4_near_equal(Mat4 a, Mat4 b, float eps);

/* ---- camera matrices ---- */
Mat4 mat4_perspective(float fovy_radians, float aspect, float znear, float zfar);
Mat4 mat4_orthographic(float left, float right, float bottom, float top, float znear, float zfar);
Mat4 mat4_look_at(Vec3 eye, Vec3 target, Vec3 up);

#endif
