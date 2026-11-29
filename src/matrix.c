/*
 * matrix.c - vector and 4x4 matrix algebra written from first principles.
 * See matrix.h for the column-major storage convention.
 */
#include "matrix.h"

#include <math.h>

/* ------------------------------------------------------------------ */
/* Vectors                                                              */
/* ------------------------------------------------------------------ */

Vec3 vec3(float x, float y, float z) { Vec3 v = {x, y, z}; return v; }
Vec3 vec3_add(Vec3 a, Vec3 b) { return vec3(a.x + b.x, a.y + b.y, a.z + b.z); }
Vec3 vec3_sub(Vec3 a, Vec3 b) { return vec3(a.x - b.x, a.y - b.y, a.z - b.z); }
Vec3 vec3_scale(Vec3 a, float s) { return vec3(a.x * s, a.y * s, a.z * s); }
Vec3 vec3_mul(Vec3 a, Vec3 b) { return vec3(a.x * b.x, a.y * b.y, a.z * b.z); }
Vec3 vec3_min(Vec3 a, Vec3 b) { return vec3(fminf(a.x, b.x), fminf(a.y, b.y), fminf(a.z, b.z)); }
Vec3 vec3_max(Vec3 a, Vec3 b) { return vec3(fmaxf(a.x, b.x), fmaxf(a.y, b.y), fmaxf(a.z, b.z)); }
float vec3_dot(Vec3 a, Vec3 b) { return a.x * b.x + a.y * b.y + a.z * b.z; }

/* a x b = (ay*bz - az*by, az*bx - ax*bz, ax*by - ay*bx) */
Vec3 vec3_cross(Vec3 a, Vec3 b)
{
    return vec3(a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x);
}

float vec3_length(Vec3 a) { return sqrtf(vec3_dot(a, a)); }
float vec3_distance(Vec3 a, Vec3 b) { return vec3_length(vec3_sub(a, b)); }

Vec3 vec3_normalize(Vec3 a)
{
    float len = vec3_length(a);
    if (len < 1e-12f) return vec3(0.0f, 0.0f, 0.0f);
    return vec3_scale(a, 1.0f / len);
}

Vec3 vec3_lerp(Vec3 a, Vec3 b, float t) { return vec3_add(a, vec3_scale(vec3_sub(b, a), t)); }

Vec4 vec4(float x, float y, float z, float w) { Vec4 v = {x, y, z, w}; return v; }

/* ------------------------------------------------------------------ */
/* Matrices                                                             */
/* ------------------------------------------------------------------ */

float mat4_get(Mat4 m, int row, int col) { return m.m[col * 4 + row]; }
void mat4_set(Mat4 *m, int row, int col, float v) { m->m[col * 4 + row] = v; }

Mat4 mat4_identity(void)
{
    Mat4 r = {{0}};
    r.m[0] = r.m[5] = r.m[10] = r.m[15] = 1.0f;
    return r;
}

/* Matrix product C = A * B: C(r,c) = sum_k A(r,k) * B(k,c). */
Mat4 mat4_multiply(Mat4 a, Mat4 b)
{
    Mat4 r;
    for (int c = 0; c < 4; ++c) {
        for (int row = 0; row < 4; ++row) {
            float sum = 0.0f;
            for (int k = 0; k < 4; ++k) sum += a.m[k * 4 + row] * b.m[c * 4 + k];
            r.m[c * 4 + row] = sum;
        }
    }
    return r;
}

Vec4 mat4_mul_vec4(Mat4 m, Vec4 v)
{
    Vec4 r;
    r.x = m.m[0] * v.x + m.m[4] * v.y + m.m[8] * v.z + m.m[12] * v.w;
    r.y = m.m[1] * v.x + m.m[5] * v.y + m.m[9] * v.z + m.m[13] * v.w;
    r.z = m.m[2] * v.x + m.m[6] * v.y + m.m[10] * v.z + m.m[14] * v.w;
    r.w = m.m[3] * v.x + m.m[7] * v.y + m.m[11] * v.z + m.m[15] * v.w;
    return r;
}

Vec3 mat4_transform_point(Mat4 m, Vec3 p)
{
    Vec4 r = mat4_mul_vec4(m, vec4(p.x, p.y, p.z, 1.0f));
    return vec3(r.x, r.y, r.z);
}

Vec3 mat4_transform_direction(Mat4 m, Vec3 d)
{
    Vec4 r = mat4_mul_vec4(m, vec4(d.x, d.y, d.z, 0.0f));
    return vec3(r.x, r.y, r.z);
}

Vec3 mat4_project_point(Mat4 m, Vec3 p)
{
    Vec4 r = mat4_mul_vec4(m, vec4(p.x, p.y, p.z, 1.0f));
    float w = (fabsf(r.w) < 1e-12f) ? 1e-12f : r.w;
    return vec3(r.x / w, r.y / w, r.z / w);
}

Mat4 mat4_transpose(Mat4 m)
{
    Mat4 r;
    for (int row = 0; row < 4; ++row)
        for (int c = 0; c < 4; ++c) r.m[row * 4 + c] = m.m[c * 4 + row];
    return r;
}

/*
 * General 4x4 inverse by cofactor expansion: inv(M) = adj(M) / det(M).
 * Returns false (and leaves *out untouched) when M is singular.
 */
bool mat4_inverse(Mat4 mat, Mat4 *out)
{
    const float *m = mat.m;
    float inv[16];

    inv[0] = m[5] * m[10] * m[15] - m[5] * m[11] * m[14] - m[9] * m[6] * m[15] +
             m[9] * m[7] * m[14] + m[13] * m[6] * m[11] - m[13] * m[7] * m[10];
    inv[4] = -m[4] * m[10] * m[15] + m[4] * m[11] * m[14] + m[8] * m[6] * m[15] -
             m[8] * m[7] * m[14] - m[12] * m[6] * m[11] + m[12] * m[7] * m[10];
    inv[8] = m[4] * m[9] * m[15] - m[4] * m[11] * m[13] - m[8] * m[5] * m[15] +
             m[8] * m[7] * m[13] + m[12] * m[5] * m[11] - m[12] * m[7] * m[9];
    inv[12] = -m[4] * m[9] * m[14] + m[4] * m[10] * m[13] + m[8] * m[5] * m[14] -
              m[8] * m[6] * m[13] - m[12] * m[5] * m[10] + m[12] * m[6] * m[9];
    inv[1] = -m[1] * m[10] * m[15] + m[1] * m[11] * m[14] + m[9] * m[2] * m[15] -
             m[9] * m[3] * m[14] - m[13] * m[2] * m[11] + m[13] * m[3] * m[10];
    inv[5] = m[0] * m[10] * m[15] - m[0] * m[11] * m[14] - m[8] * m[2] * m[15] +
             m[8] * m[3] * m[14] + m[12] * m[2] * m[11] - m[12] * m[3] * m[10];
    inv[9] = -m[0] * m[9] * m[15] + m[0] * m[11] * m[13] + m[8] * m[1] * m[15] -
             m[8] * m[3] * m[13] - m[12] * m[1] * m[11] + m[12] * m[3] * m[9];
    inv[13] = m[0] * m[9] * m[14] - m[0] * m[10] * m[13] - m[8] * m[1] * m[14] +
              m[8] * m[2] * m[13] + m[12] * m[1] * m[10] - m[12] * m[2] * m[9];
    inv[2] = m[1] * m[6] * m[15] - m[1] * m[7] * m[14] - m[5] * m[2] * m[15] +
             m[5] * m[3] * m[14] + m[13] * m[2] * m[7] - m[13] * m[3] * m[6];
    inv[6] = -m[0] * m[6] * m[15] + m[0] * m[7] * m[14] + m[4] * m[2] * m[15] -
             m[4] * m[3] * m[14] - m[12] * m[2] * m[7] + m[12] * m[3] * m[6];
    inv[10] = m[0] * m[5] * m[15] - m[0] * m[7] * m[13] - m[4] * m[1] * m[15] +
              m[4] * m[3] * m[13] + m[12] * m[1] * m[7] - m[12] * m[3] * m[5];
    inv[14] = -m[0] * m[5] * m[14] + m[0] * m[6] * m[13] + m[4] * m[1] * m[14] -
              m[4] * m[2] * m[13] - m[12] * m[1] * m[6] + m[12] * m[2] * m[5];
    inv[3] = -m[1] * m[6] * m[11] + m[1] * m[7] * m[10] + m[5] * m[2] * m[11] -
             m[5] * m[3] * m[10] - m[9] * m[2] * m[7] + m[9] * m[3] * m[6];
    inv[7] = m[0] * m[6] * m[11] - m[0] * m[7] * m[10] - m[4] * m[2] * m[11] +
             m[4] * m[3] * m[10] + m[8] * m[2] * m[7] - m[8] * m[3] * m[6];
    inv[11] = -m[0] * m[5] * m[11] + m[0] * m[7] * m[9] + m[4] * m[1] * m[11] -
              m[4] * m[3] * m[9] - m[8] * m[1] * m[7] + m[8] * m[3] * m[5];
    inv[15] = m[0] * m[5] * m[10] - m[0] * m[6] * m[9] - m[4] * m[1] * m[10] +
              m[4] * m[2] * m[9] + m[8] * m[1] * m[6] - m[8] * m[2] * m[5];

    float det = m[0] * inv[0] + m[1] * inv[4] + m[2] * inv[8] + m[3] * inv[12];
    if (fabsf(det) < 1e-12f) return false;

    float inv_det = 1.0f / det;
    for (int i = 0; i < 16; ++i) out->m[i] = inv[i] * inv_det;
    return true;
}

/*
 * Normals must be transformed by the inverse-transpose of the model matrix so
 * they stay perpendicular to surfaces under non-uniform scaling.
 */
Mat4 mat4_normal_matrix(Mat4 model)
{
    Mat4 inv;
    if (!mat4_inverse(model, &inv)) return mat4_identity();
    Mat4 n = mat4_transpose(inv);
    n.m[12] = n.m[13] = n.m[14] = 0.0f;
    n.m[3] = n.m[7] = n.m[11] = 0.0f;
    n.m[15] = 1.0f;
    return n;
}

Vec3 mat4_get_translation(Mat4 m) { return vec3(m.m[12], m.m[13], m.m[14]); }

Vec3 mat4_get_column3(Mat4 m, int col) { return vec3(m.m[col * 4], m.m[col * 4 + 1], m.m[col * 4 + 2]); }

bool mat4_near_equal(Mat4 a, Mat4 b, float eps)
{
    for (int i = 0; i < 16; ++i)
        if (fabsf(a.m[i] - b.m[i]) > eps) return false;
    return true;
}

/* ------------------------------------------------------------------ */
/* Camera matrices                                                      */
/* ------------------------------------------------------------------ */

/*
 * Perspective projection (right-handed eye space, OpenGL clip space).
 * f = cot(fovy / 2). The eye looks down -Z; points between the near and far
 * planes map to normalised device depth [-1, 1].
 *
 *   | f/aspect  0        0                 0              |
 *   | 0         f        0                 0              |
 *   | 0         0   (f+n)/(n-f)      2*f*n/(n-f)          |
 *   | 0         0       -1                 0              |
 */
Mat4 mat4_perspective(float fovy_radians, float aspect, float znear, float zfar)
{
    Mat4 r = {{0}};
    float f = 1.0f / tanf(fovy_radians * 0.5f);
    r.m[0] = f / aspect;
    r.m[5] = f;
    r.m[10] = (zfar + znear) / (znear - zfar);
    r.m[11] = -1.0f;
    r.m[14] = (2.0f * zfar * znear) / (znear - zfar);
    return r;
}

/* Orthographic (parallel) projection of the box [l,r] x [b,t] x [-n,-f]. */
Mat4 mat4_orthographic(float left, float right, float bottom, float top, float znear, float zfar)
{
    Mat4 r = mat4_identity();
    r.m[0] = 2.0f / (right - left);
    r.m[5] = 2.0f / (top - bottom);
    r.m[10] = -2.0f / (zfar - znear);
    r.m[12] = -(right + left) / (right - left);
    r.m[13] = -(top + bottom) / (top - bottom);
    r.m[14] = -(zfar + znear) / (zfar - znear);
    return r;
}

/*
 * Look-at view matrix. Builds an orthonormal camera basis
 *   f = forward, s = side (right), u = true up
 * and expresses world points in that basis, with the eye at the origin.
 */
Mat4 mat4_look_at(Vec3 eye, Vec3 target, Vec3 up)
{
    Vec3 f = vec3_normalize(vec3_sub(target, eye));
    Vec3 s = vec3_normalize(vec3_cross(f, up));
    Vec3 u = vec3_cross(s, f);

    Mat4 r = mat4_identity();
    r.m[0] = s.x; r.m[4] = s.y; r.m[8] = s.z;
    r.m[1] = u.x; r.m[5] = u.y; r.m[9] = u.z;
    r.m[2] = -f.x; r.m[6] = -f.y; r.m[10] = -f.z;
    r.m[12] = -vec3_dot(s, eye);
    r.m[13] = -vec3_dot(u, eye);
    r.m[14] = vec3_dot(f, eye);
    return r;
}
