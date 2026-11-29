/*
 * collision.c - AABB and OBB intersection tests.
 *
 * The OBB test is the separating axis theorem (SAT): two convex boxes are
 * disjoint exactly when their projections onto some axis do not overlap.
 * For boxes it is enough to test 15 axes: the 3 face normals of each box and
 * the 9 cross products of one edge direction from each box.
 */
#include "collision.h"

#include <float.h>
#include <math.h>

AABB aabb_make(Vec3 min, Vec3 max)
{
    AABB b = {min, max};
    return b;
}

AABB aabb_from_center_half(Vec3 c, Vec3 h) { return aabb_make(vec3_sub(c, h), vec3_add(c, h)); }

AABB aabb_empty(void)
{
    return aabb_make(vec3(FLT_MAX, FLT_MAX, FLT_MAX), vec3(-FLT_MAX, -FLT_MAX, -FLT_MAX));
}

AABB aabb_expand_point(AABB box, Vec3 p) { return aabb_make(vec3_min(box.min, p), vec3_max(box.max, p)); }

AABB aabb_merge(AABB a, AABB b) { return aabb_make(vec3_min(a.min, b.min), vec3_max(a.max, b.max)); }

bool aabb_is_valid(AABB box) { return box.min.x <= box.max.x && box.min.y <= box.max.y && box.min.z <= box.max.z; }

Vec3 aabb_center(AABB box) { return vec3_scale(vec3_add(box.min, box.max), 0.5f); }

Vec3 aabb_half(AABB box) { return vec3_scale(vec3_sub(box.max, box.min), 0.5f); }

/* Two AABBs overlap when their intervals overlap on all three axes. */
bool aabb_overlap(AABB a, AABB b)
{
    return a.min.x <= b.max.x && a.max.x >= b.min.x &&
           a.min.y <= b.max.y && a.max.y >= b.min.y &&
           a.min.z <= b.max.z && a.max.z >= b.min.z;
}

bool aabb_contains_point(AABB box, Vec3 p)
{
    return p.x >= box.min.x && p.x <= box.max.x &&
           p.y >= box.min.y && p.y <= box.max.y &&
           p.z >= box.min.z && p.z <= box.max.z;
}

/*
 * Arvo's method: the new centre is M * c, and each new half extent is the
 * sum of |M_ij| * h_j over the old half extents h.
 */
AABB aabb_transform(AABB local, Mat4 m)
{
    Vec3 c = mat4_transform_point(m, aabb_center(local));
    Vec3 h = aabb_half(local);
    Vec3 e;
    e.x = fabsf(mat4_get(m, 0, 0)) * h.x + fabsf(mat4_get(m, 0, 1)) * h.y + fabsf(mat4_get(m, 0, 2)) * h.z;
    e.y = fabsf(mat4_get(m, 1, 0)) * h.x + fabsf(mat4_get(m, 1, 1)) * h.y + fabsf(mat4_get(m, 1, 2)) * h.z;
    e.z = fabsf(mat4_get(m, 2, 0)) * h.x + fabsf(mat4_get(m, 2, 1)) * h.y + fabsf(mat4_get(m, 2, 2)) * h.z;
    return aabb_from_center_half(c, e);
}

OBB obb_from_transform(Mat4 m, Vec3 local_center, Vec3 half)
{
    OBB box;
    box.center = mat4_transform_point(m, local_center);
    float hs[3] = {half.x, half.y, half.z};
    float out[3];
    for (int i = 0; i < 3; ++i) {
        Vec3 col = mat4_get_column3(m, i);
        float len = vec3_length(col);
        box.axis[i] = len > 1e-9f ? vec3_scale(col, 1.0f / len) : vec3(i == 0, i == 1, i == 2);
        out[i] = hs[i] * len;
    }
    box.half = vec3(out[0], out[1], out[2]);
    return box;
}

OBB obb_from_aabb(AABB b)
{
    OBB box;
    box.center = aabb_center(b);
    box.axis[0] = vec3(1, 0, 0);
    box.axis[1] = vec3(0, 1, 0);
    box.axis[2] = vec3(0, 0, 1);
    box.half = aabb_half(b);
    return box;
}

void obb_corners(const OBB *box, Vec3 out[8])
{
    for (int i = 0; i < 8; ++i) {
        float sx = (i & 1) ? 1.0f : -1.0f;
        float sy = (i & 2) ? 1.0f : -1.0f;
        float sz = (i & 4) ? 1.0f : -1.0f;
        Vec3 p = box->center;
        p = vec3_add(p, vec3_scale(box->axis[0], sx * box->half.x));
        p = vec3_add(p, vec3_scale(box->axis[1], sy * box->half.y));
        p = vec3_add(p, vec3_scale(box->axis[2], sz * box->half.z));
        out[i] = p;
    }
}

/* Separating axis test after Ericson, Real-Time Collision Detection, 4.4.1. */
bool obb_overlap(const OBB *a, const OBB *b)
{
    const float EPS = 1e-6f;
    float ea[3] = {a->half.x, a->half.y, a->half.z};
    float eb[3] = {b->half.x, b->half.y, b->half.z};
    float R[3][3], AbsR[3][3];

    /* Rotation expressing b in a's frame. */
    for (int i = 0; i < 3; ++i)
        for (int j = 0; j < 3; ++j) R[i][j] = vec3_dot(a->axis[i], b->axis[j]);

    /* Translation vector in a's frame. */
    Vec3 tv = vec3_sub(b->center, a->center);
    float t[3] = {vec3_dot(tv, a->axis[0]), vec3_dot(tv, a->axis[1]), vec3_dot(tv, a->axis[2])};

    /* The epsilon guards against near-parallel edges, whose cross product is ~0. */
    for (int i = 0; i < 3; ++i)
        for (int j = 0; j < 3; ++j) AbsR[i][j] = fabsf(R[i][j]) + EPS;

    float ra, rb;
    /* Axes L = A0, A1, A2 */
    for (int i = 0; i < 3; ++i) {
        ra = ea[i];
        rb = eb[0] * AbsR[i][0] + eb[1] * AbsR[i][1] + eb[2] * AbsR[i][2];
        if (fabsf(t[i]) > ra + rb) return false;
    }
    /* Axes L = B0, B1, B2 */
    for (int j = 0; j < 3; ++j) {
        ra = ea[0] * AbsR[0][j] + ea[1] * AbsR[1][j] + ea[2] * AbsR[2][j];
        rb = eb[j];
        if (fabsf(t[0] * R[0][j] + t[1] * R[1][j] + t[2] * R[2][j]) > ra + rb) return false;
    }
    /* L = A0 x B0 */
    ra = ea[1] * AbsR[2][0] + ea[2] * AbsR[1][0];
    rb = eb[1] * AbsR[0][2] + eb[2] * AbsR[0][1];
    if (fabsf(t[2] * R[1][0] - t[1] * R[2][0]) > ra + rb) return false;
    /* L = A0 x B1 */
    ra = ea[1] * AbsR[2][1] + ea[2] * AbsR[1][1];
    rb = eb[0] * AbsR[0][2] + eb[2] * AbsR[0][0];
    if (fabsf(t[2] * R[1][1] - t[1] * R[2][1]) > ra + rb) return false;
    /* L = A0 x B2 */
    ra = ea[1] * AbsR[2][2] + ea[2] * AbsR[1][2];
    rb = eb[0] * AbsR[0][1] + eb[1] * AbsR[0][0];
    if (fabsf(t[2] * R[1][2] - t[1] * R[2][2]) > ra + rb) return false;
    /* L = A1 x B0 */
    ra = ea[0] * AbsR[2][0] + ea[2] * AbsR[0][0];
    rb = eb[1] * AbsR[1][2] + eb[2] * AbsR[1][1];
    if (fabsf(t[0] * R[2][0] - t[2] * R[0][0]) > ra + rb) return false;
    /* L = A1 x B1 */
    ra = ea[0] * AbsR[2][1] + ea[2] * AbsR[0][1];
    rb = eb[0] * AbsR[1][2] + eb[2] * AbsR[1][0];
    if (fabsf(t[0] * R[2][1] - t[2] * R[0][1]) > ra + rb) return false;
    /* L = A1 x B2 */
    ra = ea[0] * AbsR[2][2] + ea[2] * AbsR[0][2];
    rb = eb[0] * AbsR[1][1] + eb[1] * AbsR[1][0];
    if (fabsf(t[0] * R[2][2] - t[2] * R[0][2]) > ra + rb) return false;
    /* L = A2 x B0 */
    ra = ea[0] * AbsR[1][0] + ea[1] * AbsR[0][0];
    rb = eb[1] * AbsR[2][2] + eb[2] * AbsR[2][1];
    if (fabsf(t[1] * R[0][0] - t[0] * R[1][0]) > ra + rb) return false;
    /* L = A2 x B1 */
    ra = ea[0] * AbsR[1][1] + ea[1] * AbsR[0][1];
    rb = eb[0] * AbsR[2][2] + eb[2] * AbsR[2][0];
    if (fabsf(t[1] * R[0][1] - t[0] * R[1][1]) > ra + rb) return false;
    /* L = A2 x B2 */
    ra = ea[0] * AbsR[1][2] + ea[1] * AbsR[0][2];
    rb = eb[0] * AbsR[2][1] + eb[1] * AbsR[2][0];
    if (fabsf(t[1] * R[0][2] - t[0] * R[1][2]) > ra + rb) return false;

    return true; /* no separating axis exists */
}

/* Slab method: intersect the ray with the three pairs of parallel planes. */
bool ray_aabb(Vec3 origin, Vec3 dir, AABB box, float *t_hit)
{
    float tmin = 0.0f, tmax = FLT_MAX;
    float o[3] = {origin.x, origin.y, origin.z};
    float d[3] = {dir.x, dir.y, dir.z};
    float mn[3] = {box.min.x, box.min.y, box.min.z};
    float mx[3] = {box.max.x, box.max.y, box.max.z};
    for (int i = 0; i < 3; ++i) {
        if (fabsf(d[i]) < 1e-12f) {
            if (o[i] < mn[i] || o[i] > mx[i]) return false;
        } else {
            float inv = 1.0f / d[i];
            float t1 = (mn[i] - o[i]) * inv;
            float t2 = (mx[i] - o[i]) * inv;
            if (t1 > t2) { float tmp = t1; t1 = t2; t2 = tmp; }
            if (t1 > tmin) tmin = t1;
            if (t2 < tmax) tmax = t2;
            if (tmin > tmax) return false;
        }
    }
    if (t_hit) *t_hit = tmin;
    return true;
}
