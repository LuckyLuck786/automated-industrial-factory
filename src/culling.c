/*
 * culling.c - frustum planes from a view-projection matrix and the frustum/AABB
 * test (feature 14). Derivation in culling.h.
 */
#include "culling.h"

#include <math.h>

/* Row i of a column-major matrix (m[c * 4 + r]). */
static Vec4 matrix_row(Mat4 m, int i)
{
    return vec4(m.m[i], m.m[4 + i], m.m[8 + i], m.m[12 + i]);
}

static Vec4 plane_normalised(Vec4 p)
{
    /* An invertible matrix never gives a zero normal. */
    float inv = 1.0f / sqrtf(p.x * p.x + p.y * p.y + p.z * p.z);
    return vec4(p.x * inv, p.y * inv, p.z * inv, p.w * inv);
}

Frustum frustum_from_matrix(Mat4 vp)
{
    Vec4 r0 = matrix_row(vp, 0), r1 = matrix_row(vp, 1), r2 = matrix_row(vp, 2), r3 = matrix_row(vp, 3);
    Frustum f;
    f.plane[FRUSTUM_LEFT] = plane_normalised(vec4(r3.x + r0.x, r3.y + r0.y, r3.z + r0.z, r3.w + r0.w));
    f.plane[FRUSTUM_RIGHT] = plane_normalised(vec4(r3.x - r0.x, r3.y - r0.y, r3.z - r0.z, r3.w - r0.w));
    f.plane[FRUSTUM_BOTTOM] = plane_normalised(vec4(r3.x + r1.x, r3.y + r1.y, r3.z + r1.z, r3.w + r1.w));
    f.plane[FRUSTUM_TOP] = plane_normalised(vec4(r3.x - r1.x, r3.y - r1.y, r3.z - r1.z, r3.w - r1.w));
    f.plane[FRUSTUM_NEAR] = plane_normalised(vec4(r3.x + r2.x, r3.y + r2.y, r3.z + r2.z, r3.w + r2.w));
    f.plane[FRUSTUM_FAR] = plane_normalised(vec4(r3.x - r2.x, r3.y - r2.y, r3.z - r2.z, r3.w - r2.w));
    return f;
}

float frustum_plane_distance(const Frustum *f, FrustumPlane plane, Vec3 p)
{
    Vec4 q = f->plane[plane];
    return q.x * p.x + q.y * p.y + q.z * p.z + q.w;
}

bool frustum_intersects_aabb(const Frustum *f, AABB box)
{
    Vec3 c = aabb_center(box), h = aabb_half(box);
    for (int i = 0; i < FRUSTUM_PLANE_COUNT; ++i) {
        Vec4 q = f->plane[i];
        float centre = q.x * c.x + q.y * c.y + q.z * c.z + q.w;
        float reach = fabsf(q.x) * h.x + fabsf(q.y) * h.y + fabsf(q.z) * h.z;
        if (centre + reach < -FRUSTUM_CULL_MARGIN) return false;
    }
    return true;
}
