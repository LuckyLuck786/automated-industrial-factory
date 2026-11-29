/*
 * tangents.c - per-vertex tangent frames from UV derivatives (see tangents.h).
 */
#include "tangents.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>

Vec4 tangent_orthonormalize(Vec3 n, Vec3 t_sum, Vec3 b_sum)
{
    Vec3 t = vec3_sub(t_sum, vec3_scale(n, vec3_dot(n, t_sum)));
    float len = vec3_length(t);
    if (len < TANGENT_LENGTH_EPSILON) {
        /* No usable UV gradient: any unit vector perpendicular to n. */
        Vec3 axis = fabsf(n.x) < 0.9f ? vec3(1, 0, 0) : vec3(0, 1, 0);
        t = vec3_normalize(vec3_sub(axis, vec3_scale(n, vec3_dot(n, axis))));
        return vec4(t.x, t.y, t.z, 1.0f);
    }
    t = vec3_scale(t, 1.0f / len);
    float w = vec3_dot(vec3_cross(n, t), b_sum) < 0.0f ? -1.0f : 1.0f;
    return vec4(t.x, t.y, t.z, w);
}

static Vec3 read3(const float *base, size_t stride, unsigned i)
{
    const float *p = base + (size_t)i * stride;
    return vec3(p[0], p[1], p[2]);
}

bool tangents_compute(int vertex_count, size_t stride, const float *pos, const float *nrm, const float *uv,
                      int index_count, const unsigned *indices, float *tan)
{
    if (vertex_count < 0 || index_count < 0 || index_count % 3 != 0) {
        fprintf(stderr, "[tangents] invalid counts (%d vertices, %d indices)\n", vertex_count, index_count);
        return false;
    }
    Vec3 *acc = calloc((size_t)vertex_count * 2 + 1, sizeof(Vec3)); /* T sums, then B sums */
    if (!acc) {
        fprintf(stderr, "[tangents] out of memory for %d vertices\n", vertex_count);
        return false;
    }
    Vec3 *tsum = acc, *bsum = acc + vertex_count;
    for (int k = 0; k < index_count; k += 3) {
        unsigned i0 = indices[k], i1 = indices[k + 1], i2 = indices[k + 2];
        if (i0 >= (unsigned)vertex_count || i1 >= (unsigned)vertex_count || i2 >= (unsigned)vertex_count) {
            fprintf(stderr, "[tangents] index out of range in triangle %d\n", k / 3);
            free(acc);
            return false;
        }
        Vec3 p0 = read3(pos, stride, i0);
        Vec3 e1 = vec3_sub(read3(pos, stride, i1), p0), e2 = vec3_sub(read3(pos, stride, i2), p0);
        const float *w0 = uv + (size_t)i0 * stride, *w1 = uv + (size_t)i1 * stride, *w2 = uv + (size_t)i2 * stride;
        float du1 = w1[0] - w0[0], dv1 = w1[1] - w0[1], du2 = w2[0] - w0[0], dv2 = w2[1] - w0[1];
        float det = du1 * dv2 - du2 * dv1;
        if (fabsf(det) < TANGENT_UV_DET_EPSILON) continue;
        float r = 1.0f / det;
        Vec3 t = vec3_scale(vec3_sub(vec3_scale(e1, dv2), vec3_scale(e2, dv1)), r);
        Vec3 b = vec3_scale(vec3_sub(vec3_scale(e2, du1), vec3_scale(e1, du2)), r);
        unsigned tri[3] = {i0, i1, i2};
        for (int c = 0; c < 3; ++c) {
            tsum[tri[c]] = vec3_add(tsum[tri[c]], t);
            bsum[tri[c]] = vec3_add(bsum[tri[c]], b);
        }
    }
    for (int i = 0; i < vertex_count; ++i) {
        Vec3 n = vec3_normalize(read3(nrm, stride, (unsigned)i));
        Vec4 t = tangent_orthonormalize(n, tsum[i], bsum[i]);
        float *o = tan + (size_t)i * stride;
        o[0] = t.x; o[1] = t.y; o[2] = t.z; o[3] = t.w;
    }
    free(acc);
    return true;
}
