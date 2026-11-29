/*
 * bezier.c - cubic Bezier curve evaluation, derivatives and arc-length
 * parameterisation.
 */
#include "bezier.h"

#include <math.h>

static float clamp01(float t) { return t < 0.0f ? 0.0f : (t > 1.0f ? 1.0f : t); }

Bezier3 bezier_make(Vec3 p0, Vec3 p1, Vec3 p2, Vec3 p3)
{
    Bezier3 b = {{p0, p1, p2, p3}};
    return b;
}

/* Bernstein basis: b0 = (1-t)^3, b1 = 3(1-t)^2 t, b2 = 3(1-t) t^2, b3 = t^3. */
Vec3 bezier_eval(const Bezier3 *b, float t)
{
    t = clamp01(t);
    float u = 1.0f - t;
    float b0 = u * u * u;
    float b1 = 3.0f * u * u * t;
    float b2 = 3.0f * u * t * t;
    float b3 = t * t * t;
    Vec3 r = vec3_scale(b->p[0], b0);
    r = vec3_add(r, vec3_scale(b->p[1], b1));
    r = vec3_add(r, vec3_scale(b->p[2], b2));
    r = vec3_add(r, vec3_scale(b->p[3], b3));
    return r;
}

/* de Casteljau: three rounds of linear interpolation between neighbours. */
Vec3 bezier_eval_casteljau(const Bezier3 *b, float t)
{
    t = clamp01(t);
    Vec3 q[4] = {b->p[0], b->p[1], b->p[2], b->p[3]};
    for (int level = 3; level > 0; --level)
        for (int i = 0; i < level; ++i) q[i] = vec3_lerp(q[i], q[i + 1], t);
    return q[0];
}

/* B'(t) = 3(1-t)^2 (P1-P0) + 6(1-t)t (P2-P1) + 3t^2 (P3-P2) */
Vec3 bezier_tangent(const Bezier3 *b, float t)
{
    t = clamp01(t);
    float u = 1.0f - t;
    Vec3 d0 = vec3_sub(b->p[1], b->p[0]);
    Vec3 d1 = vec3_sub(b->p[2], b->p[1]);
    Vec3 d2 = vec3_sub(b->p[3], b->p[2]);
    Vec3 r = vec3_scale(d0, 3.0f * u * u);
    r = vec3_add(r, vec3_scale(d1, 6.0f * u * t));
    r = vec3_add(r, vec3_scale(d2, 3.0f * t * t));
    return r;
}

/* Polyline approximation of the arc length. */
float bezier_length(const Bezier3 *b, int samples)
{
    if (samples < 1) samples = 1;
    float len = 0.0f;
    Vec3 prev = b->p[0];
    for (int i = 1; i <= samples; ++i) {
        Vec3 p = bezier_eval(b, (float)i / (float)samples);
        len += vec3_distance(prev, p);
        prev = p;
    }
    return len;
}

Bezier3 bezier_lifted_arc(Vec3 from, Vec3 to, Vec3 up, float lift)
{
    Vec3 l = vec3_scale(vec3_normalize(up), lift);
    return bezier_make(from, vec3_add(from, l), vec3_add(to, l), to);
}

float bezier_eval_1d(float a, float b, float c, float d, float t)
{
    t = clamp01(t);
    float u = 1.0f - t;
    return u * u * u * a + 3.0f * u * u * t * b + 3.0f * u * t * t * c + t * t * t * d;
}

/* Sample the curve and store the cumulative length at each sample. */
void bezier_path_init(BezierPath *path, Bezier3 curve)
{
    path->curve = curve;
    path->lut_t[0] = 0.0f;
    path->lut_s[0] = 0.0f;
    Vec3 prev = curve.p[0];
    float s = 0.0f;
    for (int i = 1; i <= BEZIER_LUT_SAMPLES; ++i) {
        float t = (float)i / (float)BEZIER_LUT_SAMPLES;
        Vec3 p = bezier_eval(&curve, t);
        s += vec3_distance(prev, p);
        path->lut_t[i] = t;
        path->lut_s[i] = s;
        prev = p;
    }
    path->length = s;
}

/* Invert s(t) by binary search in the table, then interpolate linearly. */
float bezier_path_param_at_distance(const BezierPath *path, float s)
{
    if (s <= 0.0f) return 0.0f;
    if (s >= path->length) return 1.0f;
    int lo = 0, hi = BEZIER_LUT_SAMPLES;
    while (hi - lo > 1) {
        int mid = (lo + hi) / 2;
        if (path->lut_s[mid] < s) lo = mid;
        else hi = mid;
    }
    float span = path->lut_s[hi] - path->lut_s[lo];
    float f = span > 1e-9f ? (s - path->lut_s[lo]) / span : 0.0f;
    return path->lut_t[lo] + f * (path->lut_t[hi] - path->lut_t[lo]);
}

Vec3 bezier_path_point_at_distance(const BezierPath *path, float s)
{
    return bezier_eval(&path->curve, bezier_path_param_at_distance(path, s));
}

Vec3 bezier_path_tangent_at_distance(const BezierPath *path, float s)
{
    return vec3_normalize(bezier_tangent(&path->curve, bezier_path_param_at_distance(path, s)));
}

float ease_smoothstep(float t)
{
    t = clamp01(t);
    return t * t * (3.0f - 2.0f * t);
}

float ease_smootherstep(float t)
{
    t = clamp01(t);
    return t * t * t * (t * (t * 6.0f - 15.0f) + 10.0f);
}
