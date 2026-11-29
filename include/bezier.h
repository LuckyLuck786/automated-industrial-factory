#ifndef FACTORY_BEZIER_H
#define FACTORY_BEZIER_H

/*
 * Cubic Bezier curves:
 *   B(t) = (1-t)^3 P0 + 3(1-t)^2 t P1 + 3(1-t) t^2 P2 + t^3 P3,  t in [0, 1]
 * Used for robot trajectories, the curved conveyor and camera flights.
 */

#include "matrix.h"

#define BEZIER_LUT_SAMPLES 64

typedef struct {
    Vec3 p[4];
} Bezier3;

/* Curve plus an arc-length lookup table, for constant-speed travel. */
typedef struct {
    Bezier3 curve;
    float length;
    float lut_t[BEZIER_LUT_SAMPLES + 1];
    float lut_s[BEZIER_LUT_SAMPLES + 1];
} BezierPath;

Bezier3 bezier_make(Vec3 p0, Vec3 p1, Vec3 p2, Vec3 p3);
Vec3 bezier_eval(const Bezier3 *b, float t);             /* Bernstein polynomial form */
Vec3 bezier_eval_casteljau(const Bezier3 *b, float t);   /* repeated linear interpolation */
Vec3 bezier_tangent(const Bezier3 *b, float t);          /* first derivative dB/dt */
float bezier_length(const Bezier3 *b, int samples);

/* Curve that leaves `from` and arrives at `to` with both control points raised by `lift`. */
Bezier3 bezier_lifted_arc(Vec3 from, Vec3 to, Vec3 up, float lift);

/* 1D cubic Bezier with control values (a, b, c, d). */
float bezier_eval_1d(float a, float b, float c, float d, float t);

void bezier_path_init(BezierPath *path, Bezier3 curve);
float bezier_path_param_at_distance(const BezierPath *path, float s);
Vec3 bezier_path_point_at_distance(const BezierPath *path, float s);
Vec3 bezier_path_tangent_at_distance(const BezierPath *path, float s);

/* Easing curves mapping [0,1] to [0,1] with zero slope at both ends. */
float ease_smoothstep(float t);
float ease_smootherstep(float t);

#endif
