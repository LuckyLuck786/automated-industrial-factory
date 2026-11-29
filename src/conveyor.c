/*
 * conveyor.c - straight and curved conveyor paths.
 */
#include "conveyor.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

#include "transformations.h"

static void set_name(Conveyor *c, const char *name)
{
    snprintf(c->name, sizeof(c->name), "%s", name);
}

void conveyor_init_line(Conveyor *c, const char *name, Vec3 start, Vec3 end, float speed)
{
    memset(c, 0, sizeof(*c));
    set_name(c, name);
    c->start = start;
    c->end = end;
    c->length = vec3_distance(start, end);
    c->speed = speed;
    c->running = true;
    c->next = -1;
}

void conveyor_init_curve(Conveyor *c, const char *name, Bezier3 curve, float speed)
{
    memset(c, 0, sizeof(*c));
    set_name(c, name);
    c->curved = true;
    bezier_path_init(&c->path, curve);
    c->start = curve.p[0];
    c->end = curve.p[3];
    c->length = c->path.length;
    c->speed = speed;
    c->running = true;
    c->next = -1;
}

Vec3 conveyor_point(const Conveyor *c, float s)
{
    if (c->curved) return bezier_path_point_at_distance(&c->path, s);
    float t = c->length > 1e-6f ? s / c->length : 0.0f;
    return vec3_lerp(c->start, c->end, t); /* extrapolates beyond the ends on purpose */
}

Vec3 conveyor_direction(const Conveyor *c, float s)
{
    if (c->curved) return bezier_path_tangent_at_distance(&c->path, s);
    return vec3_normalize(vec3_sub(c->end, c->start));
}

float conveyor_project(const Conveyor *c, Vec3 p)
{
    if (!c->curved) {
        Vec3 d = vec3_sub(c->end, c->start);
        float len2 = vec3_dot(d, d);
        if (len2 < 1e-12f) return 0.0f;
        float t = vec3_dot(vec3_sub(p, c->start), d) / len2;
        if (t < 0.0f) t = 0.0f;
        if (t > 1.0f) t = 1.0f;
        return t * c->length;
    }
    float best_s = 0.0f, best_d = 1e30f;
    for (int i = 0; i <= 200; ++i) {
        float s = c->length * (float)i / 200.0f;
        float d = vec3_distance(conveyor_point(c, s), p);
        if (d < best_d) { best_d = d; best_s = s; }
    }
    return best_s;
}

void conveyor_add_gate(Conveyor *c, int gate_id, float s)
{
    if (c->gate_count >= CONVEYOR_MAX_GATES) return;
    c->gate_id[c->gate_count] = gate_id;
    c->gate_s[c->gate_count] = s;
    c->gate_count++;
}

Mat4 conveyor_product_transform(const Conveyor *c, float s)
{
    Vec3 p = conveyor_point(c, s);
    float yaw = transform_yaw_from_direction(conveyor_direction(c, s));
    return mat4_multiply(transform_translation_v(p), transform_rotation_y(yaw));
}
