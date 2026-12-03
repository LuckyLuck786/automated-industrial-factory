/*
 * lighting.c - light parameters and the shadow-map light camera.
 */
#include "lighting.h"

#include <float.h>
#include <math.h>
#include <string.h>

void lighting_init(Lighting *l, AABB shadow_bounds)
{
    memset(l, 0, sizeof(*l));
    l->sun_dir = vec3_normalize(vec3(-0.32f, -1.0f, -0.22f));
    l->sun_color = vec3(1.10f, 1.06f, 0.98f);
    l->sky_ambient = vec3(0.30f, 0.33f, 0.38f);
    l->ground_ambient = vec3(0.12f, 0.115f, 0.11f);
    l->fog_color = vec3(0.70f, 0.73f, 0.77f);
    l->fog_density = 0.004f;
    l->lamp_color = vec3(0.95f, 0.88f, 0.76f);
    l->lamp_range = 15.0f;
    l->shadow_bounds = shadow_bounds;
}

void lighting_add_lamp(Lighting *l, Vec3 p)
{
    if (l->lamp_count < LIGHT_MAX_LAMPS) l->lamps[l->lamp_count++] = p;
}

/* Partial selection sort of the lamps by distance to the focus point. */
void lighting_select_point_lights(Lighting *l, Vec3 focus)
{
    int used[LIGHT_MAX_LAMPS] = {0};
    l->point_count = 0;
    for (int k = 0; k < LIGHT_MAX_POINT && k < l->lamp_count; ++k) {
        int best = -1;
        float best_d = FLT_MAX;
        for (int i = 0; i < l->lamp_count; ++i) {
            if (used[i]) continue;
            Vec3 d = vec3_sub(l->lamps[i], focus);
            float dist = d.x * d.x + d.z * d.z;
            if (dist < best_d) { best_d = dist; best = i; }
        }
        used[best] = 1;
        l->point_pos[k] = l->lamps[best];
        l->point_color[k] = l->lamp_color;
        l->point_range[k] = l->lamp_range;
        l->point_count++;
    }
    /* feature 04: the welding arc replaces the farthest selected lamp while it burns. */
    if (l->extra_on) {
        int k = l->point_count < LIGHT_MAX_POINT ? l->point_count++ : LIGHT_MAX_POINT - 1;
        l->point_pos[k] = l->extra_pos;
        l->point_color[k] = l->extra_color;
        l->point_range[k] = l->extra_range;
    }
}

void lighting_set_extra_light(Lighting *l, bool on, Vec3 position, Vec3 color, float range)
{
    l->extra_on = on;
    l->extra_pos = position;
    l->extra_color = color;
    l->extra_range = range;
}

Mat4 lighting_light_view_projection(const Lighting *l)
{
    Vec3 c = aabb_center(l->shadow_bounds);
    Vec3 h = aabb_half(l->shadow_bounds);
    float radius = vec3_length(h);
    Vec3 eye = vec3_sub(c, vec3_scale(l->sun_dir, radius * 1.5f));
    Mat4 view = mat4_look_at(eye, c, vec3(0.0f, 0.0f, -1.0f));

    /* Fit the orthographic box to the bounds' corners in light space. */
    float lo[3] = {FLT_MAX, FLT_MAX, FLT_MAX}, hi[3] = {-FLT_MAX, -FLT_MAX, -FLT_MAX};
    for (int i = 0; i < 8; ++i) {
        Vec3 p = vec3((i & 1) ? l->shadow_bounds.max.x : l->shadow_bounds.min.x,
                      (i & 2) ? l->shadow_bounds.max.y : l->shadow_bounds.min.y,
                      (i & 4) ? l->shadow_bounds.max.z : l->shadow_bounds.min.z);
        Vec3 q = mat4_transform_point(view, p);
        float v[3] = {q.x, q.y, q.z};
        for (int k = 0; k < 3; ++k) {
            lo[k] = fminf(lo[k], v[k]);
            hi[k] = fmaxf(hi[k], v[k]);
        }
    }
    Mat4 proj = mat4_orthographic(lo[0], hi[0], lo[1], hi[1], -hi[2] - 1.0f, -lo[2] + 1.0f);
    return mat4_multiply(proj, view);
}
