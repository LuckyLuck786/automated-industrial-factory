#ifndef FACTORY_LIGHTING_H
#define FACTORY_LIGHTING_H

/*
 * Light setup: a shadow-casting key light from the roof skylights, a
 * hemispherical ambient term and the high-bay lamps as point lights.
 * The eight lamps nearest the area of interest are active each frame.
 */

#include "collision.h"
#include "matrix.h"

#define LIGHT_MAX_LAMPS 64
#define LIGHT_MAX_POINT 8

typedef struct {
    Vec3 sun_dir;   /* direction the light travels */
    Vec3 sun_color;
    Vec3 sky_ambient, ground_ambient;
    Vec3 fog_color;
    float fog_density;

    Vec3 lamps[LIGHT_MAX_LAMPS];
    int lamp_count;
    Vec3 lamp_color;
    float lamp_range;

    int point_count;
    Vec3 point_pos[LIGHT_MAX_POINT];
    Vec3 point_color[LIGHT_MAX_POINT];
    float point_range[LIGHT_MAX_POINT];

    AABB shadow_bounds; /* region covered by the shadow map */

    /* feature 04: one dynamic light (welding arc), takes the last point-light slot while on */
    bool extra_on;
    Vec3 extra_pos, extra_color;
    float extra_range;
} Lighting;

void lighting_init(Lighting *l, AABB shadow_bounds);
void lighting_add_lamp(Lighting *l, Vec3 position);
void lighting_select_point_lights(Lighting *l, Vec3 focus);
void lighting_set_extra_light(Lighting *l, bool on, Vec3 position, Vec3 color, float range); /* feature 04 */

/* Orthographic light camera enclosing shadow_bounds: P_light * V_light. */
Mat4 lighting_light_view_projection(const Lighting *l);

#endif
