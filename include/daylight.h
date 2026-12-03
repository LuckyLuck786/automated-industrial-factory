#ifndef FACTORY_DAYLIGHT_H
#define FACTORY_DAYLIGHT_H

/*
 * Day/night cycle (feature 11). Pure functions, no OpenGL.
 *
 *  - Solar model: declination for a fixed date, hour angle from the local solar
 *    time, named latitude -> sun elevation and azimuth -> GL sun direction.
 *  - Light by sun elevation: sun colour and intensity (warm at low sun), sky and
 *    ground ambient, fog, sky gradient, skylight glow, lamp dimming, star field.
 *    Every quantity is a piecewise-linear function of elevation, so it is
 *    continuous over the whole day.
 *  - Visual clock (not the simulation): time of day, play/pause, speed.
 *  - Cascaded shadow map helpers: bounding sphere of a view-frustum slice and a
 *    texel-snapped orthographic light camera around it.
 */

#include <stdbool.h>

#include "collision.h"
#include "matrix.h"

#define DAYLIGHT_LATITUDE_DEG 45.0f     /* mid-latitude site, northern hemisphere */
#define DAYLIGHT_DAY_OF_YEAR 105        /* 15 April: sunset about 18:38 solar time */
#define DAYLIGHT_DEFAULT_HOURS 10.0f    /* start-up time of day, cycle paused */
#define DAYLIGHT_SECONDS_PER_DAY 240.0f /* default speed: one day per 4 minutes */
#define DAYLIGHT_HOURS_PER_DAY 24.0f
#define DAYLIGHT_SUN_STEP_DEG 0.5f      /* sun angles are quantised so the shadow cache is rarely redrawn */

typedef struct {
    float hours;              /* local solar time, 0..24 */
    float elevation_deg;      /* above the horizon, exact */
    float azimuth_deg;        /* from north, clockwise (east = 90) */
    bool sun_up;              /* elevation > 0: sun light and sun shadows on */
    Vec3 sun_dir;             /* GL world (+X east, +Y up, +Z south), direction the light travels,
                                 from the quantised angles */
    Vec3 sun_color;           /* colour times intensity, 0 when the sun is down */
    float sun_intensity;      /* 0..1, luminance of sun_color relative to full day */
    Vec3 sky_ambient, ground_ambient, fog_color;
    Vec3 sky_zenith, sky_horizon; /* display colours for the sky gradient */
    float skylight_glow;      /* emissive brightness of the roof skylight glass */
    float lamp_intensity;     /* high-bay lamp multiplier: 1 at night, dimmed in daylight */
    float night;              /* 0 day .. 1 full night (star field) */
} DaylightState;

typedef struct {
    float hours;
    bool playing;
    float seconds_per_day;
} DaylightClock;

/* Solar position for a latitude and day of year at a local solar time. */
void daylight_sun_angles(float hours, float latitude_deg, int day_of_year, float *elevation_deg, float *azimuth_deg);
/* Unit vector from the scene towards the sun (GL axes). */
Vec3 daylight_sun_vector(float elevation_deg, float azimuth_deg);
float daylight_quantize(float value, float step);
/* Everything the renderer needs for one time of day (fixed date and latitude). */
DaylightState daylight_evaluate(float hours);

void daylight_clock_init(DaylightClock *c);
void daylight_clock_advance(DaylightClock *c, float real_dt);

/* Cascaded shadow maps. A frustum slice between view depths n and f (symmetric
 * perspective) is enclosed by a sphere on the view axis; the sphere does not
 * change size when the camera turns, so the cascade does not shimmer. */
void daylight_slice_sphere(float n, float f, float tan_half_fov_y, float aspect, float *center_depth,
                           float *radius);
float daylight_snap(float value, float step);
/* Orthographic light camera (P * V) of size 2 radius around `center`, its x/y
 * origin snapped to whole shadow-map texels; depth spans the whole scene so every
 * caster between the light and the slice is kept. */
Mat4 daylight_cascade_matrix(Vec3 sun_dir, AABB scene, Vec3 center, float radius, int map_size);

#endif
