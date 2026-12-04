/*
 * daylight.c - solar position, light colours by sun elevation, visual clock and
 * cascaded-shadow-map fitting (feature 11).
 */
#include "daylight.h"

#include <float.h>
#include <math.h>

#define DAYS_PER_YEAR 365.0f
#define AXIAL_TILT_DEG 23.44f
#define DECLINATION_DAY_OFFSET 10.0f /* days from the December solstice to 1 January */
#define DEG_PER_HOUR 15.0f
#define SOLAR_NOON 12.0f
#define CASCADE_DEPTH_MARGIN 1.0f    /* metres added in front of and behind the scene */

/* Light keyframes by sun elevation (degrees). Values between keys are linear,
 * values outside the table are held, so every output is continuous. The 35 degree
 * key reproduces the original fixed lighting. */
typedef struct {
    float elevation;
    Vec3 sun, sky_ambient, ground_ambient, fog, zenith, horizon;
    float skylight_glow, lamp, night;
} LightKey;

static const LightKey KEYS[] = {
    {-12.0f, {0, 0, 0}, {0.06f, 0.065f, 0.09f}, {0.035f, 0.035f, 0.04f}, {0.10f, 0.11f, 0.15f},
     {0.025f, 0.035f, 0.08f}, {0.07f, 0.09f, 0.16f}, 0.02f, 1.0f, 1.0f},
    {-4.0f, {0, 0, 0}, {0.10f, 0.10f, 0.14f}, {0.05f, 0.045f, 0.05f}, {0.28f, 0.25f, 0.30f},
     {0.14f, 0.17f, 0.30f}, {0.50f, 0.32f, 0.30f}, 0.08f, 1.0f, 0.4f},
    {0.0f, {0, 0, 0}, {0.17f, 0.16f, 0.19f}, {0.08f, 0.065f, 0.06f}, {0.50f, 0.40f, 0.38f},
     {0.26f, 0.30f, 0.46f}, {0.90f, 0.50f, 0.30f}, 0.25f, 1.0f, 0.05f},
    {6.0f, {0.95f, 0.62f, 0.36f}, {0.24f, 0.24f, 0.27f}, {0.10f, 0.085f, 0.075f}, {0.66f, 0.58f, 0.52f},
     {0.36f, 0.44f, 0.60f}, {0.92f, 0.66f, 0.42f}, 0.45f, 0.95f, 0.0f},
    {15.0f, {1.05f, 0.92f, 0.75f}, {0.28f, 0.30f, 0.34f}, {0.11f, 0.10f, 0.095f}, {0.70f, 0.70f, 0.70f},
     {0.42f, 0.54f, 0.70f}, {0.80f, 0.76f, 0.68f}, 0.70f, 0.85f, 0.0f},
    {35.0f, {1.10f, 1.06f, 0.98f}, {0.30f, 0.33f, 0.38f}, {0.12f, 0.115f, 0.11f}, {0.70f, 0.73f, 0.77f},
     {0.46f, 0.58f, 0.72f}, {0.74f, 0.77f, 0.80f}, 0.90f, 0.75f, 0.0f},
};
#define KEY_COUNT ((int)(sizeof(KEYS) / sizeof(KEYS[0])))
#define FULL_DAY_KEY (KEY_COUNT - 1)

static float luminance(Vec3 c) { return 0.2126f * c.x + 0.7152f * c.y + 0.0722f * c.z; }

/* Sun direction in local east/north/up from declination d, latitude p and hour
 * angle h (rotation of the equatorial direction):
 *   east  = -cos d sin h
 *   north =  sin d cos p - cos d sin p cos h
 *   up    =  sin d sin p + cos d cos p cos h  (= sin elevation) */
void daylight_sun_angles(float hours, float latitude_deg, int day_of_year, float *elevation_deg, float *azimuth_deg)
{
    float decl = DEG2RAD(-AXIAL_TILT_DEG * cosf(DEG2RAD(360.0f / DAYS_PER_YEAR *
                                                         ((float)day_of_year + DECLINATION_DAY_OFFSET))));
    float lat = DEG2RAD(latitude_deg);
    float h = DEG2RAD(DEG_PER_HOUR * (hours - SOLAR_NOON));
    float east = -cosf(decl) * sinf(h);
    float north = sinf(decl) * cosf(lat) - cosf(decl) * sinf(lat) * cosf(h);
    float up = sinf(decl) * sinf(lat) + cosf(decl) * cosf(lat) * cosf(h);
    *elevation_deg = RAD2DEG(asinf(fmaxf(-1.0f, fminf(1.0f, up))));
    float az = RAD2DEG(atan2f(east, north));
    *azimuth_deg = az < 0.0f ? az + 360.0f : az;
}

Vec3 daylight_sun_vector(float elevation_deg, float azimuth_deg)
{
    float e = DEG2RAD(elevation_deg), a = DEG2RAD(azimuth_deg);
    /* GL: +X east, +Y up, +Z south (north = -Z) */
    return vec3(cosf(e) * sinf(a), sinf(e), -cosf(e) * cosf(a));
}

float daylight_quantize(float value, float step) { return floorf(value / step + 0.5f) * step; }

DaylightState daylight_evaluate(float hours)
{
    DaylightState s;
    s.hours = hours;
    daylight_sun_angles(hours, DAYLIGHT_LATITUDE_DEG, DAYLIGHT_DAY_OF_YEAR, &s.elevation_deg, &s.azimuth_deg);
    s.sun_up = s.elevation_deg > 0.0f;
    float qe = daylight_quantize(s.elevation_deg, DAYLIGHT_SUN_STEP_DEG);
    float qa = daylight_quantize(s.azimuth_deg, DAYLIGHT_SUN_STEP_DEG);
    s.sun_dir = vec3_scale(daylight_sun_vector(qe, qa), -1.0f);

    int k = 0;
    while (k + 1 < KEY_COUNT && KEYS[k + 1].elevation <= s.elevation_deg) ++k;
    const LightKey *a = &KEYS[k];
    const LightKey *b = &KEYS[k + 1 < KEY_COUNT ? k + 1 : k];
    float t = b->elevation > a->elevation ? (s.elevation_deg - a->elevation) / (b->elevation - a->elevation) : 0.0f;
    t = fmaxf(0.0f, fminf(1.0f, t));
    s.sun_color = vec3_lerp(a->sun, b->sun, t);
    s.sky_ambient = vec3_lerp(a->sky_ambient, b->sky_ambient, t);
    s.ground_ambient = vec3_lerp(a->ground_ambient, b->ground_ambient, t);
    s.fog_color = vec3_lerp(a->fog, b->fog, t);
    s.sky_zenith = vec3_lerp(a->zenith, b->zenith, t);
    s.sky_horizon = vec3_lerp(a->horizon, b->horizon, t);
    s.skylight_glow = a->skylight_glow + (b->skylight_glow - a->skylight_glow) * t;
    s.lamp_intensity = a->lamp + (b->lamp - a->lamp) * t;
    s.night = a->night + (b->night - a->night) * t;
    s.sun_intensity = luminance(s.sun_color) / luminance(KEYS[FULL_DAY_KEY].sun);
    return s;
}

void daylight_clock_init(DaylightClock *c)
{
    c->hours = DAYLIGHT_DEFAULT_HOURS;
    c->playing = false;
    c->seconds_per_day = DAYLIGHT_SECONDS_PER_DAY;
}

void daylight_clock_advance(DaylightClock *c, float real_dt)
{
    if (!c->playing || c->seconds_per_day <= 0.0f) return;
    c->hours = fmodf(c->hours + real_dt * DAYLIGHT_HOURS_PER_DAY / c->seconds_per_day, DAYLIGHT_HOURS_PER_DAY);
    if (c->hours < 0.0f) c->hours += DAYLIGHT_HOURS_PER_DAY;
}

/* Corners of the slice lie at axial depth z in {n, f} and radial distance z k,
 * k^2 = tan^2(fov_x / 2) + tan^2(fov_y / 2). A centre at depth d is equidistant
 * from the near and far corners when (d - n)^2 + n^2 k^2 = (f - d)^2 + f^2 k^2, i.e.
 * d = (n + f)(1 + k^2) / 2. If that lies beyond f, the far-plane circle (centre f,
 * radius f k) already encloses the slice. */
void daylight_slice_sphere(float n, float f, float tan_half_fov_y, float aspect, float *center_depth, float *radius)
{
    float tx = tan_half_fov_y * aspect;
    float k2 = tx * tx + tan_half_fov_y * tan_half_fov_y;
    float d = 0.5f * (n + f) * (1.0f + k2);
    if (d > f) d = f;
    float far2 = (f - d) * (f - d) + f * f * k2;
    float near2 = (d - n) * (d - n) + n * n * k2;
    *center_depth = d;
    *radius = sqrtf(fmaxf(far2, near2));
}

float daylight_snap(float value, float step) { return floorf(value / step) * step; }

Mat4 daylight_cascade_matrix(Vec3 sun_dir, AABB scene, Vec3 center, float radius, int map_size)
{
    /* Light view anchored at the world origin: it changes only with the sun, so
     * snapping in its x/y plane is snapping to a fixed texel grid. */
    Vec3 up = fabsf(sun_dir.z) > 0.99f ? vec3(1, 0, 0) : vec3(0, 0, -1);
    Mat4 view = mat4_look_at(vec3_scale(sun_dir, -1.0f), vec3(0, 0, 0), up);
    float texel = 2.0f * radius / (float)map_size;
    Vec3 c = mat4_transform_point(view, center);
    float cx = daylight_snap(c.x, texel), cy = daylight_snap(c.y, texel);
    float zlo = FLT_MAX, zhi = -FLT_MAX;
    for (int i = 0; i < 8; ++i) {
        Vec3 p = vec3((i & 1) ? scene.max.x : scene.min.x, (i & 2) ? scene.max.y : scene.min.y,
                      (i & 4) ? scene.max.z : scene.min.z);
        float z = mat4_transform_point(view, p).z;
        zlo = fminf(zlo, z);
        zhi = fmaxf(zhi, z);
    }
    Mat4 proj = mat4_orthographic(cx - radius, cx + radius, cy - radius, cy + radius, -zhi - CASCADE_DEPTH_MARGIN,
                                  -zlo + CASCADE_DEPTH_MARGIN);
    return mat4_multiply(proj, view);
}
