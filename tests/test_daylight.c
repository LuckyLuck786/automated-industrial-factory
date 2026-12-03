/* Unit tests for the day/night model and the cascaded-shadow-map helpers (feature 11). */
#include "daylight.h"
#include "test_common.h"

static void test_noon_higher_than_morning(void)
{
    DaylightState noon = daylight_evaluate(12.0f), morning = daylight_evaluate(8.0f);
    CHECK(noon.elevation_deg > morning.elevation_deg);
    CHECK(morning.elevation_deg > 0.0f);
    /* noon elevation = 90 - latitude + declination (about 9.4 degrees on day 105) */
    CHECK_NEAR(noon.elevation_deg, 90.0f - DAYLIGHT_LATITUDE_DEG + 9.4f, 0.3f);
    CHECK_NEAR(noon.azimuth_deg, 180.0f, 0.01f); /* due south */
    CHECK(morning.azimuth_deg > 0.0f && morning.azimuth_deg < 180.0f); /* east of south */
}

static void test_symmetric_about_noon(void)
{
    for (float dh = 0.5f; dh < 12.0f; dh += 0.75f) {
        float e1, a1, e2, a2;
        daylight_sun_angles(12.0f - dh, DAYLIGHT_LATITUDE_DEG, DAYLIGHT_DAY_OF_YEAR, &e1, &a1);
        daylight_sun_angles(12.0f + dh, DAYLIGHT_LATITUDE_DEG, DAYLIGHT_DAY_OF_YEAR, &e2, &a2);
        CHECK_NEAR(e1, e2, 1e-3);
        CHECK_NEAR(a1 + a2, 360.0f, 1e-2);
    }
}

static void test_night_and_sunset(void)
{
    DaylightState midnight = daylight_evaluate(0.0f), late = daylight_evaluate(23.0f);
    CHECK(midnight.elevation_deg < 0.0f);
    CHECK(!midnight.sun_up && !late.sun_up);
    CHECK_NEAR(midnight.sun_intensity, 0.0f, 1e-6);
    CHECK_NEAR(late.lamp_intensity, 1.0f, 1e-6);
    CHECK(late.night > 0.9f);
    DaylightState dusk = daylight_evaluate(18.5f), day = daylight_evaluate(DAYLIGHT_DEFAULT_HOURS);
    CHECK(dusk.sun_up && dusk.elevation_deg < 5.0f);
    /* warm low sun: red clearly above blue, unlike the near-white midday sun */
    CHECK(dusk.sun_color.x > 2.0f * dusk.sun_color.z);
    CHECK(day.sun_color.x < 1.2f * day.sun_color.z);
    CHECK(day.lamp_intensity < late.lamp_intensity);
    CHECK(day.elevation_deg > 40.0f);
}

static void test_sun_direction(void)
{
    Vec3 east = daylight_sun_vector(0.0f, 90.0f), south = daylight_sun_vector(0.0f, 180.0f);
    CHECK_VEC3(east, 1.0f, 0.0f, 0.0f, 1e-5);
    CHECK_VEC3(south, 0.0f, 0.0f, 1.0f, 1e-5); /* GL +Z is south */
    DaylightState s = daylight_evaluate(10.0f);
    CHECK(s.sun_dir.y < 0.0f);                      /* light travels down */
    CHECK_NEAR(vec3_length(s.sun_dir), 1.0f, 1e-5);
    CHECK(s.sun_dir.x < 0.0f && s.sun_dir.z < 0.0f); /* morning sun in the south-east shines north-west */
}

static void test_quantised_sun(void)
{
    CHECK_NEAR(daylight_quantize(10.26f, 0.5f), 10.5f, 1e-5);
    CHECK_NEAR(daylight_quantize(-3.2f, 0.5f), -3.0f, 1e-5);
    /* one minute of solar time moves the sun about 0.25 degrees: the direction
     * (and so the static shadow cache) changes at most every few minutes */
    int changes = 0;
    Vec3 prev = daylight_evaluate(9.0f).sun_dir;
    for (int m = 1; m <= 60; ++m) {
        Vec3 d = daylight_evaluate(9.0f + (float)m / 60.0f).sun_dir;
        if (vec3_distance(d, prev) > 0.0f) ++changes;
        prev = d;
    }
    CHECK(changes > 0 && changes < 40);
}

static void test_colour_continuity(void)
{
    DaylightState prev = daylight_evaluate(0.0f);
    float worst = 0.0f;
    for (int i = 1; i <= 24 * 60; ++i) {
        DaylightState s = daylight_evaluate((float)i / 60.0f);
        float d = vec3_distance(s.sun_color, prev.sun_color) + vec3_distance(s.sky_ambient, prev.sky_ambient) +
                  vec3_distance(s.fog_color, prev.fog_color) + vec3_distance(s.sky_horizon, prev.sky_horizon) +
                  fabsf(s.lamp_intensity - prev.lamp_intensity) + fabsf(s.night - prev.night);
        if (d > worst) worst = d;
        prev = s;
    }
    CHECK(worst < 0.08f); /* no jump larger than a few percent per minute of solar time */
}

static void test_clock(void)
{
    DaylightClock c;
    daylight_clock_init(&c);
    CHECK_NEAR(c.hours, 10.0f, 1e-6);
    CHECK(!c.playing);
    daylight_clock_advance(&c, 30.0f);
    CHECK_NEAR(c.hours, 10.0f, 1e-6); /* paused */
    c.playing = true;
    daylight_clock_advance(&c, DAYLIGHT_SECONDS_PER_DAY / 4.0f);
    CHECK_NEAR(c.hours, 16.0f, 1e-4);
    daylight_clock_advance(&c, DAYLIGHT_SECONDS_PER_DAY / 2.0f);
    CHECK_NEAR(c.hours, 4.0f, 1e-3); /* wraps past midnight */
}

static void test_slice_sphere(void)
{
    float tan_y = tanf(DEG2RAD(22.5f)), aspect = 1.8f, d, r;
    daylight_slice_sphere(0.1f, 8.0f, tan_y, aspect, &d, &r);
    /* every corner of the slice lies inside the sphere */
    float tx = tan_y * aspect;
    for (int i = 0; i < 2; ++i) {
        float z = i ? 8.0f : 0.1f;
        float dist = sqrtf((z - d) * (z - d) + z * z * (tx * tx + tan_y * tan_y));
        CHECK(dist <= r + 1e-4f);
    }
    /* and the sphere is tight: the near and far corners touch it */
    CHECK_NEAR(sqrtf((8.0f - d) * (8.0f - d) + 64.0f * (tx * tx + tan_y * tan_y)), r, 1e-3);
    /* wide slice: the centre is clamped to the far plane */
    daylight_slice_sphere(0.1f, 25.0f, tanf(DEG2RAD(40.0f)), 2.0f, &d, &r);
    CHECK_NEAR(d, 25.0f, 1e-5);
}

static void test_texel_snapping(void)
{
    CHECK_NEAR(daylight_snap(1.37f, 0.25f), 1.25f, 1e-6);
    CHECK_NEAR(daylight_snap(-0.1f, 0.25f), -0.25f, 1e-6);
    AABB scene = aabb_make(vec3(-26, 0, -17), vec3(26, 10, 17));
    Vec3 sun = vec3_normalize(vec3(-0.4f, -0.8f, -0.3f));
    float radius = 8.0f;
    int size = 2048;
    float texel = 2.0f * radius / (float)size;
    Mat4 a = daylight_cascade_matrix(sun, scene, vec3(1.0f, 1.0f, 2.0f), radius, size);
    /* sub-texel camera moves keep the same matrix (no shimmering) */
    int same = 0;
    for (int dx = 0; dx < 10; ++dx) {
        Mat4 c = daylight_cascade_matrix(sun, scene, vec3(1.0f + 0.09f * texel * (float)dx, 1.0f, 2.0f), radius, size);
        same += mat4_near_equal(a, c, 1e-6f);
    }
    CHECK(same >= 1 && same <= 10);
    /* a world point moves by whole texels in shadow-map space when the cascade moves */
    Mat4 m = daylight_cascade_matrix(sun, scene, vec3(5.0f, 1.0f, 2.0f), radius, size);
    Vec3 p0 = mat4_project_point(a, vec3(0, 0, 0)), p1 = mat4_project_point(m, vec3(0, 0, 0));
    float shift_texels = (p1.x - p0.x) * 0.5f * (float)size;
    CHECK_NEAR(shift_texels, roundf(shift_texels), 1e-2);
    /* the snapped cascade still covers its centre and the whole scene depth */
    Vec3 c = mat4_project_point(a, vec3(1.0f, 1.0f, 2.0f));
    CHECK(fabsf(c.x) < 1.0f && fabsf(c.y) < 1.0f);
    Vec3 lo = mat4_project_point(a, vec3(1.0f, 0.0f, 2.0f)), hi = mat4_project_point(a, vec3(1.0f, 10.0f, 2.0f));
    CHECK(lo.z > -1.0f && lo.z < 1.0f && hi.z > -1.0f && hi.z < 1.0f);
}

int main(void)
{
    RUN(test_noon_higher_than_morning);
    RUN(test_symmetric_about_noon);
    RUN(test_night_and_sunset);
    RUN(test_sun_direction);
    RUN(test_quantised_sun);
    RUN(test_colour_continuity);
    RUN(test_clock);
    RUN(test_slice_sphere);
    RUN(test_texel_snapping);
    return test_summary("daylight");
}
