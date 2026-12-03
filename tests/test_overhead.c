/*
 * test_overhead.c - power-and-free overhead conveyor: path, accumulation,
 * drop-section height profile, frame conservation, determinism.
 */
#include <string.h>

#include "overhead.h"
#include "test_common.h"

/* Fixture in GL coordinates (x, up, -blender_y), same plan as blender/layout.py. */
#define FX_WEST -7.0f
#define FX_EAST 11.75f
#define FX_NORTH 3.9f
#define FX_SOUTH 9.6f
#define FX_RADIUS 0.8f
#define FX_RUN 4.05f
#define FX_BOTTOM 1.42f

static OverheadLayout fixture(void)
{
    OverheadLayout L;
    memset(&L, 0, sizeof(L));
    L.segment_count = overhead_rounded_loop(L.segment, FX_WEST, FX_EAST, FX_NORTH, FX_SOUTH, FX_RADIUS, FX_RUN);
    L.drop[OVERHEAD_DROP_LOAD].in = vec3(FX_WEST, FX_RUN, 7.65f);
    L.drop[OVERHEAD_DROP_LOAD].flat_a = vec3(FX_WEST, FX_BOTTOM, 6.4f);
    L.drop[OVERHEAD_DROP_LOAD].flat_b = vec3(FX_WEST, FX_BOTTOM, 6.0f);
    L.drop[OVERHEAD_DROP_LOAD].out = vec3(FX_WEST, FX_RUN, 4.75f);
    L.booth_in = vec3(FX_EAST, FX_RUN, 5.0f);
    L.coat_stop = vec3(FX_EAST, FX_RUN, 5.55f);
    L.booth_out = vec3(FX_EAST, FX_RUN, 6.1f);
    L.drop[OVERHEAD_DROP_UNLOAD].in = vec3(FX_EAST, FX_RUN, 6.15f);
    L.drop[OVERHEAD_DROP_UNLOAD].flat_a = vec3(FX_EAST, FX_BOTTOM, 7.35f);
    L.drop[OVERHEAD_DROP_UNLOAD].flat_b = vec3(FX_EAST, FX_BOTTOM, 7.65f);
    L.drop[OVERHEAD_DROP_UNLOAD].out = vec3(FX_EAST, FX_RUN, 8.8f);
    return L;
}

static Overhead g_o, g_o2;

static void test_path_and_spacing(void)
{
    OverheadLayout L = fixture();
    CHECK(overhead_init(&g_o, &L));
    Overhead *o = &g_o;
    /* Perimeter of the rounded rectangle: straights plus a full circle. */
    float w = FX_EAST - FX_WEST, h = FX_SOUTH - FX_NORTH;
    float expected = 2.0f * (w - 2 * FX_RADIUS) + 2.0f * (h - 2 * FX_RADIUS) + 2.0f * 3.14159265f * FX_RADIUS;
    CHECK_NEAR(o->length, expected, 0.01);
    CHECK(o->carrier_count == (int)(o->length / OVERHEAD_CARRIER_PITCH));
    /* Quarter turn endpoints and tangent continuity at every join. */
    for (int k = 0; k < o->segment_count; ++k) {
        float s = o->seg_start[k];
        Vec3 before = overhead_direction(o, s - 1e-3f), after = overhead_direction(o, s + 1e-3f);
        CHECK(vec3_dot(before, after) > 0.999f);
    }
    /* Two seconds of running: no carrier reaches a stop yet, so all ride the chain. */
    float gap0 = o->length / (float)o->carrier_count;
    for (int step = 0; step < 240; ++step) overhead_step(o, 1.0f / 120.0f);
    float worst = 0.0f;
    for (int i = 0; i < o->carrier_count; ++i) {
        /* Gap by the stored parameter... */
        float g = overhead_gap(o, i);
        if (fabsf(g - gap0) > worst) worst = fabsf(g - gap0);
        /* ...and by an independent polyline integration of the plan path. */
        float s0 = o->carrier[i].s, len = 0.0f;
        Vec3 prev = overhead_point(o, s0);
        prev.y = 0;
        const int n = 400;
        for (int k = 1; k <= n; ++k) {
            Vec3 p = overhead_point(o, s0 + g * (float)k / (float)n);
            p.y = 0;
            len += vec3_distance(prev, p);
            prev = p;
        }
        CHECK_NEAR(len, gap0, 0.01);
    }
    CHECK(worst < 1e-3f);
}

static void test_height_profile(void)
{
    Overhead *o = &g_o;
    for (int d = 0; d < OVERHEAD_DROP_COUNT; ++d) {
        const OverheadDropProfile *p = &o->drop[d];
        CHECK_NEAR(overhead_height(o, p->s_in - 0.01f), FX_RUN, 1e-5);
        CHECK_NEAR(overhead_height(o, p->s_out + 0.01f), FX_RUN, 1e-5);
        CHECK_NEAR(overhead_height(o, 0.5f * (p->s_a + p->s_b)), FX_BOTTOM, 1e-5);
        /* Continuity and bounded slope: |dh| per step at most the smoothstep peak 1.5 depth / ramp. */
        float ramp = fminf(p->s_a - p->s_in, p->s_out - p->s_b);
        float max_slope = 1.5f * (FX_RUN - FX_BOTTOM) / ramp;
        float ds = 0.001f, worst = 0.0f;
        for (float s = p->s_in - 0.2f; s < p->s_out + 0.2f; s += ds) {
            float dh = fabsf(overhead_height(o, s + ds) - overhead_height(o, s));
            if (dh > worst) worst = dh;
        }
        CHECK(worst <= max_slope * ds * 1.01f);
        /* Zero slope at the ramp ends (smoothstep), so the carrier enters and leaves level. */
        CHECK(fabsf(overhead_height(o, p->s_in + 0.01f) - FX_RUN) < 0.002f);
        CHECK(fabsf(overhead_height(o, p->s_a - 0.01f) - FX_BOTTOM) < 0.002f);
    }
    /* Stations sit at the drop bottoms (hook height) and the coat stop at run height. */
    CHECK_NEAR(overhead_point(o, o->stop_s[OVERHEAD_LOAD]).y, FX_BOTTOM, 1e-5);
    CHECK_NEAR(overhead_point(o, o->stop_s[OVERHEAD_LOAD]).z, 6.2f, 0.01);
    CHECK_NEAR(overhead_point(o, o->stop_s[OVERHEAD_COAT]).y, FX_RUN, 1e-5);
}

static int long_run(Overhead *o, double seconds, float *min_gap_seen, int *conservation_errors)
{
    int steps = (int)(seconds * 120.0);
    *min_gap_seen = 1e9f;
    *conservation_errors = 0;
    for (int k = 0; k < steps; ++k) {
        overhead_step(o, 1.0f / 120.0f);
        for (int i = 0; i < o->carrier_count; ++i) {
            float g = overhead_gap(o, i);
            if (g < *min_gap_seen) *min_gap_seen = g;
        }
        const OverheadCounters *c = &o->counters;
        if (c->fed != overhead_frames_in_system(o) + c->shipped) (*conservation_errors)++;
        if (c->loaded != c->unloaded + overhead_loaded_count(o)) (*conservation_errors)++;
    }
    return steps;
}

static void test_accumulation_and_conservation(void)
{
    OverheadLayout L = fixture();
    CHECK(overhead_init(&g_o, &L));
    Overhead *o = &g_o;
    float min_gap;
    int errors;
    long_run(o, 3600.0, &min_gap, &errors);
    CHECK(min_gap >= OVERHEAD_MIN_GAP - 1e-3f);
    CHECK(errors == 0);
    const OverheadCounters *c = &o->counters;
    printf("  1 h: fed %d loaded %d coated %d unloaded %d shipped %d, min gap %.3f m\n", c->fed, c->loaded, c->coated,
           c->unloaded, c->shipped, min_gap);
    CHECK(c->fed >= 100);          /* one every 30 s once the stand is free */
    CHECK(c->unloaded >= c->fed - 10);
    CHECK(c->shipped > 0);
    CHECK(c->coated >= c->unloaded);
    /* Empty carriers queue at the load station between frames. */
    CHECK(overhead_queue(o, OVERHEAD_LOAD) >= 1);
}

static void test_starved_and_blocked(void)
{
    /* No frames: every carrier ends up queued behind the load stop at exactly min gap. */
    OverheadLayout L = fixture();
    CHECK(overhead_init(&g_o, &L));
    Overhead *o = &g_o;
    o->auto_feed = false;
    float min_gap;
    int errors;
    long_run(o, 600.0, &min_gap, &errors);
    CHECK(min_gap >= OVERHEAD_MIN_GAP - 1e-3f);
    CHECK(errors == 0);
    CHECK(overhead_queue(o, OVERHEAD_LOAD) == o->carrier_count);
    CHECK(overhead_load_station_free(o));
    /* The chain keeps moving while every carrier is stopped. */
    float c0 = o->chain_pos;
    overhead_step(o, 1.0f);
    CHECK(fabsf(overhead_wrap(o, o->chain_pos - c0) - OVERHEAD_CHAIN_SPEED) < 1e-4f);
    /* External hand-off contract: one frame accepted, a second refused until loaded. */
    CHECK(overhead_load_frame(o));
    CHECK(!overhead_load_station_free(o));
    CHECK(!overhead_load_frame(o));
    for (int k = 0; k < (int)(OVERHEAD_LOAD_TIME * 120.0f) + 2; ++k) overhead_step(o, 1.0f / 120.0f);
    CHECK(overhead_load_station_free(o));
    CHECK(overhead_loaded_count(o) == 1);
}

static void test_determinism(void)
{
    OverheadLayout L = fixture();
    CHECK(overhead_init(&g_o, &L));
    CHECK(overhead_init(&g_o2, &L));
    for (int k = 0; k < 120 * 900; ++k) {
        overhead_step(&g_o, 1.0f / 120.0f);
        overhead_step(&g_o2, 1.0f / 120.0f);
    }
    CHECK(memcmp(&g_o, &g_o2, sizeof(Overhead)) == 0);
}

static void test_bad_layout(void)
{
    OverheadLayout L = fixture();
    L.segment[3].p[3].x += 0.5f; /* break the loop */
    fprintf(stderr, "(expected error follows)\n");
    CHECK(!overhead_init(&g_o, &L));
    OverheadLayout E;
    memset(&E, 0, sizeof(E));
    CHECK(overhead_init(&g_o, &E));
    CHECK(!g_o.enabled);
    CHECK(!overhead_load_frame(&g_o));
}

int main(void)
{
    RUN(test_path_and_spacing);
    RUN(test_height_profile);
    RUN(test_accumulation_and_conservation);
    RUN(test_starved_and_blocked);
    RUN(test_determinism);
    RUN(test_bad_layout);
    return test_summary("overhead");
}
