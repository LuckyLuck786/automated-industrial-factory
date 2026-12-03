/* AGV fleet: roadmap checks, A*, Bezier fillets, reservations, scanner,
 * battery thresholds and determinism. The roadmap copies blender/layout.py
 * (Blender (x, y) becomes GL (x, 0, -y)). */
#include <string.h>

#include "agv.h"
#include "test_common.h"

#define DT (1.0f / 120.0f)

static const struct { const char *name; float x, y; } NODES[] = {
    {"Dock1", 7.0f, -15.6f}, {"Dock2", 9.0f, -15.6f}, {"Dock3", 11.0f, -15.6f},
    {"JD1", 7.0f, -11.3f}, {"JD2", 9.0f, -11.3f}, {"JD3", 11.0f, -11.3f},
    {"WSE1", 14.2f, -11.3f}, {"WSE2", 14.2f, -9.5f},
    {"PalletSouth", 18.85f, -9.5f}, {"PalletPick", 18.85f, -7.35f}, {"PalletNorth", 18.85f, -4.8f},
    {"FGNorth", 23.1f, -4.8f}, {"FinishedDrop", 23.1f, -11.0f},
    {"NE", 18.85f, 10.2f}, {"N1", 6.0f, 10.2f}, {"N2", -6.0f, 10.2f}, {"N3", -11.8f, 10.2f}, {"Park1", 6.0f, 12.2f},
    {"NW1", -11.8f, 7.8f}, {"RawJ", -14.5f, 7.8f}, {"RawPick", -14.5f, 9.6f}, {"RawDrop", -17.4f, 7.4f},
};
static const char *SEGMENTS[][2] = {
    {"Dock1", "JD1"}, {"Dock2", "JD2"}, {"Dock3", "JD3"}, {"JD1", "JD2"}, {"JD2", "JD3"},
    {"JD3", "WSE1"}, {"WSE1", "WSE2"}, {"WSE2", "PalletSouth"}, {"PalletSouth", "PalletPick"},
    {"PalletPick", "PalletNorth"}, {"PalletNorth", "FGNorth"}, {"FGNorth", "FinishedDrop"},
    {"PalletNorth", "NE"}, {"NE", "N1"}, {"N1", "N2"}, {"N2", "N3"}, {"N1", "Park1"},
    {"N3", "NW1"}, {"NW1", "RawJ"}, {"RawJ", "RawPick"}, {"RawJ", "RawDrop"},
};

static Vec3 gl(float x, float y) { return vec3(x, 0.0f, -y); }

static void set_geometry(AgvRoadmap *m)
{
    AgvGeometry *g = &m->geom;
    g->half_length = 0.65f;
    g->half_width = 0.45f;
    g->deck_top = 0.35f;
    g->lift = 0.10f;
    g->stand_top = 0.40f;
    g->pallet_size = vec3(1.22f, 0.15f, 1.0f);
    g->bin_size = vec3(1.2f, 0.54f, 0.8f);
    g->box_size = vec3(0.36f, 0.27f, 0.30f);
}

static void build_plant_map(AgvRoadmap *m)
{
    agv_roadmap_clear(m);
    set_geometry(m);
    for (size_t i = 0; i < sizeof(NODES) / sizeof(NODES[0]); ++i) agv_roadmap_add_node(m, NODES[i].name, gl(NODES[i].x, NODES[i].y));
    for (size_t i = 0; i < sizeof(SEGMENTS) / sizeof(SEGMENTS[0]); ++i) {
        agv_roadmap_add_lane(m, SEGMENTS[i][0], SEGMENTS[i][1]);
        agv_roadmap_add_lane(m, SEGMENTS[i][1], SEGMENTS[i][0]);
    }
    m->pallet_deck = vec3(18.85f, 0.55f, 7.35f);
    m->fg_buffer[0] = gl(25.05f, -9.98f);
    m->fg_buffer[1] = gl(25.05f, -11.25f);
    m->fg_buffer_count = 2;
}

static const float BATTERY[AGV_COUNT] = {0.92f, 0.66f, 0.41f};

static void test_roadmap_and_validation(void)
{
    AgvRoadmap m;
    build_plant_map(&m);
    CHECK(m.node_count == 22);
    CHECK(m.lane_count == 42);
    CHECK(m.segment_count == 21);
    CHECK(m.nodes[agv_roadmap_find(&m, "Dock2")].kind == AGV_NODE_DOCK);
    CHECK(m.nodes[agv_roadmap_find(&m, "PalletPick")].kind == AGV_NODE_PALLET_PICK);
    CHECK(m.nodes[agv_roadmap_find(&m, "N2")].kind == AGV_NODE_WAYPOINT);
    char err[160];
    CHECK(agv_roadmap_validate(&m, NULL, NULL, 0, err, sizeof(err)));
    CHECK(!agv_roadmap_add_lane(&m, "N1", "Nowhere"));

    /* A box across the north lane must be rejected and named. */
    AABB box = aabb_make(vec3(0.0f, 0.0f, -10.5f), vec3(0.5f, 1.0f, -10.0f));
    const char names[1][32] = {"TestCrate"};
    CHECK(!agv_roadmap_validate(&m, &box, names, 1, err, sizeof(err)));
    CHECK(strstr(err, "TestCrate") != NULL);
    /* Same box 0.6 m north of the lane: clear once inflated by the half width 0.45. */
    box = aabb_make(vec3(0.0f, 0.0f, -11.4f), vec3(0.5f, 1.0f, -10.8f));
    CHECK(agv_roadmap_validate(&m, &box, names, 1, err, sizeof(err)));
    /* Overhead boxes (cable tray) do not block the floor. */
    box = aabb_make(vec3(0.0f, 3.6f, -10.5f), vec3(0.5f, 3.8f, -10.0f));
    CHECK(agv_roadmap_validate(&m, &box, names, 1, err, sizeof(err)));

    CHECK(agv_segment_hits_box(vec3(-1, 0, 0), vec3(1, 0, 0), aabb_make(vec3(-0.1f, 0, -0.1f), vec3(0.1f, 1, 0.1f)), 0.0f));
    CHECK(!agv_segment_hits_box(vec3(-1, 0, 1), vec3(1, 0, 1), aabb_make(vec3(-0.1f, 0, -0.1f), vec3(0.1f, 1, 0.1f)), 0.5f));
    CHECK(agv_segment_hits_box(vec3(-1, 0, 0.5f), vec3(1, 0, 0.5f), aabb_make(vec3(-0.1f, 0, -0.1f), vec3(0.1f, 1, 0.1f)), 0.45f));
}

/* Brute force: shortest simple path by depth-first enumeration. */
static float best_len;
static void dfs(const AgvRoadmap *m, int n, int goal, float len, bool *seen)
{
    if (len >= best_len) return;
    if (n == goal) { best_len = len; return; }
    seen[n] = true;
    for (int l = 0; l < m->lane_count; ++l)
        if (m->lanes[l].from == n && !seen[m->lanes[l].to]) dfs(m, m->lanes[l].to, goal, len + m->lanes[l].length, seen);
    seen[n] = false;
}

static void test_astar(void)
{
    /* Small graph: a 3x3 grid with one diagonal shortcut and one one-way lane. */
    AgvRoadmap m;
    agv_roadmap_clear(&m);
    set_geometry(&m);
    char name[8];
    for (int r = 0; r < 3; ++r)
        for (int c = 0; c < 3; ++c) {
            snprintf(name, sizeof(name), "G%d%d", r, c);
            agv_roadmap_add_node(&m, name, vec3((float)c * 3.0f, 0, (float)r * 3.0f));
        }
    const char *pairs[][2] = {{"G00", "G01"}, {"G01", "G02"}, {"G10", "G11"}, {"G11", "G12"}, {"G20", "G21"},
                              {"G21", "G22"}, {"G00", "G10"}, {"G10", "G20"}, {"G01", "G11"}, {"G11", "G21"},
                              {"G02", "G12"}, {"G12", "G22"}};
    for (size_t i = 0; i < sizeof(pairs) / sizeof(pairs[0]); ++i) {
        CHECK(agv_roadmap_add_lane(&m, pairs[i][0], pairs[i][1]));
        CHECK(agv_roadmap_add_lane(&m, pairs[i][1], pairs[i][0]));
    }
    CHECK(agv_roadmap_add_lane(&m, "G00", "G11")); /* one-way diagonal */
    int path[AGV_MAX_ROUTE];
    float cost = 0.0f;
    int n = agv_astar(&m, agv_roadmap_find(&m, "G00"), agv_roadmap_find(&m, "G22"), false, path, AGV_MAX_ROUTE, &cost);
    CHECK(n == 4);
    CHECK_NEAR(cost, 3.0f * sqrtf(2.0f) + 6.0f, 1e-4);
    CHECK(path[1] == agv_roadmap_find(&m, "G11"));
    /* Opposite direction cannot use the one-way diagonal. */
    n = agv_astar(&m, agv_roadmap_find(&m, "G22"), agv_roadmap_find(&m, "G00"), false, path, AGV_MAX_ROUTE, &cost);
    CHECK(n == 5);
    CHECK_NEAR(cost, 12.0f, 1e-4);

    /* Optimality against exhaustive search for every pair on the plant roadmap. */
    AgvRoadmap p;
    build_plant_map(&p);
    int worse = 0;
    for (int a = 0; a < p.node_count; ++a)
        for (int b = 0; b < p.node_count; ++b) {
            if (a == b) continue;
            bool seen[AGV_MAX_NODES] = {false};
            best_len = 1e30f;
            dfs(&p, a, b, 0.0f, seen);
            float c = -1.0f;
            agv_astar(&p, a, b, false, path, AGV_MAX_ROUTE, &c);
            if (fabsf(c - best_len) > 1e-3f) worse++;
        }
    CHECK(worse == 0);

    /* A loaded AGV may not pass under the palletiser. */
    int ps = agv_roadmap_find(&p, "PalletSouth"), pn = agv_roadmap_find(&p, "PalletNorth");
    CHECK(agv_astar(&p, ps, pn, false, path, AGV_MAX_ROUTE, &cost) == 3);
    CHECK(agv_astar(&p, ps, pn, true, path, AGV_MAX_ROUTE, &cost) < 0);
}

static void test_fillet(void)
{
    Vec3 corner = vec3(0, 0, 0), din = vec3(1, 0, 0), dout = vec3(0, 0, -1);
    Bezier3 b = agv_corner_fillet(corner, din, dout, 1.0f);
    CHECK_VEC3(bezier_eval(&b, 0.0f), -1.0f, 0.0f, 0.0f, 1e-5);
    CHECK_VEC3(bezier_eval(&b, 1.0f), 0.0f, 0.0f, -1.0f, 1e-5);
    Vec3 t0 = vec3_normalize(bezier_tangent(&b, 0.0f)), t1 = vec3_normalize(bezier_tangent(&b, 1.0f));
    CHECK_VEC3(t0, 1.0f, 0.0f, 0.0f, 1e-5); /* G1: tangent matches the incoming lane */
    CHECK_VEC3(t1, 0.0f, 0.0f, -1.0f, 1e-5);
    float k = agv_bezier_max_curvature(&b);
    CHECK(k > 0.5f && k < 3.0f); /* a 90 deg fillet with 1 m cut-back: radius between 0.33 and 2 m */
    BezierPath path;
    bezier_path_init(&path, b);
    Vec3 mid = bezier_path_point_at_distance(&path, 0.5f * path.length);
    CHECK_NEAR(mid.x, mid.z, 1e-2); /* symmetric about the bisector */
}

static void test_scanner(void)
{
    AgvRoadmap m;
    build_plant_map(&m);
    static AgvFleet f;
    CHECK(agv_fleet_reset(&f, &m, BATTERY));
    Agv a = f.agv[0];
    a.pos = vec3(0, 0, 0);
    a.heading = 0.0f; /* facing +X */
    a.running = false;
    FloorBody b = {vec3(0.65f + 0.3f + 0.3f, 0, 0), 0.3f};
    CHECK(agv_scan_body(&f, &a, &b) == 2);
    b.position = vec3(0.65f + 1.2f, 0, 0);
    CHECK(agv_scan_body(&f, &a, &b) == 1);
    b.position = vec3(0.65f + 2.2f, 0, 0);
    CHECK(agv_scan_body(&f, &a, &b) == 0);
    b.position = vec3(1.0f, 0, 1.6f); /* beside, outside the field width */
    CHECK(agv_scan_body(&f, &a, &b) == 0);
    b.position = vec3(-1.5f, 0, 0); /* behind */
    CHECK(agv_scan_body(&f, &a, &b) == 0);
    a.running = true;
    a.reverse = true; /* driving backwards: the field looks behind */
    CHECK(agv_scan_body(&f, &a, &b) == 2);

    /* Fleet response: a body planted in front of a driving AGV stops it; moving it away resumes. */
    agv_request_raw_run(&f);
    bool stopped = false, resumed = false;
    for (int i = 0; i < 120 * 60 && !resumed; ++i) {
        agv_step(&f, DT);
        Agv *v = NULL;
        for (int k = 0; k < AGV_COUNT; ++k)
            if (f.agv[k].task == AGV_TASK_RAW && f.agv[k].running && !f.agv[k].reverse && fabsf(f.agv[k].speed) > 0.5f)
                v = &f.agv[k];
        if (v && !stopped) {
            FloorBody w = {vec3_add(v->pos, vec3_scale(vec3(cosf(v->heading), 0, -sinf(v->heading)), 1.2f)), 0.25f};
            agv_set_external_bodies(&f, &w, 1);
            for (int s = 0; s < 240; ++s) agv_step(&f, DT);
            stopped = v->state == AGV_ST_STOPPED && fabsf(v->speed) < 1e-6f;
            agv_set_external_bodies(&f, NULL, 0);
            for (int s = 0; s < 240; ++s) agv_step(&f, DT);
            resumed = fabsf(v->speed) > 0.05f;
        }
    }
    CHECK(stopped);
    CHECK(resumed);
}

typedef struct {
    int pallets_full, overlaps, owner_errors;
    float max_wait_for_pickup;
    bool charged_low, went_to_charge;
} RunStats;

/* Emulates the palletiser (pallet full every `fill` seconds of FILLING) and a raw
 * release every `release` seconds. Checks footprints and reservations every step. */
static RunStats long_run(AgvFleet *f, float seconds, float fill, float release)
{
    RunStats st = {0};
    float fill_timer = 0.0f, release_timer = 0.0f, wait = 0.0f;
    int steps = (int)(seconds / DT);
    for (int i = 0; i < steps; ++i) {
        if (agv_pallet_spot(f) == AGV_SPOT_FILLING) {
            fill_timer += DT;
            if (fill_timer >= fill) {
                agv_pallet_full(f, 18);
                st.pallets_full++;
                fill_timer = 0.0f;
            }
        }
        if (agv_pallet_spot(f) == AGV_SPOT_FULL) {
            wait += DT;
            if (wait > st.max_wait_for_pickup) st.max_wait_for_pickup = wait;
        } else {
            wait = 0.0f;
        }
        release_timer += DT;
        if (release_timer >= release) {
            agv_request_raw_run(f);
            release_timer = 0.0f;
        }
        agv_step(f, DT);
        for (int a = 0; a < AGV_COUNT; ++a) {
            if (f->node_owner[f->agv[a].node] != a) st.owner_errors++;
            if (f->agv[a].state == AGV_ST_CHARGING && f->agv[a].battery < AGV_BATTERY_LOW + 0.02f) st.charged_low = true;
            if (f->agv[a].task == AGV_TASK_CHARGE) st.went_to_charge = true;
            for (int b = a + 1; b < AGV_COUNT; ++b) {
                OBB oa = agv_footprint(f, &f->agv[a]), ob = agv_footprint(f, &f->agv[b]);
                if (obb_overlap(&oa, &ob)) st.overlaps++;
            }
        }
    }
    return st;
}

static void test_long_run_no_overlap(void)
{
    AgvRoadmap m;
    build_plant_map(&m);
    static AgvFleet f;
    CHECK(agv_fleet_reset(&f, &m, BATTERY));
    RunStats st = long_run(&f, 3.0f * 3600.0f, 240.0f, 20.0f);
    printf("  3 h: %d pallets full, %d delivered, raw %d requested / %d delivered / %d merged, %.0f m driven, "
           "longest pallet wait %.0f s\n",
           st.pallets_full, f.pallets_delivered, f.raw_requested, f.raw_delivered, f.raw_coalesced, f.distance_total,
           st.max_wait_for_pickup);
    CHECK(st.overlaps == 0);
    CHECK(st.owner_errors == 0);
    CHECK(st.pallets_full >= 20);
    CHECK(f.pallets_delivered >= st.pallets_full - 1);
    CHECK(f.raw_delivered > 100);
    CHECK(st.max_wait_for_pickup < 240.0f); /* never deadlocked */
    CHECK(st.went_to_charge);
    for (int a = 0; a < AGV_COUNT; ++a) CHECK(f.agv[a].tasks_done > 0);
    /* Delivered pallets on display stay bounded: stand plus buffer slots. */
    int visible = 0;
    for (int k = 0; k < AGV_PALLET_POOL; ++k)
        if (f.pallets[k].state == AGV_POOL_STAND || f.pallets[k].state == AGV_POOL_BUFFER) visible++;
    CHECK(visible <= 1 + AGV_FG_BUFFER_SLOTS);
}

static void test_battery_threshold(void)
{
    AgvRoadmap m;
    build_plant_map(&m);
    static AgvFleet f;
    float low[AGV_COUNT] = {0.255f, 0.95f, 0.95f};
    CHECK(agv_fleet_reset(&f, &m, low));
    /* AGV01 is the nearest to the raw pick only after the others are busy; keep work flowing. */
    bool charging = false, below = false;
    float peak_after = 0.0f;
    for (int i = 0; i < 120 * 1800; ++i) {
        if (i % (120 * 20) == 0) agv_request_raw_run(&f);
        agv_step(&f, DT);
        Agv *a = &f.agv[0];
        if (a->battery < AGV_BATTERY_LOW) below = true;
        if (a->state == AGV_ST_CHARGING) charging = true;
        if (charging) peak_after = fmaxf(peak_after, a->battery);
        /* Below the threshold an AGV never takes a transport task. */
        if (a->battery < AGV_BATTERY_LOW - 0.01f) CHECK(a->task != AGV_TASK_RAW || a->load != AGV_LOAD_NONE || a->running);
    }
    CHECK(below);
    CHECK(charging);
    CHECK(peak_after >= AGV_BATTERY_FULL - 1e-3f);
    CHECK(f.agv[0].battery >= AGV_BATTERY_LOW);
}

static void test_determinism(void)
{
    AgvRoadmap m;
    build_plant_map(&m);
    static AgvFleet a, b;
    CHECK(agv_fleet_reset(&a, &m, BATTERY));
    CHECK(agv_fleet_reset(&b, &m, BATTERY));
    long_run(&a, 900.0f, 200.0f, 20.0f);
    long_run(&b, 900.0f, 200.0f, 20.0f);
    bool same = true;
    for (int i = 0; i < AGV_COUNT; ++i) {
        same = same && memcmp(&a.agv[i].pos, &b.agv[i].pos, sizeof(Vec3)) == 0 && a.agv[i].heading == b.agv[i].heading &&
               a.agv[i].battery == b.agv[i].battery && a.agv[i].state == b.agv[i].state;
    }
    CHECK(same);
    CHECK(a.raw_delivered == b.raw_delivered && a.pallets_delivered == b.pallets_delivered);
}

static void test_inactive_without_roadmap(void)
{
    AgvRoadmap m;
    agv_roadmap_clear(&m);
    static AgvFleet f;
    CHECK(agv_fleet_reset(&f, &m, BATTERY));
    CHECK(!f.active);
    agv_request_raw_run(&f);
    agv_step(&f, DT);
    FloorBody out[4];
    CHECK(agv_floor_bodies(&f, out, 4) == 0);
}

int main(void)
{
    RUN(test_roadmap_and_validation);
    RUN(test_astar);
    RUN(test_fillet);
    RUN(test_scanner);
    RUN(test_battery_threshold);
    RUN(test_determinism);
    RUN(test_inactive_without_roadmap);
    RUN(test_long_run_no_overlap);
    return test_summary("agv");
}
