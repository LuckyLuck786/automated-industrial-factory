/*
 * agv.c - AGV fleet: roadmap, A*, Bezier corner smoothing, reservation-based
 * traffic control, differential-drive kinematics, safety scanner, battery,
 * pallet and raw-bin missions. No OpenGL; deterministic (fixed step, no
 * random numbers, AGVs updated in index order).
 */
#include "agv.h"

#include <math.h>
#include <stdarg.h>
#include <stdio.h>
#include <string.h>

#include "transformations.h"

#define AGV_INF 1e30f
#define TURN_STOP_DEG 100.0f        /* sharper turns are not filleted: the AGV stops there */
#define REVERSE_TURN_STOP_DEG 20.0f /* a reversing AGV stops at any real corner and pivots */
#define FORWARD_LIMIT_DEG 100.0f    /* start direction within this of the heading: drive forwards */
#define PIVOT_TOLERANCE 0.002f      /* rad */
#define MIN_FILLET_TURN_DEG 1.0f
#define FILLET_FRACTION 0.45f       /* fillet cut-back as a fraction of the shorter lane */
#define CURVATURE_SAMPLES 16
#define CREEP_SPEED 0.03f           /* m/s: last millimetres of a decelerating approach */
#define ARRIVE_EPS 0.001f           /* m */
#define CORNER_SAMPLES 12           /* fillet samples checked against obstacles */
#define CORNER_SHRINK 0.8f          /* fillet cut-back reduction per fitting step */

static const char *STATE_NAMES[AGV_ST_COUNT] = {"Idle", "Waiting for traffic", "Driving", "Slow (warning field)",
                                                "Protective stop", "Pivoting", "Lifting", "Lowering", "Charging",
                                                "Waiting for AS/RS bin"};
static const char *TASK_NAMES[] = {"none", "Pallet to finished goods", "Raw bin to C1", "Charge", "Park"};

const char *agv_state_name(AgvState s) { return (s >= 0 && s < AGV_ST_COUNT) ? STATE_NAMES[s] : "?"; }
const char *agv_task_name(AgvTask t) { return (t >= AGV_TASK_NONE && t <= AGV_TASK_PARK) ? TASK_NAMES[t] : "?"; }

/* ------------------------------------------------------------------ */
/* Small helpers                                                        */
/* ------------------------------------------------------------------ */

static Vec3 flat(Vec3 v) { return vec3(v.x, 0.0f, v.z); }
static float heading_of(Vec3 d) { return atan2f(-d.z, d.x); }
static Vec3 heading_dir(float h) { return vec3(cosf(h), 0.0f, -sinf(h)); }
static Vec3 lateral_of(Vec3 f) { return vec3(-f.z, 0.0f, f.x); }
static float minf(float a, float b) { return a < b ? a : b; }
static float maxf(float a, float b) { return a > b ? a : b; }
static float clampf(float v, float lo, float hi) { return v < lo ? lo : (v > hi ? hi : v); }

static float wrap_angle(float a)
{
    while (a > MATH_PI) a -= 2.0f * MATH_PI;
    while (a < -MATH_PI) a += 2.0f * MATH_PI;
    return a;
}

static float cross2(Vec3 a, Vec3 b) { return a.x * b.z - a.z * b.x; }

static void push_event(AgvFleet *f, int severity, const char *fmt, ...)
{
    if (f->event_count >= AGV_EVENT_CAPACITY) {
        memmove(&f->events[0], &f->events[1], sizeof(AgvEvent) * (AGV_EVENT_CAPACITY - 1));
        f->event_count--;
    }
    AgvEvent *e = &f->events[f->event_count++];
    e->severity = severity;
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(e->text, sizeof(e->text), fmt, ap);
    va_end(ap);
}

bool agv_pop_event(AgvFleet *f, AgvEvent *out)
{
    if (f->event_count == 0) return false;
    *out = f->events[0];
    memmove(&f->events[0], &f->events[1], sizeof(AgvEvent) * (size_t)(f->event_count - 1));
    f->event_count--;
    return true;
}

/* ------------------------------------------------------------------ */
/* Roadmap                                                              */
/* ------------------------------------------------------------------ */

void agv_roadmap_clear(AgvRoadmap *m) { memset(m, 0, sizeof(*m)); }

AgvNodeKind agv_node_kind_from_name(const char *name)
{
    if (strncmp(name, "Dock", 4) == 0) return AGV_NODE_DOCK;
    if (strncmp(name, "Park", 4) == 0) return AGV_NODE_PARK;
    if (strcmp(name, "PalletPick") == 0) return AGV_NODE_PALLET_PICK;
    if (strcmp(name, "FinishedDrop") == 0) return AGV_NODE_FINISHED_DROP;
    if (strcmp(name, "RawPick") == 0) return AGV_NODE_RAW_PICK;
    if (strcmp(name, "RawDrop") == 0) return AGV_NODE_RAW_DROP;
    return AGV_NODE_WAYPOINT;
}

int agv_roadmap_find(const AgvRoadmap *m, const char *name)
{
    for (int i = 0; i < m->node_count; ++i)
        if (strcmp(m->nodes[i].name, name) == 0) return i;
    return -1;
}

int agv_roadmap_add_node(AgvRoadmap *m, const char *name, Vec3 pos)
{
    if (m->node_count >= AGV_MAX_NODES) {
        fprintf(stderr, "[agv] too many roadmap nodes (max %d) at '%s'\n", AGV_MAX_NODES, name);
        return -1;
    }
    if (agv_roadmap_find(m, name) >= 0) {
        fprintf(stderr, "[agv] duplicate roadmap node '%s'\n", name);
        return -1;
    }
    AgvNode *n = &m->nodes[m->node_count];
    snprintf(n->name, sizeof(n->name), "%s", name);
    n->pos = flat(pos);
    n->kind = agv_node_kind_from_name(name);
    n->max_cut = AGV_CORNER_RADIUS;
    return m->node_count++;
}

static int find_lane(const AgvRoadmap *m, int from, int to)
{
    for (int i = 0; i < m->lane_count; ++i)
        if (m->lanes[i].from == from && m->lanes[i].to == to) return i;
    return -1;
}

bool agv_roadmap_add_lane(AgvRoadmap *m, const char *from, const char *to)
{
    int a = agv_roadmap_find(m, from), b = agv_roadmap_find(m, to);
    if (a < 0 || b < 0 || a == b) {
        fprintf(stderr, "[agv] lane %s -> %s names a missing node\n", from, to);
        return false;
    }
    if (m->lane_count >= AGV_MAX_LANES) {
        fprintf(stderr, "[agv] too many lanes (max %d)\n", AGV_MAX_LANES);
        return false;
    }
    if (find_lane(m, a, b) >= 0) {
        fprintf(stderr, "[agv] duplicate lane %s -> %s\n", from, to);
        return false;
    }
    AgvLane *l = &m->lanes[m->lane_count];
    l->from = a;
    l->to = b;
    l->length = vec3_distance(m->nodes[a].pos, m->nodes[b].pos);
    int rev = find_lane(m, b, a);
    l->segment = rev >= 0 ? m->lanes[rev].segment : m->segment_count++;
    m->lane_count++;
    return true;
}

bool agv_segment_hits_box(Vec3 a, Vec3 b, AABB box, float inflate)
{
    /* Liang-Barsky / slab clipping of a + t (b - a), t in [0, 1], in the x-z plane. */
    float lo[2] = {box.min.x - inflate, box.min.z - inflate};
    float hi[2] = {box.max.x + inflate, box.max.z + inflate};
    float p0[2] = {a.x, a.z}, d[2] = {b.x - a.x, b.z - a.z};
    float t0 = 0.0f, t1 = 1.0f;
    for (int k = 0; k < 2; ++k) {
        if (fabsf(d[k]) < 1e-9f) {
            if (p0[k] < lo[k] || p0[k] > hi[k]) return false;
            continue;
        }
        float ta = (lo[k] - p0[k]) / d[k], tb = (hi[k] - p0[k]) / d[k];
        if (ta > tb) { float t = ta; ta = tb; tb = t; }
        t0 = maxf(t0, ta);
        t1 = minf(t1, tb);
        if (t0 > t1) return false;
    }
    return true;
}

static float point_segment_distance(Vec3 p, Vec3 a, Vec3 b)
{
    Vec3 ab = flat(vec3_sub(b, a)), ap = flat(vec3_sub(p, a));
    float len2 = vec3_dot(ab, ab);
    float t = len2 > 0.0f ? clampf(vec3_dot(ap, ab) / len2, 0.0f, 1.0f) : 0.0f;
    return vec3_length(flat(vec3_sub(p, vec3_add(a, vec3_scale(ab, t)))));
}

static float segment_distance(Vec3 a, Vec3 b, Vec3 c, Vec3 d)
{
    float d1 = cross2(vec3_sub(b, a), vec3_sub(c, a)), d2 = cross2(vec3_sub(b, a), vec3_sub(d, a));
    float d3 = cross2(vec3_sub(d, c), vec3_sub(a, c)), d4 = cross2(vec3_sub(d, c), vec3_sub(b, c));
    if (((d1 > 0) != (d2 > 0)) && ((d3 > 0) != (d4 > 0))) return 0.0f; /* proper crossing */
    return minf(minf(point_segment_distance(a, c, d), point_segment_distance(b, c, d)),
                minf(point_segment_distance(c, a, b), point_segment_distance(d, a, b)));
}

static bool is_handoff(AgvNodeKind k)
{
    return k == AGV_NODE_PALLET_PICK || k == AGV_NODE_FINISHED_DROP || k == AGV_NODE_RAW_PICK || k == AGV_NODE_RAW_DROP;
}

static bool box_contains_xz(AABB b, Vec3 p)
{
    return p.x >= b.min.x && p.x <= b.max.x && p.z >= b.min.z && p.z <= b.max.z;
}

/* A machine served at a handoff spot: it contains the spot (the palletiser gantry above the
 * stand) or the AGV docks end-on against it (the AS/RS P&D lane). Lanes into it are exempt. */
static bool serves_spot(const AgvRoadmap *m, AABB box, const AgvNode *n)
{
    if (!is_handoff(n->kind)) return false;
    float dx = fmaxf(fmaxf(box.min.x - n->pos.x, n->pos.x - box.max.x), 0.0f);
    float dz = fmaxf(fmaxf(box.min.z - n->pos.z, n->pos.z - box.max.z), 0.0f);
    return sqrtf(dx * dx + dz * dz) <= m->geom.half_length + AGV_DOCK_TOLERANCE;
}

static float load_half_across(const AgvGeometry *g) { return maxf(g->pallet_size.x, g->bin_size.x) * 0.5f; }
static float load_half_along(const AgvGeometry *g) { return maxf(g->pallet_size.z, g->bin_size.z) * 0.5f; }
static float clearance_radius(const AgvGeometry *g)
{
    float along = maxf(g->half_length, load_half_along(g)), across = maxf(g->half_width, load_half_across(g));
    return sqrtf(along * along + across * across);
}

Bezier3 agv_corner_fillet(Vec3 corner, Vec3 din, Vec3 dout, float cut)
{
    /* Quadratic Bezier P0, C, P3 with the control point C at the corner, elevated to
     * cubic form: P1 = P0 + 2/3 (C - P0), P2 = P3 + 2/3 (C - P3). G1 continuous with both lanes. */
    Vec3 p0 = vec3_sub(corner, vec3_scale(din, cut));
    Vec3 p3 = vec3_add(corner, vec3_scale(dout, cut));
    Vec3 p1 = vec3_add(p0, vec3_scale(din, cut * (2.0f / 3.0f)));
    Vec3 p2 = vec3_sub(p3, vec3_scale(dout, cut * (2.0f / 3.0f)));
    return bezier_make(p0, p1, p2, p3);
}

float agv_bezier_max_curvature(const Bezier3 *b)
{
    float kmax = 0.0f;
    for (int i = 0; i <= CURVATURE_SAMPLES; ++i) {
        float t = (float)i / CURVATURE_SAMPLES, u = 1.0f - t;
        Vec3 d1 = bezier_tangent(b, t);
        Vec3 d2 = vec3_add(vec3_scale(vec3_add(vec3_sub(b->p[2], vec3_scale(b->p[1], 2.0f)), b->p[0]), 6.0f * u),
                           vec3_scale(vec3_add(vec3_sub(b->p[3], vec3_scale(b->p[2], 2.0f)), b->p[1]), 6.0f * t));
        float speed = sqrtf(d1.x * d1.x + d1.z * d1.z);
        if (speed < 1e-6f) continue;
        float k = fabsf(cross2(d1, d2)) / (speed * speed * speed); /* kappa = |B' x B''| / |B'|^3 */
        kmax = maxf(kmax, k);
    }
    return kmax;
}

static float fillet_cut(float len_in, float len_out, float max_cut)
{
    return minf(max_cut, FILLET_FRACTION * minf(len_in, len_out));
}

/* Index of the first obstacle (inflated by the half width) that the fillet at the
 * corner in -> out touches, or -1. Machines served at a handoff end are exempt. */
static int corner_blocked(const AgvRoadmap *m, const AgvLane *in, const AgvLane *out, float cut, const AABB *obstacles,
                          int obstacle_count)
{
    const AgvGeometry *g = &m->geom;
    Vec3 c = m->nodes[in->to].pos;
    Vec3 din = vec3_normalize(vec3_sub(c, m->nodes[in->from].pos));
    Vec3 dout = vec3_normalize(vec3_sub(m->nodes[out->to].pos, c));
    Bezier3 bz = agv_corner_fillet(c, din, dout, cut);
    const AgvNode *ends[2] = {&m->nodes[in->from], &m->nodes[out->to]};
    for (int o = 0; o < obstacle_count; ++o) {
        if (obstacles[o].min.y >= AGV_ENVELOPE_HEIGHT || box_contains_xz(obstacles[o], c)) continue;
        bool served = false;
        for (int e = 0; e < 2; ++e)
            if (serves_spot(m, obstacles[o], ends[e])) served = true;
        if (served) continue;
        AABB box = obstacles[o];
        box.min.x -= g->half_width; box.min.z -= g->half_width;
        box.max.x += g->half_width; box.max.z += g->half_width;
        for (int k = 0; k <= CORNER_SAMPLES; ++k)
            if (box_contains_xz(box, bezier_eval(&bz, (float)k / CORNER_SAMPLES))) return o;
    }
    return -1;
}

void agv_roadmap_fit_corners(AgvRoadmap *m, const AABB *obstacles, int obstacle_count)
{
    for (int i = 0; i < m->lane_count; ++i) {
        for (int j = 0; j < m->lane_count; ++j) {
            const AgvLane *in = &m->lanes[i], *out = &m->lanes[j];
            if (in->to != out->from || in->from == out->to) continue;
            AgvNode *n = &m->nodes[in->to];
            while (n->max_cut > AGV_MIN_CORNER_CUT &&
                   corner_blocked(m, in, out, fillet_cut(in->length, out->length, n->max_cut), obstacles, obstacle_count) >= 0)
                n->max_cut = maxf(AGV_MIN_CORNER_CUT, n->max_cut * CORNER_SHRINK);
        }
    }
}

bool agv_roadmap_validate(const AgvRoadmap *m, const AABB *obstacles, const char (*names)[32], int obstacle_count,
                          char *err, int err_size)
{
    const AgvGeometry *g = &m->geom;
    float separation = 2.0f * clearance_radius(g);
    for (int i = 0; i < m->lane_count; ++i) {
        const AgvLane *l = &m->lanes[i];
        const AgvNode *a = &m->nodes[l->from], *b = &m->nodes[l->to];
        if (l->length < AGV_MIN_LANE) {
            snprintf(err, (size_t)err_size, "lane %s -> %s is %.2f m, shorter than %.2f m", a->name, b->name, l->length,
                     AGV_MIN_LANE);
            return false;
        }
        if (find_lane(m, l->to, l->from) < 0 && m->nodes[l->to].kind != AGV_NODE_WAYPOINT) {
            snprintf(err, (size_t)err_size, "lane %s -> %s ends at a spot with no lane back", a->name, b->name);
            return false;
        }
        for (int o = 0; o < obstacle_count; ++o) {
            if (obstacles[o].min.y >= AGV_ENVELOPE_HEIGHT) continue; /* overhead */
            /* A machine that the AGV serves from underneath (the palletiser gantry) contains the spot. */
            if (serves_spot(m, obstacles[o], a) || serves_spot(m, obstacles[o], b)) continue;
            if (agv_segment_hits_box(a->pos, b->pos, obstacles[o], g->half_width)) {
                snprintf(err, (size_t)err_size, "lane %s -> %s crosses obstacle '%s' (inflated by %.2f m)", a->name,
                         b->name, names ? names[o] : "?", g->half_width);
                return false;
            }
        }
    }
    /* Corner fillets: sample the Bezier against the same inflated boxes. */
    for (int i = 0; i < m->lane_count; ++i) {
        for (int j = 0; j < m->lane_count; ++j) {
            const AgvLane *in = &m->lanes[i], *out = &m->lanes[j];
            if (in->to != out->from || in->from == out->to) continue;
            int o = corner_blocked(m, in, out, fillet_cut(in->length, out->length, m->nodes[in->to].max_cut), obstacles,
                                   obstacle_count);
            if (o >= 0) {
                snprintf(err, (size_t)err_size, "corner at %s (from %s to %s) touches obstacle '%s'",
                         m->nodes[in->to].name, m->nodes[in->from].name, m->nodes[out->to].name, names ? names[o] : "?");
                return false;
            }
        }
    }
    /* Spacing: vehicles on lanes that share no node, or at a node off a lane, never touch. */
    for (int i = 0; i < m->lane_count; ++i) {
        const AgvLane *l = &m->lanes[i];
        for (int j = i + 1; j < m->lane_count; ++j) {
            const AgvLane *k = &m->lanes[j];
            if (l->from == k->from || l->from == k->to || l->to == k->from || l->to == k->to) continue;
            float dist = segment_distance(m->nodes[l->from].pos, m->nodes[l->to].pos, m->nodes[k->from].pos,
                                          m->nodes[k->to].pos);
            if (dist < separation) {
                snprintf(err, (size_t)err_size, "lanes %s-%s and %s-%s are %.2f m apart (need %.2f m)",
                         m->nodes[l->from].name, m->nodes[l->to].name, m->nodes[k->from].name, m->nodes[k->to].name,
                         dist, separation);
                return false;
            }
        }
        for (int n = 0; n < m->node_count; ++n) {
            if (n == l->from || n == l->to) continue;
            float dist = point_segment_distance(m->nodes[n].pos, m->nodes[l->from].pos, m->nodes[l->to].pos);
            if (dist < separation) {
                snprintf(err, (size_t)err_size, "node %s is %.2f m from lane %s-%s (need %.2f m)", m->nodes[n].name,
                         dist, m->nodes[l->from].name, m->nodes[l->to].name, separation);
                return false;
            }
        }
    }
    return true;
}

/* ------------------------------------------------------------------ */
/* A* shortest path                                                     */
/* ------------------------------------------------------------------ */

int agv_astar(const AgvRoadmap *m, int start, int goal, bool loaded, int *out, int max, float *cost)
{
    if (start < 0 || goal < 0 || start >= m->node_count || goal >= m->node_count) return -1;
    float gs[AGV_MAX_NODES], fs[AGV_MAX_NODES];
    int came[AGV_MAX_NODES];
    bool open[AGV_MAX_NODES], closed[AGV_MAX_NODES];
    for (int i = 0; i < m->node_count; ++i) {
        gs[i] = fs[i] = AGV_INF;
        came[i] = -1;
        open[i] = closed[i] = false;
    }
    Vec3 gp = m->nodes[goal].pos;
    gs[start] = 0.0f;
    fs[start] = vec3_distance(m->nodes[start].pos, gp); /* f = g + h, h = Euclidean distance (admissible) */
    open[start] = true;
    for (;;) {
        int cur = -1;
        for (int i = 0; i < m->node_count; ++i)
            if (open[i] && (cur < 0 || fs[i] < fs[cur] || (fs[i] == fs[cur] && i < cur))) cur = i;
        if (cur < 0) return -1;
        if (cur == goal) break;
        open[cur] = false;
        closed[cur] = true;
        for (int l = 0; l < m->lane_count; ++l) {
            const AgvLane *ln = &m->lanes[l];
            if (ln->from != cur || closed[ln->to]) continue;
            int nb = ln->to;
            if (loaded && m->nodes[nb].kind == AGV_NODE_PALLET_PICK && nb != goal) continue;
            float g = gs[cur] + ln->length;
            if (g < gs[nb]) {
                gs[nb] = g;
                fs[nb] = g + vec3_distance(m->nodes[nb].pos, gp);
                came[nb] = cur;
                open[nb] = true;
            }
        }
    }
    int count = 0;
    for (int n = goal; n >= 0; n = came[n]) count++;
    if (count > max) return -1;
    int k = count;
    for (int n = goal; n >= 0; n = came[n]) out[--k] = n;
    if (cost) *cost = gs[goal];
    return count;
}

float agv_route_cost(const AgvFleet *f, int from, int to, bool loaded)
{
    int tmp[AGV_MAX_ROUTE];
    float c = 0.0f;
    if (from == to) return 0.0f;
    return agv_astar(&f->map, from, to, loaded, tmp, AGV_MAX_ROUTE, &c) > 0 ? c : -1.0f;
}

/* ------------------------------------------------------------------ */
/* Poses, footprints, scanner                                           */
/* ------------------------------------------------------------------ */

Mat4 agv_pose(const Agv *a) { return mat4_multiply(transform_translation_v(a->pos), transform_rotation_y(a->heading)); }

static float deck_height(const AgvFleet *f, const Agv *a) { return f->map.geom.deck_top + a->lift * f->map.geom.lift; }

static void load_extent(const AgvFleet *f, const Agv *a, float *along, float *across)
{
    const AgvGeometry *g = &f->map.geom;
    *along = g->half_length;
    *across = g->half_width;
    if (a->load == AGV_LOAD_PALLET) {
        *along = maxf(*along, g->pallet_size.z * 0.5f);
        *across = maxf(*across, g->pallet_size.x * 0.5f);
    } else if (a->load == AGV_LOAD_BIN) {
        *along = maxf(*along, g->bin_size.z * 0.5f);
        *across = maxf(*across, g->bin_size.x * 0.5f);
    }
}

OBB agv_footprint(const AgvFleet *f, const Agv *a)
{
    float along, across;
    load_extent(f, a, &along, &across);
    OBB o;
    Vec3 fw = heading_dir(a->heading);
    o.center = vec3(a->pos.x, AGV_ENVELOPE_HEIGHT * 0.5f, a->pos.z);
    o.axis[0] = fw;
    o.axis[1] = vec3(0, 1, 0);
    o.axis[2] = vec3_cross(fw, vec3(0, 1, 0));
    o.half = vec3(along, AGV_ENVELOPE_HEIGHT * 0.5f, across);
    return o;
}

static Vec3 motion_dir(const Agv *a)
{
    Vec3 fw = heading_dir(a->heading);
    return (a->running && a->reverse) ? vec3_scale(fw, -1.0f) : fw;
}

void agv_field_corners(const AgvFleet *f, const Agv *a, float length, Vec3 out[4])
{
    float along, across;
    load_extent(f, a, &along, &across);
    Vec3 m = motion_dir(a), lat = lateral_of(m);
    float w = across + AGV_FIELD_MARGIN;
    Vec3 front = vec3_add(a->pos, vec3_scale(m, along));
    out[0] = vec3_add(front, vec3_scale(lat, w));
    out[1] = vec3_add(out[0], vec3_scale(m, length));
    out[3] = vec3_sub(front, vec3_scale(lat, w));
    out[2] = vec3_add(out[3], vec3_scale(m, length));
}

int agv_scan_body(const AgvFleet *f, const Agv *a, const FloorBody *body)
{
    float along, across;
    load_extent(f, a, &along, &across);
    Vec3 m = motion_dir(a), lat = lateral_of(m);
    Vec3 front = vec3_add(a->pos, vec3_scale(m, along));
    Vec3 d = flat(vec3_sub(body->position, front));
    float u = vec3_dot(d, m), w = vec3_dot(d, lat), half = across + AGV_FIELD_MARGIN;
    /* Distance from the body centre to each field rectangle [0, L] x [-half, half]. */
    float cw = clampf(w, -half, half);
    float du_p = u - clampf(u, 0.0f, AGV_PROTECT_FIELD), du_w = u - clampf(u, 0.0f, AGV_WARN_FIELD);
    if (sqrtf(du_p * du_p + (w - cw) * (w - cw)) <= body->radius) return 2;
    if (sqrtf(du_w * du_w + (w - cw) * (w - cw)) <= body->radius) return 1;
    return 0;
}

static FloorBody body_of(const AgvFleet *f, const Agv *a)
{
    float along, across;
    load_extent(f, a, &along, &across);
    FloorBody b;
    b.position = a->pos;
    b.radius = sqrtf(along * along + across * across);
    return b;
}

int agv_floor_bodies(const AgvFleet *f, FloorBody *out, int max)
{
    if (!f->active) return 0;
    int n = 0;
    for (int i = 0; i < AGV_COUNT && n < max; ++i) out[n++] = body_of(f, &f->agv[i]);
    return n;
}

void agv_set_external_bodies(AgvFleet *f, const FloorBody *bodies, int n)
{
    if (n > AGV_MAX_EXTERNAL) {
        fprintf(stderr, "[agv] %d external floor bodies, only the first %d are scanned\n", n, AGV_MAX_EXTERNAL);
        n = AGV_MAX_EXTERNAL;
    }
    f->external_count = n < 0 ? 0 : n;
    if (f->external_count > 0) memcpy(f->external, bodies, sizeof(FloorBody) * (size_t)f->external_count);
}

static int scan(const AgvFleet *f, const Agv *a)
{
    int worst = 0;
    for (int i = 0; i < AGV_COUNT; ++i) {
        if (i == a->id) continue;
        FloorBody b = body_of(f, &f->agv[i]);
        int r = agv_scan_body(f, a, &b);
        if (r > worst) worst = r;
    }
    for (int i = 0; i < f->external_count; ++i) {
        int r = agv_scan_body(f, a, &f->external[i]);
        if (r > worst) worst = r;
    }
    return worst;
}

Mat4 agv_carton_pose(const AgvFleet *f, const AgvLoadItem *pallet, int k)
{
    const AgvGeometry *g = &f->map.geom;
    int per_layer = 9, layer = k / per_layer, idx = k % per_layer;
    float ix = (float)(idx % 3) - 1.0f, iz = (float)(idx / 3) - 1.0f;
    Vec3 local = vec3(ix * (g->box_size.x + 0.01f), g->pallet_size.y + (float)layer * g->box_size.y,
                      iz * (g->box_size.z + 0.01f));
    return mat4_multiply(pallet->pose, transform_translation_v(local));
}

/* ------------------------------------------------------------------ */
/* Reservations                                                         */
/* ------------------------------------------------------------------ */

static int lane_segment(const AgvFleet *f, int from, int to)
{
    int l = find_lane(&f->map, from, to);
    return l >= 0 ? f->map.lanes[l].segment : -1;
}

static bool try_reserve(AgvFleet *f, Agv *a)
{
    for (int k = 0; k < a->route_len; ++k) {
        int o = f->node_owner[a->route[k]];
        if (o >= 0 && o != a->id) return false;
        if (k + 1 < a->route_len) {
            int s = lane_segment(f, a->route[k], a->route[k + 1]);
            if (s < 0) return false;
            o = f->segment_owner[s];
            if (o >= 0 && o != a->id) return false;
        }
    }
    for (int k = 0; k < a->route_len; ++k) {
        f->node_owner[a->route[k]] = a->id;
        if (k + 1 < a->route_len) f->segment_owner[lane_segment(f, a->route[k], a->route[k + 1])] = a->id;
    }
    return true;
}

/* The vehicle centre has reached route index k: release what lies behind it,
 * unless the rest of the mission comes back to it. */
static void release_behind(AgvFleet *f, Agv *a, int k)
{
    int n = a->route[k - 1];
    int s = lane_segment(f, a->route[k - 1], a->route[k]);
    bool node_later = false, seg_later = false;
    for (int j = k; j < a->route_len; ++j) {
        if (a->route[j] == n) node_later = true;
        if (j + 1 < a->route_len && lane_segment(f, a->route[j], a->route[j + 1]) == s) seg_later = true;
    }
    if (!node_later && f->node_owner[n] == a->id) f->node_owner[n] = -1;
    if (!seg_later && s >= 0 && f->segment_owner[s] == a->id) f->segment_owner[s] = -1;
}

/* ------------------------------------------------------------------ */
/* Runs: smoothed path between two stops                                */
/* ------------------------------------------------------------------ */

static Vec3 npos(const AgvFleet *f, const Agv *a, int k) { return f->map.nodes[a->route[k]].pos; }

static float turn_at(const AgvFleet *f, const Agv *a, int k)
{
    Vec3 din = vec3_sub(npos(f, a, k), npos(f, a, k - 1)), dout = vec3_sub(npos(f, a, k + 1), npos(f, a, k));
    return fabsf(wrap_angle(heading_of(dout) - heading_of(din)));
}

static void add_line(Agv *a, Vec3 p, Vec3 q, float *s)
{
    float len = vec3_distance(p, q);
    if (len < 1e-5f) return;
    AgvPiece *pc = &a->pieces[a->piece_count++];
    memset(pc, 0, sizeof(*pc));
    pc->curve = false;
    pc->a = p;
    pc->b = q;
    pc->s0 = *s;
    pc->length = len;
    pc->vmax = AGV_INF;
    *s += len;
}

/* Builds the run starting at the cursor. Returns false if the vehicle must first pivot. */
static bool begin_run(AgvFleet *f, Agv *a)
{
    int c = a->cursor;
    Vec3 d0 = vec3_normalize(vec3_sub(npos(f, a, c + 1), npos(f, a, c)));
    float want = heading_of(d0);
    float diff = wrap_angle(want - a->heading);
    bool reverse = fabsf(diff) > DEG2RAD(FORWARD_LIMIT_DEG);
    float target = reverse ? wrap_angle(want + MATH_PI) : want;
    if (fabsf(wrap_angle(target - a->heading)) > PIVOT_TOLERANCE) {
        a->pivoting = true;
        a->pivot_target = target;
        return false;
    }
    a->heading = target;
    a->reverse = reverse;

    /* Last node of the run: an action, the route end, a sharp turn, or any corner when reversing. */
    int j = c + 1;
    while (j < a->route_len - 1 && a->action[j] == AGV_ACT_NONE) {
        float t = turn_at(f, a, j);
        if (t >= DEG2RAD(TURN_STOP_DEG) || (reverse && t >= DEG2RAD(REVERSE_TURN_STOP_DEG))) break;
        if (2 * (j + 1 - c) + 2 > AGV_MAX_PIECES) break;
        ++j;
    }
    a->run_first = c;
    a->run_last = j;
    a->piece_count = 0;
    float s = 0.0f;
    Vec3 from = npos(f, a, c);
    a->node_s[0] = 0.0f;
    for (int k = c + 1; k <= j; ++k) {
        Vec3 p = npos(f, a, k);
        if (k == j) {
            add_line(a, from, p, &s);
            a->node_s[k - c] = s;
            break;
        }
        Vec3 prev = npos(f, a, k - 1), next = npos(f, a, k + 1);
        Vec3 din = vec3_normalize(vec3_sub(p, prev)), dout = vec3_normalize(vec3_sub(next, p));
        float turn = fabsf(wrap_angle(heading_of(dout) - heading_of(din)));
        if (turn < DEG2RAD(MIN_FILLET_TURN_DEG)) {
            add_line(a, from, p, &s);
            a->node_s[k - c] = s;
            from = p;
            continue;
        }
        float cut = fillet_cut(vec3_distance(prev, p), vec3_distance(p, next), f->map.nodes[a->route[k]].max_cut);
        Bezier3 bz = agv_corner_fillet(p, din, dout, cut);
        add_line(a, from, bz.p[0], &s);
        AgvPiece *pc = &a->pieces[a->piece_count++];
        memset(pc, 0, sizeof(*pc));
        pc->curve = true;
        bezier_path_init(&pc->path, bz);
        pc->s0 = s;
        pc->length = pc->path.length;
        float kappa = agv_bezier_max_curvature(&bz);
        pc->vmax = kappa > 1e-6f ? sqrtf(AGV_LATERAL_ACCEL / kappa) : AGV_INF;
        a->node_s[k - c] = s + 0.5f * pc->length;
        s += pc->length;
        from = bz.p[3];
    }
    a->run_length = s;
    a->run_s = 0.0f;
    a->running = true;
    return true;
}

static void run_point(const Agv *a, float s, Vec3 *pos, Vec3 *tangent)
{
    const AgvPiece *pc = &a->pieces[a->piece_count - 1];
    for (int i = 0; i < a->piece_count; ++i)
        if (s <= a->pieces[i].s0 + a->pieces[i].length) { pc = &a->pieces[i]; break; }
    float u = clampf(s - pc->s0, 0.0f, pc->length);
    if (pc->curve) {
        *pos = bezier_path_point_at_distance(&pc->path, u);
        *tangent = bezier_path_tangent_at_distance(&pc->path, u);
    } else {
        *pos = vec3_lerp(pc->a, pc->b, u / pc->length);
        *tangent = vec3_sub(pc->b, pc->a);
    }
    pos->y = 0.0f;
}

/* Trapezoidal profile: accelerate to cruise, respect every curve limit ahead
 * (v^2 = v_c^2 + 2 a d) and stop at the end of the run. */
static float target_speed(const Agv *a, float cruise)
{
    float s = a->run_s;
    float v = minf(cruise, sqrtf(2.0f * AGV_DECEL * maxf(0.0f, a->run_length - s)));
    for (int i = 0; i < a->piece_count; ++i) {
        const AgvPiece *pc = &a->pieces[i];
        if (pc->vmax >= AGV_INF) continue;
        if (s >= pc->s0 && s <= pc->s0 + pc->length) v = minf(v, pc->vmax);
        else if (pc->s0 > s) v = minf(v, sqrtf(pc->vmax * pc->vmax + 2.0f * AGV_DECEL * (pc->s0 - s)));
    }
    return v;
}

/* ------------------------------------------------------------------ */
/* Load pools                                                           */
/* ------------------------------------------------------------------ */

#define CASTINGS_PER_LAYER 4
#define CASTING_GAP 0.012f /* between castings in a tote */

static int free_item(AgvLoadItem *items, int n)
{
    for (int i = 0; i < n; ++i)
        if (items[i].state == AGV_POOL_HIDDEN) return i;
    return -1;
}

static Mat4 item_pose(Vec3 floor_point, float bottom_y, float yaw)
{
    return mat4_multiply(transform_translation(floor_point.x, bottom_y, floor_point.z), transform_rotation_y(yaw));
}

static bool at_stand_node(const AgvFleet *f, const Agv *a)
{
    if (a->running || a->node < 0) return false;
    AgvNodeKind k = f->map.nodes[a->node].kind;
    return k == AGV_NODE_PALLET_PICK || k == AGV_NODE_FINISHED_DROP || k == AGV_NODE_RAW_DROP;
}

static void update_carried_pose(AgvFleet *f, Agv *a)
{
    if (a->load_item < 0) return;
    AgvLoadItem *it = a->load == AGV_LOAD_PALLET ? &f->pallets[a->load_item] : &f->bins[a->load_item];
    float y = deck_height(f, a);
    if (at_stand_node(f, a)) y = maxf(y, f->map.geom.stand_top);
    it->pose = item_pose(a->pos, y, a->heading + 0.5f * MATH_PI);
}

static void place_new_spot_pallet(AgvFleet *f)
{
    int p = free_item(f->pallets, AGV_PALLET_POOL);
    if (p < 0) {
        push_event(f, 2, "AGV: no empty pallet in the pool for the palletiser");
        return;
    }
    AgvLoadItem *it = &f->pallets[p];
    it->state = AGV_POOL_PALLETISER;
    it->cartons = 0;
    it->agv = -1;
    it->pose = item_pose(f->map.pallet_deck, f->map.pallet_deck.y - f->map.geom.pallet_size.y, 0.0f);
    f->spot_pallet = p;
    f->pallet_spot = AGV_SPOT_FILLING;
    f->pallet_assigned = false;
}

/* ------------------------------------------------------------------ */
/* Fleet life cycle                                                     */
/* ------------------------------------------------------------------ */

bool agv_fleet_reset(AgvFleet *f, const AgvRoadmap *map, const float initial_battery[AGV_COUNT])
{
    memset(f, 0, sizeof(*f));
    f->map = *map;
    for (int i = 0; i < AGV_MAX_NODES; ++i) f->node_owner[i] = f->node_target[i] = -1;
    for (int i = 0; i < AGV_MAX_LANES; ++i) f->segment_owner[i] = -1;
    f->spot_pallet = f->fg_stand_pallet = f->drop_bin = -1;
    for (int k = 0; k < AGV_FG_BUFFER_SLOTS; ++k) f->fg_buffer[k] = -1;
    f->active = map->node_count > 0;
    if (!f->active) return true;

    const AgvRoadmap *m = &f->map;
    f->n_pallet = f->n_finished = f->n_raw_pick = f->n_raw_drop = -1;
    for (int i = 0; i < m->node_count; ++i) {
        switch (m->nodes[i].kind) {
        case AGV_NODE_PALLET_PICK: f->n_pallet = i; break;
        case AGV_NODE_FINISHED_DROP: f->n_finished = i; break;
        case AGV_NODE_RAW_PICK: f->n_raw_pick = i; break;
        case AGV_NODE_RAW_DROP: f->n_raw_drop = i; break;
        case AGV_NODE_PARK: if (f->park_count < 4) f->n_park[f->park_count++] = i; break;
        case AGV_NODE_DOCK: if (f->dock_count < AGV_COUNT) f->n_dock[f->dock_count++] = i; break;
        default: break;
        }
    }
    if (f->n_pallet < 0 || f->n_finished < 0 || f->n_raw_pick < 0 || f->n_raw_drop < 0 || f->dock_count < AGV_COUNT) {
        fprintf(stderr, "[agv] roadmap needs PalletPick, FinishedDrop, RawPick, RawDrop and %d docks\n", AGV_COUNT);
        f->active = false;
        return false;
    }
    for (int i = 0; i < AGV_COUNT; ++i) {
        Agv *a = &f->agv[i];
        a->id = i;
        a->home_dock = f->n_dock[i];
        a->node = a->home_dock;
        a->pos = m->nodes[a->node].pos;
        /* Parked nose-in: facing away from the lane that leads into the dock. */
        for (int l = 0; l < m->lane_count; ++l)
            if (m->lanes[l].to == a->node) {
                a->heading = heading_of(vec3_sub(a->pos, m->nodes[m->lanes[l].from].pos));
                break;
            }
        a->battery = initial_battery[i];
        a->load_item = -1;
        a->state = AGV_ST_IDLE;
        f->node_owner[a->node] = i;
    }
    place_new_spot_pallet(f);
    return true;
}

void agv_pallet_full(AgvFleet *f, int cartons)
{
    if (!f->active) return;
    if (f->pallet_spot != AGV_SPOT_FILLING) {
        push_event(f, 2, "AGV: pallet reported full while the spot is not filling");
        return;
    }
    f->pallet_spot = AGV_SPOT_FULL;
    f->full_cartons = cartons;
    f->pallets[f->spot_pallet].cartons = cartons;
    push_event(f, 0, "AGV: full pallet (%d cartons) waiting at the palletiser", cartons);
}

AgvPalletSpot agv_pallet_spot(const AgvFleet *f) { return f->pallet_spot; }

void agv_request_raw_run(AgvFleet *f)
{
    if (!f->active) return;
    f->raw_requested++;
    if (f->raw_pending >= AGV_RAW_QUEUE_MAX) {
        f->raw_coalesced++;
        if (f->raw_coalesced == 1) push_event(f, 1, "AGV: raw run queue full (%d), later requests are merged", AGV_RAW_QUEUE_MAX);
        return;
    }
    f->raw_pending++;
}

void agv_manage_stand(AgvFleet *f, int castings_per_bin)
{
    if (!f->active) return;
    f->stand_managed = true;
    f->bin_castings = castings_per_bin;
    float heading = 0.0f;
    for (int l = 0; l < f->map.lane_count; ++l)
        if (f->map.lanes[l].to == f->n_raw_drop)
            heading = heading_of(vec3_sub(f->map.nodes[f->n_raw_drop].pos, f->map.nodes[f->map.lanes[l].from].pos));
    AgvLoadItem *it = &f->bins[0];
    it->state = AGV_POOL_STAND;
    it->castings = castings_per_bin;
    it->pose = item_pose(f->map.nodes[f->n_raw_drop].pos, f->map.geom.stand_top, heading + 0.5f * MATH_PI);
    f->drop_bin = 0;
}

void agv_set_raw_source_point(AgvFleet *f, Vec3 p)
{
    f->raw_source = p;
    f->raw_roll_on = true;
}

int agv_take_stand_bin(AgvFleet *f)
{
    int b = f->drop_bin;
    f->drop_bin = -1;
    return b;
}

void agv_free_bin(AgvFleet *f, int item) { f->bins[item].state = AGV_POOL_HIDDEN; }

/* 2 x 2 castings per layer; top layer has the highest indices. */
Mat4 agv_casting_pose(const AgvLoadItem *bin, int k, Vec3 size)
{
    float across = 0.5f * (size.z + CASTING_GAP) * ((k & 1) ? 1.0f : -1.0f);
    float along = 0.5f * (size.x + CASTING_GAP) * ((k & 2) ? 1.0f : -1.0f);
    float y = AGV_BIN_FLOOR + (float)(k / CASTINGS_PER_LAYER) * size.y;
    return mat4_multiply(bin->pose, mat4_multiply(transform_translation(across, y, along),
                                                 transform_rotation_y(0.5f * MATH_PI)));
}

void agv_set_raw_source(AgvFleet *f, bool gated, bool bin_ready)
{
    f->raw_gated = gated;
    f->raw_source_ready = bin_ready;
}

int agv_take_raw_pickups(AgvFleet *f)
{
    int n = f->raw_taken;
    f->raw_taken = 0;
    return n;
}

/* ------------------------------------------------------------------ */
/* Missions and dispatching                                             */
/* ------------------------------------------------------------------ */

typedef struct {
    int goal;
    AgvAction action;
    bool loaded;
} Leg;

static bool plan_mission(AgvFleet *f, Agv *a, AgvTask task, const Leg *legs, int n)
{
    int len = 1;
    a->route[0] = a->node;
    a->action[0] = AGV_ACT_NONE;
    int prev = a->node;
    for (int i = 0; i < n; ++i) {
        int tmp[AGV_MAX_ROUTE];
        int c = prev == legs[i].goal ? 1 : agv_astar(&f->map, prev, legs[i].goal, legs[i].loaded, tmp, AGV_MAX_ROUTE, NULL);
        if (c < 0 || len + c - 1 > AGV_MAX_ROUTE) {
            push_event(f, 2, "AGV%02d: no route from %s to %s", a->id + 1, f->map.nodes[prev].name,
                       f->map.nodes[legs[i].goal].name);
            return false;
        }
        if (prev == legs[i].goal) tmp[0] = prev;
        for (int k = 1; k < c; ++k) {
            a->route[len] = tmp[k];
            a->action[len] = AGV_ACT_NONE;
            len++;
        }
        a->action[len - 1] = legs[i].action;
        prev = legs[i].goal;
    }
    a->route_len = len;
    a->cursor = 0;
    a->task = task;
    a->reserved = false;
    a->action_done = false;
    a->running = a->pivoting = false;
    a->state = AGV_ST_WAIT_TRAFFIC;
    f->node_target[prev] = a->id;
    return true;
}

static bool idle(const Agv *a) { return a->task == AGV_TASK_NONE && !a->running && !a->pivoting; }
static bool available(const Agv *a) { return idle(a) && !a->charging && a->battery >= AGV_BATTERY_LOW; }

static bool node_free_for(const AgvFleet *f, int n, int id)
{
    return (f->node_owner[n] < 0 || f->node_owner[n] == id) && (f->node_target[n] < 0 || f->node_target[n] == id);
}

static int nearest_available(const AgvFleet *f, int goal)
{
    int best = -1;
    float best_cost = AGV_INF;
    for (int i = 0; i < AGV_COUNT; ++i) {
        const Agv *a = &f->agv[i];
        if (!available(a) || a->load != AGV_LOAD_NONE) continue;
        float c = agv_route_cost(f, a->node, goal, false);
        if (c >= 0.0f && c < best_cost) { best_cost = c; best = i; }
    }
    return best;
}

static int free_dock(const AgvFleet *f, const Agv *a)
{
    if (node_free_for(f, a->home_dock, a->id)) return a->home_dock;
    for (int k = 0; k < f->dock_count; ++k)
        if (node_free_for(f, f->n_dock[k], a->id)) return f->n_dock[k];
    return -1;
}

static bool at_rest_spot(const AgvFleet *f, const Agv *a)
{
    AgvNodeKind k = f->map.nodes[a->node].kind;
    return k == AGV_NODE_DOCK || k == AGV_NODE_PARK;
}

static void dispatch(AgvFleet *f)
{
    /* 1. Low batteries go to a dock first. */
    for (int i = 0; i < AGV_COUNT; ++i) {
        Agv *a = &f->agv[i];
        if (!idle(a) || a->charging || a->battery >= AGV_BATTERY_LOW) continue;
        if (f->map.nodes[a->node].kind == AGV_NODE_DOCK) {
            a->charging = true;
            push_event(f, 0, "AGV%02d battery %.0f %%: charging at %s", i + 1, a->battery * 100.0f, f->map.nodes[a->node].name);
            continue;
        }
        int d = free_dock(f, a);
        if (d < 0) continue;
        Leg leg = {d, AGV_ACT_NONE, a->load != AGV_LOAD_NONE};
        if (plan_mission(f, a, AGV_TASK_CHARGE, &leg, 1))
            push_event(f, 1, "AGV%02d battery %.0f %%: going to charge at %s", i + 1, a->battery * 100.0f,
                       f->map.nodes[d].name);
    }
    /* 2. Full pallet: needs the finished-goods stand to be free. */
    if (f->pallet_spot == AGV_SPOT_FULL && !f->pallet_assigned && f->fg_stand_pallet < 0 &&
        f->node_target[f->n_finished] < 0) {
        int i = nearest_available(f, f->n_pallet);
        if (i >= 0) {
            Leg legs[2] = {{f->n_pallet, AGV_ACT_LIFT_PALLET, false}, {f->n_finished, AGV_ACT_LOWER_PALLET, true}};
            if (plan_mission(f, &f->agv[i], AGV_TASK_PALLET, legs, 2)) {
                f->pallet_assigned = true;
                push_event(f, 0, "AGV%02d assigned: full pallet to finished goods", i + 1);
            }
        }
    }
    /* 3. Raw runs, one at a time to the single C1 drop stand. */
    if (f->raw_pending > 0 && f->node_target[f->n_raw_drop] < 0) {
        int i = nearest_available(f, f->n_raw_pick);
        if (i >= 0) {
            Leg legs[2] = {{f->n_raw_pick, AGV_ACT_LIFT_BIN, false}, {f->n_raw_drop, AGV_ACT_LOWER_BIN, true}};
            if (plan_mission(f, &f->agv[i], AGV_TASK_RAW, legs, 2)) f->raw_pending--;
        }
    }
    /* 4. Idle vehicles off a rest spot park: own dock, a park spot, any dock. */
    for (int i = 0; i < AGV_COUNT; ++i) {
        Agv *a = &f->agv[i];
        if (!available(a) || at_rest_spot(f, a)) continue;
        int goal = node_free_for(f, a->home_dock, i) ? a->home_dock : -1;
        for (int k = 0; goal < 0 && k < f->park_count; ++k)
            if (node_free_for(f, f->n_park[k], i)) goal = f->n_park[k];
        if (goal < 0) goal = free_dock(f, a);
        if (goal < 0) continue;
        Leg leg = {goal, AGV_ACT_NONE, a->load != AGV_LOAD_NONE};
        plan_mission(f, a, AGV_TASK_PARK, &leg, 1);
    }
}

static void finish_mission(AgvFleet *f, Agv *a)
{
    int goal = a->route[a->route_len - 1];
    if (f->node_target[goal] == a->id) f->node_target[goal] = -1;
    if (a->task == AGV_TASK_CHARGE) {
        a->charging = true;
        push_event(f, 0, "AGV%02d docked at %s: charging", a->id + 1, f->map.nodes[goal].name);
    }
    if (a->task == AGV_TASK_PALLET || a->task == AGV_TASK_RAW) a->tasks_done++;
    a->task = AGV_TASK_NONE;
    a->state = a->charging ? AGV_ST_CHARGING : AGV_ST_IDLE;
}

/* Starts or advances the action at the current node; returns true when it is complete. */
static bool do_action(AgvFleet *f, Agv *a, float dt)
{
    AgvAction act = a->action[a->cursor];
    if (act == AGV_ACT_NONE || a->action_done) return true;
    bool lifting = act == AGV_ACT_LIFT_PALLET || act == AGV_ACT_LIFT_BIN;
    if (a->timer == 0.0f) {
        if (act == AGV_ACT_LIFT_PALLET) {
            if (f->pallet_spot != AGV_SPOT_FULL || f->spot_pallet < 0) {
                push_event(f, 2, "AGV%02d at the palletiser but no full pallet is waiting", a->id + 1);
                a->action_done = true;
                return true;
            }
            AgvLoadItem *it = &f->pallets[f->spot_pallet];
            it->state = AGV_POOL_CARRIED;
            it->agv = a->id;
            a->load = AGV_LOAD_PALLET;
            a->load_item = f->spot_pallet;
            f->spot_pallet = -1;
            f->pallet_spot = AGV_SPOT_LIFTED;
        } else if (act == AGV_ACT_LIFT_BIN) {
            if (f->raw_gated && !f->raw_source_ready) {
                a->state = AGV_ST_WAIT_LOAD;
                return false;
            }
            int b = free_item(f->bins, AGV_BIN_POOL);
            if (b < 0) {
                push_event(f, 2, "AGV%02d: no free raw bin in the pool", a->id + 1);
                a->action_done = true;
                return true;
            }
            f->bins[b].state = AGV_POOL_CARRIED;
            f->bins[b].agv = a->id;
            f->bins[b].castings = f->bin_castings;
            a->load = AGV_LOAD_BIN;
            a->load_item = b;
            a->lift = 1.0f; /* the AS/RS lane rolls the bin onto the raised deck */
            f->raw_source_ready = false;
            f->raw_taken++;
        }
    }
    a->state = lifting ? AGV_ST_LIFT : AGV_ST_LOWER;
    a->timer += dt;
    float u = ease_smoothstep(clampf(a->timer / AGV_LIFT_TIME, 0.0f, 1.0f));
    if (act != AGV_ACT_LIFT_BIN) a->lift = lifting ? u : 1.0f - u;
    update_carried_pose(f, a);
    if (act == AGV_ACT_LIFT_BIN && f->raw_roll_on && a->load_item >= 0) {
        /* The tote rolls off the lane end and settles on the deck. */
        AgvLoadItem *it = &f->bins[a->load_item];
        Vec3 deck = mat4_get_translation(it->pose);
        float roll = ease_smootherstep(clampf(a->timer / AGV_ROLL_ON_TIME, 0.0f, 1.0f));
        Vec3 p = vec3_lerp(f->raw_source, deck, roll);
        it->pose = item_pose(p, p.y, a->heading + 0.5f * MATH_PI);
    }
    if (a->timer < (act == AGV_ACT_LIFT_BIN ? AGV_ROLL_ON_TIME : AGV_LIFT_TIME)) return false;

    a->battery -= AGV_DRAIN_PER_LIFT;
    a->timer = 0.0f;
    a->action_done = true;
    if (act == AGV_ACT_LOWER_PALLET) {
        AgvLoadItem *it = &f->pallets[a->load_item];
        it->state = AGV_POOL_STAND;
        it->placed_at = f->time;
        f->fg_stand_pallet = a->load_item;
        f->fg_timer = 0.0f;
        f->pallets_delivered++;
        push_event(f, 0, "AGV%02d delivered pallet %d to finished goods", a->id + 1, f->pallets_delivered);
        a->load = AGV_LOAD_NONE;
        a->load_item = -1;
    } else if (act == AGV_ACT_LOWER_BIN) {
        if (f->drop_bin >= 0) f->bins[f->drop_bin].state = AGV_POOL_HIDDEN; /* previous bin consumed */
        f->bins[a->load_item].state = AGV_POOL_STAND;
        f->drop_bin = a->load_item;
        f->raw_delivered++;
        a->load = AGV_LOAD_NONE;
        a->load_item = -1;
    }
    return true;
}

static void update_vehicle(AgvFleet *f, Agv *a, float dt)
{
    a->omega = 0.0f;
    a->field_hit = 0.0f;
    if (a->charging) {
        a->state = AGV_ST_CHARGING;
        a->battery = minf(1.0f, a->battery + AGV_CHARGE_RATE * dt);
        if (a->battery >= AGV_BATTERY_FULL) {
            a->charging = false;
            a->state = AGV_ST_IDLE;
            push_event(f, 0, "AGV%02d charged to %.0f %%", a->id + 1, a->battery * 100.0f);
        }
        a->speed = 0.0f;
        return;
    }
    a->battery = maxf(0.0f, a->battery - AGV_DRAIN_IDLE * dt);
    if (a->task == AGV_TASK_NONE) {
        a->state = AGV_ST_IDLE;
        a->speed = 0.0f;
        return;
    }
    if (!a->reserved) {
        if (!try_reserve(f, a)) {
            a->state = AGV_ST_WAIT_TRAFFIC;
            return;
        }
        a->reserved = true;
    }
    if (a->pivoting) {
        a->state = AGV_ST_PIVOT;
        float d = wrap_angle(a->pivot_target - a->heading), stepr = AGV_PIVOT_RATE * dt;
        if (fabsf(d) <= stepr) {
            a->heading = a->pivot_target;
            a->pivoting = false;
        } else {
            a->heading = wrap_angle(a->heading + (d > 0 ? stepr : -stepr));
            a->omega = d > 0 ? AGV_PIVOT_RATE : -AGV_PIVOT_RATE;
        }
        update_carried_pose(f, a);
        return;
    }
    if (!a->running) {
        if (!do_action(f, a, dt)) return;
        if (f->stand_managed && a->load == AGV_LOAD_BIN && a->node == f->n_raw_pick && f->drop_bin >= 0) {
            a->state = AGV_ST_WAIT_LOAD; /* the drop stand still holds a tote */
            return;
        }
        if (a->cursor >= a->route_len - 1) {
            finish_mission(f, a);
            return;
        }
        if (!begin_run(f, a)) return; /* pivot first; the finished action stays done */
        a->action_done = false;
    }

    float cruise = a->reverse ? AGV_REVERSE_SPEED : (a->load != AGV_LOAD_NONE ? AGV_LOADED_SPEED : AGV_CRUISE_SPEED);
    float target = target_speed(a, cruise);
    int field = scan(f, a);
    a->field_hit = (float)field;
    if (field == 2) target = 0.0f;
    else if (field == 1) target = minf(target, AGV_WARN_FACTOR * cruise);
    float v = fabsf(a->speed);
    v += clampf(target - v, -AGV_DECEL * dt, AGV_ACCEL * dt);
    v = maxf(0.0f, v);
    if (field < 2 && v < CREEP_SPEED) v = CREEP_SPEED;
    a->state = field == 2 ? AGV_ST_STOPPED : field == 1 ? AGV_ST_SLOW : AGV_ST_DRIVING;
    if (field == 2) v = 0.0f;

    float ds = minf(v * dt, a->run_length - a->run_s);
    a->run_s += ds;
    a->odometer += ds;
    f->distance_total += ds;
    a->battery = maxf(0.0f, a->battery - AGV_DRAIN_PER_METRE * ds);
    a->speed = a->reverse ? -v : v;

    Vec3 pos, tan;
    run_point(a, a->run_s, &pos, &tan);
    float h = heading_of(tan);
    if (a->reverse) h = wrap_angle(h + MATH_PI);
    a->omega = dt > 0.0f ? wrap_angle(h - a->heading) / dt : 0.0f;
    a->pos = pos;
    a->heading = h;

    /* Release resources behind the vehicle centre. */
    for (int k = a->cursor + 1; k <= a->run_last; ++k) {
        if (a->run_s + ARRIVE_EPS < a->node_s[k - a->run_first]) break;
        release_behind(f, a, k);
        a->node = a->route[k];
        a->cursor = k;
    }
    if (a->run_s >= a->run_length - ARRIVE_EPS) {
        a->running = false;
        a->speed = 0.0f;
        a->cursor = a->run_last;
        a->node = a->route[a->cursor];
        a->pos = f->map.nodes[a->node].pos;
    }
    update_carried_pose(f, a);
}

static void update_handoffs(AgvFleet *f, float dt)
{
    if (f->pallet_spot == AGV_SPOT_LIFTED && f->node_owner[f->n_pallet] < 0) {
        f->pallet_spot = AGV_SPOT_EMPTY;
        f->spot_timer = 0.0f;
    }
    if (f->pallet_spot == AGV_SPOT_EMPTY) {
        f->spot_timer += dt;
        if (f->spot_timer >= AGV_MAGAZINE_TIME && f->node_owner[f->n_pallet] < 0) place_new_spot_pallet(f);
    }
    if (f->fg_stand_pallet >= 0) {
        f->fg_timer += dt;
        if (f->fg_timer >= AGV_FG_TRANSFER_TIME && f->node_owner[f->n_finished] < 0 && f->map.fg_buffer_count > 0) {
            int slots = f->map.fg_buffer_count < AGV_FG_BUFFER_SLOTS ? f->map.fg_buffer_count : AGV_FG_BUFFER_SLOTS;
            if (f->fg_buffer[slots - 1] >= 0) { /* buffer full: the oldest leaves on a truck */
                f->pallets[f->fg_buffer[0]].state = AGV_POOL_HIDDEN;
                for (int k = 0; k + 1 < slots; ++k) f->fg_buffer[k] = f->fg_buffer[k + 1];
                f->fg_buffer[slots - 1] = -1;
            }
            int k = 0;
            while (f->fg_buffer[k] >= 0) ++k;
            f->fg_buffer[k] = f->fg_stand_pallet;
            for (int j = 0; j < slots; ++j) {
                if (f->fg_buffer[j] < 0) continue;
                AgvLoadItem *it = &f->pallets[f->fg_buffer[j]];
                it->state = AGV_POOL_BUFFER;
                it->slot = j;
                it->pose = item_pose(f->map.fg_buffer[j], 0.0f, 0.5f * MATH_PI);
            }
            f->fg_stand_pallet = -1;
        }
    }
}

void agv_step(AgvFleet *f, float dt)
{
    if (!f->active) return;
    f->time += dt;
    update_handoffs(f, dt);
    dispatch(f);
    for (int i = 0; i < AGV_COUNT; ++i) update_vehicle(f, &f->agv[i], dt);
}
