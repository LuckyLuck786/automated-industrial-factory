/*
 * overhead.c - overhead power-and-free conveyor and finishing booth.
 */
#include "overhead.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

#include "transformations.h"

#define BEZIER_CIRCLE_K 0.5523f   /* control arm of a cubic quarter circle, times R */
#define JOIN_TOLERANCE 1e-3f      /* segment end to next segment start, m */
#define PROJECT_SAMPLES 200       /* per segment, for overhead_project */
#define STOP_EPS 1e-4f            /* "at the stop" tolerance, m */
#define QUEUE_SLACK 0.05f         /* a follower within min gap + slack counts as queued */
#define MAX_RESOLVE_PASSES 8

static const char *STATION_NAMES[OVERHEAD_STATION_COUNT] = {"LOAD", "COAT", "UNLOAD"};

const char *overhead_station_name(OverheadStation st)
{
    return (st >= 0 && st < OVERHEAD_STATION_COUNT) ? STATION_NAMES[st] : "?";
}

/* ------------------------------------------------------------------ */
/* Path                                                                 */
/* ------------------------------------------------------------------ */

static Bezier3 straight(Vec3 a, Vec3 b)
{
    /* Control points at the thirds: B(t) is then linear in t, so t = s / L exactly. */
    return bezier_make(a, vec3_lerp(a, b, 1.0f / 3.0f), vec3_lerp(a, b, 2.0f / 3.0f), b);
}

static Bezier3 quarter_turn(Vec3 from, Vec3 dir_in, Vec3 to, Vec3 dir_out, float radius)
{
    float arm = BEZIER_CIRCLE_K * radius;
    return bezier_make(from, vec3_add(from, vec3_scale(dir_in, arm)), vec3_sub(to, vec3_scale(dir_out, arm)), to);
}

int overhead_rounded_loop(Bezier3 *out, float xw, float xe, float zn, float zs, float r, float y)
{
    /* GL: north is -Z. Clockwise from above: north on the west side, east on the north side. */
    Vec3 N = vec3(0, 0, -1), E = vec3(1, 0, 0), S = vec3(0, 0, 1), W = vec3(-1, 0, 0);
    Vec3 p[8] = {
        vec3(xw, y, zs - r), vec3(xw, y, zn + r), vec3(xw + r, y, zn), vec3(xe - r, y, zn),
        vec3(xe, y, zn + r), vec3(xe, y, zs - r), vec3(xe - r, y, zs), vec3(xw + r, y, zs),
    };
    out[0] = straight(p[0], p[1]);
    out[1] = quarter_turn(p[1], N, p[2], E, r);
    out[2] = straight(p[2], p[3]);
    out[3] = quarter_turn(p[3], E, p[4], S, r);
    out[4] = straight(p[4], p[5]);
    out[5] = quarter_turn(p[5], S, p[6], W, r);
    out[6] = straight(p[6], p[7]);
    out[7] = quarter_turn(p[7], W, p[0], N, r);
    return 8;
}

float overhead_wrap(const Overhead *o, float s)
{
    float w = fmodf(s, o->length);
    if (w < 0.0f) w += o->length;
    if (w >= o->length) w = 0.0f;
    return w;
}

static int segment_at(const Overhead *o, float s)
{
    int k = 0;
    while (k < o->segment_count - 1 && s >= o->seg_start[k + 1]) ++k;
    return k;
}

static Vec3 plan_point(const Overhead *o, float s)
{
    s = overhead_wrap(o, s);
    int k = segment_at(o, s);
    return bezier_path_point_at_distance(&o->path[k], s - o->seg_start[k]);
}

Vec3 overhead_direction(const Overhead *o, float s)
{
    s = overhead_wrap(o, s);
    int k = segment_at(o, s);
    Vec3 d = bezier_path_tangent_at_distance(&o->path[k], s - o->seg_start[k]);
    d.y = 0.0f;
    return vec3_normalize(d);
}

/* h(s): run height, smoothstep down to the bottom, flat, smoothstep back up. */
float overhead_height(const Overhead *o, float s)
{
    s = overhead_wrap(o, s);
    for (int d = 0; d < OVERHEAD_DROP_COUNT; ++d) {
        const OverheadDropProfile *p = &o->drop[d];
        float depth = o->run_height - p->bottom;
        if (s >= p->s_in && s < p->s_a) return o->run_height - depth * ease_smoothstep((s - p->s_in) / (p->s_a - p->s_in));
        if (s >= p->s_a && s <= p->s_b) return p->bottom;
        if (s > p->s_b && s <= p->s_out) return p->bottom + depth * ease_smoothstep((s - p->s_b) / (p->s_out - p->s_b));
    }
    return o->run_height;
}

Vec3 overhead_point(const Overhead *o, float s)
{
    Vec3 p = plan_point(o, s);
    p.y = overhead_height(o, s);
    return p;
}

float overhead_project(const Overhead *o, Vec3 p)
{
    float best_s = 0.0f, best_d = 1e30f;
    for (int k = 0; k < o->segment_count; ++k) {
        float len = o->path[k].length;
        for (int i = 0; i <= PROJECT_SAMPLES; ++i) {
            float ds = len * (float)i / (float)PROJECT_SAMPLES;
            Vec3 q = bezier_path_point_at_distance(&o->path[k], ds);
            float dx = q.x - p.x, dz = q.z - p.z;
            float d = dx * dx + dz * dz;
            if (d < best_d) { best_d = d; best_s = o->seg_start[k] + ds; }
        }
    }
    return overhead_wrap(o, best_s);
}

Mat4 overhead_carrier_transform(const Overhead *o, int i)
{
    float s = o->carrier[i].s;
    float yaw = transform_yaw_from_direction(overhead_direction(o, s));
    return mat4_multiply(transform_translation_v(overhead_point(o, s)), transform_rotation_y(yaw));
}

float overhead_gap(const Overhead *o, int i)
{
    int ahead = (i + 1) % o->carrier_count;
    return overhead_wrap(o, o->carrier[ahead].s - o->carrier[i].s);
}

/* ------------------------------------------------------------------ */
/* Init                                                                 */
/* ------------------------------------------------------------------ */

bool overhead_init(Overhead *o, const OverheadLayout *L)
{
    memset(o, 0, sizeof(*o));
    if (L->segment_count == 0) return true; /* layout without an overhead conveyor (test fixtures) */
    if (L->segment_count > OVERHEAD_MAX_SEGMENTS) {
        fprintf(stderr, "[overhead] %d segments, at most %d\n", L->segment_count, OVERHEAD_MAX_SEGMENTS);
        return false;
    }
    o->segment_count = L->segment_count;
    o->run_height = L->segment[0].p[0].y;
    for (int k = 0; k < o->segment_count; ++k) {
        const Bezier3 *b = &L->segment[k];
        const Bezier3 *next = &L->segment[(k + 1) % o->segment_count];
        if (vec3_distance(b->p[3], next->p[0]) > JOIN_TOLERANCE) {
            fprintf(stderr, "[overhead] segment %d does not join segment %d: the loop is not closed\n", k,
                    (k + 1) % o->segment_count);
            return false;
        }
        bezier_path_init(&o->path[k], *b);
        o->seg_start[k] = o->length;
        o->length += o->path[k].length;
    }
    o->seg_start[o->segment_count] = o->length;

    for (int d = 0; d < OVERHEAD_DROP_COUNT; ++d) {
        const OverheadDropMarkers *m = &L->drop[d];
        OverheadDropProfile *p = &o->drop[d];
        p->s_in = overhead_project(o, m->in);
        p->s_a = overhead_project(o, m->flat_a);
        p->s_b = overhead_project(o, m->flat_b);
        p->s_out = overhead_project(o, m->out);
        p->bottom = m->flat_a.y;
        if (!(p->s_in < p->s_a && p->s_a < p->s_b && p->s_b < p->s_out) || p->bottom >= o->run_height) {
            fprintf(stderr, "[overhead] drop section %d markers out of order (s %.2f %.2f %.2f %.2f, bottom %.2f)\n", d,
                    p->s_in, p->s_a, p->s_b, p->s_out, p->bottom);
            return false;
        }
    }
    if (o->drop[0].s_out >= o->drop[1].s_in && o->drop[1].s_out >= o->drop[0].s_in) {
        fprintf(stderr, "[overhead] drop sections overlap\n");
        return false;
    }
    o->stop_s[OVERHEAD_LOAD] = 0.5f * (o->drop[OVERHEAD_DROP_LOAD].s_a + o->drop[OVERHEAD_DROP_LOAD].s_b);
    o->stop_s[OVERHEAD_UNLOAD] = 0.5f * (o->drop[OVERHEAD_DROP_UNLOAD].s_a + o->drop[OVERHEAD_DROP_UNLOAD].s_b);
    o->stop_s[OVERHEAD_COAT] = overhead_project(o, L->coat_stop);
    o->booth_s_in = overhead_project(o, L->booth_in);
    o->booth_s_out = overhead_project(o, L->booth_out);
    if (!(o->booth_s_in < o->stop_s[OVERHEAD_COAT] && o->stop_s[OVERHEAD_COAT] < o->booth_s_out)) {
        fprintf(stderr, "[overhead] coat stop is not inside the spray zone\n");
        return false;
    }

    o->carrier_count = (int)floorf(o->length / OVERHEAD_CARRIER_PITCH);
    if (o->carrier_count < 2 || o->carrier_count > OVERHEAD_MAX_CARRIERS ||
        o->length / (float)o->carrier_count < OVERHEAD_MIN_GAP) {
        fprintf(stderr, "[overhead] loop of %.2f m gives %d carriers (allowed 2..%d)\n", o->length, o->carrier_count,
                OVERHEAD_MAX_CARRIERS);
        return false;
    }
    o->dog_count = o->carrier_count * OVERHEAD_DOGS_PER_CARRIER;
    o->dog_pitch = o->length / (float)o->dog_count;
    o->chain_speed = OVERHEAD_CHAIN_SPEED;
    for (int i = 0; i < o->carrier_count; ++i) {
        OverheadCarrier *c = &o->carrier[i];
        c->dog = i * OVERHEAD_DOGS_PER_CARRIER;
        c->s = overhead_wrap(o, (float)c->dog * o->dog_pitch);
        c->engaged = true;
        c->station = -1;
    }
    o->auto_feed = true;
    o->feed_timer = OVERHEAD_FEED_INTERVAL - 1.0f;
    o->enabled = true;
    return true;
}

/* ------------------------------------------------------------------ */
/* Stands and stations                                                  */
/* ------------------------------------------------------------------ */

bool overhead_load_station_free(const Overhead *o) { return o->enabled && !o->load_stand; }

bool overhead_load_frame(Overhead *o)
{
    if (!overhead_load_station_free(o)) return false;
    o->load_stand = true;
    o->counters.fed++;
    return true;
}

static bool needs(const OverheadCarrier *c, int st)
{
    switch (st) {
    case OVERHEAD_LOAD: return !c->frame;
    case OVERHEAD_COAT: return c->frame && !c->coated;
    default: return c->frame && c->coated;
    }
}

static void release(OverheadCarrier *c)
{
    c->station = -1;
    c->timer = 0.0f;
}

static void update_stations(Overhead *o, float dt)
{
    for (int i = 0; i < o->carrier_count; ++i) {
        OverheadCarrier *c = &o->carrier[i];
        switch (c->station) {
        case OVERHEAD_LOAD:
            if (!o->load_stand) { c->timer = 0.0f; break; }
            c->timer += dt;
            if (c->timer >= OVERHEAD_LOAD_TIME) {
                o->load_stand = false;
                c->frame = true;
                c->coat = 0.0f;
                c->coated = false;
                o->counters.loaded++;
                release(c);
            }
            break;
        case OVERHEAD_COAT:
            c->timer += dt;
            if (c->coat >= 1.0f && c->timer >= OVERHEAD_COAT_MIN_DWELL) {
                c->coated = true;
                o->counters.coated++;
                release(c);
            }
            break;
        case OVERHEAD_UNLOAD:
            if (o->unload_stand) { c->timer = 0.0f; break; }
            c->timer += dt;
            if (c->timer >= OVERHEAD_UNLOAD_TIME) {
                o->unload_stand = true;
                o->transfer_timer = 0.0f;
                c->frame = false;
                c->coat = 0.0f;
                c->coated = false;
                o->counters.unloaded++;
                release(c);
            }
            break;
        default: break;
        }
    }

    if (o->auto_feed) {
        o->feed_timer += dt;
        if (o->feed_timer >= OVERHEAD_FEED_INTERVAL && overhead_load_frame(o)) o->feed_timer = 0.0f;
    }
    if (o->rack_timer > 0.0f) {
        o->rack_timer -= dt;
        if (o->rack_timer <= 0.0f) {
            o->rack_timer = 0.0f;
            o->counters.shipped += o->rack_count;
            o->rack_count = 0;
        }
    }
    if (o->unload_stand) {
        o->transfer_timer += dt;
        if (o->transfer_timer >= OVERHEAD_TRANSFER_TIME && o->rack_count < OVERHEAD_RACK_SLOTS && o->rack_timer <= 0.0f) {
            o->unload_stand = false;
            o->rack_count++;
            if (o->rack_count == OVERHEAD_RACK_SLOTS) o->rack_timer = OVERHEAD_RACK_EXCHANGE_TIME;
        }
    }
}

/* ------------------------------------------------------------------ */
/* Power and free motion                                                */
/* ------------------------------------------------------------------ */

static void update_motion(Overhead *o, float dt)
{
    int n = o->carrier_count;
    float adv = o->chain_speed * dt;
    float c0 = o->chain_pos;
    float c1 = overhead_wrap(o, c0 + adv);
    float want[OVERHEAD_MAX_CARRIERS], a[OVERHEAD_MAX_CARRIERS];

    /* 1. Desired advance of each carrier on its own. */
    for (int i = 0; i < n; ++i) {
        const OverheadCarrier *c = &o->carrier[i];
        float d = 0.0f;
        if (c->station >= 0) d = 0.0f;
        else if (c->engaged) d = adv;
        else {
            /* The next dog is phi behind the carrier; it arrives once the chain has moved phi. */
            float phi = fmodf(c->s - c0, o->dog_pitch);
            if (phi < 0.0f) phi += o->dog_pitch;
            d = (phi <= adv) ? adv - phi : 0.0f;
        }
        for (int st = 0; st < OVERHEAD_STATION_COUNT && d > 0.0f; ++st) {
            if (!needs(c, st)) continue;
            float ds = overhead_wrap(o, o->stop_s[st] - c->s);
            if (ds <= d) d = ds;
        }
        want[i] = d;
    }

    /* 2. Accumulation: a_i = min(want_i, a_ahead + gap_i - min_gap). The carrier with the
     *    smallest wish is never limited, so start there and go backwards round the loop.
     *    A free carrier that cannot take its whole dog move stays put (it does not engage). */
    int root = 0;
    for (int i = 1; i < n; ++i)
        if (want[i] < want[root]) root = i;
    for (int i = 0; i < n; ++i) a[i] = want[i];
    bool changed = true;
    for (int pass = 0; pass < MAX_RESOLVE_PASSES && changed; ++pass) {
        changed = false;
        for (int k = 1; k <= n; ++k) {
            int i = ((root - k) % n + n) % n;
            int ahead = (i + 1) % n;
            const OverheadCarrier *c = &o->carrier[i];
            float lim = a[ahead] + overhead_gap(o, i) - OVERHEAD_MIN_GAP;
            float ai = a[i] < lim ? a[i] : lim;
            if (ai < 0.0f) ai = 0.0f;
            if (!c->engaged && c->station < 0 && ai < want[i]) ai = 0.0f;
            if (ai != a[i]) { a[i] = ai; changed = true; }
        }
    }
    if (changed) {
        /* Did not settle: hold everything this step (always safe, gaps unchanged). */
        fprintf(stderr, "[overhead] accumulation did not settle at chain %.3f; holding all carriers\n", c0);
        for (int i = 0; i < n; ++i) a[i] = 0.0f;
    }

    /* 3. Move, engage, disengage, arrive. */
    for (int i = 0; i < n; ++i) {
        OverheadCarrier *c = &o->carrier[i];
        bool was_free = !c->engaged;
        c->s = overhead_wrap(o, c->s + a[i]);
        if (c->engaged) {
            if (a[i] < adv) c->engaged = false; /* knocked off its dog: stopped */
            else c->s = overhead_wrap(o, c1 + (float)c->dog * o->dog_pitch);
        } else if (was_free && c->station < 0 && a[i] > 0.0f) {
            float on_dog = overhead_wrap(o, c->s - c1) / o->dog_pitch;
            int dog = (int)lroundf(on_dog) % o->dog_count;
            if (fabsf(on_dog - roundf(on_dog)) * o->dog_pitch < STOP_EPS * 10.0f) {
                c->engaged = true;
                c->dog = dog;
                c->s = overhead_wrap(o, c1 + (float)dog * o->dog_pitch);
            }
        }
        if (c->station < 0) {
            for (int st = 0; st < OVERHEAD_STATION_COUNT; ++st) {
                float ds = overhead_wrap(o, o->stop_s[st] - c->s);
                if (needs(c, st) && (ds < STOP_EPS || ds > o->length - STOP_EPS)) {
                    c->s = o->stop_s[st];
                    c->station = st;
                    c->timer = 0.0f;
                    c->engaged = false;
                }
            }
        }
    }
    o->chain_pos = c1;
}

static void update_coating(Overhead *o, float dt)
{
    for (int i = 0; i < o->carrier_count; ++i) {
        OverheadCarrier *c = &o->carrier[i];
        if (!c->frame || c->coated || c->s < o->booth_s_in || c->s > o->booth_s_out) continue;
        c->coat += dt / OVERHEAD_COAT_TIME;
        if (c->coat > 1.0f) c->coat = 1.0f;
    }
}

void overhead_step(Overhead *o, float dt)
{
    if (!o->enabled) return;
    update_stations(o, dt);
    update_motion(o, dt);
    update_coating(o, dt);
}

/* ------------------------------------------------------------------ */
/* Reporting                                                            */
/* ------------------------------------------------------------------ */

int overhead_loaded_count(const Overhead *o)
{
    int k = 0;
    for (int i = 0; i < o->carrier_count; ++i) k += o->carrier[i].frame ? 1 : 0;
    return k;
}

int overhead_queue(const Overhead *o, OverheadStation st)
{
    int n = o->carrier_count;
    for (int i = 0; i < n; ++i) {
        if (o->carrier[i].station != (int)st) continue;
        int q = 1;
        for (int k = 1; k < n; ++k) {
            int j = ((i - k) % n + n) % n;
            const OverheadCarrier *c = &o->carrier[j];
            if (c->engaged || c->station >= 0 || overhead_gap(o, j) > OVERHEAD_MIN_GAP + QUEUE_SLACK) break;
            q++;
        }
        return q;
    }
    return 0;
}

int overhead_frames_in_system(const Overhead *o)
{
    return (o->load_stand ? 1 : 0) + (o->unload_stand ? 1 : 0) + overhead_loaded_count(o) + o->rack_count;
}
