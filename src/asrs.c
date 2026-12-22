/*
 * asrs.c - stacker crane motion, slot management and P&D lanes of the AS/RS.
 *
 * Crane coordinates: travel = world x of the mast, lift = world height of the
 * fork surface (the bottom of a carried bin), fork = extension towards the
 * north row (positive) or the south row (negative), measured from the aisle
 * centre.
 */
#include "asrs.h"

#include <math.h>
#include <string.h>

/* Initial inventory pattern: slot k is filled when (k * A + B) mod N is below
 * the initial stock; A and the FIFO multiplier are coprime with N, so both
 * maps are permutations and the pattern is deterministic. */
#define FILL_MULTIPLIER 53
#define FILL_OFFSET 11
#define AGE_MULTIPLIER 29
#define AGE_OFFSET 5
#define AGE_STEP_SECONDS 10.0
#define FIRST_BIN_ID 1
#define LANE_CREEP 0.02f /* m/s at the very end of a lane move */

static const char *PHASE_NAMES[] = {"IDLE", "TRAVEL", "WAIT LANE", "FORKS OUT", "LIFT", "FORKS IN"};
static const char *CYCLE_NAMES[] = {"none", "single store", "single retrieve", "dual command"};

const char *asrs_phase_name(AsrsPhase p) { return PHASE_NAMES[p]; }
const char *asrs_cycle_name(AsrsCycleType c) { return CYCLE_NAMES[c]; }

/* ------------------------------------------------------------------ */
/* Trapezoidal velocity profile                                         */
/* ------------------------------------------------------------------ */

/* Accelerate at amax to vmax, cruise, decelerate. If D < vmax^2 / amax the
 * peak vmax is never reached: triangular profile with vp = sqrt(D amax). */
float asrs_profile_time(float d, float vmax, float amax)
{
    if (d <= 0.0f) return 0.0f;
    if (d <= vmax * vmax / amax) return 2.0f * sqrtf(d / amax);
    return d / vmax + vmax / amax;
}

static float peak_velocity(float d, float vmax, float amax)
{
    return d <= vmax * vmax / amax ? sqrtf(d * amax) : vmax;
}

float asrs_profile_distance(float t, float d, float vmax, float amax)
{
    float total = asrs_profile_time(d, vmax, amax);
    if (t <= 0.0f || d <= 0.0f) return 0.0f;
    if (t >= total) return d;
    float vp = peak_velocity(d, vmax, amax);
    float ta = vp / amax;
    if (t < ta) return 0.5f * amax * t * t;
    if (t < total - ta) return 0.5f * vp * ta + vp * (t - ta);
    float r = total - t;
    return d - 0.5f * amax * r * r;
}

float asrs_profile_velocity(float t, float d, float vmax, float amax)
{
    float total = asrs_profile_time(d, vmax, amax);
    if (t <= 0.0f || t >= total) return 0.0f;
    float vp = peak_velocity(d, vmax, amax);
    float ta = vp / amax;
    if (t < ta) return amax * t;
    if (t < total - ta) return vp;
    return amax * (total - t);
}

/* Integral of asrs_profile_distance from 0 to t. */
static double profile_integral(double t, double d, float vmax, float amax)
{
    double total = asrs_profile_time((float)d, vmax, amax);
    if (t <= 0.0) return 0.0;
    double vp = peak_velocity((float)d, vmax, amax), ta = vp / amax, area = 0.0;
    double t1 = fmin(t, ta);
    area += amax * t1 * t1 * t1 / 6.0;
    if (t > ta) {
        double c = fmin(t, total - ta) - ta;
        area += 0.5 * vp * ta * c + 0.5 * vp * c * c;
    }
    if (t > total - ta) {
        double r0 = ta, r1 = fmax(total - t, 0.0);
        area += d * (r0 - r1) - amax * (r0 * r0 * r0 - r1 * r1 * r1) / 6.0;
    }
    if (t > total) area += d * (t - total);
    return area;
}

float asrs_scurve_time(float d, float vmax, float amax)
{
    return d > 0.0f ? asrs_profile_time(d, vmax, amax) + ASRS_JERK_TIME : 0.0f;
}

float asrs_scurve_distance(float t, float d, float vmax, float amax)
{
    if (t <= 0.0f || d <= 0.0f) return 0.0f;
    if (t >= asrs_scurve_time(d, vmax, amax)) return d;
    return (float)((profile_integral(t, d, vmax, amax) - profile_integral((double)t - ASRS_JERK_TIME, d, vmax, amax)) /
                   ASRS_JERK_TIME);
}

static void axis_move(AsrsAxis *ax, float target)
{
    ax->from = ax->pos;
    ax->to = target;
    ax->t = 0.0f;
    ax->duration = asrs_scurve_time(fabsf(target - ax->pos), ax->vmax, ax->amax);
    ax->moving = ax->duration > 0.0f;
    if (!ax->moving) ax->pos = target;
}

static void axis_step(AsrsAxis *ax, float dt)
{
    if (!ax->moving) return;
    ax->t += dt;
    float d = fabsf(ax->to - ax->from);
    float s = asrs_scurve_distance(ax->t, d, ax->vmax, ax->amax);
    ax->pos = ax->from + (ax->to >= ax->from ? s : -s);
    if (ax->t >= ax->duration) {
        ax->pos = ax->to;
        ax->moving = false;
    }
}

/* ------------------------------------------------------------------ */
/* Geometry helpers                                                     */
/* ------------------------------------------------------------------ */

int asrs_slot_index(int side, int bay, int level) { return (side * ASRS_BAYS + bay) * ASRS_LEVELS + level; }

static float fork_target(const Asrs *a, Vec3 p) { return a->layout.home.z - p.z; }

static AsrsStop make_stop(const Asrs *a, AsrsOp op, AsrsPlace place, int slot)
{
    const AsrsLayout *L = &a->layout;
    Vec3 p = place == ASRS_AT_SLOT ? L->slot[slot] : place == ASRS_AT_IN_LANE ? L->in_pick : L->out_drop;
    AsrsStop st = {op, place, slot, p.x, p.y, fork_target(a, p)};
    return st;
}

static float approach_height(const AsrsStop *st)
{
    return st->op == ASRS_OP_PICK ? st->seat - ASRS_FORK_CLEARANCE : st->seat + ASRS_FORK_CLEARANCE;
}

static float leave_height(const AsrsStop *st)
{
    return st->op == ASRS_OP_PICK ? st->seat + ASRS_FORK_CLEARANCE : st->seat - ASRS_FORK_CLEARANCE;
}

static float travel_time(float x0, float z0, float x1, float z1)
{
    return fmaxf(asrs_scurve_time(fabsf(x1 - x0), ASRS_TRAVEL_VMAX, ASRS_TRAVEL_AMAX),
                 asrs_scurve_time(fabsf(z1 - z0), ASRS_LIFT_VMAX, ASRS_LIFT_AMAX));
}

/* Cycle time: per stop, t = max(tx, tz) + 2 t_fork + t_lift-stroke. */
static float stops_time(const AsrsStop *stops, int n, float x, float z)
{
    float t = 0.0f;
    float tf_stroke = asrs_scurve_time(2.0f * ASRS_FORK_CLEARANCE, ASRS_LIFT_VMAX, ASRS_LIFT_AMAX);
    for (int i = 0; i < n; ++i) {
        const AsrsStop *st = &stops[i];
        t += travel_time(x, z, st->x, approach_height(st));
        t += 2.0f * asrs_scurve_time(fabsf(st->fork), ASRS_FORK_VMAX, ASRS_FORK_AMAX) + tf_stroke;
        x = st->x;
        z = leave_height(st);
    }
    return t;
}

float asrs_predicted_cycle_time(const Asrs *a)
{
    return stops_time(a->stops, a->stop_count, a->start_x, a->start_z);
}

Vec3 asrs_lane_point(const AsrsLane *lane, int k, Vec3 start, Vec3 end)
{
    float t = lane->length > 0.0f ? lane->s[k] / lane->length : 0.0f;
    return vec3_lerp(start, end, t);
}

/* ------------------------------------------------------------------ */
/* Inventory                                                            */
/* ------------------------------------------------------------------ */

int asrs_stock(const Asrs *a)
{
    int n = 0;
    for (int i = 0; i < ASRS_SLOT_COUNT; ++i) n += a->slots[i].bin >= 0;
    return n;
}

int asrs_bins_in_system(const Asrs *a)
{
    return asrs_stock(a) + a->out_lane.count + a->in_lane.count + (a->held_bin >= 0);
}

float asrs_average_cycle_time(const Asrs *a) { return a->cycles > 0 ? (float)(a->cycle_time_sum / a->cycles) : 0.0f; }

int asrs_storage_slot(const Asrs *a, float from_x, float from_z)
{
    int best = -1;
    float best_t = 0.0f;
    for (int i = 0; i < ASRS_SLOT_COUNT; ++i) {
        if (a->slots[i].bin >= 0 || a->slots[i].reserved) continue;
        Vec3 p = a->layout.slot[i];
        float t = travel_time(from_x, from_z, p.x, p.y + ASRS_FORK_CLEARANCE);
        if (best < 0 || t < best_t - ASRS_POSITION_TOLERANCE) { best = i; best_t = t; }
    }
    return best;
}

int asrs_retrieval_slot(const Asrs *a)
{
    int best = -1;
    for (int i = 0; i < ASRS_SLOT_COUNT; ++i) {
        const AsrsSlot *s = &a->slots[i];
        if (s->bin < 0 || s->reserved) continue;
        if (best < 0 || s->stored_at < a->slots[best].stored_at) best = i;
    }
    return best;
}

static void lane_push(AsrsLane *l, int bin)
{
    l->s[l->count] = 0.0f;
    l->v[l->count] = 0.0f;
    l->bin[l->count] = bin;
    l->count++;
}

static int lane_pop_front(AsrsLane *l)
{
    int bin = l->bin[0];
    for (int i = 1; i < l->count; ++i) {
        l->s[i - 1] = l->s[i];
        l->v[i - 1] = l->v[i];
        l->bin[i - 1] = l->bin[i];
    }
    l->count--;
    return bin;
}

static bool lane_entry_clear(const AsrsLane *l)
{
    return l->count < ASRS_LANE_CAPACITY && (l->count == 0 || l->s[l->count - 1] >= ASRS_BIN_PITCH);
}

static bool lane_front_ready(const AsrsLane *l) { return l->count > 0 && l->s[0] >= l->length; }

static void lane_step(AsrsLane *l, float dt)
{
    for (int i = 0; i < l->count; ++i) {
        float limit = i == 0 ? l->length : l->s[i - 1] - ASRS_BIN_PITCH;
        float room = limit - l->s[i];
        if (room <= 0.0f) { l->v[i] = 0.0f; continue; }
        /* Accelerate to lane speed; brake along v = sqrt(2 a room), never slower than a creep. */
        float brake = fmaxf(LANE_CREEP, sqrtf(2.0f * ASRS_LANE_ACCEL * room));
        l->v[i] = fminf(fminf(l->v[i] + ASRS_LANE_ACCEL * dt, ASRS_LANE_SPEED), brake);
        l->s[i] = fminf(l->s[i] + l->v[i] * dt, limit);
    }
}

/* ------------------------------------------------------------------ */
/* Life cycle                                                           */
/* ------------------------------------------------------------------ */

void asrs_init(Asrs *a, const AsrsLayout *layout)
{
    memset(a, 0, sizeof(*a));
    a->layout = *layout;
    a->held_bin = -1;
    a->next_bin_id = FIRST_BIN_ID;
    for (int i = 0; i < ASRS_SLOT_COUNT; ++i) a->slots[i].bin = -1;
    if (!layout->present) return;

    const float vmax[ASRS_AXIS_COUNT] = {ASRS_TRAVEL_VMAX, ASRS_LIFT_VMAX, ASRS_FORK_VMAX};
    const float amax[ASRS_AXIS_COUNT] = {ASRS_TRAVEL_AMAX, ASRS_LIFT_AMAX, ASRS_FORK_AMAX};
    const float home[ASRS_AXIS_COUNT] = {layout->home.x, layout->home.y, 0.0f};
    for (int k = 0; k < ASRS_AXIS_COUNT; ++k) {
        a->axis[k].vmax = vmax[k];
        a->axis[k].amax = amax[k];
        a->axis[k].pos = home[k];
    }
    a->out_lane.length = vec3_length(vec3_sub(layout->out_end, layout->out_drop));
    a->in_lane.length = vec3_length(vec3_sub(layout->in_pick, layout->in_entry));

    for (int i = 0; i < ASRS_SLOT_COUNT; ++i) {
        if ((i * FILL_MULTIPLIER + FILL_OFFSET) % ASRS_SLOT_COUNT >= ASRS_INITIAL_STOCK) continue;
        a->slots[i].bin = a->next_bin_id++;
        a->slots[i].stored_at = -AGE_STEP_SECONDS * (double)(1 + (i * AGE_MULTIPLIER + AGE_OFFSET) % ASRS_SLOT_COUNT);
        a->initial_bins++;
    }
}

void asrs_request_retrieval(Asrs *a)
{
    if (!a->layout.present) return;
    a->pending_retrievals++;
    a->requests++;
}

bool asrs_bin_ready(const Asrs *a) { return a->layout.present && lane_front_ready(&a->out_lane); }

bool asrs_take_bin(Asrs *a)
{
    if (!asrs_bin_ready(a)) return false;
    lane_pop_front(&a->out_lane);
    a->out_wait = 0.0f;
    a->taken++;
    return true;
}

/* ------------------------------------------------------------------ */
/* Crane sequencing                                                     */
/* ------------------------------------------------------------------ */

static void begin_stop(Asrs *a)
{
    const AsrsStop *st = &a->stops[a->stop_index];
    a->phase = ASRS_TRAVEL;
    axis_move(&a->axis[ASRS_AXIS_TRAVEL], st->x);
    axis_move(&a->axis[ASRS_AXIS_LIFT], approach_height(st));
}

static void plan_cycle(Asrs *a)
{
    const AsrsLayout *L = &a->layout;
    bool in_ready = lane_front_ready(&a->in_lane);
    int ret = (a->pending_retrievals > 0 && a->out_lane.count < ASRS_LANE_CAPACITY) ? asrs_retrieval_slot(a) : -1;
    bool backlog = a->pending_retrievals >= ASRS_BACKLOG_LIMIT && ret >= 0;
    int sto = in_ready && !backlog ? asrs_storage_slot(a, L->in_pick.x, L->in_pick.y + ASRS_FORK_CLEARANCE) : -1;
    a->stop_count = 0;
    if (sto >= 0) {
        a->stops[a->stop_count++] = make_stop(a, ASRS_OP_PICK, ASRS_AT_IN_LANE, -1);
        a->stops[a->stop_count++] = make_stop(a, ASRS_OP_DEPOSIT, ASRS_AT_SLOT, sto);
        a->slots[sto].reserved = true;
    }
    if (ret >= 0) {
        a->stops[a->stop_count++] = make_stop(a, ASRS_OP_PICK, ASRS_AT_SLOT, ret);
        a->stops[a->stop_count++] = make_stop(a, ASRS_OP_DEPOSIT, ASRS_AT_OUT_LANE, -1);
        a->slots[ret].reserved = true;
        a->pending_retrievals--;
    }
    if (a->stop_count == 0) return;
    a->cycle = (sto >= 0 && ret >= 0) ? ASRS_CYCLE_DUAL : sto >= 0 ? ASRS_CYCLE_STORE : ASRS_CYCLE_RETRIEVE;
    a->stop_index = 0;
    a->cycle_start = a->time;
    a->start_x = a->axis[ASRS_AXIS_TRAVEL].pos;
    a->start_z = a->axis[ASRS_AXIS_LIFT].pos;
    begin_stop(a);
}

/* The bin changes hands when the fork surface crosses the seat height. */
static void transfer(Asrs *a, const AsrsStop *st)
{
    float z = a->axis[ASRS_AXIS_LIFT].pos;
    if (st->op == ASRS_OP_PICK && a->held_bin < 0 && z >= st->seat) {
        if (st->place == ASRS_AT_SLOT) {
            a->held_bin = a->slots[st->slot].bin;
            a->slots[st->slot].bin = -1;
            a->slots[st->slot].reserved = false;
        } else {
            a->held_bin = lane_pop_front(&a->in_lane);
        }
    } else if (st->op == ASRS_OP_DEPOSIT && a->held_bin >= 0 && z <= st->seat) {
        if (st->place == ASRS_AT_SLOT) {
            a->slots[st->slot].bin = a->held_bin;
            a->slots[st->slot].stored_at = a->time;
            a->slots[st->slot].reserved = false;
        } else {
            lane_push(&a->out_lane, a->held_bin);
        }
        a->held_bin = -1;
    }
}

static void finish_cycle(Asrs *a)
{
    float t = (float)(a->time - a->cycle_start);
    a->cycles++;
    a->cycles_by_type[a->cycle]++;
    a->cycle_time_sum += t;
    a->last_cycle_time = t;
    a->cycle = ASRS_CYCLE_NONE;
    a->phase = ASRS_IDLE;
}

static void update_crane(Asrs *a, float dt)
{
    for (int k = 0; k < ASRS_AXIS_COUNT; ++k) axis_step(&a->axis[k], dt);
    if (a->phase == ASRS_IDLE) {
        plan_cycle(a);
        return;
    }
    const AsrsStop *st = &a->stops[a->stop_index];
    AsrsAxis *travel = &a->axis[ASRS_AXIS_TRAVEL], *lift = &a->axis[ASRS_AXIS_LIFT], *fork = &a->axis[ASRS_AXIS_FORK];
    switch (a->phase) {
    case ASRS_TRAVEL:
        if (travel->moving || lift->moving) break;
        a->phase = ASRS_WAIT_LANE;
        /* fall through */
    case ASRS_WAIT_LANE:
        if (st->place == ASRS_AT_OUT_LANE && !lane_entry_clear(&a->out_lane)) break;
        /* Interlock: forks move only with travel and lift in position. */
        if (fabsf(travel->pos - st->x) > ASRS_POSITION_TOLERANCE ||
            fabsf(lift->pos - approach_height(st)) > ASRS_POSITION_TOLERANCE) break;
        a->phase = ASRS_EXTEND;
        axis_move(fork, st->fork);
        break;
    case ASRS_EXTEND:
        if (fork->moving) break;
        a->phase = ASRS_LIFT;
        axis_move(lift, leave_height(st));
        break;
    case ASRS_LIFT:
        transfer(a, st);
        if (lift->moving) break;
        a->phase = ASRS_RETRACT;
        axis_move(fork, 0.0f);
        break;
    case ASRS_RETRACT:
        if (fork->moving) break;
        if (++a->stop_index < a->stop_count) begin_stop(a);
        else finish_cycle(a);
        break;
    default: break;
    }
}

static int stock_position(const Asrs *a)
{
    bool storing = a->cycle == ASRS_CYCLE_STORE || a->cycle == ASRS_CYCLE_DUAL;
    bool store_done = storing && a->stop_index > 1;
    return asrs_stock(a) + a->in_lane.count + (storing && !store_done && a->held_bin >= 0 ? 1 : 0);
}

static void update_replenishment(Asrs *a, float dt)
{
    int stock = stock_position(a);
    if (stock <= ASRS_REORDER_POINT) a->replenishing = true;
    if (stock >= ASRS_ORDER_UP_TO) a->replenishing = false;
    if (!a->replenishing) {
        a->inbound_timer = 0.0f;
        return;
    }
    a->inbound_timer += dt;
    if (a->inbound_timer >= ASRS_INBOUND_INTERVAL && lane_entry_clear(&a->in_lane)) {
        lane_push(&a->in_lane, a->next_bin_id++);
        a->arrived++;
        a->inbound_timer = 0.0f;
    }
}

void asrs_step(Asrs *a, float dt)
{
    if (!a->layout.present) return;
    a->time += dt;
    lane_step(&a->out_lane, dt);
    lane_step(&a->in_lane, dt);
    update_replenishment(a, dt);
    update_crane(a, dt);

    /* Standalone: clear an outbound bin nobody collects. */
    if (!a->external_pickup && lane_front_ready(&a->out_lane)) {
        a->out_wait += dt;
        if (a->out_wait >= ASRS_PICKUP_TIMEOUT) {
            lane_pop_front(&a->out_lane);
            a->expired++;
            a->out_wait = 0.0f;
        }
    } else {
        a->out_wait = 0.0f;
    }
}
