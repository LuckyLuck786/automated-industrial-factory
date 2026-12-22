#ifndef FACTORY_ASRS_H
#define FACTORY_ASRS_H

/*
 * Automated storage and retrieval system (AS/RS): one stacker crane in an
 * aisle between two single-deep rack rows of tote bins, with an outbound and
 * an inbound pick-up/drop (P&D) roller lane through the south row.
 *
 * Motion: three independent axes (travel along the aisle, lift, telescopic
 * forks), each with a trapezoidal velocity profile (triangular when the move
 * is too short to reach the maximum velocity). Travel and lift run at the same
 * time; the forks extend only when both are in position.
 *
 * Warehouse management: slot table, closest-open-slot storage (by crane
 * travel time), FIFO retrieval (oldest storage time), single and dual-command
 * cycles, (s, S) replenishment with periodic inbound bins.
 *
 * No OpenGL. Deterministic: fixed step, no random numbers. World coordinates
 * are OpenGL (x east, y up, z south).
 */

#include <stdbool.h>

#include "matrix.h"

#define ASRS_SIDES 2  /* 0 = south row, 1 = north row */
#define ASRS_BAYS 7
#define ASRS_LEVELS 6
#define ASRS_SLOT_COUNT (ASRS_SIDES * ASRS_BAYS * ASRS_LEVELS)
#define ASRS_LANE_CAPACITY 2
#define ASRS_MAX_STOPS 4
#define ASRS_BACKLOG_LIMIT 2 /* with this many retrievals waiting, storage is deferred */

/* Crane axis limits (m/s, m/s^2). */
#define ASRS_TRAVEL_VMAX 3.0f
#define ASRS_TRAVEL_AMAX 2.0f
#define ASRS_LIFT_VMAX 2.2f
#define ASRS_LIFT_AMAX 2.0f
#define ASRS_FORK_VMAX 1.4f
#define ASRS_FORK_AMAX 3.0f
#define ASRS_JERK_TIME 0.30f       /* s over which acceleration builds up (S-curve) */
#define ASRS_FORK_CLEARANCE 0.04f  /* forks pass this far below / above a bin seat */
#define ASRS_POSITION_TOLERANCE 1e-4f

/* P&D lanes and stock policy. */
#define ASRS_LANE_SPEED 0.35f      /* m/s */
#define ASRS_LANE_ACCEL 0.35f      /* m/s^2, soft start and stop of a bin */
#define ASRS_BIN_PITCH 0.85f       /* minimum centre distance of bins on a lane */
#define ASRS_PICKUP_TIMEOUT 8.0f   /* s an outbound bin waits before it is cleared (standalone) */
#define ASRS_INITIAL_STOCK 60
#define ASRS_REORDER_POINT 48      /* s: replenishment starts at or below this stock */
#define ASRS_ORDER_UP_TO 66        /* S: replenishment stops at or above this stock */
#define ASRS_INBOUND_INTERVAL 12.0f /* s between inbound bins while replenishing */

/* Positions measured from the Blender markers (Spot_ASRS_*). */
typedef struct {
    bool present;                 /* false: the plant has no AS/RS (unit-test fixtures) */
    Vec3 slot[ASRS_SLOT_COUNT];   /* bin seat: bottom centre of a stored bin */
    Vec3 home;                    /* crane reference: mast x, fork surface at lane height, aisle centre */
    Vec3 out_drop, out_end;       /* outbound lane: crane deposit, AGV pick-up (Spot_ASRS_PD) */
    Vec3 in_entry, in_pick;       /* inbound lane: arrival, crane pick */
} AsrsLayout;

typedef enum { ASRS_AXIS_TRAVEL, ASRS_AXIS_LIFT, ASRS_AXIS_FORK, ASRS_AXIS_COUNT } AsrsAxisId;

typedef struct {
    float pos;
    float from, to;
    float vmax, amax;
    float t, duration;
    bool moving;
} AsrsAxis;

typedef enum { ASRS_IDLE, ASRS_TRAVEL, ASRS_WAIT_LANE, ASRS_EXTEND, ASRS_LIFT, ASRS_RETRACT } AsrsPhase;
typedef enum { ASRS_OP_PICK, ASRS_OP_DEPOSIT } AsrsOp;
typedef enum { ASRS_AT_SLOT, ASRS_AT_IN_LANE, ASRS_AT_OUT_LANE } AsrsPlace;
typedef enum { ASRS_CYCLE_NONE, ASRS_CYCLE_STORE, ASRS_CYCLE_RETRIEVE, ASRS_CYCLE_DUAL } AsrsCycleType;

typedef struct {
    AsrsOp op;
    AsrsPlace place;
    int slot;         /* for ASRS_AT_SLOT */
    float x, seat, fork;
} AsrsStop;

typedef struct {
    float s[ASRS_LANE_CAPACITY]; /* distance from the lane start; index 0 is the front */
    float v[ASRS_LANE_CAPACITY]; /* speed of each bin */
    int bin[ASRS_LANE_CAPACITY];
    int count;
    float length;
} AsrsLane;

typedef struct {
    int bin;          /* bin id, -1 = empty */
    double stored_at; /* storage time (FIFO key) */
    bool reserved;    /* claimed by the running cycle */
} AsrsSlot;

typedef struct Asrs {
    AsrsLayout layout;
    double time;

    AsrsAxis axis[ASRS_AXIS_COUNT];
    AsrsPhase phase;
    AsrsCycleType cycle;
    AsrsStop stops[ASRS_MAX_STOPS];
    int stop_count, stop_index;
    int held_bin;      /* bin on the forks, -1 = none */
    double cycle_start;
    float start_x, start_z; /* crane pose when the cycle began */

    AsrsSlot slots[ASRS_SLOT_COUNT];
    AsrsLane out_lane, in_lane;
    float out_wait;    /* s the front outbound bin has waited at the pick-up point */

    bool external_pickup; /* AGVs collect the bins: no pick-up timeout */
    int pending_retrievals;
    bool replenishing;
    float inbound_timer;
    int next_bin_id;

    /* counters */
    int cycles, cycles_by_type[4];
    double cycle_time_sum;
    float last_cycle_time;
    int initial_bins, arrived, taken, expired, requests;
} Asrs;

/* Trapezoidal profile of one axis move over `distance` (>= 0). */
float asrs_profile_time(float distance, float vmax, float amax);
float asrs_profile_distance(float t, float distance, float vmax, float amax); /* covered at time t */
float asrs_profile_velocity(float t, float distance, float vmax, float amax);

/* S-curve: the trapezoidal move averaged over ASRS_JERK_TIME. Acceleration is
 * continuous and the move takes ASRS_JERK_TIME longer. */
float asrs_scurve_time(float distance, float vmax, float amax);
float asrs_scurve_distance(float t, float distance, float vmax, float amax);

int asrs_slot_index(int side, int bay, int level);
void asrs_init(Asrs *a, const AsrsLayout *layout);
void asrs_step(Asrs *a, float dt);

/* Line coupling (AGV contract). */
void asrs_request_retrieval(Asrs *a);
bool asrs_bin_ready(const Asrs *a);   /* an outbound bin waits at Spot_ASRS_PD */
bool asrs_take_bin(Asrs *a);          /* removes it; false if none is ready */

/* Warehouse rules, exposed for tests and the panel. */
int asrs_storage_slot(const Asrs *a, float from_x, float from_z); /* closest open slot by travel time, -1 none */
int asrs_retrieval_slot(const Asrs *a);                           /* oldest stored bin, -1 none */
float asrs_predicted_cycle_time(const Asrs *a);                   /* running cycle, from its start pose */
int asrs_stock(const Asrs *a);                                    /* bins in the racks */
int asrs_bins_in_system(const Asrs *a);                           /* racks + lanes + forks */
float asrs_average_cycle_time(const Asrs *a);
Vec3 asrs_lane_point(const AsrsLane *lane, int k, Vec3 start, Vec3 end); /* world position of bin k */
const char *asrs_phase_name(AsrsPhase phase);
const char *asrs_cycle_name(AsrsCycleType cycle);

#endif
