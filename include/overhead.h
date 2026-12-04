#ifndef FACTORY_OVERHEAD_H
#define FACTORY_OVERHEAD_H

/*
 * Overhead power-and-free conveyor with a finishing (powder-coat) booth.
 *
 * Path: a closed loop of straights and cubic Bezier quarter turns at the
 * free-track running height, parameterised by plan arc length s in [0, L)
 * (each segment has the arc-length table from bezier.c). At the two drop
 * sections the running height follows smoothstep ramps down to the station
 * height and back up: h(s) is a function of s only.
 *
 * Power and free: the chain always moves at constant speed and carries
 * pusher dogs every `dog_pitch` metres. A carrier is either engaged (its
 * position is that of one dog) or free (stopped). Carriers disengage when
 * they reach a station that has work for them or when they would come
 * closer than `min_gap` to the carrier ahead; a free carrier re-engages on
 * the next dog that reaches it, if it may move. Carriers never pass each
 * other, so the gap invariant gap >= min_gap holds at every step.
 *
 * Process: load station (frame on the hand-off stand), coat station (spray
 * zone in the booth with a short dwell, colour goes from raw steel to the
 * coat colour), unload station (frame onto the unload stand, then onto the
 * rack; a full rack is exchanged after a delay).
 *
 * World (OpenGL) coordinates: +Y up. No OpenGL in this module.
 */

#include <stdbool.h>

#include "bezier.h"
#include "matrix.h"

#define OVERHEAD_MAX_SEGMENTS 16
#define OVERHEAD_MAX_CARRIERS 40
#define OVERHEAD_CARRIER_PITCH 2.0f   /* nominal carrier spacing on the chain, m */
#define OVERHEAD_DOGS_PER_CARRIER 4   /* chain dogs between two carriers */
#define OVERHEAD_CHAIN_SPEED 0.20f    /* m/s */
#define OVERHEAD_MIN_GAP 1.30f        /* accumulation spacing (frame 1.0 m + clearance), m */
#define OVERHEAD_FEED_INTERVAL 30.0f  /* standalone: a frame appears on the stand every N s */
#define OVERHEAD_LOAD_TIME 4.0f       /* hooks engage the frame, s */
#define OVERHEAD_UNLOAD_TIME 4.0f
#define OVERHEAD_COAT_TIME 12.0f      /* exposure for a full coat, s */
#define OVERHEAD_COAT_MIN_DWELL 3.0f  /* stop at the spray position at least this long, s */
#define OVERHEAD_TRANSFER_TIME 6.0f   /* unload stand to rack, s */
#define OVERHEAD_RACK_SLOTS 6
#define OVERHEAD_RACK_EXCHANGE_TIME 20.0f

typedef enum { OVERHEAD_LOAD, OVERHEAD_COAT, OVERHEAD_UNLOAD, OVERHEAD_STATION_COUNT } OverheadStation;
typedef enum { OVERHEAD_DROP_LOAD, OVERHEAD_DROP_UNLOAD, OVERHEAD_DROP_COUNT } OverheadDrop;

/* A drop section: descent ramp in..flat_a, flat bottom flat_a..flat_b (the
 * station stops at its middle), ascent ramp flat_b..out. flat_a carries the
 * bottom running height. */
typedef struct {
    Vec3 in, flat_a, flat_b, out;
} OverheadDropMarkers;

/* Plant data, read from Blender markers (or built by hand in tests). */
typedef struct {
    Bezier3 segment[OVERHEAD_MAX_SEGMENTS]; /* closed loop at running height, in travel order */
    int segment_count;
    OverheadDropMarkers drop[OVERHEAD_DROP_COUNT];
    Vec3 coat_stop;                         /* spray position */
    Vec3 booth_in, booth_out;               /* spray zone along the path */
} OverheadLayout;

typedef struct {
    float s;          /* plan arc length along the loop, [0, length) */
    bool engaged;     /* riding on a chain dog */
    int dog;          /* dog index while engaged */
    int station;      /* OverheadStation it is stopped at, or -1 */
    float timer;      /* time at the current station */
    bool frame;       /* carries a frame */
    float coat;       /* 0 raw steel .. 1 fully coated */
    bool coated;      /* coat finished and counted */
} OverheadCarrier;

typedef struct {
    float s_in, s_a, s_b, s_out;
    float bottom; /* running height at the flat bottom */
} OverheadDropProfile;

typedef struct {
    int fed, loaded, coated, unloaded, shipped;
} OverheadCounters;

typedef struct Overhead {
    bool enabled;
    BezierPath path[OVERHEAD_MAX_SEGMENTS];
    float seg_start[OVERHEAD_MAX_SEGMENTS + 1];
    int segment_count;
    float length;
    float run_height;
    OverheadDropProfile drop[OVERHEAD_DROP_COUNT];
    float stop_s[OVERHEAD_STATION_COUNT];
    float booth_s_in, booth_s_out;

    float chain_speed, chain_pos, dog_pitch;
    int dog_count;

    OverheadCarrier carrier[OVERHEAD_MAX_CARRIERS];
    int carrier_count;

    bool auto_feed;     /* standalone: frames appear on the load stand */
    float feed_timer;
    bool load_stand;    /* a frame waits on the load hand-off stand */
    bool unload_stand;  /* a frame sits on the unload stand */
    float transfer_timer;
    int rack_count;
    float rack_timer;   /* rack exchange in progress while > 0 */
    OverheadCounters counters;
} Overhead;

/* Fills `out` with a rounded rectangle loop (clockwise seen from above,
 * starting at the start of the west straight, heading north = -Z). Corners
 * are cubic Bezier quarter turns with k = 0.5523 R. Returns the segment count. */
int overhead_rounded_loop(Bezier3 *out, float x_west, float x_east, float z_north, float z_south, float radius,
                          float height);

/* Builds the path and places carriers every ~OVERHEAD_CARRIER_PITCH. Fails
 * loudly (message, false) on an invalid layout; a layout with no segments
 * leaves the conveyor disabled and returns true. */
bool overhead_init(Overhead *o, const OverheadLayout *layout);
void overhead_step(Overhead *o, float dt);

/* Cross-feature contract (welding cell hand-off). */
bool overhead_load_station_free(const Overhead *o);
bool overhead_load_frame(Overhead *o);

/* Geometry */
float overhead_wrap(const Overhead *o, float s);
float overhead_height(const Overhead *o, float s);       /* running height h(s) */
Vec3 overhead_point(const Overhead *o, float s);          /* point at running height h(s) */
Vec3 overhead_direction(const Overhead *o, float s);      /* horizontal unit tangent */
float overhead_project(const Overhead *o, Vec3 p);        /* closest s to p in plan */
Mat4 overhead_carrier_transform(const Overhead *o, int i); /* origin at the trolley running point, +X along travel */
float overhead_gap(const Overhead *o, int i);              /* arc length to the carrier ahead */

/* Reporting */
int overhead_loaded_count(const Overhead *o);
int overhead_queue(const Overhead *o, OverheadStation st); /* carriers held at st including the one at the stop */
int overhead_frames_in_system(const Overhead *o);          /* stands + carriers + rack */
const char *overhead_station_name(OverheadStation st);

#endif
