#ifndef FACTORY_LOADER_H
#define FACTORY_LOADER_H

/*
 * Infeed loader: a gantry over the C1 drop stand, the start of conveyor C1 and
 * the empties stack. A magnetic tool lifts raw castings out of the tote an AGV
 * delivered and sets them on the moving belt; the empty tote goes to the stack.
 *
 * Motion: lift, traverse and lower overlap, each on a smootherstep timeline, so
 * velocity and acceleration are continuous. The end of a belt placement tracks
 * the belt: the tool ramps up to belt speed and the casting is released with no
 * relative velocity.
 *
 * This module is the machine only. Products, totes and orders are connected in
 * simulation.c. No OpenGL. World coordinates (x east, y up, z south).
 */

#include <stdbool.h>

#include "matrix.h"

#define LOADER_TOTE_CASTINGS 8      /* castings in a full tote: 2 x 2 per layer, 2 layers */
#define LOADER_REORDER_AT 6         /* castings left when the next tote is requested */
#define LOADER_STACK_MAX 3          /* nested empty totes before the stack is collected */
#define LOADER_GRIP_TIME 0.35f      /* s magnet on or off */
#define LOADER_PART_MOVE_TIME 2.6f  /* s tote to belt, carrying a casting */
#define LOADER_EMPTY_MOVE_TIME 1.8f /* s tool moves without a load */
#define LOADER_TOTE_MOVE_TIME 3.6f  /* s empty tote to the stack */
#define LOADER_TRACK_TIME 0.7f      /* s of belt tracking before release */
#define LOADER_CLEAR_TIME 25.0f     /* s a full stack waits before it is collected */

typedef struct {
    bool present;      /* false: parts appear on C1 directly (unit-test fixtures) */
    Vec3 tool_rest;    /* tool face at its rest pose; its height is the safe travel height */
    Vec3 stack;        /* floor centre of the empties stack */
    float casting_top; /* raw casting height, including its bosses */
} LoaderLayout;

typedef enum {
    LOADER_WAIT_TOTE,    /* parked, no tote on the stand */
    LOADER_TO_PART,      /* moving onto the next casting */
    LOADER_READY,        /* resting on it, waiting for the release time */
    LOADER_GRIP_PART,
    LOADER_CARRY_PART,
    LOADER_RELEASE_PART,
    LOADER_TO_TOTE,      /* tote empty: moving onto its floor */
    LOADER_GRIP_TOTE,
    LOADER_CARRY_TOTE,
    LOADER_RELEASE_TOTE,
    LOADER_TO_REST
} LoaderPhase;

typedef struct {
    LoaderLayout layout;
    LoaderPhase phase;
    float t, duration;
    Vec3 tool, from, to;
    float track_speed;  /* belt speed matched at the end of the move, along +x */
    int castings;       /* left in the tote on the stand */
    int product;        /* product on the tool or about to be lifted, -1 none */
    int stand_item;     /* AGV pool index of the tote on the stand, -1 none */
    int stack_item[LOADER_STACK_MAX], stack_count;
    float stack_timer;
    bool requested;     /* the next tote has been ordered */
    int parts_loaded, totes_emptied;
} InfeedLoader;

void loader_reset(InfeedLoader *l, const LoaderLayout *layout);

/* Tool position at time t of a pick-and-place move. */
Vec3 loader_path(Vec3 from, Vec3 to, float safe_y, float t, float duration, float track_speed);

/* Starts a phase: with a move (duration > 0) or a dwell at the current position. */
void loader_move(InfeedLoader *l, LoaderPhase phase, Vec3 to, float duration, float track_speed);
void loader_dwell(InfeedLoader *l, LoaderPhase phase, float duration);
bool loader_step(InfeedLoader *l, float dt); /* true once the phase time has elapsed */

const char *loader_phase_name(LoaderPhase phase);

#endif
