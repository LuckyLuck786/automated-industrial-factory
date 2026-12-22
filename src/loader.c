/*
 * loader.c - motion of the infeed loader gantry (tote to conveyor C1).
 */
#include "loader.h"

#include <math.h>
#include <string.h>

#include "bezier.h"

/* Overlapped axis timelines, as fractions of the move. The traverse starts when
 * the lift is about 90 percent done, so loads clear the tote walls. */
#define LIFT_END 0.42f
#define TRAVERSE_START 0.30f
#define TRAVERSE_END 0.74f
#define LOWER_START 0.62f

static const char *PHASE_NAMES[] = {"Waiting for a tote", "Moving to casting", "Ready", "Gripping casting",
                                    "Loading conveyor", "Releasing on belt", "Moving to empty tote", "Gripping tote",
                                    "Stacking empty tote", "Releasing tote", "Parking"};

const char *loader_phase_name(LoaderPhase p) { return PHASE_NAMES[p]; }

void loader_reset(InfeedLoader *l, const LoaderLayout *layout)
{
    memset(l, 0, sizeof(*l));
    l->layout = *layout;
    l->tool = l->from = l->to = layout->tool_rest;
    l->product = l->stand_item = -1;
    l->phase = LOADER_WAIT_TOTE;
}

static float ramp(float u, float a, float b)
{
    float t = (u - a) / (b - a);
    return ease_smootherstep(t < 0.0f ? 0.0f : t > 1.0f ? 1.0f : t);
}

Vec3 loader_path(Vec3 from, Vec3 to, float safe_y, float t, float duration, float track_speed)
{
    float u = duration > 0.0f ? t / duration : 1.0f;
    float across = ramp(u, TRAVERSE_START, TRAVERSE_END);
    float up = ramp(u, 0.0f, LIFT_END), down = ramp(u, LOWER_START, 1.0f);
    Vec3 p;
    p.x = from.x + (to.x - from.x) * across;
    p.z = from.z + (to.z - from.z) * across;
    p.y = from.y + (safe_y - from.y) * up + (to.y - safe_y) * down;
    /* Belt tracking: velocity ramps 0 -> v over the last LOADER_TRACK_TIME seconds
     * and the offset ends at 0, x(t) = v T (w^2 - 1) / 2 with w = 0..1. */
    float w = (t - (duration - LOADER_TRACK_TIME)) / LOADER_TRACK_TIME;
    w = w < 0.0f ? 0.0f : w > 1.0f ? 1.0f : w;
    p.x += 0.5f * track_speed * LOADER_TRACK_TIME * (w * w - 1.0f) * across;
    return p;
}

void loader_move(InfeedLoader *l, LoaderPhase phase, Vec3 to, float duration, float track_speed)
{
    l->phase = phase;
    l->from = l->tool;
    l->to = to;
    l->t = 0.0f;
    l->duration = duration;
    l->track_speed = track_speed;
}

void loader_dwell(InfeedLoader *l, LoaderPhase phase, float duration)
{
    loader_move(l, phase, l->tool, duration, 0.0f);
}

bool loader_step(InfeedLoader *l, float dt)
{
    l->t += dt;
    if (l->t >= l->duration) {
        l->t = l->duration;
        l->tool = l->to;
        return true;
    }
    if (vec3_length(vec3_sub(l->to, l->from)) > 0.0f)
        l->tool = loader_path(l->from, l->to, l->layout.tool_rest.y, l->t, l->duration, l->track_speed);
    return false;
}
