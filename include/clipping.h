#ifndef FACTORY_CLIPPING_H
#define FACTORY_CLIPPING_H

/*
 * Cohen-Sutherland line clipping against an axis-aligned rectangle.
 * Used by the dashboard's 2D factory floor map, which clips every wall,
 * conveyor and product segment to the visible map window.
 */

#include <stdbool.h>

enum {
    CS_INSIDE = 0, /* 0000 */
    CS_LEFT = 1,   /* 0001 */
    CS_RIGHT = 2,  /* 0010 */
    CS_BOTTOM = 4, /* 0100 */
    CS_TOP = 8     /* 1000 */
};

typedef struct {
    float xmin, ymin, xmax, ymax;
} ClipRect;

typedef enum {
    CLIP_ACCEPTED_TRIVIAL, /* both end points inside */
    CLIP_REJECTED_TRIVIAL, /* both end points share an outside region */
    CLIP_CLIPPED,          /* segment was shortened to the window */
    CLIP_REJECTED          /* rejected after one or more clipping steps */
} ClipOutcome;

int cs_outcode(float x, float y, const ClipRect *r);

/* Clips the segment in place. Returns false when nothing is visible. */
bool cs_clip_line(float *x0, float *y0, float *x1, float *y1, const ClipRect *r, ClipOutcome *outcome);

#endif
