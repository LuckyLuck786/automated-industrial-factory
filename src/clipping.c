/*
 * clipping.c - Cohen-Sutherland line clipping.
 *
 * Each end point gets a 4-bit region code (left, right, bottom, top).
 *  - Both codes 0          -> trivially accept.
 *  - Codes share a bit     -> trivially reject (both on the same outside side).
 *  - Otherwise move the outside end point onto the boundary it violates and
 *    repeat. At most four iterations are needed.
 */
#include "clipping.h"

int cs_outcode(float x, float y, const ClipRect *r)
{
    int code = CS_INSIDE;
    if (x < r->xmin) code |= CS_LEFT;
    else if (x > r->xmax) code |= CS_RIGHT;
    if (y < r->ymin) code |= CS_BOTTOM;
    else if (y > r->ymax) code |= CS_TOP;
    return code;
}

bool cs_clip_line(float *x0, float *y0, float *x1, float *y1, const ClipRect *r, ClipOutcome *outcome)
{
    int c0 = cs_outcode(*x0, *y0, r);
    int c1 = cs_outcode(*x1, *y1, r);
    bool clipped = false;

    for (;;) {
        if (!(c0 | c1)) {
            if (outcome) *outcome = clipped ? CLIP_CLIPPED : CLIP_ACCEPTED_TRIVIAL;
            return true;
        }
        if (c0 & c1) {
            if (outcome) *outcome = clipped ? CLIP_REJECTED : CLIP_REJECTED_TRIVIAL;
            return false;
        }

        /* Pick an end point that is outside and intersect with one boundary. */
        int out = c0 ? c0 : c1;
        float x = 0.0f, y = 0.0f;
        float dx = *x1 - *x0, dy = *y1 - *y0;
        if (out & CS_TOP) {
            x = *x0 + dx * (r->ymax - *y0) / dy;
            y = r->ymax;
        } else if (out & CS_BOTTOM) {
            x = *x0 + dx * (r->ymin - *y0) / dy;
            y = r->ymin;
        } else if (out & CS_RIGHT) {
            y = *y0 + dy * (r->xmax - *x0) / dx;
            x = r->xmax;
        } else { /* CS_LEFT */
            y = *y0 + dy * (r->xmin - *x0) / dx;
            x = r->xmin;
        }
        clipped = true;
        if (out == c0) {
            *x0 = x; *y0 = y;
            c0 = cs_outcode(*x0, *y0, r);
        } else {
            *x1 = x; *y1 = y;
            c1 = cs_outcode(*x1, *y1, r);
        }
    }
}
