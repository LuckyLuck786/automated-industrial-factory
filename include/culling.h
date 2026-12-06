#ifndef FACTORY_CULLING_H
#define FACTORY_CULLING_H

/*
 * View-frustum culling (feature 14, render batching).
 *
 * A point p is inside the view volume of a view-projection matrix M when its
 * clip coordinates (x, y, z, w) = M (p, 1) satisfy -w <= x, y, z <= w. With r_i
 * the i-th row of M, each of the six inequalities is a world-space half-space
 * (Gribb and Hartmann):
 *     left  (r3 + r0) . (p, 1) >= 0     right (r3 - r0) . (p, 1) >= 0
 *     bottom (r3 + r1) . (p, 1) >= 0    top   (r3 - r1) . (p, 1) >= 0
 *     near  (r3 + r2) . (p, 1) >= 0     far   (r3 - r2) . (p, 1) >= 0
 * The same extraction works for perspective and orthographic matrices.
 *
 * Each plane (n, d) is scaled to |n| = 1, so n . p + d is a signed distance in
 * metres. An axis-aligned box with centre c and half extents h lies entirely
 * behind a plane when even its corner furthest along n is behind it:
 *     n . c + d + |n.x| h.x + |n.y| h.y + |n.z| h.z < 0.
 * A box behind any one plane is invisible and is culled. The test is
 * conservative: a box outside the frustum near one of its edges, but not
 * behind a single plane, is kept. That costs a draw, never a visible object.
 */

#include <stdbool.h>

#include "collision.h"
#include "matrix.h"

/* Slack (m) in the box test, so a box touching a plane survives rounding. */
#define FRUSTUM_CULL_MARGIN 0.01f

typedef enum {
    FRUSTUM_LEFT,
    FRUSTUM_RIGHT,
    FRUSTUM_BOTTOM,
    FRUSTUM_TOP,
    FRUSTUM_NEAR,
    FRUSTUM_FAR,
    FRUSTUM_PLANE_COUNT
} FrustumPlane;

typedef struct {
    Vec4 plane[FRUSTUM_PLANE_COUNT]; /* (n.x, n.y, n.z, d) with |n| = 1; inside when n . p + d >= 0 */
} Frustum;

/* Planes of an invertible view-projection matrix (OpenGL clip space). */
Frustum frustum_from_matrix(Mat4 view_projection);
/* Signed distance (m) of p from one plane; positive on the inside. */
float frustum_plane_distance(const Frustum *f, FrustumPlane plane, Vec3 p);
/* False only when the box lies entirely behind one plane (minus the margin). */
bool frustum_intersects_aabb(const Frustum *f, AABB box);

#endif
