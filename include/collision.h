#ifndef FACTORY_COLLISION_H
#define FACTORY_COLLISION_H

/*
 * Collision detection with axis-aligned bounding boxes (AABB) and oriented
 * bounding boxes (OBB, separating axis theorem), plus ray tests for picking.
 */

#include <stdbool.h>

#include "matrix.h"

typedef struct {
    Vec3 min;
    Vec3 max;
} AABB;

typedef struct {
    Vec3 center;
    Vec3 axis[3]; /* orthonormal local axes in world space */
    Vec3 half;    /* half extents along each axis */
} OBB;

AABB aabb_make(Vec3 min, Vec3 max);
AABB aabb_from_center_half(Vec3 center, Vec3 half);
AABB aabb_empty(void);
AABB aabb_expand_point(AABB box, Vec3 p);
AABB aabb_merge(AABB a, AABB b);
bool aabb_is_valid(AABB box);
Vec3 aabb_center(AABB box);
Vec3 aabb_half(AABB box);
bool aabb_overlap(AABB a, AABB b);
bool aabb_contains_point(AABB box, Vec3 p);
AABB aabb_transform(AABB local, Mat4 m); /* tight AABB of a transformed AABB */

/* OBB of a local box [-half, +half] placed by matrix m (scale is folded into half). */
OBB obb_from_transform(Mat4 m, Vec3 local_center, Vec3 half);
OBB obb_from_aabb(AABB box);
bool obb_overlap(const OBB *a, const OBB *b);
void obb_corners(const OBB *box, Vec3 out[8]);

/* Slab test. Returns true on a hit and writes the entry distance. */
bool ray_aabb(Vec3 origin, Vec3 dir, AABB box, float *t_hit);

#endif
