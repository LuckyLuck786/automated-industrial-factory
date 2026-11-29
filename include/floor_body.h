#ifndef FACTORY_FLOOR_BODY_H
#define FACTORY_FLOOR_BODY_H

/*
 * Something that moves on the factory floor (an AGV, a worker). Safety
 * scanners and path followers keep clear of these. World (OpenGL)
 * coordinates: +Y up, the floor is y = 0.
 */

#include "matrix.h"

typedef struct {
    Vec3 position; /* centre on the floor */
    float radius;  /* footprint radius in metres */
} FloorBody;

#endif
