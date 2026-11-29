#ifndef FACTORY_CONVEYOR_H
#define FACTORY_CONVEYOR_H

/*
 * Conveyor geometry. A conveyor is either a straight segment or a cubic
 * Bezier curve, parameterised by arc length s in [0, length]. Products are
 * positioned at conveyor_point(s) and face conveyor_direction(s).
 */

#include <stdbool.h>

#include "bezier.h"
#include "matrix.h"

#define CONVEYOR_MAX_GATES 4

typedef struct {
    char name[8];
    bool curved;
    Vec3 start, end;
    BezierPath path;
    float length;
    float speed;   /* m/s */
    bool running;
    float travel;  /* accumulated belt travel in metres (drives UVs and rollers) */
    int next;      /* downstream conveyor index or -1 */
    int gate_id[CONVEYOR_MAX_GATES];
    float gate_s[CONVEYOR_MAX_GATES];
    int gate_count;
} Conveyor;

void conveyor_init_line(Conveyor *c, const char *name, Vec3 start, Vec3 end, float speed);
void conveyor_init_curve(Conveyor *c, const char *name, Bezier3 curve, float speed);
Vec3 conveyor_point(const Conveyor *c, float s);
Vec3 conveyor_direction(const Conveyor *c, float s);
float conveyor_project(const Conveyor *c, Vec3 p); /* closest arc length to p */
void conveyor_add_gate(Conveyor *c, int gate_id, float s);

/* Product placement on the belt: origin at bottom centre, +X along travel. */
Mat4 conveyor_product_transform(const Conveyor *c, float s);

#endif
