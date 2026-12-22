#ifndef FACTORY_PRODUCTION_H
#define FACTORY_PRODUCTION_H

/*
 * Products and their production state machine.
 *
 *   RAW_MATERIAL -> PICKING -> MACHINING -> ASSEMBLY -> INSPECTION -> SORTING
 *                                                                 |-> PACKAGING -> COMPLETED
 *                                                                 '-> REJECTED
 */

#include <stdbool.h>

#include "matrix.h"

#define PRODUCT_CATEGORY_COUNT 3
#define PRODUCT_HISTORY_MAX 12

typedef enum {
    STAGE_RAW_MATERIAL,
    STAGE_PICKING,
    STAGE_MACHINING,
    STAGE_ASSEMBLY,
    STAGE_INSPECTION,
    STAGE_SORTING,
    STAGE_PACKAGING,
    STAGE_COMPLETED,
    STAGE_REJECTED,
    STAGE_COUNT
} ProductStage;

typedef enum { LOOK_RAW, LOOK_MACHINED, LOOK_ASSEMBLED, LOOK_BOXED } ProductLook;

/* Who currently owns (and therefore positions) the product. */
typedef enum {
    HOLDER_NONE,
    HOLDER_CONVEYOR,
    HOLDER_LOADER, /* on the infeed loader tool, tote to C1 */
    HOLDER_ROBOT,
    HOLDER_FIXTURE,
    HOLDER_TRANSFER, /* scripted motion: pusher stroke, chute slide */
    HOLDER_BIN,
    HOLDER_GANTRY,
    HOLDER_PALLET
} ProductHolder;

typedef struct {
    bool active;
    int id;
    int category; /* 0 = A, 1 = B, 2 = C (cap colour) */
    ProductStage stage;
    ProductLook look;
    ProductHolder holder;
    int holder_index;      /* conveyor or robot index */
    float s;               /* distance along the holding conveyor */
    unsigned gates_passed; /* bit per conveyor gate already released */
    bool defect;
    bool inspected;
    bool passed;
    bool has_cap;
    float box_scale;       /* packaging: carton forming 0..1 */
    Mat4 transform;        /* world transform, origin at the bottom centre */
    double created_at;
    double finished_at;
    ProductStage history[PRODUCT_HISTORY_MAX];
    int history_len;
} Product;

const char *product_stage_name(ProductStage stage);
const char *product_category_name(int category);
bool product_transition_allowed(ProductStage from, ProductStage to);

/* Applies a validated transition and records it in the history. Returns false
 * (and leaves the product unchanged) for an illegal transition. */
bool product_transition(Product *p, ProductStage to);
void product_init(Product *p, int id, int category, double now);

#endif
