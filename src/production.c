/*
 * production.c - product stage names and the transition table.
 */
#include "production.h"

#include <string.h>

#include "transformations.h"

static const char *STAGE_NAMES[STAGE_COUNT] = {
    "RAW_MATERIAL", "PICKING", "MACHINING", "ASSEMBLY", "INSPECTION",
    "SORTING", "PACKAGING", "COMPLETED", "REJECTED",
};

const char *product_stage_name(ProductStage stage)
{
    return (stage >= 0 && stage < STAGE_COUNT) ? STAGE_NAMES[stage] : "INVALID";
}

const char *product_category_name(int category)
{
    static const char *names[PRODUCT_CATEGORY_COUNT] = {"Housing A", "Housing B", "Housing C"};
    return (category >= 0 && category < PRODUCT_CATEGORY_COUNT) ? names[category] : "Unknown";
}

bool product_transition_allowed(ProductStage from, ProductStage to)
{
    switch (from) {
    case STAGE_RAW_MATERIAL: return to == STAGE_PICKING;
    case STAGE_PICKING: return to == STAGE_MACHINING;
    case STAGE_MACHINING: return to == STAGE_ASSEMBLY;
    case STAGE_ASSEMBLY: return to == STAGE_INSPECTION;
    case STAGE_INSPECTION: return to == STAGE_SORTING;
    case STAGE_SORTING: return to == STAGE_PACKAGING || to == STAGE_REJECTED;
    case STAGE_PACKAGING: return to == STAGE_COMPLETED;
    default: return false; /* COMPLETED and REJECTED are final */
    }
}

bool product_transition(Product *p, ProductStage to)
{
    if (!product_transition_allowed(p->stage, to)) return false;
    p->stage = to;
    if (p->history_len < PRODUCT_HISTORY_MAX) p->history[p->history_len++] = to;
    return true;
}

void product_init(Product *p, int id, int category, double now)
{
    memset(p, 0, sizeof(*p));
    p->active = true;
    p->id = id;
    p->category = category;
    p->stage = STAGE_RAW_MATERIAL;
    p->look = LOOK_RAW;
    p->holder = HOLDER_NONE;
    p->holder_index = -1;
    p->transform = mat4_identity();
    p->created_at = now;
    p->history[0] = STAGE_RAW_MATERIAL;
    p->history_len = 1;
}
