#ifndef FACTORY_DRAW_LIST_H
#define FACTORY_DRAW_LIST_H

/*
 * Instanced draw lists (feature 14, render batching). No OpenGL here: the
 * renderer builds one list per pass and issues the draws.
 *
 * Every animated node and every product instance that passes the pass's culling
 * test adds one entry per mesh primitive. Entries with the same geometry (vertex
 * array), material and per-draw overrides (tint, emissive colour, uv offset,
 * emissive map) form a group. The renderer draws a group with
 * glDrawElementsInstanced, RENDER_INSTANCE_BATCH copies per call; each copy reads
 * its own model and normal matrix from a uniform array indexed by gl_InstanceID.
 * Depth-only lists (shadow maps) need no material, so they group by geometry.
 *
 * Draw order: opaque and alpha-tested groups follow the order in which their
 * first entry appears; with the depth test their result does not depend on
 * order. A blended entry joins only the group of the blended entry just before
 * it, so transparent surfaces are composited in exactly the unbatched order.
 */

#include <stdbool.h>

#include "collision.h"
#include "model_loader.h"

/* Copies per instanced draw call: the length of the u_model[] and
 * u_normal_matrix[] arrays in the vertex shaders (#define INSTANCE_BATCH). */
#define RENDER_INSTANCE_BATCH 64
#define RENDER_NORMAL_MATRIX_FLOATS 9 /* mat3 normal matrix, column-major */

typedef enum { DRAW_OPAQUE, DRAW_ALPHA_TEST, DRAW_BLEND } DrawClass;

/* A mesh drawn for one frame only (products, cartons, welded frames). */
typedef struct {
    const Model *model;
    int mesh;
    Mat4 world;
    float tint[4];
    bool emissive_set;
    float emissive[3];
    bool cast_shadow;
} MeshInstance;

/* How a draw looks: material plus every per-draw override. Draws with equal
 * looks need no state change in between. The fields leave no padding, because
 * looks and keys are compared byte-wise. */
typedef struct {
    const Model *model;
    int material;              /* index into model->materials, -1 = default material */
    int emissive_set;          /* 1: `emissive` replaces the material's emissive colour */
    unsigned emissive_texture; /* feature 12 override, 0 = the material's own map */
    float tint[4];
    float emissive[3];         /* zero unless emissive_set */
    float uv_offset[2];
} DrawLook;

typedef struct {
    DrawLook look;   /* all zero in depth-only lists */
    unsigned vao;    /* geometry: byte-identical primitives share one vertex array */
    int index_count;
} DrawKey;

typedef struct {
    DrawKey key;
    DrawClass cls;
    int first, count; /* the group's matrices: model[first .. first + count) */
} DrawGroup;

/* Which entries a list takes. */
typedef struct {
    bool depth_only;   /* shadow maps: opaque primitives of shadow casters, grouped by geometry */
    bool static_nodes; /* also nodes that never move (cascade 0: the static batches span the hall) */
    bool hide_roof;    /* colour lists: roof cut-away */
    /* culling test on the world AABB of a node's mesh or an instance; NULL keeps all */
    bool (*visible)(const void *ctx, AABB world_box);
    const void *visible_ctx;
} DrawListSpec;

typedef struct DrawEntry DrawEntry; /* build scratch: group and source of one entry */

typedef struct {
    DrawGroup *groups;
    int group_count, group_cap;
    Mat4 *model;   /* entry world matrices sorted by group: the u_model[] uploads */
    float *normal; /* RENDER_NORMAL_MATRIX_FLOATS per entry, colour lists: u_normal_matrix[] */
    DrawEntry *entries;
    int entry_count, entry_cap;
    Mat4 *source;  /* build scratch: world matrix of each node or instance with entries */
    float *source_normal;
    int source_count, source_cap;
    int *slot;     /* hash table of opaque and alpha-tested groups: group + 1, 0 = empty */
    int slot_cap, hashed;
    int culled;    /* nodes and instances rejected by `visible` in the last build */
} DrawList;

/* Material of a primitive; `index` < 0 gives the renderer's default material. */
const Material *draw_material(const Model *m, int index);
/* `alpha` is the per-draw tint alpha: a faded product instance is blended. */
DrawClass draw_class(const Material *mt, float alpha);

void draw_list_build(DrawList *list, Model *const *models, int model_count, const MeshInstance *instances,
                     int instance_count, const DrawListSpec *spec);
void draw_list_free(DrawList *list);

#endif
