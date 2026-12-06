#ifndef FACTORY_MODEL_LOADER_H
#define FACTORY_MODEL_LOADER_H

/*
 * glTF 2.0 / GLB loader (parsing by cgltf, everything else here): uploads
 * meshes and textures to OpenGL, rebuilds the node hierarchy with our own
 * TRS matrices, reads per-node flags from the Blender custom properties
 * (glTF "extras") and merges all static geometry into per-material batches.
 *
 * Nodes are stored parent-first, so world matrices can be computed in one
 * forward pass: world(i) = world(parent(i)) * local(i).
 */

#include <stdbool.h>

#include "collision.h"
#include "matrix.h"

#define MODEL_NAME_MAX 64

typedef enum { ALPHA_OPAQUE, ALPHA_MASK, ALPHA_BLEND } AlphaMode;

typedef struct {
    char name[MODEL_NAME_MAX];
    float base_color[4];
    float metallic, roughness;
    float emissive[3];
    int base_texture;     /* index into Model.textures, -1 = none */
    int emissive_texture; /* index into Model.textures, -1 = none */
    /* feature 10 (normal mapping): tangent-space normal map, linear RGB */
    int normal_texture;   /* index into Model.textures, -1 = none */
    float normal_scale;   /* glTF normalTexture.scale: strength of the xy perturbation */
    AlphaMode alpha_mode;
    float alpha_cutoff;
    bool double_sided;
} Material;

typedef struct {
    unsigned vao, vbo, ebo;
    int index_count;
    int material;
    AABB bounds;
    bool shared; /* feature 14: buffers belong to an earlier primitive with identical data */
} Primitive;

typedef struct {
    int first_primitive, primitive_count;
    AABB bounds;
} Mesh;

typedef struct {
    char name[MODEL_NAME_MAX];
    int parent;
    int mesh;            /* -1 for empties (markers, TCP frames) */
    Mat4 rest_local;     /* local transform as exported */
    Mat4 local;          /* current local transform (animation writes here) */
    Mat4 world;
    bool dynamic;        /* flagged in Blender: this node moves */
    bool animated;       /* dynamic, or below a dynamic ancestor */
    bool cast_shadow;
    bool roof;           /* hidden when the camera is above the roof */
    bool obstacle;
    float scroll;        /* belt UV tile length (0 = no scrolling) */
    float roller;        /* roller radius (0 = not a roller) */
    float travel;        /* machine-specific stroke from extras */
    /* per-draw overrides */
    bool visible;
    float tint[4];
    bool emissive_set;
    float emissive[3];
    float uv_offset[2];
    unsigned emissive_texture_override; /* feature 12: GL texture drawn as the emissive map, 0 = material's own */
} ModelNode;

typedef struct {
    unsigned vao, vbo, ebo;
    int index_count;
    int material;
    bool cast_shadow;
    bool roof;
} Batch;

typedef struct {
    char path[512];
    ModelNode *nodes;
    int node_count;
    Mesh *meshes;
    int mesh_count;
    Primitive *prims;
    int prim_count;
    Material *materials;
    int material_count;
    unsigned *textures;
    int texture_count;
    Batch *batches;
    int batch_count;
    int batched_nodes;
    int triangle_count;
    int shared_prims; /* feature 14: primitives drawn from another primitive's buffers */
} Model;

bool model_load(Model *model, const char *path);
void model_free(Model *model);
int model_find_node(const Model *model, const char *name);
void model_update_world(Model *model);
AABB model_node_bounds(const Model *model, int node);         /* world AABB of the node's own mesh */
AABB model_node_local_bounds(const Model *model, int node);   /* mesh-space AABB */
AABB model_subtree_bounds(const Model *model, int node);      /* node and all descendants */
bool model_is_descendant(const Model *model, int node, int ancestor);

#endif
