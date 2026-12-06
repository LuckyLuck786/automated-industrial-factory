/*
 * draw_list.c - per-pass instanced draw lists (feature 14). See draw_list.h.
 *
 * Build: one forward pass over the animated nodes and product instances puts
 * every surviving primitive into a group (hash table on the key bytes, or the
 * previous blended group), then a counting sort by group lays the matrices of
 * each group out contiguously, in entry order, ready for one uniform upload.
 */
#include "draw_list.h"

#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define DRAW_LIST_MIN_CAPACITY 64
#define DRAW_LIST_MIN_SLOTS 256 /* hash slots, a power of two, kept at most half full */
#define FNV_OFFSET_BASIS 2166136261u
#define FNV_PRIME 16777619u
#define BLEND_ALPHA_LIMIT 0.999f /* tint alpha below this draws in the blended pass */
#define NORMAL_MATRIX_BYTES (sizeof(float) * RENDER_NORMAL_MATRIX_FLOATS)

_Static_assert(sizeof(DrawLook) == sizeof(const Model *) + 3 * sizeof(int) + 9 * sizeof(float),
               "DrawLook must have no padding: looks are compared byte-wise");
_Static_assert(sizeof(DrawKey) == sizeof(DrawLook) + 2 * sizeof(int),
               "DrawKey must have no padding: keys are compared byte-wise");

struct DrawEntry {
    int group, source;
};

static const Material DEFAULT_MATERIAL = {"default", {0.7f, 0.7f, 0.7f, 1.0f}, 0.0f, 0.6f, {0, 0, 0}, -1, -1,
                                          -1, 1.0f, ALPHA_OPAQUE, 0.5f, false};

const Material *draw_material(const Model *m, int index)
{
    return (index >= 0 && index < m->material_count) ? &m->materials[index] : &DEFAULT_MATERIAL;
}

DrawClass draw_class(const Material *mt, float alpha)
{
    if (mt->alpha_mode == ALPHA_BLEND || alpha < BLEND_ALPHA_LIMIT) return DRAW_BLEND;
    return mt->alpha_mode == ALPHA_MASK ? DRAW_ALPHA_TEST : DRAW_OPAQUE;
}

static void out_of_memory(const char *what, int count)
{
    fprintf(stderr, "[draw_list] out of memory (%d %s)\n", count, what);
    exit(EXIT_FAILURE);
}

/* Grow an array to hold `need` elements of `size` bytes; `*cap` doubles. Arrays
 * that share one capacity are grown from copies of the same old `*cap`. */
static void *reserve(void *p, int need, int *cap, size_t size)
{
    if (need <= *cap) return p;
    int n = *cap > 0 ? *cap : DRAW_LIST_MIN_CAPACITY;
    while (n < need) n *= 2;
    void *q = realloc(p, size * (size_t)n);
    if (!q) out_of_memory("list elements", n);
    *cap = n;
    return q;
}

static uint32_t key_hash(const DrawKey *k)
{
    const unsigned char *b = (const unsigned char *)k;
    uint32_t h = FNV_OFFSET_BASIS;
    for (size_t i = 0; i < sizeof(*k); ++i) h = (h ^ b[i]) * FNV_PRIME; /* FNV-1a */
    return h;
}

static void slot_insert(DrawList *L, int group)
{
    uint32_t mask = (uint32_t)L->slot_cap - 1u;
    uint32_t i = key_hash(&L->groups[group].key) & mask;
    while (L->slot[i]) i = (i + 1u) & mask; /* linear probing */
    L->slot[i] = group + 1;
}

static void slots_reset(DrawList *L, int cap)
{
    if (cap != L->slot_cap || !L->slot) {
        free(L->slot);
        L->slot = malloc(sizeof(int) * (size_t)cap);
        if (!L->slot) out_of_memory("hash slots", cap);
        L->slot_cap = cap;
    }
    memset(L->slot, 0, sizeof(int) * (size_t)cap);
}

static int add_group(DrawList *L, const DrawKey *k, DrawClass cls)
{
    L->groups = reserve(L->groups, L->group_count + 1, &L->group_cap, sizeof(DrawGroup));
    DrawGroup *g = &L->groups[L->group_count];
    memcpy(&g->key, k, sizeof(*k));
    g->cls = cls;
    g->first = g->count = 0;
    return L->group_count++;
}

static int group_for(DrawList *L, const DrawKey *k, DrawClass cls, int *last_blend)
{
    if (cls == DRAW_BLEND) { /* keep the unbatched order: merge only with the previous blended draw */
        if (*last_blend >= 0 && memcmp(&L->groups[*last_blend].key, k, sizeof(*k)) == 0) return *last_blend;
        return *last_blend = add_group(L, k, cls);
    }
    uint32_t mask = (uint32_t)L->slot_cap - 1u;
    for (uint32_t i = key_hash(k) & mask;; i = (i + 1u) & mask) {
        int g = L->slot[i] - 1;
        if (g < 0) break;
        if (memcmp(&L->groups[g].key, k, sizeof(*k)) == 0) return g;
    }
    int g = add_group(L, k, cls);
    if (2 * (L->hashed + 1) > L->slot_cap) { /* keep the table at most half full */
        slots_reset(L, L->slot_cap * 2);
        for (int h = 0; h < L->group_count - 1; ++h)
            if (L->groups[h].cls != DRAW_BLEND) slot_insert(L, h);
    }
    slot_insert(L, g);
    L->hashed++;
    return g;
}

/* World matrix (and, for colour lists, normal matrix) of one node or instance. */
static int add_source(DrawList *L, Mat4 world, bool normals)
{
    int cap = L->source_cap;
    L->source = reserve(L->source, L->source_count + 1, &L->source_cap, sizeof(Mat4));
    L->source_normal = reserve(L->source_normal, L->source_count + 1, &cap, NORMAL_MATRIX_BYTES);
    L->source[L->source_count] = world;
    if (normals) {
        Mat4 nm = mat4_normal_matrix(world);
        float *out = L->source_normal + RENDER_NORMAL_MATRIX_FLOATS * L->source_count;
        for (int c = 0; c < 3; ++c)
            for (int r = 0; r < 3; ++r) out[c * 3 + r] = nm.m[c * 4 + r];
    }
    return L->source_count++;
}

static void add_entry(DrawList *L, int group, int source)
{
    int need = L->entry_count + 1, cap_model = L->entry_cap, cap_normal = L->entry_cap;
    L->entries = reserve(L->entries, need, &L->entry_cap, sizeof(DrawEntry));
    L->model = reserve(L->model, need, &cap_model, sizeof(Mat4));
    L->normal = reserve(L->normal, need, &cap_normal, NORMAL_MATRIX_BYTES);
    L->entries[L->entry_count].group = group;
    L->entries[L->entry_count].source = source;
    L->entry_count++;
}

/* All primitives of one node or instance; `look` carries its overrides. */
static void add_mesh(DrawList *L, const DrawListSpec *spec, const Model *m, int mesh_index, Mat4 world,
                     const DrawLook *look, float alpha, int *last_blend)
{
    const Mesh *mesh = &m->meshes[mesh_index];
    int source = -1;
    for (int p = 0; p < mesh->primitive_count; ++p) {
        const Primitive *pr = &m->prims[mesh->first_primitive + p];
        const Material *mt = draw_material(m, pr->material);
        DrawKey key;
        memset(&key, 0, sizeof(key));
        DrawClass cls = DRAW_OPAQUE;
        if (spec->depth_only) {
            if (mt->alpha_mode != ALPHA_OPAQUE) continue;
        } else {
            cls = draw_class(mt, alpha);
            key.look = *look;
            key.look.material = pr->material;
        }
        key.vao = pr->vao;
        key.index_count = pr->index_count;
        if (source < 0) source = add_source(L, world, !spec->depth_only);
        add_entry(L, group_for(L, &key, cls, last_blend), source);
    }
}

/* Counting sort of the entries by group: each group's matrices become contiguous
 * and keep the entry order. */
static void lay_out_groups(DrawList *L, bool normals)
{
    for (int g = 0; g < L->group_count; ++g) L->groups[g].count = 0;
    for (int e = 0; e < L->entry_count; ++e) L->groups[L->entries[e].group].count++;
    int first = 0;
    for (int g = 0; g < L->group_count; ++g) {
        L->groups[g].first = first;
        first += L->groups[g].count;
        L->groups[g].count = 0;
    }
    for (int e = 0; e < L->entry_count; ++e) {
        DrawGroup *g = &L->groups[L->entries[e].group];
        int k = g->first + g->count++, s = L->entries[e].source;
        L->model[k] = L->source[s];
        if (normals)
            memcpy(L->normal + RENDER_NORMAL_MATRIX_FLOATS * k, L->source_normal + RENDER_NORMAL_MATRIX_FLOATS * s,
                   NORMAL_MATRIX_BYTES);
    }
}

static bool culled(DrawList *L, const DrawListSpec *spec, AABB local, Mat4 world)
{
    if (!spec->visible || spec->visible(spec->visible_ctx, aabb_transform(local, world))) return false;
    L->culled++;
    return true;
}

void draw_list_build(DrawList *L, Model *const *models, int model_count, const MeshInstance *instances,
                     int instance_count, const DrawListSpec *spec)
{
    L->group_count = L->entry_count = L->source_count = L->hashed = L->culled = 0;
    slots_reset(L, L->slot_cap > DRAW_LIST_MIN_SLOTS ? L->slot_cap : DRAW_LIST_MIN_SLOTS);
    int last_blend = -1;
    DrawLook look;

    for (int mi = 0; mi < model_count; ++mi) {
        const Model *m = models[mi];
        for (int i = 0; i < m->node_count; ++i) {
            const ModelNode *n = &m->nodes[i];
            if (n->mesh < 0 || !n->visible || (!n->animated && !spec->static_nodes)) continue;
            if (spec->depth_only ? !n->cast_shadow : (n->roof && spec->hide_roof)) continue;
            if (culled(L, spec, m->meshes[n->mesh].bounds, n->world)) continue;
            memset(&look, 0, sizeof(look));
            look.model = m;
            look.emissive_set = n->emissive_set;
            look.emissive_texture = n->emissive_texture_override;
            memcpy(look.tint, n->tint, sizeof(look.tint));
            if (n->emissive_set) memcpy(look.emissive, n->emissive, sizeof(look.emissive));
            memcpy(look.uv_offset, n->uv_offset, sizeof(look.uv_offset));
            add_mesh(L, spec, m, n->mesh, n->world, &look, 1.0f, &last_blend);
        }
    }
    for (int i = 0; i < instance_count; ++i) {
        const MeshInstance *in = &instances[i];
        if (spec->depth_only && !in->cast_shadow) continue;
        if (culled(L, spec, in->model->meshes[in->mesh].bounds, in->world)) continue;
        memset(&look, 0, sizeof(look));
        look.model = in->model;
        look.emissive_set = in->emissive_set;
        memcpy(look.tint, in->tint, sizeof(look.tint));
        if (in->emissive_set) memcpy(look.emissive, in->emissive, sizeof(look.emissive));
        add_mesh(L, spec, in->model, in->mesh, in->world, &look, in->tint[3], &last_blend);
    }
    lay_out_groups(L, !spec->depth_only);
}

void draw_list_free(DrawList *L)
{
    free(L->groups);
    free(L->model);
    free(L->normal);
    free(L->entries);
    free(L->source);
    free(L->source_normal);
    free(L->slot);
    memset(L, 0, sizeof(*L));
}
