/*
 * model_loader.c - glTF loading, GPU upload and static batching.
 */
#include "model_loader.h"

#include <glad/gl.h>
#include <stddef.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "cgltf.h"
#include "stb_image.h"
#include "tangents.h"
#include "transformations.h"

typedef struct {
    float pos[3];
    float normal[3];
    float uv[2];
    float tangent[4]; /* feature 10: xyz unit tangent, w = bitangent handedness */
} Vertex;

#define VERTEX_FLOATS (sizeof(Vertex) / sizeof(float))

typedef struct {
    Vertex *verts;
    unsigned *indices;
    int vert_count, index_count;
} CpuPrimitive;

typedef struct {
    Vertex *verts;
    unsigned *indices;
    int vert_count, vert_cap, index_count, index_cap;
    int material;
    bool cast_shadow, roof;
} BatchBuilder;

static void *xrealloc(void *p, size_t n)
{
    void *q = realloc(p, n);
    if (!q) {
        fprintf(stderr, "[model] out of memory (%zu bytes)\n", n);
        exit(EXIT_FAILURE);
    }
    return q;
}

static void copy_name(char *dst, const char *src)
{
    snprintf(dst, MODEL_NAME_MAX, "%s", src ? src : "");
}

/* Minimal reader for numeric custom properties in the extras JSON object. */
static float extras_number(const char *json, const char *key, float fallback)
{
    if (!json) return fallback;
    char pattern[64];
    snprintf(pattern, sizeof(pattern), "\"%s\"", key);
    const char *p = strstr(json, pattern);
    if (!p) return fallback;
    p += strlen(pattern);
    while (*p == ' ' || *p == ':' || *p == '\t') ++p;
    return strtof(p, NULL);
}

/* Our own TRS composition of the glTF node transform: M = T * R(q) * S. */
static Mat4 node_local_transform(const cgltf_node *n)
{
    if (n->has_matrix) {
        Mat4 m;
        memcpy(m.m, n->matrix, sizeof(m.m));
        return m;
    }
    Vec3 t = n->has_translation ? vec3(n->translation[0], n->translation[1], n->translation[2]) : vec3(0, 0, 0);
    Vec3 s = n->has_scale ? vec3(n->scale[0], n->scale[1], n->scale[2]) : vec3(1, 1, 1);
    Mat4 r = n->has_rotation ? transform_from_quaternion(n->rotation[0], n->rotation[1], n->rotation[2], n->rotation[3])
                             : mat4_identity();
    return transform_trs(t, r, s);
}

/* Colour textures are sRGB; normal maps store vectors and are linear (feature 10). */
static unsigned upload_texture(const unsigned char *pixels, int w, int h, bool linear)
{
    unsigned tex;
    glGenTextures(1, &tex);
    glBindTexture(GL_TEXTURE_2D, tex);
    glTexImage2D(GL_TEXTURE_2D, 0, linear ? GL_RGBA8 : GL_SRGB8_ALPHA8, w, h, 0, GL_RGBA, GL_UNSIGNED_BYTE, pixels);
    glGenerateMipmap(GL_TEXTURE_2D);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR_MIPMAP_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_REPEAT);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_REPEAT);
    return tex;
}

static void upload_geometry(unsigned *vao, unsigned *vbo, unsigned *ebo, const Vertex *v, int vn, const unsigned *idx, int in)
{
    glGenVertexArrays(1, vao);
    glGenBuffers(1, vbo);
    glGenBuffers(1, ebo);
    glBindVertexArray(*vao);
    glBindBuffer(GL_ARRAY_BUFFER, *vbo);
    glBufferData(GL_ARRAY_BUFFER, (GLsizeiptr)(vn * (int)sizeof(Vertex)), v, GL_STATIC_DRAW);
    glBindBuffer(GL_ELEMENT_ARRAY_BUFFER, *ebo);
    glBufferData(GL_ELEMENT_ARRAY_BUFFER, (GLsizeiptr)(in * (int)sizeof(unsigned)), idx, GL_STATIC_DRAW);
    glEnableVertexAttribArray(0);
    glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, sizeof(Vertex), (void *)offsetof(Vertex, pos));
    glEnableVertexAttribArray(1);
    glVertexAttribPointer(1, 3, GL_FLOAT, GL_FALSE, sizeof(Vertex), (void *)offsetof(Vertex, normal));
    glEnableVertexAttribArray(2);
    glVertexAttribPointer(2, 2, GL_FLOAT, GL_FALSE, sizeof(Vertex), (void *)offsetof(Vertex, uv));
    glEnableVertexAttribArray(3);
    glVertexAttribPointer(3, 4, GL_FLOAT, GL_FALSE, sizeof(Vertex), (void *)offsetof(Vertex, tangent));
    glBindVertexArray(0);
}

/* feature 14: an earlier primitive with byte-identical vertices and indices, or -1.
 * Copies of one part (rollers, totes, robot links, worker limbs) are exported as
 * separate meshes with the same data; sharing one vertex array lets the renderer
 * draw them instanced. */
static int identical_primitive(const CpuPrimitive *cpu, int count, const CpuPrimitive *c)
{
    for (int i = 0; i < count; ++i)
        if (cpu[i].vert_count == c->vert_count && cpu[i].index_count == c->index_count &&
            memcmp(cpu[i].verts, c->verts, sizeof(Vertex) * (size_t)c->vert_count) == 0 &&
            memcmp(cpu[i].indices, c->indices, sizeof(unsigned) * (size_t)c->index_count) == 0)
            return i;
    return -1;
}

static bool read_primitive(const cgltf_primitive *src, CpuPrimitive *out)
{
    const cgltf_accessor *pos = NULL, *nrm = NULL, *uv = NULL;
    for (cgltf_size a = 0; a < src->attributes_count; ++a) {
        const cgltf_attribute *at = &src->attributes[a];
        if (at->type == cgltf_attribute_type_position) pos = at->data;
        else if (at->type == cgltf_attribute_type_normal) nrm = at->data;
        else if (at->type == cgltf_attribute_type_texcoord && at->index == 0) uv = at->data;
    }
    if (!pos || src->type != cgltf_primitive_type_triangles) return false;
    int n = (int)pos->count;
    out->vert_count = n;
    out->verts = xrealloc(NULL, sizeof(Vertex) * (size_t)n);
    for (int i = 0; i < n; ++i) {
        Vertex *v = &out->verts[i];
        cgltf_accessor_read_float(pos, (cgltf_size)i, v->pos, 3);
        if (nrm) cgltf_accessor_read_float(nrm, (cgltf_size)i, v->normal, 3);
        else { v->normal[0] = 0; v->normal[1] = 1; v->normal[2] = 0; }
        if (uv) cgltf_accessor_read_float(uv, (cgltf_size)i, v->uv, 2);
        else v->uv[0] = v->uv[1] = 0.0f;
    }
    if (src->indices) {
        out->index_count = (int)src->indices->count;
        out->indices = xrealloc(NULL, sizeof(unsigned) * (size_t)out->index_count);
        for (int i = 0; i < out->index_count; ++i)
            out->indices[i] = (unsigned)cgltf_accessor_read_index(src->indices, (cgltf_size)i);
    } else {
        out->index_count = n;
        out->indices = xrealloc(NULL, sizeof(unsigned) * (size_t)n);
        for (int i = 0; i < n; ++i) out->indices[i] = (unsigned)i;
    }
    /* feature 10: tangents from the UV gradient. glTF's v runs down the image while
     * the normal maps store +Y = up the image (OpenGL convention), so the tangent
     * frame is built in (u, -v): v is negated for the computation and restored. */
    for (int i = 0; i < n; ++i) out->verts[i].uv[1] = -out->verts[i].uv[1];
    bool ok = tangents_compute(n, VERTEX_FLOATS, out->verts[0].pos, out->verts[0].normal, out->verts[0].uv,
                               out->index_count, out->indices, out->verts[0].tangent);
    for (int i = 0; i < n; ++i) out->verts[i].uv[1] = -out->verts[i].uv[1];
    if (!ok) {
        free(out->verts);
        free(out->indices);
        return false;
    }
    return true;
}

static int add_node(Model *m, const cgltf_data *d, const cgltf_node *n, int parent, int *mesh_of)
{
    int idx = m->node_count++;
    ModelNode *mn = &m->nodes[idx];
    memset(mn, 0, sizeof(*mn));
    copy_name(mn->name, n->name);
    mn->parent = parent;
    mn->mesh = n->mesh ? mesh_of[n->mesh - d->meshes] : -1;
    mn->rest_local = mn->local = node_local_transform(n);
    const char *ex = n->extras.data;
    mn->dynamic = extras_number(ex, "dynamic", 0.0f) != 0.0f;
    mn->obstacle = extras_number(ex, "obstacle", 0.0f) != 0.0f;
    mn->scroll = extras_number(ex, "scroll", 0.0f);
    mn->roller = extras_number(ex, "roller", 0.0f);
    mn->travel = extras_number(ex, "travel", 0.0f);
    bool noshadow = extras_number(ex, "noshadow", 0.0f) != 0.0f;
    mn->roof = extras_number(ex, "roof", 0.0f) != 0.0f;
    mn->cast_shadow = !noshadow;
    mn->animated = mn->dynamic;
    if (parent >= 0) {
        const ModelNode *p = &m->nodes[parent];
        mn->animated |= p->animated;
        mn->roof |= p->roof;
        mn->cast_shadow &= p->cast_shadow;
    }
    mn->visible = true;
    mn->tint[0] = mn->tint[1] = mn->tint[2] = mn->tint[3] = 1.0f;
    for (cgltf_size c = 0; c < n->children_count; ++c) add_node(m, d, n->children[c], idx, mesh_of);
    return idx;
}

static BatchBuilder *batch_for(BatchBuilder **list, int *count, int material, bool shadow, bool roof)
{
    for (int i = 0; i < *count; ++i) {
        BatchBuilder *b = &(*list)[i];
        if (b->material == material && b->cast_shadow == shadow && b->roof == roof) return b;
    }
    *list = xrealloc(*list, sizeof(BatchBuilder) * (size_t)(*count + 1));
    BatchBuilder *b = &(*list)[(*count)++];
    memset(b, 0, sizeof(*b));
    b->material = material;
    b->cast_shadow = shadow;
    b->roof = roof;
    return b;
}

/* Bake the world transform into the vertices of a static node's primitive. */
static void append_to_batch(BatchBuilder *b, const CpuPrimitive *p, Mat4 world)
{
    Mat4 nm = mat4_normal_matrix(world);
    /* feature 10: a mirroring transform flips the handedness of the tangent frame */
    Vec3 c0 = mat4_get_column3(world, 0), c1 = mat4_get_column3(world, 1), c2 = mat4_get_column3(world, 2);
    float handed = vec3_dot(vec3_cross(c0, c1), c2) < 0.0f ? -1.0f : 1.0f;
    if (b->vert_count + p->vert_count > b->vert_cap) {
        b->vert_cap = (b->vert_count + p->vert_count) * 2;
        b->verts = xrealloc(b->verts, sizeof(Vertex) * (size_t)b->vert_cap);
    }
    if (b->index_count + p->index_count > b->index_cap) {
        b->index_cap = (b->index_count + p->index_count) * 2;
        b->indices = xrealloc(b->indices, sizeof(unsigned) * (size_t)b->index_cap);
    }
    for (int i = 0; i < p->vert_count; ++i) {
        const Vertex *s = &p->verts[i];
        Vertex *v = &b->verts[b->vert_count + i];
        Vec3 wp = mat4_transform_point(world, vec3(s->pos[0], s->pos[1], s->pos[2]));
        Vec3 wn = vec3_normalize(mat4_transform_direction(nm, vec3(s->normal[0], s->normal[1], s->normal[2])));
        v->pos[0] = wp.x; v->pos[1] = wp.y; v->pos[2] = wp.z;
        v->normal[0] = wn.x; v->normal[1] = wn.y; v->normal[2] = wn.z;
        v->uv[0] = s->uv[0]; v->uv[1] = s->uv[1];
        /* feature 10: tangents are directions in the surface, transformed by the 3x3 model matrix */
        Vec3 wt = vec3_normalize(mat4_transform_direction(world, vec3(s->tangent[0], s->tangent[1], s->tangent[2])));
        v->tangent[0] = wt.x; v->tangent[1] = wt.y; v->tangent[2] = wt.z; v->tangent[3] = s->tangent[3] * handed;
    }
    for (int i = 0; i < p->index_count; ++i) b->indices[b->index_count + i] = p->indices[i] + (unsigned)b->vert_count;
    b->vert_count += p->vert_count;
    b->index_count += p->index_count;
}

bool model_load(Model *m, const char *path)
{
    memset(m, 0, sizeof(*m));
    snprintf(m->path, sizeof(m->path), "%s", path);
    cgltf_options opt;
    memset(&opt, 0, sizeof(opt));
    cgltf_data *d = NULL;
    cgltf_result res = cgltf_parse_file(&opt, path, &d);
    if (res != cgltf_result_success) {
        fprintf(stderr, "[model] cannot parse %s (cgltf error %d)\n", path, (int)res);
        return false;
    }
    if ((res = cgltf_load_buffers(&opt, d, path)) != cgltf_result_success ||
        (res = cgltf_validate(d)) != cgltf_result_success) {
        fprintf(stderr, "[model] invalid buffers in %s (cgltf error %d)\n", path, (int)res);
        cgltf_free(d);
        return false;
    }

    /* feature 10: images referenced as normalTexture hold vectors, not colours. */
    bool *linear = xrealloc(NULL, sizeof(bool) * (d->images_count + 1));
    memset(linear, 0, sizeof(bool) * (d->images_count + 1));
    for (cgltf_size i = 0; i < d->materials_count; ++i) {
        const cgltf_texture *nt = d->materials[i].normal_texture.texture;
        if (nt && nt->image) linear[nt->image - d->images] = true;
    }
    for (cgltf_size i = 0; i < d->materials_count; ++i) {
        const cgltf_material *mt = &d->materials[i];
        const cgltf_texture *ct[2] = {mt->pbr_metallic_roughness.base_color_texture.texture, mt->emissive_texture.texture};
        for (int k = 0; k < 2; ++k)
            if (ct[k] && ct[k]->image && linear[ct[k]->image - d->images]) {
                fprintf(stderr, "[model] %s: image %d is used as both a normal map and a colour texture\n", path,
                        (int)(ct[k]->image - d->images));
                free(linear);
                cgltf_free(d);
                return false;
            }
    }

    /* Textures: decode every image with stb_image; failures fall back to "no texture". */
    m->texture_count = (int)d->images_count;
    m->textures = xrealloc(NULL, sizeof(unsigned) * (size_t)(m->texture_count + 1));
    for (int i = 0; i < m->texture_count; ++i) {
        const cgltf_image *img = &d->images[i];
        m->textures[i] = 0;
        if (!img->buffer_view) {
            fprintf(stderr, "[model] %s: image %d is not embedded, using untextured material\n", path, i);
            continue;
        }
        const unsigned char *bytes = cgltf_buffer_view_data(img->buffer_view);
        int w, h, ch;
        unsigned char *px = stbi_load_from_memory(bytes, (int)img->buffer_view->size, &w, &h, &ch, 4);
        if (!px) {
            fprintf(stderr, "[model] %s: cannot decode image %d (%s), using untextured material\n", path, i,
                    stbi_failure_reason());
            continue;
        }
        m->textures[i] = upload_texture(px, w, h, linear[i]);
        stbi_image_free(px);
    }

    m->material_count = (int)d->materials_count;
    m->materials = xrealloc(NULL, sizeof(Material) * (size_t)(m->material_count + 1));
    for (int i = 0; i < m->material_count; ++i) {
        const cgltf_material *src = &d->materials[i];
        Material *mt = &m->materials[i];
        memset(mt, 0, sizeof(*mt));
        copy_name(mt->name, src->name);
        const cgltf_pbr_metallic_roughness *pbr = &src->pbr_metallic_roughness;
        memcpy(mt->base_color, pbr->base_color_factor, sizeof(mt->base_color));
        mt->metallic = pbr->metallic_factor;
        mt->roughness = pbr->roughness_factor;
        float strength = src->has_emissive_strength ? src->emissive_strength.emissive_strength : 1.0f;
        for (int k = 0; k < 3; ++k) mt->emissive[k] = src->emissive_factor[k] * strength;
        mt->base_texture = -1;
        mt->emissive_texture = -1;
        mt->normal_texture = -1;
        mt->normal_scale = src->normal_texture.scale;
        if (src->normal_texture.texture && src->normal_texture.texture->image) {
            int ti = (int)(src->normal_texture.texture->image - d->images);
            if (m->textures[ti]) mt->normal_texture = ti;
        }
        if (pbr->base_color_texture.texture && pbr->base_color_texture.texture->image) {
            int ti = (int)(pbr->base_color_texture.texture->image - d->images);
            if (m->textures[ti]) mt->base_texture = ti;
        }
        if (src->emissive_texture.texture && src->emissive_texture.texture->image) {
            int ti = (int)(src->emissive_texture.texture->image - d->images);
            if (m->textures[ti]) mt->emissive_texture = ti;
        }
        mt->alpha_mode = src->alpha_mode == cgltf_alpha_mode_mask ? ALPHA_MASK
                       : src->alpha_mode == cgltf_alpha_mode_blend ? ALPHA_BLEND : ALPHA_OPAQUE;
        mt->alpha_cutoff = src->alpha_cutoff > 0.0f ? src->alpha_cutoff : 0.5f;
        /* Blender exports texture-alpha cut-outs as BLEND; the fence is a mask. */
        if (strstr(mt->name, "Mask")) mt->alpha_mode = ALPHA_MASK;
        mt->double_sided = src->double_sided;
    }

    /* Meshes: read every primitive to the CPU, upload it, keep the CPU copy for batching. */
    int *mesh_of = xrealloc(NULL, sizeof(int) * (d->meshes_count + 1));
    int total_prims = 0;
    for (cgltf_size i = 0; i < d->meshes_count; ++i) total_prims += (int)d->meshes[i].primitives_count;
    m->prims = xrealloc(NULL, sizeof(Primitive) * (size_t)(total_prims + 1));
    CpuPrimitive *cpu = xrealloc(NULL, sizeof(CpuPrimitive) * (size_t)(total_prims + 1));
    m->meshes = xrealloc(NULL, sizeof(Mesh) * (d->meshes_count + 1));
    for (cgltf_size i = 0; i < d->meshes_count; ++i) {
        Mesh *mesh = &m->meshes[m->mesh_count];
        mesh_of[i] = m->mesh_count++;
        mesh->first_primitive = m->prim_count;
        mesh->bounds = aabb_empty();
        for (cgltf_size p = 0; p < d->meshes[i].primitives_count; ++p) {
            const cgltf_primitive *src = &d->meshes[i].primitives[p];
            CpuPrimitive *c = &cpu[m->prim_count];
            if (!read_primitive(src, c)) continue;
            Primitive *gp = &m->prims[m->prim_count++];
            gp->material = src->material ? (int)(src->material - d->materials) : -1;
            gp->index_count = c->index_count;
            gp->bounds = aabb_empty();
            for (int v = 0; v < c->vert_count; ++v)
                gp->bounds = aabb_expand_point(gp->bounds, vec3(c->verts[v].pos[0], c->verts[v].pos[1], c->verts[v].pos[2]));
            mesh->bounds = aabb_merge(mesh->bounds, gp->bounds);
            int twin = identical_primitive(cpu, m->prim_count - 1, c); /* feature 14 */
            gp->shared = twin >= 0;
            if (gp->shared) {
                gp->vao = m->prims[twin].vao;
                gp->vbo = m->prims[twin].vbo;
                gp->ebo = m->prims[twin].ebo;
                m->shared_prims++;
            } else {
                upload_geometry(&gp->vao, &gp->vbo, &gp->ebo, c->verts, c->vert_count, c->indices, c->index_count);
            }
            m->triangle_count += c->index_count / 3;
        }
        mesh->primitive_count = m->prim_count - mesh->first_primitive;
    }

    m->nodes = xrealloc(NULL, sizeof(ModelNode) * (d->nodes_count + 1));
    const cgltf_scene *scene = d->scene ? d->scene : (d->scenes_count ? &d->scenes[0] : NULL);
    if (scene) {
        for (cgltf_size i = 0; i < scene->nodes_count; ++i) add_node(m, d, scene->nodes[i], -1, mesh_of);
    }
    model_update_world(m);

    /* Static batching: nodes that never move are pre-transformed and merged
     * by (material, shadow, roof) so the whole building draws in a few calls. */
    BatchBuilder *builders = NULL;
    int builder_count = 0;
    for (int i = 0; i < m->node_count; ++i) {
        ModelNode *n = &m->nodes[i];
        if (n->animated || n->mesh < 0) continue;
        const Mesh *mesh = &m->meshes[n->mesh];
        for (int p = 0; p < mesh->primitive_count; ++p) {
            int pi = mesh->first_primitive + p;
            BatchBuilder *b = batch_for(&builders, &builder_count, m->prims[pi].material, n->cast_shadow, n->roof);
            append_to_batch(b, &cpu[pi], n->world);
        }
        m->batched_nodes++;
    }
    m->batches = xrealloc(NULL, sizeof(Batch) * (size_t)(builder_count + 1));
    for (int i = 0; i < builder_count; ++i) {
        BatchBuilder *b = &builders[i];
        Batch *gb = &m->batches[m->batch_count++];
        gb->material = b->material;
        gb->cast_shadow = b->cast_shadow;
        gb->roof = b->roof;
        gb->index_count = b->index_count;
        upload_geometry(&gb->vao, &gb->vbo, &gb->ebo, b->verts, b->vert_count, b->indices, b->index_count);
        free(b->verts);
        free(b->indices);
    }
    free(builders);
    for (int i = 0; i < m->prim_count; ++i) {
        free(cpu[i].verts);
        free(cpu[i].indices);
    }
    free(cpu);
    free(mesh_of);
    free(linear);
    cgltf_free(d);
    printf("[model] %s: %d nodes (%d batched into %d draws), %d meshes (%d primitives share geometry), %d materials, "
           "%d textures, %d triangles\n", path, m->node_count, m->batched_nodes, m->batch_count, m->mesh_count,
           m->shared_prims, m->material_count, m->texture_count, m->triangle_count);
    return true;
}

void model_free(Model *m)
{
    for (int i = 0; i < m->prim_count; ++i) {
        if (m->prims[i].shared) continue; /* feature 14: freed with the primitive that owns them */
        glDeleteVertexArrays(1, &m->prims[i].vao);
        glDeleteBuffers(1, &m->prims[i].vbo);
        glDeleteBuffers(1, &m->prims[i].ebo);
    }
    for (int i = 0; i < m->batch_count; ++i) {
        glDeleteVertexArrays(1, &m->batches[i].vao);
        glDeleteBuffers(1, &m->batches[i].vbo);
        glDeleteBuffers(1, &m->batches[i].ebo);
    }
    for (int i = 0; i < m->texture_count; ++i)
        if (m->textures[i]) glDeleteTextures(1, &m->textures[i]);
    free(m->nodes);
    free(m->meshes);
    free(m->prims);
    free(m->materials);
    free(m->textures);
    free(m->batches);
    memset(m, 0, sizeof(*m));
}

int model_find_node(const Model *m, const char *name)
{
    for (int i = 0; i < m->node_count; ++i)
        if (strcmp(m->nodes[i].name, name) == 0) return i;
    return -1;
}

void model_update_world(Model *m)
{
    for (int i = 0; i < m->node_count; ++i) {
        ModelNode *n = &m->nodes[i];
        n->world = n->parent >= 0 ? mat4_multiply(m->nodes[n->parent].world, n->local) : n->local;
    }
}

AABB model_node_local_bounds(const Model *m, int node)
{
    if (node < 0 || m->nodes[node].mesh < 0) return aabb_empty();
    return m->meshes[m->nodes[node].mesh].bounds;
}

AABB model_node_bounds(const Model *m, int node)
{
    AABB local = model_node_local_bounds(m, node);
    if (!aabb_is_valid(local)) return local;
    return aabb_transform(local, m->nodes[node].world);
}

bool model_is_descendant(const Model *m, int node, int ancestor)
{
    for (int p = node; p >= 0; p = m->nodes[p].parent)
        if (p == ancestor) return true;
    return false;
}

AABB model_subtree_bounds(const Model *m, int node)
{
    AABB b = aabb_empty();
    for (int i = node; i < m->node_count; ++i) {
        if (i != node && !model_is_descendant(m, i, node)) continue;
        AABB nb = model_node_bounds(m, i);
        if (aabb_is_valid(nb)) b = aabb_merge(b, nb);
    }
    return b;
}
