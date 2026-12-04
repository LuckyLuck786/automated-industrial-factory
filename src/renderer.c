/*
 * renderer.c - shader programs, shadow mapping and scene drawing.
 */
#include "renderer.h"
#include "heatmap_render.h" /* feature 7 */

#include <glad/gl.h>
#include <math.h>
#include <stddef.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define SHADOW_MAP_SIZE 4096
#define TEX_UNIT_NORMAL 5 /* feature 10: normal maps (units 0-2: base, emissive, shadow) */
/* feature 11: cascaded shadow maps */
#define CSM_TEXTURE_UNIT 6
#define CSM_SIZE 2048
#define CSM_SPLIT_DISTANCE 8.0f /* view depth (m) covered by cascade 0, see docs/features/11 */
#define CSM_BLEND_BAND 1.5f     /* cascade 0 fades into cascade 1 over this depth (m) */
#define CSM_EDGE_TEXELS 2.0f    /* radius margin: snapping moves the cascade up to one texel */
#define ROOF_MAP_SIZE 2048      /* roof trusses and purlins for the light shafts (3 cm texels) */

static char *read_text_file(const char *path)
{
    FILE *f = fopen(path, "rb");
    if (!f) {
        fprintf(stderr, "[renderer] cannot open shader %s\n", path);
        return NULL;
    }
    fseek(f, 0, SEEK_END);
    long n = ftell(f);
    fseek(f, 0, SEEK_SET);
    char *buf = malloc((size_t)n + 1);
    if (!buf) {
        fclose(f);
        return NULL;
    }
    size_t got = fread(buf, 1, (size_t)n, f);
    buf[got] = '\0';
    fclose(f);
    return buf;
}

static unsigned compile_shader(GLenum type, const char *src, const char *name)
{
    unsigned s = glCreateShader(type);
    glShaderSource(s, 1, &src, NULL);
    glCompileShader(s);
    int ok = 0;
    glGetShaderiv(s, GL_COMPILE_STATUS, &ok);
    if (!ok) {
        char log[4096];
        glGetShaderInfoLog(s, sizeof(log), NULL, log);
        fprintf(stderr, "[renderer] compile error in %s:\n%s\n", name, log);
        glDeleteShader(s);
        return 0;
    }
    return s;
}

/* Insert `defines` after the #version line of a shader source (takes ownership of src). */
static char *with_defines(char *src, const char *defines)
{
    if (!src || !defines) return src;
    const char *eol = strchr(src, '\n');
    size_t head = eol ? (size_t)(eol - src) + 1 : strlen(src);
    size_t n = strlen(src) + strlen(defines) + 2;
    char *out = malloc(n);
    if (out) {
        memcpy(out, src, head);
        snprintf(out + head, n - head, "%s\n%s", defines, src + head);
    }
    free(src);
    return out;
}

/* `defines` (may be NULL) is inserted into the fragment shader, e.g. "#define ALPHA_TEST". */
static unsigned load_program_defines(const char *root, const char *vert_name, const char *frag_name,
                                     const char *defines)
{
    char vpath[1024], fpath[1024];
    snprintf(vpath, sizeof(vpath), "%s/shaders/%s", root, vert_name);
    snprintf(fpath, sizeof(fpath), "%s/shaders/%s", root, frag_name);
    char *vs = read_text_file(vpath), *fs = with_defines(read_text_file(fpath), defines);
    unsigned prog = 0;
    if (vs && fs) {
        unsigned v = compile_shader(GL_VERTEX_SHADER, vs, vert_name);
        unsigned f = compile_shader(GL_FRAGMENT_SHADER, fs, frag_name);
        if (v && f) {
            prog = glCreateProgram();
            glAttachShader(prog, v);
            glAttachShader(prog, f);
            glLinkProgram(prog);
            int ok = 0;
            glGetProgramiv(prog, GL_LINK_STATUS, &ok);
            if (!ok) {
                char log[4096];
                glGetProgramInfoLog(prog, sizeof(log), NULL, log);
                fprintf(stderr, "[renderer] link error (%s + %s):\n%s\n", vert_name, frag_name, log);
                glDeleteProgram(prog);
                prog = 0;
            }
        }
        if (v) glDeleteShader(v);
        if (f) glDeleteShader(f);
    }
    free(vs);
    free(fs);
    return prog;
}

unsigned renderer_load_program(const char *root, const char *vert_name, const char *frag_name)
{
    return load_program_defines(root, vert_name, frag_name, NULL);
}

static void cache_uniforms(Renderer *r, FactoryVariant variant)
{
    unsigned p = r->prog_factory[variant];
    FactoryUniforms *u = &r->u[variant];
#define LOC(field, name) u->field = glGetUniformLocation(p, name)
    LOC(model, "u_model"); LOC(normal, "u_normal_matrix"); LOC(view, "u_view"); LOC(projection, "u_projection");
    LOC(light_vp, "u_light_view_projection"); LOC(uv_offset, "u_uv_offset");
    LOC(base_color, "u_base_color"); LOC(metallic, "u_metallic"); LOC(roughness, "u_roughness");
    LOC(emissive, "u_emissive"); LOC(has_base_tex, "u_has_base_tex"); LOC(base_tex, "u_base_tex");
    LOC(has_emissive_tex, "u_has_emissive_tex"); LOC(emissive_tex, "u_emissive_tex"); LOC(tint, "u_tint");
    LOC(alpha_cutoff, "u_alpha_cutoff"); LOC(camera_pos, "u_camera_pos");
    LOC(sun_dir, "u_sun_dir"); LOC(sun_color, "u_sun_color"); LOC(sky_ambient, "u_sky_ambient");
    LOC(ground_ambient, "u_ground_ambient"); LOC(point_count, "u_point_count"); LOC(point_pos, "u_point_pos");
    LOC(point_color, "u_point_color"); LOC(point_range, "u_point_range"); LOC(shadow_map, "u_shadow_map");
    LOC(shadows, "u_shadows"); LOC(shadow_texel, "u_shadow_texel"); LOC(fog_color, "u_fog_color");
    LOC(fog_density, "u_fog_density"); LOC(enable_ambient, "u_enable_ambient");
    LOC(enable_diffuse, "u_enable_diffuse"); LOC(enable_specular, "u_enable_specular");
    LOC(debug_view, "u_debug_view"); LOC(znear, "u_near"); LOC(zfar, "u_far");
    LOC(ao_tex, "u_ao_tex"); LOC(ssao, "u_ssao"); LOC(ao_viewport, "u_ao_viewport"); /* SSAO (feature 09) */
    LOC(has_normal_tex, "u_has_normal_tex"); LOC(normal_tex, "u_normal_tex"); LOC(normal_scale, "u_normal_scale");
    LOC(csm_map, "u_csm_map"); LOC(csm_on, "u_csm_on"); LOC(csm_vp, "u_csm_view_projection"); /* feature 11 */
    LOC(csm_split, "u_csm_split"); LOC(csm_band, "u_csm_band"); LOC(csm_texel, "u_csm_texel");
#undef LOC
}

static bool create_shadow_target(int size, unsigned *tex, unsigned *fbo)
{
    glGenTextures(1, tex);
    glBindTexture(GL_TEXTURE_2D, *tex);
    glTexImage2D(GL_TEXTURE_2D, 0, GL_DEPTH_COMPONENT16, size, size, 0, GL_DEPTH_COMPONENT, GL_UNSIGNED_SHORT, NULL);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_COMPARE_MODE, GL_COMPARE_REF_TO_TEXTURE);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_COMPARE_FUNC, GL_LEQUAL);
    glGenFramebuffers(1, fbo);
    glBindFramebuffer(GL_FRAMEBUFFER, *fbo);
    glFramebufferTexture2D(GL_FRAMEBUFFER, GL_DEPTH_ATTACHMENT, GL_TEXTURE_2D, *tex, 0);
    glDrawBuffer(GL_NONE);
    glReadBuffer(GL_NONE);
    bool ok = glCheckFramebufferStatus(GL_FRAMEBUFFER) == GL_FRAMEBUFFER_COMPLETE;
    if (!ok) fprintf(stderr, "[renderer] shadow framebuffer incomplete\n");
    glBindFramebuffer(GL_FRAMEBUFFER, 0);
    return ok;
}

bool renderer_init(Renderer *r, const char *root)
{
    memset(r, 0, sizeof(*r));
    r->prog_factory[FACTORY_OPAQUE] = renderer_load_program(root, "factory.vert", "factory.frag");
    r->prog_factory[FACTORY_ALPHA_TEST] = load_program_defines(root, "factory.vert", "factory.frag", "#define ALPHA_TEST");
    r->prog_shadow = renderer_load_program(root, "shadow.vert", "shadow.frag");
    r->prog_lines = renderer_load_program(root, "lines.vert", "lines.frag");
    r->prog_sky = renderer_load_program(root, "sky.vert", "sky.frag");
    r->prog_beam = renderer_load_program(root, "inspection.vert", "inspection.frag");
    if (!r->prog_factory[FACTORY_OPAQUE] || !r->prog_factory[FACTORY_ALPHA_TEST] || !r->prog_shadow || !r->prog_lines || !r->prog_sky || !r->prog_beam) {
        fprintf(stderr, "[renderer] shader setup failed\n");
        return false;
    }
    cache_uniforms(r, FACTORY_OPAQUE);
    cache_uniforms(r, FACTORY_ALPHA_TEST);

    /* SSAO (feature 09): prepass variants of the factory program plus its own passes. */
    r->prog_factory[FACTORY_SSAO_PREPASS] = renderer_load_program(root, "ssao_prepass.vert", "ssao_prepass.frag");
    r->prog_factory[FACTORY_SSAO_PREPASS_ALPHA_TEST] =
        load_program_defines(root, "ssao_prepass.vert", "ssao_prepass.frag", "#define ALPHA_TEST");
    if (!r->prog_factory[FACTORY_SSAO_PREPASS] || !r->prog_factory[FACTORY_SSAO_PREPASS_ALPHA_TEST] ||
        !ssao_init(&r->ssao, root)) {
        fprintf(stderr, "[renderer] SSAO setup failed\n");
        return false;
    }
    cache_uniforms(r, FACTORY_SSAO_PREPASS);
    cache_uniforms(r, FACTORY_SSAO_PREPASS_ALPHA_TEST);
    r->settings.ssao = true;

    /* Shadow map (sampled with hardware depth comparison, sampler2DShadow) and the
     * static-caster cache it is refreshed from each frame. 16-bit depth: the light
     * box is about 65 m deep, so one step is 1 mm, well below the shadow bias. */
    r->shadow_size = SHADOW_MAP_SIZE;
    if (!create_shadow_target(r->shadow_size, &r->shadow_tex, &r->shadow_fbo) ||
        !create_shadow_target(r->shadow_size, &r->shadow_static_tex, &r->shadow_static_fbo))
        return false;
    r->csm_size = CSM_SIZE; /* feature 11: cascade 0, re-rendered every frame */
    r->roof_size = ROOF_MAP_SIZE;
    if (!create_shadow_target(r->csm_size, &r->csm_tex, &r->csm_fbo) ||
        !create_shadow_target(r->roof_size, &r->roof_tex, &r->roof_fbo) || !shafts_init(&r->shafts, root))
        return false;

    glGenVertexArrays(1, &r->empty_vao);
    glGenVertexArrays(1, &r->line_vao);
    glGenBuffers(1, &r->line_vbo);
    glBindVertexArray(r->line_vao);
    glBindBuffer(GL_ARRAY_BUFFER, r->line_vbo);
    glEnableVertexAttribArray(0);
    glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, sizeof(LineVertex), (void *)offsetof(LineVertex, pos));
    glEnableVertexAttribArray(1);
    glVertexAttribPointer(1, 4, GL_FLOAT, GL_FALSE, sizeof(LineVertex), (void *)offsetof(LineVertex, color));

    glGenVertexArrays(1, &r->beam_vao);
    glGenBuffers(1, &r->beam_vbo);
    glBindVertexArray(r->beam_vao);
    glBindBuffer(GL_ARRAY_BUFFER, r->beam_vbo);
    glEnableVertexAttribArray(0);
    glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, 5 * sizeof(float), (void *)0);
    glEnableVertexAttribArray(1);
    glVertexAttribPointer(1, 2, GL_FLOAT, GL_FALSE, 5 * sizeof(float), (void *)(3 * sizeof(float)));
    glBindVertexArray(0);

    glGenQueries(RENDER_PASS_COUNT, r->pass_query);
    if (!post_init(&r->post, root)) return false; /* feature 10 */

    r->settings.shadows = r->settings.ambient = r->settings.diffuse = r->settings.specular = true;
    r->settings.show_roof = true;
    r->settings.normal_maps = r->settings.bloom = r->settings.reflections = true; /* feature 10 */
    r->settings.light_shafts = true; /* feature 11 */
    return true;
}

void renderer_shutdown(Renderer *r)
{
    glDeleteProgram(r->prog_factory[FACTORY_OPAQUE]);
    glDeleteProgram(r->prog_factory[FACTORY_ALPHA_TEST]);
    glDeleteProgram(r->prog_factory[FACTORY_SSAO_PREPASS]); /* SSAO (feature 09) */
    glDeleteProgram(r->prog_factory[FACTORY_SSAO_PREPASS_ALPHA_TEST]);
    ssao_shutdown(&r->ssao);
    glDeleteProgram(r->prog_shadow);
    glDeleteProgram(r->prog_lines);
    glDeleteProgram(r->prog_sky);
    glDeleteProgram(r->prog_beam);
    glDeleteFramebuffers(1, &r->shadow_fbo);
    glDeleteTextures(1, &r->shadow_tex);
    glDeleteFramebuffers(1, &r->shadow_static_fbo);
    glDeleteTextures(1, &r->shadow_static_tex);
    glDeleteFramebuffers(1, &r->csm_fbo); /* feature 11 */
    glDeleteTextures(1, &r->csm_tex);
    glDeleteFramebuffers(1, &r->roof_fbo);
    glDeleteTextures(1, &r->roof_tex);
    shafts_shutdown(&r->shafts);
    glDeleteVertexArrays(1, &r->empty_vao);
    glDeleteVertexArrays(1, &r->line_vao);
    glDeleteBuffers(1, &r->line_vbo);
    glDeleteVertexArrays(1, &r->beam_vao);
    glDeleteBuffers(1, &r->beam_vbo);
    glDeleteQueries(RENDER_PASS_COUNT, r->pass_query);
    post_shutdown(&r->post); /* feature 10 */
    free(r->lines[0]);
    free(r->lines[1]);
}

void renderer_begin(Renderer *r, const Camera *cam, int vx, int vy, int vw, int vh, float time)
{
    r->view = cam->view;
    r->projection = cam->projection;
    r->view_projection = cam->view_projection;
    r->inverse_view_projection = cam->inverse_view_projection;
    r->camera_pos = cam->eye;
    r->light_focus = cam->free_mode ? cam->look_target : cam->orbit.target;
    r->znear = cam->znear;
    r->zfar = cam->zfar;
    r->vp_x = vx; r->vp_y = vy; r->vp_w = vw; r->vp_h = vh;
    r->time = time;
    r->instance_count = 0;
    r->beam_count = 0;
    r->line_count[0] = r->line_count[1] = 0;
    r->draw_calls = 0;
    r->triangles = 0;
    lighting_select_point_lights(&r->lighting, r->light_focus);
    r->light_vp = lighting_light_view_projection(&r->lighting);

    /* feature 11: cascade 0 encloses the view-frustum slice [near, split] in a sphere
     * (fixed size while the camera turns) and is snapped to whole texels. */
    r->csm_on = false;
    if (!cam->orthographic) {
        float depth, radius;
        daylight_slice_sphere(cam->znear, CSM_SPLIT_DISTANCE, tanf(cam->fov_y * 0.5f), cam->aspect, &depth, &radius);
        radius *= 1.0f + 2.0f * CSM_EDGE_TEXELS / (float)r->csm_size;
        Vec3 forward = vec3(-cam->view.m[2], -cam->view.m[6], -cam->view.m[10]); /* -row 2 of the view matrix */
        Vec3 center = vec3_add(cam->eye, vec3_scale(forward, depth));
        r->csm_vp = daylight_cascade_matrix(r->lighting.sun_dir, r->lighting.shadow_bounds, center, radius, r->csm_size);
        r->csm_center = center;
        r->csm_radius = radius;
        r->csm_on = true;
    }
}

void renderer_submit(Renderer *r, const Model *m, int mesh, Mat4 world, const float tint[4], const float *emissive,
                     bool cast_shadow)
{
    if (mesh < 0 || r->instance_count >= RENDER_MAX_INSTANCES) return;
    MeshInstance *in = &r->instances[r->instance_count++];
    in->model = m;
    in->mesh = mesh;
    in->world = world;
    for (int i = 0; i < 4; ++i) in->tint[i] = tint ? tint[i] : 1.0f;
    in->emissive_set = emissive != NULL;
    if (emissive) memcpy(in->emissive, emissive, sizeof(in->emissive));
    in->cast_shadow = cast_shadow;
}

void renderer_line(Renderer *r, Vec3 a, Vec3 b, Vec4 c, bool on_top)
{
    int k = on_top ? 1 : 0;
    if (r->line_count[k] + 2 > r->line_cap[k]) {
        int cap = r->line_cap[k] ? r->line_cap[k] * 2 : 4096;
        LineVertex *nl = realloc(r->lines[k], sizeof(LineVertex) * (size_t)cap);
        if (!nl) return;
        r->lines[k] = nl;
        r->line_cap[k] = cap;
    }
    LineVertex *v = &r->lines[k][r->line_count[k]];
    v[0] = (LineVertex){{a.x, a.y, a.z}, {c.x, c.y, c.z, c.w}};
    v[1] = (LineVertex){{b.x, b.y, b.z}, {c.x, c.y, c.z, c.w}};
    r->line_count[k] += 2;
}

void renderer_polyline(Renderer *r, const Vec3 *pts, int n, Vec4 c, bool on_top)
{
    for (int i = 0; i + 1 < n; ++i) renderer_line(r, pts[i], pts[i + 1], c, on_top);
}

void renderer_obb(Renderer *r, const OBB *box, Vec4 c, bool on_top)
{
    Vec3 p[8];
    obb_corners(box, p);
    static const int e[12][2] = {{0, 1}, {2, 3}, {4, 5}, {6, 7}, {0, 2}, {1, 3}, {4, 6}, {5, 7}, {0, 4}, {1, 5}, {2, 6}, {3, 7}};
    for (int i = 0; i < 12; ++i) renderer_line(r, p[e[i][0]], p[e[i][1]], c, on_top);
}

void renderer_aabb(Renderer *r, AABB box, Vec4 c, bool on_top)
{
    OBB o = obb_from_aabb(box);
    renderer_obb(r, &o, c, on_top);
}

void renderer_axes(Renderer *r, Mat4 f, float s, bool on_top)
{
    Vec3 o = mat4_get_translation(f);
    renderer_line(r, o, vec3_add(o, vec3_scale(vec3_normalize(mat4_get_column3(f, 0)), s)), vec4(0.95f, 0.25f, 0.2f, 1), on_top);
    renderer_line(r, o, vec3_add(o, vec3_scale(vec3_normalize(mat4_get_column3(f, 1)), s)), vec4(0.3f, 0.85f, 0.3f, 1), on_top);
    renderer_line(r, o, vec3_add(o, vec3_scale(vec3_normalize(mat4_get_column3(f, 2)), s)), vec4(0.3f, 0.5f, 1.0f, 1), on_top);
}

void renderer_beam(Renderer *r, const Vec3 corners[4], Vec3 color, float intensity)
{
    if (r->beam_count >= RENDER_MAX_BEAMS) return;
    Beam *b = &r->beams[r->beam_count++];
    memcpy(b->corners, corners, sizeof(b->corners));
    b->color = color;
    b->intensity = intensity;
}

/* ------------------------------------------------------------------ */

static void set_mat4(int loc, Mat4 m) { glUniformMatrix4fv(loc, 1, GL_FALSE, m.m); }

static const Material DEFAULT_MATERIAL = {"default", {0.7f, 0.7f, 0.7f, 1.0f}, 0.0f, 0.6f, {0, 0, 0}, -1, -1,
                                          -1, 1.0f, ALPHA_OPAQUE, 0.5f, false};

static const Material *material_of(const Model *m, int index)
{
    return (index >= 0 && index < m->material_count) ? &m->materials[index] : &DEFAULT_MATERIAL;
}

static void bind_material(Renderer *r, const Model *m, const Material *mt, const float tint[4], const float *emissive,
                          const float uv_offset[2])
{
    const FactoryUniforms *u = &r->u[r->variant];
    glUniform4fv(u->base_color, 1, mt->base_color);
    glUniform1f(u->metallic, mt->metallic);
    glUniform1f(u->roughness, mt->roughness);
    glUniform3fv(u->emissive, 1, emissive ? emissive : mt->emissive);
    glUniform4fv(u->tint, 1, tint);
    glUniform1f(u->alpha_cutoff, mt->alpha_mode == ALPHA_MASK ? mt->alpha_cutoff : 0.0f);
    glUniform2fv(u->uv_offset, 1, uv_offset);
    bool has_base = mt->base_texture >= 0;
    glUniform1i(u->has_base_tex, has_base);
    glActiveTexture(GL_TEXTURE0);
    glBindTexture(GL_TEXTURE_2D, has_base ? m->textures[mt->base_texture] : 0);
    bool has_em = mt->emissive_texture >= 0 && !emissive;
    glUniform1i(u->has_emissive_tex, has_em);
    glActiveTexture(GL_TEXTURE1);
    glBindTexture(GL_TEXTURE_2D, has_em ? m->textures[mt->emissive_texture] : 0);
    /* feature 10: normal map, only bound for materials that have one */
    bool has_nrm = mt->normal_texture >= 0 && r->settings.normal_maps;
    glUniform1i(u->has_normal_tex, has_nrm);
    if (has_nrm) {
        glUniform1f(u->normal_scale, mt->normal_scale);
        glActiveTexture(GL_TEXTURE0 + TEX_UNIT_NORMAL);
        glBindTexture(GL_TEXTURE_2D, m->textures[mt->normal_texture]);
    }
    if (mt->double_sided || mt->alpha_mode != ALPHA_OPAQUE) glDisable(GL_CULL_FACE);
    else glEnable(GL_CULL_FACE);
}

/* Feature 12: per-node emissive map (live video wall and andon screens) in place of the
 * material's own; the material's emissive factor still sets the brightness. */
static void bind_emissive_override(Renderer *r, unsigned tex)
{
    glUniform1i(r->u[r->variant].has_emissive_tex, 1);
    glActiveTexture(GL_TEXTURE1);
    glBindTexture(GL_TEXTURE_2D, tex);
}

static void draw_elements(Renderer *r, unsigned vao, int count)
{
    glBindVertexArray(vao);
    glDrawElements(GL_TRIANGLES, count, GL_UNSIGNED_INT, 0);
    r->draw_calls++;
    r->triangles += count / 3;
}

static bool roof_hidden(const Renderer *r)
{
    return !r->settings.show_roof || r->camera_pos.y > RENDER_ROOF_CUTAWAY_HEIGHT;
}

/* Bind a shadow target with depth-only state; returns the u_model location. */
static int begin_shadow_target(Renderer *r, unsigned fbo)
{
    glBindFramebuffer(GL_FRAMEBUFFER, fbo);
    glViewport(0, 0, r->shadow_size, r->shadow_size);
    glEnable(GL_DEPTH_TEST);
    glDisable(GL_CULL_FACE);
    glEnable(GL_POLYGON_OFFSET_FILL);
    glPolygonOffset(2.0f, 4.0f);
    glUseProgram(r->prog_shadow);
    set_mat4(glGetUniformLocation(r->prog_shadow, "u_light_view_projection"), r->light_vp);
    return glGetUniformLocation(r->prog_shadow, "u_model");
}

/* ---- feature 11: cascaded shadow maps and the roof occluder map ------------
 * The roof is flagged noshadow (the sun stands for the light from the many
 * skylights), so its trusses and purlins go into a separate map with cascade 1's
 * light camera, sampled only by the light shafts: they cut the beams without
 * striping the whole hall. Material names are stable (materials.py). */
static bool roof_structure(const Material *mt)
{
    return mt->alpha_mode == ALPHA_OPAQUE &&
           (strcmp(mt->name, "M_StructuralSteelBlue") == 0 || strcmp(mt->name, "M_SteelPaintedGrey") == 0);
}

static void roof_occluder_pass(Renderer *r, Model *const *models, int count)
{
    glBindFramebuffer(GL_FRAMEBUFFER, r->roof_fbo);
    glViewport(0, 0, r->roof_size, r->roof_size);
    glClear(GL_DEPTH_BUFFER_BIT);
    set_mat4(glGetUniformLocation(r->prog_shadow, "u_model"), mat4_identity());
    for (int mi = 0; mi < count; ++mi) {
        const Model *m = models[mi];
        for (int b = 0; b < m->batch_count; ++b) {
            const Batch *bt = &m->batches[b];
            if (bt->roof && roof_structure(material_of(m, bt->material))) draw_elements(r, bt->vao, bt->index_count);
        }
    }
}

/* Receivers that use cascade 0 lie inside the slice sphere (centre c, radius
 * rad in shadow-map coordinates). A caster matters if its light-space box meets
 * the sphere's disc in x/y and some part of it is nearer the light (smaller
 * depth) than the far side of the sphere. */
typedef struct { Vec3 c; float rad, depth_far; } CascadeCull;

static bool in_cascade(Mat4 vp, const CascadeCull *k, AABB b)
{
    Vec3 lo = vec3(1e30f, 1e30f, 1e30f), hi = vec3(-1e30f, -1e30f, -1e30f);
    for (int i = 0; i < 8; ++i) {
        Vec3 p = mat4_transform_point(vp, vec3((i & 1) ? b.max.x : b.min.x, (i & 2) ? b.max.y : b.min.y,
                                               (i & 4) ? b.max.z : b.min.z));
        lo = vec3_min(lo, p);
        hi = vec3_max(hi, p);
    }
    if (lo.z > k->depth_far) return false;
    float dx = fmaxf(fmaxf(lo.x - k->c.x, k->c.x - hi.x), 0.0f), dy = fmaxf(fmaxf(lo.y - k->c.y, k->c.y - hi.y), 0.0f);
    return dx * dx + dy * dy <= k->rad * k->rad;
}

static void draw_mesh_casters(Renderer *r, const Model *m, int mesh_index)
{
    const Mesh *mesh = &m->meshes[mesh_index];
    for (int p = 0; p < mesh->primitive_count; ++p) {
        const Primitive *pr = &m->prims[mesh->first_primitive + p];
        if (material_of(m, pr->material)->alpha_mode == ALPHA_OPAQUE) draw_elements(r, pr->vao, pr->index_count);
    }
}

/* Cascade 0: every caster whose AABB meets the cascade square, drawn per node
 * (the static batches span the whole hall and cannot be culled). */
static void cascade0_pass(Renderer *r, Model *const *models, int count)
{
    glBindFramebuffer(GL_FRAMEBUFFER, r->csm_fbo);
    glViewport(0, 0, r->csm_size, r->csm_size);
    glEnable(GL_DEPTH_TEST);
    glDepthMask(GL_TRUE);
    glDisable(GL_CULL_FACE);
    glEnable(GL_POLYGON_OFFSET_FILL);
    glPolygonOffset(2.0f, 4.0f);
    glClear(GL_DEPTH_BUFFER_BIT);
    glUseProgram(r->prog_shadow);
    set_mat4(glGetUniformLocation(r->prog_shadow, "u_light_view_projection"), r->csm_vp);
    int loc_model = glGetUniformLocation(r->prog_shadow, "u_model");
    /* Orthographic light camera: one metre is the same NDC distance everywhere, so the
     * sphere radius scales by the length of the matrix rows (x/y equal, z separate). */
    const float *v = r->csm_vp.m;
    CascadeCull k;
    k.c = mat4_transform_point(r->csm_vp, r->csm_center);
    k.rad = r->csm_radius * sqrtf(v[0] * v[0] + v[4] * v[4] + v[8] * v[8]);
    k.depth_far = k.c.z + r->csm_radius * sqrtf(v[2] * v[2] + v[6] * v[6] + v[10] * v[10]);
    for (int mi = 0; mi < count; ++mi) {
        const Model *m = models[mi];
        for (int i = 0; i < m->node_count; ++i) {
            const ModelNode *n = &m->nodes[i];
            if (n->mesh < 0 || !n->visible || !n->cast_shadow) continue;
            if (!in_cascade(r->csm_vp, &k, model_node_bounds(m, i))) continue;
            set_mat4(loc_model, n->world);
            draw_mesh_casters(r, m, n->mesh);
        }
    }
    for (int i = 0; i < r->instance_count; ++i) {
        const MeshInstance *in = &r->instances[i];
        if (!in->cast_shadow) continue;
        if (!in_cascade(r->csm_vp, &k, aabb_transform(in->model->meshes[in->mesh].bounds, in->world))) continue;
        set_mat4(loc_model, in->world);
        draw_mesh_casters(r, in->model, in->mesh);
    }
    glDisable(GL_POLYGON_OFFSET_FILL);
    glBindFramebuffer(GL_FRAMEBUFFER, 0);
}

/* Shadow pass: depth only, every opaque caster. Static batches never move and
 * the light is fixed, so they are drawn once into a cache; each frame copies
 * the cache and adds the moving casters on top. */
static void shadow_pass(Renderer *r, Model *const *models, int count)
{
    glDisable(GL_SCISSOR_TEST); /* the scissor would also clip the cache copy */
    if (!r->shadow_static_valid || memcmp(&r->shadow_static_light_vp, &r->light_vp, sizeof(Mat4)) != 0) {
        int loc = begin_shadow_target(r, r->shadow_static_fbo);
        glClear(GL_DEPTH_BUFFER_BIT);
        set_mat4(loc, mat4_identity());
        for (int mi = 0; mi < count; ++mi) {
            const Model *m = models[mi];
            for (int b = 0; b < m->batch_count; ++b) {
                const Batch *bt = &m->batches[b];
                if (!bt->cast_shadow || material_of(m, bt->material)->alpha_mode != ALPHA_OPAQUE) continue;
                draw_elements(r, bt->vao, bt->index_count);
            }
        }
        roof_occluder_pass(r, models, count); /* feature 11: same light camera, redrawn with the cache */
        r->shadow_static_light_vp = r->light_vp;
        r->shadow_static_valid = true;
    }
    glBindFramebuffer(GL_READ_FRAMEBUFFER, r->shadow_static_fbo);
    glBindFramebuffer(GL_DRAW_FRAMEBUFFER, r->shadow_fbo);
    glBlitFramebuffer(0, 0, r->shadow_size, r->shadow_size, 0, 0, r->shadow_size, r->shadow_size,
                      GL_DEPTH_BUFFER_BIT, GL_NEAREST);
    int loc_model = begin_shadow_target(r, r->shadow_fbo);

    for (int mi = 0; mi < count; ++mi) {
        const Model *m = models[mi];
        for (int i = 0; i < m->node_count; ++i) {
            const ModelNode *n = &m->nodes[i];
            if (!n->animated || n->mesh < 0 || !n->visible || !n->cast_shadow) continue;
            set_mat4(loc_model, n->world);
            const Mesh *mesh = &m->meshes[n->mesh];
            for (int p = 0; p < mesh->primitive_count; ++p) {
                const Primitive *pr = &m->prims[mesh->first_primitive + p];
                if (material_of(m, pr->material)->alpha_mode != ALPHA_OPAQUE) continue;
                draw_elements(r, pr->vao, pr->index_count);
            }
        }
    }
    for (int i = 0; i < r->instance_count; ++i) {
        const MeshInstance *in = &r->instances[i];
        if (!in->cast_shadow) continue;
        set_mat4(loc_model, in->world);
        const Mesh *mesh = &in->model->meshes[in->mesh];
        for (int p = 0; p < mesh->primitive_count; ++p)
            draw_elements(r, in->model->prims[mesh->first_primitive + p].vao,
                          in->model->prims[mesh->first_primitive + p].index_count);
    }
    glDisable(GL_POLYGON_OFFSET_FILL);
    glBindFramebuffer(GL_FRAMEBUFFER, 0);
}

/* Make a factory shader variant current and give it this frame's uniforms. */
static void use_factory_program(Renderer *r, FactoryVariant variant)
{
    r->variant = variant;
    glUseProgram(r->prog_factory[variant]);
    const FactoryUniforms *u = &r->u[variant];
    const Lighting *L = &r->lighting;
    const RenderSettings *s = &r->settings;
    set_mat4(u->view, r->view);
    set_mat4(u->projection, r->projection);
    set_mat4(u->light_vp, r->light_vp);
    glUniform3f(u->camera_pos, r->camera_pos.x, r->camera_pos.y, r->camera_pos.z);
    glUniform3f(u->sun_dir, L->sun_dir.x, L->sun_dir.y, L->sun_dir.z);
    glUniform3f(u->sun_color, L->sun_color.x, L->sun_color.y, L->sun_color.z);
    glUniform3f(u->sky_ambient, L->sky_ambient.x, L->sky_ambient.y, L->sky_ambient.z);
    glUniform3f(u->ground_ambient, L->ground_ambient.x, L->ground_ambient.y, L->ground_ambient.z);
    glUniform3f(u->fog_color, L->fog_color.x, L->fog_color.y, L->fog_color.z);
    glUniform1f(u->fog_density, L->fog_density);
    glUniform1i(u->point_count, L->point_count);
    glUniform3fv(u->point_pos, L->point_count, &L->point_pos[0].x);
    glUniform3fv(u->point_color, L->point_count, &L->point_color[0].x);
    glUniform1fv(u->point_range, L->point_count, L->point_range);
    glUniform1i(u->base_tex, 0);
    glUniform1i(u->emissive_tex, 1);
    glUniform1i(u->shadow_map, 2);
    glUniform1i(u->normal_tex, TEX_UNIT_NORMAL); /* feature 10 */
    glActiveTexture(GL_TEXTURE2);
    glBindTexture(GL_TEXTURE_2D, r->shadow_tex);
    glUniform1i(u->shadows, s->shadows && r->shafts.day.sun_up); /* feature 11: sun below the horizon */
    /* feature 11: cascade 0 */
    glUniform1i(u->csm_map, CSM_TEXTURE_UNIT);
    glActiveTexture(GL_TEXTURE0 + CSM_TEXTURE_UNIT);
    glBindTexture(GL_TEXTURE_2D, r->csm_tex);
    glUniform1i(u->csm_on, r->csm_on);
    set_mat4(u->csm_vp, r->csm_vp);
    glUniform1f(u->csm_split, CSM_SPLIT_DISTANCE);
    glUniform1f(u->csm_band, CSM_BLEND_BAND);
    glUniform1f(u->csm_texel, 1.0f / (float)r->csm_size);
    glUniform1f(u->shadow_texel, 1.0f / (float)r->shadow_size);
    glUniform1i(u->enable_ambient, s->ambient);
    glUniform1i(u->enable_diffuse, s->diffuse);
    glUniform1i(u->enable_specular, s->specular);
    glUniform1i(u->debug_view, s->debug_view);
    glUniform1f(u->znear, r->znear);
    glUniform1f(u->zfar, r->zfar);

    /* SSAO (feature 09): blurred half-resolution AO covering the 3D viewport. */
    bool ao = s->ssao && r->ssao.width > 0;
    glUniform1i(u->ssao, ao);
    glUniform1i(u->ao_tex, RENDER_AO_TEXTURE_UNIT);
    /* The main pass draws into the viewport-sized HDR target (feature 10), origin (0, 0). */
    glUniform4f(u->ao_viewport, 0.0f, 0.0f, 1.0f / (float)r->vp_w, 1.0f / (float)r->vp_h);
    glActiveTexture(GL_TEXTURE0 + RENDER_AO_TEXTURE_UNIT);
    glBindTexture(GL_TEXTURE_2D, ao ? ssao_result(&r->ssao) : 0);
}

typedef enum { DRAW_OPAQUE, DRAW_ALPHA_TEST, DRAW_BLEND } DrawClass;

/* `alpha` is the per-draw tint alpha: a faded product instance is blended. */
static DrawClass draw_class(const Material *mt, float alpha)
{
    if (mt->alpha_mode == ALPHA_BLEND || alpha < 0.999f) return DRAW_BLEND;
    return mt->alpha_mode == ALPHA_MASK ? DRAW_ALPHA_TEST : DRAW_OPAQUE;
}

/* One colour pass over everything of one draw class. */
static void color_pass(Renderer *r, Model *const *models, int count, DrawClass cls)
{
    const FactoryUniforms *u = &r->u[r->variant];
    static const float ONE[4] = {1, 1, 1, 1};
    static const float ZERO2[2] = {0, 0};
    bool hide_roof = roof_hidden(r);

    set_mat4(u->model, mat4_identity());
    set_mat4(u->normal, mat4_identity());
    for (int mi = 0; mi < count; ++mi) {
        const Model *m = models[mi];
        for (int b = 0; b < m->batch_count; ++b) {
            const Batch *bt = &m->batches[b];
            const Material *mt = material_of(m, bt->material);
            if (draw_class(mt, 1.0f) != cls || (bt->roof && hide_roof)) continue;
            bind_material(r, m, mt, ONE, NULL, ZERO2);
            draw_elements(r, bt->vao, bt->index_count);
        }
    }
    for (int mi = 0; mi < count; ++mi) {
        const Model *m = models[mi];
        for (int i = 0; i < m->node_count; ++i) {
            const ModelNode *n = &m->nodes[i];
            if (!n->animated || n->mesh < 0 || !n->visible || (n->roof && hide_roof)) continue;
            const Mesh *mesh = &m->meshes[n->mesh];
            bool matrices_set = false;
            for (int p = 0; p < mesh->primitive_count; ++p) {
                const Primitive *pr = &m->prims[mesh->first_primitive + p];
                const Material *mt = material_of(m, pr->material);
                if (draw_class(mt, 1.0f) != cls) continue;
                if (!matrices_set) {
                    set_mat4(u->model, n->world);
                    set_mat4(u->normal, mat4_normal_matrix(n->world));
                    matrices_set = true;
                }
                bind_material(r, m, mt, n->tint, n->emissive_set ? n->emissive : NULL, n->uv_offset);
                if (n->emissive_texture_override) bind_emissive_override(r, n->emissive_texture_override); /* feature 12 */
                draw_elements(r, pr->vao, pr->index_count);
            }
        }
    }
    for (int i = 0; i < r->instance_count; ++i) {
        const MeshInstance *in = &r->instances[i];
        const Mesh *mesh = &in->model->meshes[in->mesh];
        set_mat4(u->model, in->world);
        set_mat4(u->normal, mat4_normal_matrix(in->world));
        for (int p = 0; p < mesh->primitive_count; ++p) {
            const Primitive *pr = &in->model->prims[mesh->first_primitive + p];
            const Material *mt = material_of(in->model, pr->material);
            if (draw_class(mt, in->tint[3]) != cls) continue;
            bind_material(r, in->model, mt, in->tint, in->emissive_set ? in->emissive : NULL, ZERO2);
            draw_elements(r, pr->vao, pr->index_count);
        }
    }
}

static void draw_lines(Renderer *r, int k)
{
    if (r->line_count[k] == 0) return;
    glUseProgram(r->prog_lines);
    set_mat4(glGetUniformLocation(r->prog_lines, "u_view_projection"), r->view_projection);
    glBindVertexArray(r->line_vao);
    glBindBuffer(GL_ARRAY_BUFFER, r->line_vbo);
    glBufferData(GL_ARRAY_BUFFER, (GLsizeiptr)(sizeof(LineVertex) * (size_t)r->line_count[k]), r->lines[k],
                 GL_STREAM_DRAW);
    glDrawArrays(GL_LINES, 0, r->line_count[k]);
    r->draw_calls++;
}

static void draw_beams(Renderer *r)
{
    if (r->beam_count == 0) return;
    glUseProgram(r->prog_beam);
    set_mat4(glGetUniformLocation(r->prog_beam, "u_view_projection"), r->view_projection);
    glUniform1f(glGetUniformLocation(r->prog_beam, "u_time"), r->time);
    glBlendFunc(GL_SRC_ALPHA, GL_ONE);
    glBindVertexArray(r->beam_vao);
    glBindBuffer(GL_ARRAY_BUFFER, r->beam_vbo);
    for (int i = 0; i < r->beam_count; ++i) {
        const Beam *b = &r->beams[i];
        const Vec3 *c = b->corners;
        float v[6][5] = {
            {c[0].x, c[0].y, c[0].z, 0, 0}, {c[1].x, c[1].y, c[1].z, 1, 0}, {c[2].x, c[2].y, c[2].z, 1, 1},
            {c[0].x, c[0].y, c[0].z, 0, 0}, {c[2].x, c[2].y, c[2].z, 1, 1}, {c[3].x, c[3].y, c[3].z, 0, 1},
        };
        glBufferData(GL_ARRAY_BUFFER, sizeof(v), v, GL_STREAM_DRAW);
        glUniform3f(glGetUniformLocation(r->prog_beam, "u_color"), b->color.x, b->color.y, b->color.z);
        glUniform1f(glGetUniformLocation(r->prog_beam, "u_intensity"), b->intensity);
        glDrawArrays(GL_TRIANGLES, 0, 6);
        r->draw_calls++;
    }
    glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
}

void renderer_pass_begin(Renderer *r, RenderPass pass)
{
    if (r->profile) glBeginQuery(GL_TIME_ELAPSED, r->pass_query[pass]);
}

void renderer_pass_end(Renderer *r)
{
    if (r->profile) glEndQuery(GL_TIME_ELAPSED);
}

void renderer_pass_times_ms(Renderer *r, double ms[RENDER_PASS_COUNT])
{
    for (int i = 0; i < RENDER_PASS_COUNT; ++i) {
        GLuint64 ns = 0;
        if (r->profile) glGetQueryObjectui64v(r->pass_query[i], GL_QUERY_RESULT, &ns);
        ms[i] = (double)ns * 1e-6;
    }
}

void renderer_draw_shadows(Renderer *r, Model *const *models, int count)
{
    renderer_pass_begin(r, RENDER_PASS_SHADOW);
    /* feature 11: no sun shadows at night; cascade 0 after the whole-hall cascade 1 */
    bool sun = r->settings.shadows && r->shafts.day.sun_up;
    if (sun) shadow_pass(r, models, count);
    r->csm_on = r->csm_on && sun;
    if (r->csm_on) cascade0_pass(r, models, count);
    renderer_pass_end(r);
}

/* ---- SSAO (feature 09) ------------------------------------------------
 * The prepass is the ordinary colour pass with the prepass shader variants
 * bound, so it covers exactly what the main pass draws as opaque or
 * alpha-tested (static batches, animated nodes, instances, roof cut-away). */
void renderer_draw_ssao(Renderer *r, Model *const *models, int count)
{
    renderer_pass_begin(r, RENDER_PASS_SSAO);
    if (r->settings.ssao && ssao_begin_prepass(&r->ssao, r->vp_w, r->vp_h)) {
        use_factory_program(r, FACTORY_SSAO_PREPASS);
        color_pass(r, models, count, DRAW_OPAQUE);
        use_factory_program(r, FACTORY_SSAO_PREPASS_ALPHA_TEST);
        color_pass(r, models, count, DRAW_ALPHA_TEST);
        ssao_compute(&r->ssao, r->projection);
    }
    renderer_pass_end(r);
}

void renderer_draw(Renderer *r, Model *const *models, int count)
{
    renderer_pass_begin(r, RENDER_PASS_OPAQUE);
    /* feature 10: draw into the off-screen multisampled HDR target (viewport sized) */
    if (!post_begin_scene(&r->post, r->vp_w, r->vp_h)) {
        renderer_pass_end(r);
        return;
    }

    /* Sky behind everything. */
    glDisable(GL_DEPTH_TEST);
    glDisable(GL_CULL_FACE);
    glUseProgram(r->prog_sky);
    set_mat4(glGetUniformLocation(r->prog_sky, "u_inverse_view_projection"), r->inverse_view_projection);
    { /* feature 11: day/night sky */
        const DaylightState *d = &r->shafts.day;
        Vec3 to_sun = vec3_scale(d->sun_dir, -1.0f);
        glUniform3f(glGetUniformLocation(r->prog_sky, "u_zenith"), d->sky_zenith.x, d->sky_zenith.y, d->sky_zenith.z);
        glUniform3f(glGetUniformLocation(r->prog_sky, "u_horizon"), d->sky_horizon.x, d->sky_horizon.y, d->sky_horizon.z);
        glUniform3f(glGetUniformLocation(r->prog_sky, "u_ground"), d->fog_color.x, d->fog_color.y, d->fog_color.z);
        glUniform3f(glGetUniformLocation(r->prog_sky, "u_to_sun"), to_sun.x, to_sun.y, to_sun.z);
        glUniform1f(glGetUniformLocation(r->prog_sky, "u_night"), d->night);
    }
    glBindVertexArray(r->empty_vao);
    glDrawArrays(GL_TRIANGLES, 0, 3);

    /* Z-buffer hidden-surface removal: nearest fragment wins. */
    glEnable(GL_DEPTH_TEST);
    glDepthFunc(GL_LESS);
    glDepthMask(GL_TRUE);
    glCullFace(GL_BACK);
    glFrontFace(GL_CCW);
    if (r->settings.wireframe) glPolygonMode(GL_FRONT_AND_BACK, GL_LINE);
    use_factory_program(r, FACTORY_OPAQUE);
    color_pass(r, models, count, DRAW_OPAQUE);
    use_factory_program(r, FACTORY_ALPHA_TEST);
    color_pass(r, models, count, DRAW_ALPHA_TEST);
    renderer_pass_end(r);

    renderer_pass_begin(r, RENDER_PASS_BLEND);
    glEnable(GL_BLEND);
    glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
    glDepthMask(GL_FALSE);
    glDisable(GL_CULL_FACE);
    glUniform1i(r->u[r->variant].ssao, 0); /* SSAO (feature 09): AO texture holds the surface behind glass */
    color_pass(r, models, count, DRAW_BLEND); /* alpha-test variant, cutoff 0 unless MASK */
    if (r->settings.light_shafts && !r->settings.wireframe) shafts_draw(&r->shafts, r); /* feature 11 */
    if (r->settings.wireframe) glPolygonMode(GL_FRONT_AND_BACK, GL_FILL);
    draw_beams(r);
    if (r->effect_fn) r->effect_fn(r->effect_ctx, r); /* feature 04: welding sparks (additive, linear HDR) */
    glDepthMask(GL_TRUE);

    if (r->heatmap_overlay) heatmap_render_draw(r->heatmap_overlay, r->view_projection); /* feature 7 */
    draw_lines(r, 0);
    glDisable(GL_DEPTH_TEST);
    glDisable(GL_BLEND);
    glBindVertexArray(0);
    /* feature 10: resolve, floor reflections and bloom, all before the window clear */
    PostFrame pf = {r->settings.debug_view == 0 || r->settings.debug_view == RENDER_DEBUG_CASCADES /* feature 11 */, r->settings.bloom, r->settings.reflections, r->view, r->projection};
    post_end_scene(&r->post, &pf);
    renderer_pass_end(r);
}

/* feature 10: tone-mapped composite into the window viewport, then on-top lines. */
void renderer_composite(Renderer *r)
{
    /* Not timed separately: one full-screen pass (--bench "blend" includes the post passes). */
    glViewport(r->vp_x, r->vp_y, r->vp_w, r->vp_h);
    glEnable(GL_SCISSOR_TEST);
    glScissor(r->vp_x, r->vp_y, r->vp_w, r->vp_h);
    PostFrame pf = {r->settings.debug_view == 0 || r->settings.debug_view == RENDER_DEBUG_CASCADES /* feature 11 */, r->settings.bloom, r->settings.reflections, r->view, r->projection};
    post_composite(&r->post, &pf);
    glEnable(GL_BLEND);
    glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
    draw_lines(r, 1);
    glDisable(GL_BLEND);
    glDisable(GL_SCISSOR_TEST);
    glBindVertexArray(0);
}
