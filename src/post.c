/*
 * post.c - HDR scene target, bloom, floor reflections and tone-mapped composite
 * (feature 10). See post.h for the frame order.
 */
#include "post.h"

#include <glad/gl.h>
#include <stdio.h>
#include <string.h>

#include "renderer.h"

/* Bloom: soft-knee bright pass on linear HDR colour, then a 5-level chain. */
#define BLOOM_THRESHOLD 1.4f        /* linear HDR luminance where glow starts */
#define BLOOM_KNEE 0.7f             /* width of the soft transition below the threshold */
#define BLOOM_INTENSITY 0.045f      /* added to the scene before tone mapping */
#define BLOOM_UPSAMPLE_RADIUS 1.0f  /* tent filter radius in source texels */

/* Floor reflections: screen-space ray march on the plane y = FLOOR_Y only. */
#define SSR_FLOOR_Y 0.0f            /* world height of the hall floor (m) */
#define SSR_FLOOR_TOLERANCE 0.03f   /* pixels within this height of the plane count as floor */
#define SSR_STEPS 28                /* linear screen-space steps along the reflected ray */
#define SSR_REFINE_STEPS 5          /* binary-search steps after the first hit */
#define SSR_MAX_DISTANCE 16.0f      /* longest reflected ray in metres */
#define SSR_THICKNESS 0.6f          /* a ray this far behind the depth buffer is a miss (m) */
#define SSR_EDGE_FADE 0.12f         /* fade band at the screen border (fraction of the view) */
#define SSR_STRENGTH 0.55f          /* scales the Fresnel term */
#define SSR_MAX_WEIGHT 0.30f        /* epoxy sheen, never a mirror */
#define SSR_F0 0.04f                /* normal-incidence reflectance of a dielectric floor */
#define SSR_FLOOR_ROUGHNESS 0.35f   /* polished epoxy; widens the composite blur */
#define SSR_BLUR_TEXELS 4.0f        /* blur radius (half-res texels) at roughness 1 */

static const float POST_CLEAR_COLOR[4] = {0.12f, 0.13f, 0.14f, 1.0f};

static void delete_targets(PostFX *p)
{
    glDeleteFramebuffers(1, &p->msaa_fbo);
    glDeleteRenderbuffers(1, &p->msaa_color_rb);
    glDeleteRenderbuffers(1, &p->msaa_depth_rb);
    glDeleteFramebuffers(1, &p->resolve_fbo);
    glDeleteTextures(1, &p->color_tex);
    glDeleteTextures(1, &p->depth_tex);
    glDeleteFramebuffers(POST_BLOOM_LEVELS, p->bloom_fbo);
    glDeleteTextures(POST_BLOOM_LEVELS, p->bloom_tex);
    glDeleteFramebuffers(1, &p->ssr_fbo);
    glDeleteTextures(1, &p->ssr_tex);
    p->msaa_fbo = p->msaa_color_rb = p->msaa_depth_rb = p->resolve_fbo = p->color_tex = p->depth_tex = 0;
    memset(p->bloom_fbo, 0, sizeof(p->bloom_fbo));
    memset(p->bloom_tex, 0, sizeof(p->bloom_tex));
    p->ssr_fbo = p->ssr_tex = 0;
    p->width = p->height = 0;
}

static unsigned make_texture(GLenum internal, GLenum format, GLenum type, int w, int h)
{
    unsigned t;
    glGenTextures(1, &t);
    glBindTexture(GL_TEXTURE_2D, t);
    glTexImage2D(GL_TEXTURE_2D, 0, (GLint)internal, w, h, 0, format, type, NULL);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
    return t;
}

static bool check_fbo(const char *what)
{
    GLenum st = glCheckFramebufferStatus(GL_FRAMEBUFFER);
    if (st != GL_FRAMEBUFFER_COMPLETE) {
        fprintf(stderr, "[post] %s framebuffer incomplete (0x%x)\n", what, st);
        return false;
    }
    return true;
}

static bool color_target(unsigned *fbo, unsigned tex, const char *what)
{
    glGenFramebuffers(1, fbo);
    glBindFramebuffer(GL_FRAMEBUFFER, *fbo);
    glFramebufferTexture2D(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_TEXTURE_2D, tex, 0);
    return check_fbo(what);
}

static int half_size(int n) { return n / 2 > 1 ? n / 2 : 1; }

static bool create_targets(PostFX *p, int w, int h)
{
    delete_targets(p);
    p->width = w;
    p->height = h;

    /* Multisampled HDR scene: the window itself is single-sampled. */
    glGenRenderbuffers(1, &p->msaa_color_rb);
    glBindRenderbuffer(GL_RENDERBUFFER, p->msaa_color_rb);
    glRenderbufferStorageMultisample(GL_RENDERBUFFER, POST_MSAA_SAMPLES, GL_R11F_G11F_B10F, w, h);
    glGenRenderbuffers(1, &p->msaa_depth_rb);
    glBindRenderbuffer(GL_RENDERBUFFER, p->msaa_depth_rb);
    glRenderbufferStorageMultisample(GL_RENDERBUFFER, POST_MSAA_SAMPLES, GL_DEPTH_COMPONENT24, w, h);
    glGenFramebuffers(1, &p->msaa_fbo);
    glBindFramebuffer(GL_FRAMEBUFFER, p->msaa_fbo);
    glFramebufferRenderbuffer(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_RENDERBUFFER, p->msaa_color_rb);
    glFramebufferRenderbuffer(GL_FRAMEBUFFER, GL_DEPTH_ATTACHMENT, GL_RENDERBUFFER, p->msaa_depth_rb);
    bool ok = check_fbo("multisampled scene");

    /* Resolved scene colour and depth. */
    p->color_tex = make_texture(GL_R11F_G11F_B10F, GL_RGB, GL_FLOAT, w, h);
    p->depth_tex = make_texture(GL_DEPTH_COMPONENT24, GL_DEPTH_COMPONENT, GL_UNSIGNED_INT, w, h);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_NEAREST);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_NEAREST);
    glGenFramebuffers(1, &p->resolve_fbo);
    glBindFramebuffer(GL_FRAMEBUFFER, p->resolve_fbo);
    glFramebufferTexture2D(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_TEXTURE_2D, p->color_tex, 0);
    glFramebufferTexture2D(GL_FRAMEBUFFER, GL_DEPTH_ATTACHMENT, GL_TEXTURE_2D, p->depth_tex, 0);
    ok = ok && check_fbo("resolved scene");

    /* Bloom chain: 1/2, 1/4, ... 1/32 of the viewport. */
    int bw = w, bh = h;
    for (int i = 0; i < POST_BLOOM_LEVELS; ++i) {
        bw = half_size(bw);
        bh = half_size(bh);
        p->bloom_w[i] = bw;
        p->bloom_h[i] = bh;
        p->bloom_tex[i] = make_texture(GL_R11F_G11F_B10F, GL_RGB, GL_FLOAT, bw, bh);
        ok = ok && color_target(&p->bloom_fbo[i], p->bloom_tex[i], "bloom");
    }

    /* Half-resolution floor reflections. */
    p->ssr_w = half_size(w);
    p->ssr_h = half_size(h);
    p->ssr_tex = make_texture(GL_R11F_G11F_B10F, GL_RGB, GL_FLOAT, p->ssr_w, p->ssr_h);
    ok = ok && color_target(&p->ssr_fbo, p->ssr_tex, "reflection");

    glBindFramebuffer(GL_FRAMEBUFFER, 0);
    glBindTexture(GL_TEXTURE_2D, 0);
    if (!ok) delete_targets(p);
    return ok;
}

bool post_init(PostFX *p, const char *root)
{
    memset(p, 0, sizeof(*p));
    p->prog_down = renderer_load_program(root, "post_fullscreen.vert", "post_bloom_down.frag");
    p->prog_up = renderer_load_program(root, "post_fullscreen.vert", "post_bloom_up.frag");
    p->prog_ssr = renderer_load_program(root, "post_fullscreen.vert", "post_ssr.frag");
    p->prog_composite = renderer_load_program(root, "post_fullscreen.vert", "post_composite.frag");
    if (!p->prog_down || !p->prog_up || !p->prog_ssr || !p->prog_composite) {
        fprintf(stderr, "[post] shader setup failed\n");
        return false;
    }
    glGenVertexArrays(1, &p->vao);
    return true;
}

void post_shutdown(PostFX *p)
{
    delete_targets(p);
    glDeleteProgram(p->prog_down);
    glDeleteProgram(p->prog_up);
    glDeleteProgram(p->prog_ssr);
    glDeleteProgram(p->prog_composite);
    glDeleteVertexArrays(1, &p->vao);
}

bool post_begin_scene(PostFX *p, int w, int h)
{
    if (w <= 0 || h <= 0) return false;
    if ((w != p->width || h != p->height) && !create_targets(p, w, h)) {
        fprintf(stderr, "[post] cannot create %dx%d scene targets\n", w, h);
        return false;
    }
    glBindFramebuffer(GL_FRAMEBUFFER, p->msaa_fbo);
    glViewport(0, 0, w, h);
    glDisable(GL_SCISSOR_TEST);
    glClearColor(POST_CLEAR_COLOR[0], POST_CLEAR_COLOR[1], POST_CLEAR_COLOR[2], POST_CLEAR_COLOR[3]);
    glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);
    return true;
}

static void bind_tex(int unit, unsigned tex)
{
    glActiveTexture(GL_TEXTURE0 + (GLenum)unit);
    glBindTexture(GL_TEXTURE_2D, tex);
}

static void fullscreen(PostFX *p)
{
    glBindVertexArray(p->vao);
    glDrawArrays(GL_TRIANGLES, 0, 3);
}

static int loc(unsigned prog, const char *name) { return glGetUniformLocation(prog, name); }

static void floor_reflections(PostFX *p, const PostFrame *f)
{
    unsigned s = p->prog_ssr;
    Mat4 inv_proj, inv_view;
    if (!mat4_inverse(f->projection, &inv_proj) || !mat4_inverse(f->view, &inv_view)) {
        fprintf(stderr, "[post] singular camera matrix, reflections skipped\n");
        return;
    }
    glBindFramebuffer(GL_FRAMEBUFFER, p->ssr_fbo);
    glViewport(0, 0, p->ssr_w, p->ssr_h);
    glUseProgram(s);
    glUniformMatrix4fv(loc(s, "u_projection"), 1, GL_FALSE, f->projection.m);
    glUniformMatrix4fv(loc(s, "u_inv_projection"), 1, GL_FALSE, inv_proj.m);
    glUniformMatrix4fv(loc(s, "u_view"), 1, GL_FALSE, f->view.m);
    glUniformMatrix4fv(loc(s, "u_inv_view"), 1, GL_FALSE, inv_view.m);
    glUniform1i(loc(s, "u_color"), 0);
    glUniform1i(loc(s, "u_depth"), 1);
    glUniform1f(loc(s, "u_floor_y"), SSR_FLOOR_Y);
    glUniform1f(loc(s, "u_floor_tolerance"), SSR_FLOOR_TOLERANCE);
    glUniform1i(loc(s, "u_steps"), SSR_STEPS);
    glUniform1i(loc(s, "u_refine_steps"), SSR_REFINE_STEPS);
    glUniform1f(loc(s, "u_max_distance"), SSR_MAX_DISTANCE);
    glUniform1f(loc(s, "u_thickness"), SSR_THICKNESS);
    glUniform1f(loc(s, "u_edge_fade"), SSR_EDGE_FADE);
    glUniform1f(loc(s, "u_strength"), SSR_STRENGTH);
    glUniform1f(loc(s, "u_max_weight"), SSR_MAX_WEIGHT);
    glUniform1f(loc(s, "u_f0"), SSR_F0);
    bind_tex(0, p->color_tex);
    bind_tex(1, p->depth_tex);
    fullscreen(p);
    p->ssr_ready = true;
}

/* 13-tap downsample from `src` (w x h texels) into bloom level `level`. */
static void bloom_down(PostFX *p, unsigned src, int w, int h, int level, bool prefilter)
{
    unsigned s = p->prog_down;
    glBindFramebuffer(GL_FRAMEBUFFER, p->bloom_fbo[level]);
    glViewport(0, 0, p->bloom_w[level], p->bloom_h[level]);
    glUniform2f(loc(s, "u_texel"), 1.0f / (float)w, 1.0f / (float)h);
    glUniform1i(loc(s, "u_prefilter"), prefilter);
    bind_tex(0, src);
    fullscreen(p);
}

static void bloom(PostFX *p)
{
    unsigned s = p->prog_down;
    glUseProgram(s);
    glUniform1i(loc(s, "u_source"), 0);
    glUniform1f(loc(s, "u_threshold"), BLOOM_THRESHOLD);
    glUniform1f(loc(s, "u_knee"), BLOOM_KNEE);
    bloom_down(p, p->color_tex, p->width, p->height, 0, true);
    for (int i = 1; i < POST_BLOOM_LEVELS; ++i)
        bloom_down(p, p->bloom_tex[i - 1], p->bloom_w[i - 1], p->bloom_h[i - 1], i, false);

    /* Tent upsample, each level added onto the next larger one. */
    unsigned u = p->prog_up;
    glUseProgram(u);
    glUniform1i(loc(u, "u_source"), 0);
    glUniform1f(loc(u, "u_radius"), BLOOM_UPSAMPLE_RADIUS);
    glEnable(GL_BLEND);
    glBlendFunc(GL_ONE, GL_ONE);
    for (int i = POST_BLOOM_LEVELS - 2; i >= 0; --i) {
        glBindFramebuffer(GL_FRAMEBUFFER, p->bloom_fbo[i]);
        glViewport(0, 0, p->bloom_w[i], p->bloom_h[i]);
        glUniform2f(loc(u, "u_texel"), 1.0f / (float)p->bloom_w[i + 1], 1.0f / (float)p->bloom_h[i + 1]);
        bind_tex(0, p->bloom_tex[i + 1]);
        fullscreen(p);
    }
    glDisable(GL_BLEND);
    glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
    p->bloom_ready = true;
}

void post_end_scene(PostFX *p, const PostFrame *f)
{
    p->bloom_ready = p->ssr_ready = false;
    if (!p->msaa_fbo) return;
    bool effects = f->tonemap;
    bool reflect = effects && f->reflections;
    /* Resolve the multisampled scene; depth only when the reflections need it. */
    glBindFramebuffer(GL_READ_FRAMEBUFFER, p->msaa_fbo);
    glBindFramebuffer(GL_DRAW_FRAMEBUFFER, p->resolve_fbo);
    glBlitFramebuffer(0, 0, p->width, p->height, 0, 0, p->width, p->height, GL_COLOR_BUFFER_BIT, GL_NEAREST);
    if (reflect)
        glBlitFramebuffer(0, 0, p->width, p->height, 0, 0, p->width, p->height, GL_DEPTH_BUFFER_BIT, GL_NEAREST);

    glDisable(GL_DEPTH_TEST);
    glDisable(GL_CULL_FACE);
    glDisable(GL_BLEND);
    glDisable(GL_SCISSOR_TEST);
    if (reflect) floor_reflections(p, f);
    if (effects && f->bloom) bloom(p);
    glBindFramebuffer(GL_FRAMEBUFFER, 0);
}

void post_composite(PostFX *p, const PostFrame *f)
{
    if (!p->msaa_fbo) return;
    unsigned s = p->prog_composite;
    glDisable(GL_DEPTH_TEST);
    glDisable(GL_CULL_FACE);
    glDisable(GL_BLEND);
    glUseProgram(s);
    glUniform1i(loc(s, "u_scene"), 0);
    glUniform1i(loc(s, "u_bloom"), 1);
    glUniform1i(loc(s, "u_reflection"), 2);
    glUniform1i(loc(s, "u_tonemap"), f->tonemap);
    glUniform1i(loc(s, "u_use_bloom"), p->bloom_ready);
    glUniform1i(loc(s, "u_use_reflection"), p->ssr_ready);
    glUniform1f(loc(s, "u_bloom_intensity"), BLOOM_INTENSITY);
    glUniform2f(loc(s, "u_bloom_texel"), 1.0f / (float)p->bloom_w[0], 1.0f / (float)p->bloom_h[0]);
    glUniform1f(loc(s, "u_bloom_radius"), BLOOM_UPSAMPLE_RADIUS);
    glUniform2f(loc(s, "u_reflection_texel"), 1.0f / (float)p->ssr_w, 1.0f / (float)p->ssr_h);
    glUniform1f(loc(s, "u_reflection_blur"), SSR_FLOOR_ROUGHNESS * SSR_BLUR_TEXELS);
    bind_tex(0, p->color_tex);
    bind_tex(1, p->bloom_tex[0]);
    bind_tex(2, p->ssr_tex);
    fullscreen(p);
    glActiveTexture(GL_TEXTURE0);
}
