/*
 * ssao.c - screen-space ambient occlusion targets and passes (see ssao.h).
 */
#include "ssao.h"

#include <glad/gl.h>
#include <stdio.h>
#include <string.h>

#include "renderer.h"

#define SSAO_NOISE_UNIT 2 /* texture units used by the SSAO pass */

static void texture_2d(unsigned *tex, GLint internal, int w, int h, GLenum format, GLenum type, GLint filter,
                       GLint wrap, const void *data)
{
    glGenTextures(1, tex);
    glBindTexture(GL_TEXTURE_2D, *tex);
    glTexImage2D(GL_TEXTURE_2D, 0, internal, w, h, 0, format, type, data);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, filter);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, filter);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, wrap);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, wrap);
}

static bool framebuffer_complete(const char *name)
{
    bool ok = glCheckFramebufferStatus(GL_FRAMEBUFFER) == GL_FRAMEBUFFER_COMPLETE;
    if (!ok) fprintf(stderr, "[ssao] %s framebuffer incomplete\n", name);
    return ok;
}

static void release_targets(Ssao *s)
{
    glDeleteFramebuffers(1, &s->prepass_fbo);
    glDeleteFramebuffers(1, &s->ao_fbo);
    glDeleteFramebuffers(1, &s->blur_fbo);
    glDeleteTextures(1, &s->normal_tex);
    glDeleteTextures(1, &s->depth_tex);
    glDeleteTextures(1, &s->ao_tex);
    glDeleteTextures(1, &s->blur_tex);
    glDeleteRenderbuffers(1, &s->depth_rb);
    s->prepass_fbo = s->ao_fbo = s->blur_fbo = s->normal_tex = s->depth_tex = s->ao_tex = s->blur_tex = 0;
    s->depth_rb = 0;
    s->width = s->height = 0;
}

static bool create_targets(Ssao *s, int w, int h)
{
    release_targets(s);
    texture_2d(&s->normal_tex, GL_RGB10_A2, w, h, GL_RGBA, GL_UNSIGNED_INT_2_10_10_10_REV, GL_NEAREST,
               GL_CLAMP_TO_EDGE, NULL);
    texture_2d(&s->depth_tex, GL_R32F, w, h, GL_RED, GL_FLOAT, GL_NEAREST, GL_CLAMP_TO_EDGE, NULL);
    texture_2d(&s->ao_tex, GL_R8, w, h, GL_RED, GL_UNSIGNED_BYTE, GL_NEAREST, GL_CLAMP_TO_EDGE, NULL);
    texture_2d(&s->blur_tex, GL_R8, w, h, GL_RED, GL_UNSIGNED_BYTE, GL_LINEAR, GL_CLAMP_TO_EDGE, NULL);
    glGenRenderbuffers(1, &s->depth_rb);
    glBindRenderbuffer(GL_RENDERBUFFER, s->depth_rb);
    glRenderbufferStorage(GL_RENDERBUFFER, GL_DEPTH_COMPONENT24, w, h);

    glGenFramebuffers(1, &s->prepass_fbo);
    glBindFramebuffer(GL_FRAMEBUFFER, s->prepass_fbo);
    glFramebufferTexture2D(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_TEXTURE_2D, s->normal_tex, 0);
    glFramebufferTexture2D(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT1, GL_TEXTURE_2D, s->depth_tex, 0);
    glFramebufferRenderbuffer(GL_FRAMEBUFFER, GL_DEPTH_ATTACHMENT, GL_RENDERBUFFER, s->depth_rb);
    static const GLenum bufs[2] = {GL_COLOR_ATTACHMENT0, GL_COLOR_ATTACHMENT1};
    glDrawBuffers(2, bufs);
    bool ok = framebuffer_complete("prepass");

    glGenFramebuffers(1, &s->ao_fbo);
    glBindFramebuffer(GL_FRAMEBUFFER, s->ao_fbo);
    glFramebufferTexture2D(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_TEXTURE_2D, s->ao_tex, 0);
    ok = framebuffer_complete("ao") && ok;

    glGenFramebuffers(1, &s->blur_fbo);
    glBindFramebuffer(GL_FRAMEBUFFER, s->blur_fbo);
    glFramebufferTexture2D(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_TEXTURE_2D, s->blur_tex, 0);
    ok = framebuffer_complete("blur") && ok;
    glBindFramebuffer(GL_FRAMEBUFFER, 0);
    if (!ok) {
        release_targets(s);
        return false;
    }
    s->width = w;
    s->height = h;
    return true;
}

bool ssao_init(Ssao *s, const char *root)
{
    memset(s, 0, sizeof(*s));
    s->prog_ssao = renderer_load_program(root, "ssao_fullscreen.vert", "ssao.frag");
    s->prog_blur = renderer_load_program(root, "ssao_fullscreen.vert", "ssao_blur.frag");
    if (!s->prog_ssao || !s->prog_blur) {
        fprintf(stderr, "[ssao] shader setup failed\n");
        return false;
    }
    Vec3 noise[SSAO_NOISE_SIZE];
    if (!ssao_kernel_generate(s->kernel, SSAO_KERNEL_SIZE, SSAO_KERNEL_SEED) ||
        !ssao_noise_generate(noise, SSAO_NOISE_SIZE, SSAO_NOISE_SEED))
        return false;
    texture_2d(&s->noise_tex, GL_RGB16F, SSAO_NOISE_DIM, SSAO_NOISE_DIM, GL_RGB, GL_FLOAT, GL_NEAREST, GL_REPEAT,
               noise);
    glGenVertexArrays(1, &s->vao);

    unsigned p = s->prog_ssao;
    glUseProgram(p);
    glUniform1i(glGetUniformLocation(p, "u_normal_tex"), 0);
    glUniform1i(glGetUniformLocation(p, "u_depth_tex"), 1);
    glUniform1i(glGetUniformLocation(p, "u_noise_tex"), SSAO_NOISE_UNIT);
    s->loc_kernel = glGetUniformLocation(p, "u_kernel");
    s->loc_projection = glGetUniformLocation(p, "u_projection");
    s->loc_radius = glGetUniformLocation(p, "u_radius");
    s->loc_bias = glGetUniformLocation(p, "u_bias");
    s->loc_power = glGetUniformLocation(p, "u_power");
    s->loc_sky = glGetUniformLocation(p, "u_sky_depth");
    glUniform3fv(s->loc_kernel, SSAO_KERNEL_SIZE, &s->kernel[0].x);
    glUniform1f(s->loc_radius, SSAO_RADIUS);
    glUniform1f(s->loc_bias, SSAO_BIAS);
    glUniform1f(s->loc_power, SSAO_POWER);
    glUniform1f(s->loc_sky, SSAO_SKY_DEPTH);

    p = s->prog_blur;
    glUseProgram(p);
    glUniform1i(glGetUniformLocation(p, "u_ao_tex"), 0);
    glUniform1i(glGetUniformLocation(p, "u_depth_tex"), 1);
    s->loc_blur_tolerance = glGetUniformLocation(p, "u_depth_tolerance");
    s->loc_blur_sky = glGetUniformLocation(p, "u_sky_depth");
    glUniform1f(s->loc_blur_tolerance, SSAO_BLUR_DEPTH_TOLERANCE);
    glUniform1f(s->loc_blur_sky, SSAO_SKY_DEPTH);
    glUseProgram(0);
    return true;
}

void ssao_shutdown(Ssao *s)
{
    release_targets(s);
    glDeleteProgram(s->prog_ssao);
    glDeleteProgram(s->prog_blur);
    glDeleteTextures(1, &s->noise_tex);
    glDeleteVertexArrays(1, &s->vao);
}

bool ssao_begin_prepass(Ssao *s, int viewport_w, int viewport_h)
{
    int w = (viewport_w + 1) / 2, h = (viewport_h + 1) / 2;
    if (w < 1 || h < 1) return false;
    if ((w != s->width || h != s->height) && !create_targets(s, w, h)) return false;
    glBindFramebuffer(GL_FRAMEBUFFER, s->prepass_fbo);
    glViewport(0, 0, w, h);
    glDisable(GL_SCISSOR_TEST);
    glDisable(GL_BLEND);
    glDisable(GL_POLYGON_OFFSET_FILL);
    glEnable(GL_DEPTH_TEST);
    glDepthFunc(GL_LESS);
    glDepthMask(GL_TRUE);
    glCullFace(GL_BACK);
    glFrontFace(GL_CCW);
    static const float normal_clear[4] = {0.5f, 0.5f, 1.0f, 0.0f};
    const float depth_clear[4] = {SSAO_SKY_DEPTH, 0.0f, 0.0f, 0.0f};
    glClearBufferfv(GL_COLOR, 0, normal_clear);
    glClearBufferfv(GL_COLOR, 1, depth_clear);
    glClear(GL_DEPTH_BUFFER_BIT);
    return true;
}

void ssao_compute(Ssao *s, Mat4 projection)
{
    glDisable(GL_DEPTH_TEST);
    glDisable(GL_CULL_FACE);
    glBindVertexArray(s->vao);

    glBindFramebuffer(GL_FRAMEBUFFER, s->ao_fbo);
    glUseProgram(s->prog_ssao);
    glUniformMatrix4fv(s->loc_projection, 1, GL_FALSE, projection.m);
    glActiveTexture(GL_TEXTURE0);
    glBindTexture(GL_TEXTURE_2D, s->normal_tex);
    glActiveTexture(GL_TEXTURE1);
    glBindTexture(GL_TEXTURE_2D, s->depth_tex);
    glActiveTexture(GL_TEXTURE0 + SSAO_NOISE_UNIT);
    glBindTexture(GL_TEXTURE_2D, s->noise_tex);
    glDrawArrays(GL_TRIANGLES, 0, 3);

    glBindFramebuffer(GL_FRAMEBUFFER, s->blur_fbo);
    glUseProgram(s->prog_blur);
    glActiveTexture(GL_TEXTURE0);
    glBindTexture(GL_TEXTURE_2D, s->ao_tex);
    glDrawArrays(GL_TRIANGLES, 0, 3);

    glBindFramebuffer(GL_FRAMEBUFFER, 0);
    glBindVertexArray(0);
}

unsigned ssao_result(const Ssao *s) { return s->blur_tex; }
