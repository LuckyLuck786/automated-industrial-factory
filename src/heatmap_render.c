/*
 * heatmap_render.c - floor overlay for the traffic heat map (feature 7).
 */
#include "heatmap_render.h"

#include <glad/gl.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

#include "renderer.h"

const float HEATMAP_RAMP[HEATMAP_RAMP_STOPS][3] = {
    {0.08f, 0.13f, 0.42f}, /* dark blue */
    {0.10f, 0.55f, 0.62f}, /* teal */
    {0.96f, 0.84f, 0.18f}, /* yellow */
    {0.86f, 0.16f, 0.10f}, /* red */
};

void heatmap_ramp_color(float t, float rgb[3])
{
    t = t < 0.0f ? 0.0f : (t > 1.0f ? 1.0f : t);
    float x = t * (float)(HEATMAP_RAMP_STOPS - 1);
    int i = (int)x;
    if (i > HEATMAP_RAMP_STOPS - 2) i = HEATMAP_RAMP_STOPS - 2;
    float f = x - (float)i;
    for (int k = 0; k < 3; ++k) rgb[k] = HEATMAP_RAMP[i][k] + (HEATMAP_RAMP[i + 1][k] - HEATMAP_RAMP[i][k]) * f;
}

bool heatmap_render_init(HeatmapOverlay *o, const char *root)
{
    memset(o, 0, sizeof(*o));
    o->prog = renderer_load_program(root, "heatmap.vert", "heatmap.frag");
    if (!o->prog) {
        fprintf(stderr, "[heatmap] shader setup failed\n");
        return false;
    }
    o->loc_vp = glGetUniformLocation(o->prog, "u_view_projection");
    o->loc_rect = glGetUniformLocation(o->prog, "u_rect");
    o->loc_height = glGetUniformLocation(o->prog, "u_height");
    o->loc_grid = glGetUniformLocation(o->prog, "u_grid");
    o->loc_scale = glGetUniformLocation(o->prog, "u_scale");
    o->loc_alpha = glGetUniformLocation(o->prog, "u_alpha");
    o->loc_threshold = glGetUniformLocation(o->prog, "u_threshold");
    o->loc_ramp = glGetUniformLocation(o->prog, "u_ramp");
    glGenVertexArrays(1, &o->vao);
    glGenTextures(1, &o->tex);
    glActiveTexture(GL_TEXTURE0 + HEATMAP_TEXTURE_UNIT);
    glBindTexture(GL_TEXTURE_2D, o->tex);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
    glActiveTexture(GL_TEXTURE0);
    o->normaliser = HEATMAP_MIN_NORMALISER;
    o->last_upload = -1e9;
    return true;
}

void heatmap_render_shutdown(HeatmapOverlay *o)
{
    if (o->tex) glDeleteTextures(1, &o->tex);
    if (o->vao) glDeleteVertexArrays(1, &o->vao);
    if (o->prog) glDeleteProgram(o->prog);
    memset(o, 0, sizeof(*o));
}

void heatmap_render_update(HeatmapOverlay *o, const Heatmap *hm, double now)
{
    if (!o->prog || !hm->valid) return;
    if (o->has_data && hm->revision == o->uploaded_revision) return;
    if (now - o->last_upload < HEATMAP_UPLOAD_INTERVAL_S && now >= o->last_upload) return;
    glActiveTexture(GL_TEXTURE0 + HEATMAP_TEXTURE_UNIT);
    glBindTexture(GL_TEXTURE_2D, o->tex);
    glPixelStorei(GL_UNPACK_ALIGNMENT, 4);
    glPixelStorei(GL_UNPACK_ROW_LENGTH, 0);
    if (o->tex_w != hm->w || o->tex_h != hm->h) {
        glTexImage2D(GL_TEXTURE_2D, 0, GL_R32F, hm->w, hm->h, 0, GL_RED, GL_FLOAT, hm->value);
        o->tex_w = hm->w;
        o->tex_h = hm->h;
    } else {
        glTexSubImage2D(GL_TEXTURE_2D, 0, 0, 0, hm->w, hm->h, GL_RED, GL_FLOAT, hm->value);
    }
    glActiveTexture(GL_TEXTURE0);
    o->normaliser = fmaxf(HEATMAP_MIN_NORMALISER, heatmap_max(hm));
    o->rect[0] = hm->min_x;
    o->rect[1] = hm->min_z;
    o->rect[2] = hm->min_x + hm->cell * (float)hm->w;
    o->rect[3] = hm->min_z + hm->cell * (float)hm->h;
    o->uploaded_revision = hm->revision;
    o->last_upload = now;
    o->has_data = true;
}

void heatmap_render_draw(const HeatmapOverlay *o, Mat4 view_projection)
{
    if (!o->prog || !o->has_data) return;
    /* State on entry (renderer_draw, blended pass): depth test on, depth write off, blending on. */
    glUseProgram(o->prog);
    glUniformMatrix4fv(o->loc_vp, 1, GL_FALSE, view_projection.m);
    glUniform4fv(o->loc_rect, 1, o->rect);
    glUniform1f(o->loc_height, HEATMAP_OVERLAY_HEIGHT);
    glUniform1i(o->loc_grid, HEATMAP_TEXTURE_UNIT);
    glUniform1f(o->loc_scale, 1.0f / o->normaliser);
    glUniform1f(o->loc_alpha, HEATMAP_ALPHA);
    glUniform1f(o->loc_threshold, HEATMAP_FADE_T);
    glUniform3fv(o->loc_ramp, HEATMAP_RAMP_STOPS, &HEATMAP_RAMP[0][0]);
    glActiveTexture(GL_TEXTURE0 + HEATMAP_TEXTURE_UNIT);
    glBindTexture(GL_TEXTURE_2D, o->tex);
    glBindVertexArray(o->vao);
    glDrawArrays(GL_TRIANGLE_STRIP, 0, 4);
    glActiveTexture(GL_TEXTURE0);
}
