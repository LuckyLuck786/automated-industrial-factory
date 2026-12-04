/*
 * ui.c - immediate-mode interface rendering.
 */
#include "ui.h"

#include <glad/gl.h>
#include <math.h>
#include <stdarg.h>
#include <stddef.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "matrix.h"
#include "renderer.h"

const Color UI_BG = {0.090f, 0.098f, 0.106f, 1.0f};
const Color UI_PANEL = {0.137f, 0.149f, 0.161f, 0.94f};
const Color UI_PANEL_DARK = {0.105f, 0.114f, 0.122f, 0.96f};
const Color UI_BORDER = {0.255f, 0.278f, 0.302f, 1.0f};
const Color UI_TEXT = {0.902f, 0.910f, 0.918f, 1.0f};
const Color UI_TEXT_DIM = {0.604f, 0.639f, 0.678f, 1.0f};
const Color UI_YELLOW = {0.949f, 0.718f, 0.020f, 1.0f};
const Color UI_GREEN = {0.231f, 0.698f, 0.451f, 1.0f};
const Color UI_RED = {0.839f, 0.271f, 0.271f, 1.0f};
const Color UI_BLUE = {0.239f, 0.545f, 0.839f, 1.0f};
const Color UI_AMBER = {0.910f, 0.639f, 0.239f, 1.0f};
const Color UI_STEEL = {0.200f, 0.216f, 0.235f, 1.0f};

static const float FONT_POINTS[FONT_COUNT] = {11.5f, 13.0f, 13.0f, 16.0f, 26.0f, 12.0f};

Color ui_rgba(float r, float g, float b, float a) { Color c = {r, g, b, a}; return c; }
Color ui_alpha(Color c, float a) { c.a = a; return c; }
Rect ui_rect_make(float x, float y, float w, float h) { Rect r = {x, y, w, h}; return r; }
bool ui_contains(Rect r, float x, float y) { return x >= r.x && x <= r.x + r.w && y >= r.y && y <= r.y + r.h; }

static unsigned char *read_file(const char *path, long *size)
{
    FILE *f = fopen(path, "rb");
    if (!f) return NULL;
    fseek(f, 0, SEEK_END);
    *size = ftell(f);
    fseek(f, 0, SEEK_SET);
    unsigned char *buf = malloc((size_t)*size);
    if (buf && fread(buf, 1, (size_t)*size, f) != (size_t)*size) {
        free(buf);
        buf = NULL;
    }
    fclose(f);
    return buf;
}

bool ui_init(UI *ui, const char *root, float scale)
{
    memset(ui, 0, sizeof(*ui));
    ui->scale = scale;
    ui->active_id = -1;
    ui->prog = renderer_load_program(root, "ui.vert", "ui.frag");
    if (!ui->prog) return false;

    const char *files[FONT_COUNT] = {"DejaVuSans.ttf", "DejaVuSans.ttf", "DejaVuSans-Bold.ttf",
                                     "DejaVuSans-Bold.ttf", "DejaVuSans-Bold.ttf", "DejaVuSansMono.ttf"};
    unsigned char *ttf[FONT_COUNT] = {0};
    for (int i = 0; i < FONT_COUNT; ++i) {
        char path[1024];
        snprintf(path, sizeof(path), "%s/assets/fonts/%s", root, files[i]);
        long size = 0;
        ttf[i] = read_file(path, &size);
        if (!ttf[i]) {
            fprintf(stderr, "[ui] missing font %s\n", path);
            for (int k = 0; k < i; ++k) free(ttf[k]);
            return false;
        }
    }

    /* Pack every font size into one atlas; the last rows are kept white for solid fills. */
    ui->atlas_w = 2048;
    ui->atlas_h = scale > 1.5f ? 2048 : 1024;
    const int white_rows = 4;
    unsigned char *pixels = calloc((size_t)ui->atlas_w * (size_t)ui->atlas_h, 1);
    stbtt_pack_context pc;
    if (!pixels || !stbtt_PackBegin(&pc, pixels, ui->atlas_w, ui->atlas_h - white_rows, ui->atlas_w, 1, NULL)) {
        fprintf(stderr, "[ui] cannot create font atlas\n");
        free(pixels);
        return false;
    }
    stbtt_PackSetOversampling(&pc, scale > 1.5f ? 1 : 2, 1);
    bool ok = true;
    for (int i = 0; i < FONT_COUNT; ++i) {
        float px = FONT_POINTS[i] * scale;
        if (!stbtt_PackFontRange(&pc, ttf[i], 0, px, 32, UI_GLYPHS, ui->chars[i])) ok = false;
        stbtt_fontinfo info;
        stbtt_InitFont(&info, ttf[i], 0);
        int asc, desc, gap;
        stbtt_GetFontVMetrics(&info, &asc, &desc, &gap);
        float s = stbtt_ScaleForPixelHeight(&info, px);
        ui->ascent[i] = (float)asc * s / scale;
        ui->line_height[i] = (float)(asc - desc + gap) * s / scale;
    }
    stbtt_PackEnd(&pc);
    memset(pixels + (size_t)ui->atlas_w * (size_t)(ui->atlas_h - white_rows), 255, (size_t)ui->atlas_w * white_rows);
    ui->white_u = 2.0f / (float)ui->atlas_w;
    ui->white_v = ((float)ui->atlas_h - 2.0f) / (float)ui->atlas_h;
    for (int i = 0; i < FONT_COUNT; ++i) free(ttf[i]);
    if (!ok) fprintf(stderr, "[ui] font atlas too small, some glyphs missing\n");

    glGenTextures(1, &ui->atlas);
    glBindTexture(GL_TEXTURE_2D, ui->atlas);
    glPixelStorei(GL_UNPACK_ALIGNMENT, 1);
    glTexImage2D(GL_TEXTURE_2D, 0, GL_R8, ui->atlas_w, ui->atlas_h, 0, GL_RED, GL_UNSIGNED_BYTE, pixels);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
    free(pixels);

    glGenVertexArrays(1, &ui->vao);
    glGenBuffers(1, &ui->vbo);
    glBindVertexArray(ui->vao);
    glBindBuffer(GL_ARRAY_BUFFER, ui->vbo);
    glEnableVertexAttribArray(0);
    glVertexAttribPointer(0, 2, GL_FLOAT, GL_FALSE, sizeof(UiVertex), (void *)offsetof(UiVertex, x));
    glEnableVertexAttribArray(1);
    glVertexAttribPointer(1, 2, GL_FLOAT, GL_FALSE, sizeof(UiVertex), (void *)offsetof(UiVertex, u));
    glEnableVertexAttribArray(2);
    glVertexAttribPointer(2, 4, GL_FLOAT, GL_FALSE, sizeof(UiVertex), (void *)offsetof(UiVertex, r));
    glBindVertexArray(0);
    return true;
}

void ui_shutdown(UI *ui)
{
    glDeleteProgram(ui->prog);
    glDeleteTextures(1, &ui->atlas);
    glDeleteVertexArrays(1, &ui->vao);
    glDeleteBuffers(1, &ui->vbo);
    free(ui->verts);
}

void ui_begin(UI *ui, float width, float height, float scale, const InputState *in)
{
    ui->width = width;
    ui->height = height;
    ui->scale = scale;
    ui->in = in;
    ui->vert_count = 0;
    ui->mx = (float)in->mouse_x;
    ui->my = (float)in->mouse_y;
    ui->mouse_pressed = in->button_pressed[0];
    ui->mouse_released = in->button_released[0];
    ui->mouse_down = in->button_down[0];
    ui->panel_count = 0;
    ui->wants_mouse = ui->active_id >= 0;
    if (!ui->mouse_down) ui->active_id = -1;
}

static void push(UI *ui, float x, float y, float u, float v, Color c)
{
    if (ui->vert_count >= ui->vert_cap) {
        int cap = ui->vert_cap ? ui->vert_cap * 2 : 16384;
        UiVertex *nv = realloc(ui->verts, sizeof(UiVertex) * (size_t)cap);
        if (!nv) return;
        ui->verts = nv;
        ui->vert_cap = cap;
    }
    UiVertex *p = &ui->verts[ui->vert_count++];
    p->x = x * ui->scale; p->y = y * ui->scale;
    p->u = u; p->v = v;
    p->r = c.r; p->g = c.g; p->b = c.b; p->a = c.a;
}

static void quad_uv(UI *ui, float x0, float y0, float x1, float y1, float u0, float v0, float u1, float v1, Color c)
{
    push(ui, x0, y0, u0, v0, c); push(ui, x1, y0, u1, v0, c); push(ui, x1, y1, u1, v1, c);
    push(ui, x0, y0, u0, v0, c); push(ui, x1, y1, u1, v1, c); push(ui, x0, y1, u0, v1, c);
}

void ui_fill(UI *ui, Rect r, Color c)
{
    quad_uv(ui, r.x, r.y, r.x + r.w, r.y + r.h, ui->white_u, ui->white_v, ui->white_u, ui->white_v, c);
}

void ui_frame(UI *ui, Rect r, Color c, float t)
{
    ui_fill(ui, ui_rect_make(r.x, r.y, r.w, t), c);
    ui_fill(ui, ui_rect_make(r.x, r.y + r.h - t, r.w, t), c);
    ui_fill(ui, ui_rect_make(r.x, r.y, t, r.h), c);
    ui_fill(ui, ui_rect_make(r.x + r.w - t, r.y, t, r.h), c);
}

void ui_line(UI *ui, float x0, float y0, float x1, float y1, float t, Color c)
{
    float dx = x1 - x0, dy = y1 - y0;
    float len = sqrtf(dx * dx + dy * dy);
    if (len < 1e-5f) return;
    float nx = -dy / len * t * 0.5f, ny = dx / len * t * 0.5f;
    float u = ui->white_u, v = ui->white_v;
    push(ui, x0 + nx, y0 + ny, u, v, c); push(ui, x1 + nx, y1 + ny, u, v, c); push(ui, x1 - nx, y1 - ny, u, v, c);
    push(ui, x0 + nx, y0 + ny, u, v, c); push(ui, x1 - nx, y1 - ny, u, v, c); push(ui, x0 - nx, y0 - ny, u, v, c);
}

void ui_circle(UI *ui, float cx, float cy, float radius, Color c)
{
    const int seg = 16;
    float u = ui->white_u, v = ui->white_v;
    for (int i = 0; i < seg; ++i) {
        float a0 = 2.0f * MATH_PI * (float)i / seg, a1 = 2.0f * MATH_PI * (float)(i + 1) / seg;
        push(ui, cx, cy, u, v, c);
        push(ui, cx + cosf(a0) * radius, cy + sinf(a0) * radius, u, v, c);
        push(ui, cx + cosf(a1) * radius, cy + sinf(a1) * radius, u, v, c);
    }
}

void ui_capture(UI *ui, Rect r)
{
    if (ui->panel_count < UI_MAX_PANELS) ui->panels[ui->panel_count++] = r;
    if (ui_contains(r, ui->mx, ui->my)) ui->wants_mouse = true;
}

void ui_panel(UI *ui, Rect r, const char *title)
{
    ui_capture(ui, r);
    ui_fill(ui, r, UI_PANEL);
    ui_frame(ui, r, UI_BORDER, 1.0f);
    if (title && *title) {
        ui_fill(ui, ui_rect_make(r.x + 1, r.y + 1, r.w - 2, 24), UI_PANEL_DARK);
        ui_fill(ui, ui_rect_make(r.x + 1, r.y + 25, r.w - 2, 1), UI_BORDER);
        ui_text(ui, r.x + 10, r.y + 5, FONT_BOLD, UI_YELLOW, title);
    }
}

float ui_text(UI *ui, float x, float y, int font, Color c, const char *text)
{
    float px = x * ui->scale, py = (y + ui->ascent[font]) * ui->scale;
    float start = px;
    for (const char *s = text; *s; ++s) {
        int ch = (unsigned char)*s;
        if (ch < 32 || ch >= 32 + UI_GLYPHS) ch = '?';
        stbtt_aligned_quad q;
        stbtt_GetPackedQuad(ui->chars[font], ui->atlas_w, ui->atlas_h, ch - 32, &px, &py, &q, 1);
        float k = 1.0f / ui->scale;
        quad_uv(ui, q.x0 * k, q.y0 * k, q.x1 * k, q.y1 * k, q.s0, q.t0, q.s1, q.t1, c);
    }
    return (px - start) / ui->scale;
}

float ui_textf(UI *ui, float x, float y, int font, Color c, const char *fmt, ...)
{
    char buf[512];
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(buf, sizeof(buf), fmt, ap);
    va_end(ap);
    return ui_text(ui, x, y, font, c, buf);
}

float ui_text_width(const UI *ui, int font, const char *text)
{
    float px = 0.0f, py = 0.0f;
    for (const char *s = text; *s; ++s) {
        int ch = (unsigned char)*s;
        if (ch < 32 || ch >= 32 + UI_GLYPHS) ch = '?';
        stbtt_aligned_quad q;
        stbtt_GetPackedQuad(ui->chars[font], ui->atlas_w, ui->atlas_h, ch - 32, &px, &py, &q, 1);
    }
    return px / ui->scale;
}

void ui_text_right(UI *ui, float right_x, float y, int font, Color c, const char *text)
{
    ui_text(ui, right_x - ui_text_width(ui, font, text), y, font, c, text);
}

void ui_text_center(UI *ui, Rect r, int font, Color c, const char *text)
{
    float w = ui_text_width(ui, font, text);
    float h = ui->line_height[font];
    ui_text(ui, r.x + (r.w - w) * 0.5f, r.y + (r.h - h) * 0.5f + 1.0f, font, c, text);
}

bool ui_hovered(const UI *ui, Rect r) { return ui_contains(r, ui->mx, ui->my); }

bool ui_button(UI *ui, Rect r, const char *label, int style)
{
    bool hover = ui_hovered(ui, r) && style != BUTTON_DISABLED;
    Color fill = UI_STEEL, text = UI_TEXT, border = UI_BORDER;
    switch (style) {
    case BUTTON_PRIMARY: fill = UI_YELLOW; text = ui_rgba(0.08f, 0.08f, 0.08f, 1); border = UI_YELLOW; break;
    case BUTTON_DANGER: fill = ui_rgba(0.62f, 0.12f, 0.10f, 1); border = UI_RED; break;
    case BUTTON_SELECTED: fill = ui_rgba(0.24f, 0.26f, 0.29f, 1); border = UI_YELLOW; break;
    case BUTTON_DISABLED: fill = ui_rgba(0.15f, 0.16f, 0.17f, 1); text = ui_rgba(0.42f, 0.45f, 0.48f, 1); break;
    default: break;
    }
    if (hover) border = style == BUTTON_DANGER ? ui_rgba(1, 0.5f, 0.45f, 1) : UI_TEXT_DIM;
    ui_fill(ui, r, fill);
    ui_frame(ui, r, border, style == BUTTON_SELECTED ? 2.0f : 1.0f);
    ui_text_center(ui, r, FONT_BOLD, text, label);
    ui_capture(ui, r);
    return hover && ui->mouse_pressed;
}

bool ui_toggle(UI *ui, Rect r, const char *label, bool *value)
{
    Rect box = ui_rect_make(r.x, r.y + (r.h - 14) * 0.5f, 14, 14);
    ui_fill(ui, box, UI_PANEL_DARK);
    ui_frame(ui, box, *value ? UI_YELLOW : UI_BORDER, 1.0f);
    if (*value) ui_fill(ui, ui_rect_make(box.x + 3, box.y + 3, 8, 8), UI_YELLOW);
    ui_text(ui, r.x + 22, r.y + (r.h - ui->line_height[FONT_BODY]) * 0.5f, FONT_BODY, UI_TEXT, label);
    ui_capture(ui, r);
    if (ui_hovered(ui, r) && ui->mouse_pressed) {
        *value = !*value;
        return true;
    }
    return false;
}

bool ui_slider(UI *ui, int id, Rect r, const char *label, float *value, float lo, float hi, const char *fmt)
{
    char buf[64];
    snprintf(buf, sizeof(buf), fmt, *value);
    ui_text(ui, r.x, r.y, FONT_SMALL, UI_TEXT_DIM, label);
    ui_text_right(ui, r.x + r.w, r.y, FONT_SMALL, UI_TEXT, buf);
    Rect track = ui_rect_make(r.x, r.y + 18, r.w, 6);
    Rect hit = ui_rect_make(r.x, r.y + 12, r.w, 18);
    ui_capture(ui, hit);
    if (ui_hovered(ui, hit) && ui->mouse_pressed) ui->active_id = id;
    bool changed = false;
    if (ui->active_id == id && ui->mouse_down) {
        float t = (ui->mx - track.x) / track.w;
        t = t < 0 ? 0 : (t > 1 ? 1 : t);
        float nv = lo + t * (hi - lo);
        changed = nv != *value;
        *value = nv;
    }
    float f = (*value - lo) / (hi - lo);
    ui_fill(ui, track, UI_PANEL_DARK);
    ui_frame(ui, track, UI_BORDER, 1.0f);
    ui_fill(ui, ui_rect_make(track.x, track.y, track.w * f, track.h), ui_alpha(UI_YELLOW, 0.85f));
    ui_fill(ui, ui_rect_make(track.x + track.w * f - 3, track.y - 4, 6, 14), UI_TEXT);
    return changed;
}

void ui_bar(UI *ui, Rect r, float f, Color c)
{
    f = f < 0 ? 0 : (f > 1 ? 1 : f);
    ui_fill(ui, r, UI_PANEL_DARK);
    ui_fill(ui, ui_rect_make(r.x, r.y, r.w * f, r.h), c);
    ui_frame(ui, r, UI_BORDER, 1.0f);
}

void ui_lamp(UI *ui, float cx, float cy, Color c)
{
    ui_circle(ui, cx, cy, 5.5f, ui_rgba(0.05f, 0.05f, 0.05f, 1));
    ui_circle(ui, cx, cy, 4.0f, c);
}

void ui_end(UI *ui, int fb_w, int fb_h)
{
    if (ui->vert_count == 0) return;
    glViewport(0, 0, fb_w, fb_h);
    glDisable(GL_DEPTH_TEST);
    glDisable(GL_CULL_FACE);
    glEnable(GL_BLEND);
    glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
    glUseProgram(ui->prog);
    Mat4 proj = ui->flip_y ? mat4_orthographic(0.0f, (float)fb_w, 0.0f, (float)fb_h, -1.0f, 1.0f) /* feature 12 */
                           : mat4_orthographic(0.0f, (float)fb_w, (float)fb_h, 0.0f, -1.0f, 1.0f);
    glUniformMatrix4fv(glGetUniformLocation(ui->prog, "u_projection"), 1, GL_FALSE, proj.m);
    glUniform1i(glGetUniformLocation(ui->prog, "u_atlas"), 0);
    glActiveTexture(GL_TEXTURE0);
    glBindTexture(GL_TEXTURE_2D, ui->atlas);
    glBindVertexArray(ui->vao);
    glBindBuffer(GL_ARRAY_BUFFER, ui->vbo);
    glBufferData(GL_ARRAY_BUFFER, (GLsizeiptr)(sizeof(UiVertex) * (size_t)ui->vert_count), ui->verts, GL_STREAM_DRAW);
    glDrawArrays(GL_TRIANGLES, 0, ui->vert_count);
    glBindVertexArray(0);
    glDisable(GL_BLEND);
}
