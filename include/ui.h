#ifndef FACTORY_UI_H
#define FACTORY_UI_H

/*
 * Immediate-mode 2D interface drawn with OpenGL: panels, text (DejaVu fonts
 * baked by stb_truetype), buttons, sliders, toggles, bars and indicators.
 * Coordinates are logical points (window coordinates); the UI scales to the
 * framebuffer for high-DPI displays.
 */

#include <stdbool.h>
#include <stddef.h> /* stb_truetype.h uses size_t */

#include "input.h"
#include "stb_truetype.h"

typedef struct { float r, g, b, a; } Color;
typedef struct { float x, y, w, h; } Rect;

enum { FONT_SMALL, FONT_BODY, FONT_BOLD, FONT_TITLE, FONT_LARGE, FONT_MONO, FONT_COUNT };
enum { BUTTON_NORMAL, BUTTON_PRIMARY, BUTTON_DANGER, BUTTON_SELECTED, BUTTON_DISABLED };

#define UI_GLYPHS 95
#define UI_MAX_PANELS 64

/* Industrial SCADA palette */
extern const Color UI_BG, UI_PANEL, UI_PANEL_DARK, UI_BORDER, UI_TEXT, UI_TEXT_DIM, UI_YELLOW, UI_GREEN, UI_RED,
    UI_BLUE, UI_AMBER, UI_STEEL;

typedef struct {
    float x, y, u, v;
    float r, g, b, a;
} UiVertex;

typedef struct {
    unsigned prog, vao, vbo, atlas;
    int atlas_w, atlas_h;
    stbtt_packedchar chars[FONT_COUNT][UI_GLYPHS];
    float ascent[FONT_COUNT]; /* logical points */
    float line_height[FONT_COUNT];
    float white_u, white_v;
    UiVertex *verts;
    int vert_count, vert_cap;

    float scale;        /* framebuffer pixels per point */
    float width, height; /* logical size */
    const InputState *in;
    bool mouse_pressed, mouse_released, mouse_down;
    float mx, my;
    Rect panels[UI_MAX_PANELS];
    int panel_count;
    int active_id;      /* widget being dragged */
    bool wants_mouse;   /* pointer is over a panel this frame */
    bool flip_y;        /* feature 12: drawing into a texture sampled top row first (render-to-texture) */
} UI;

Color ui_rgba(float r, float g, float b, float a);
Color ui_alpha(Color c, float a);
Rect ui_rect_make(float x, float y, float w, float h);
bool ui_contains(Rect r, float x, float y);

bool ui_init(UI *ui, const char *root_dir, float scale);
void ui_shutdown(UI *ui);
void ui_begin(UI *ui, float width, float height, float scale, const InputState *in);
void ui_end(UI *ui, int fb_w, int fb_h);

void ui_fill(UI *ui, Rect r, Color c);
void ui_frame(UI *ui, Rect r, Color c, float thickness);
void ui_line(UI *ui, float x0, float y0, float x1, float y1, float thickness, Color c);
void ui_circle(UI *ui, float cx, float cy, float radius, Color c);
void ui_panel(UI *ui, Rect r, const char *title);   /* background, border, title strip; captures the mouse */
void ui_capture(UI *ui, Rect r);                    /* captures the mouse without drawing */

float ui_text(UI *ui, float x, float y, int font, Color c, const char *text);
float ui_textf(UI *ui, float x, float y, int font, Color c, const char *fmt, ...);
float ui_text_width(const UI *ui, int font, const char *text);
void ui_text_right(UI *ui, float right_x, float y, int font, Color c, const char *text);
void ui_text_center(UI *ui, Rect r, int font, Color c, const char *text);

bool ui_button(UI *ui, Rect r, const char *label, int style);
bool ui_toggle(UI *ui, Rect r, const char *label, bool *value);
bool ui_slider(UI *ui, int id, Rect r, const char *label, float *value, float lo, float hi, const char *fmt);
void ui_bar(UI *ui, Rect r, float fraction, Color c);
void ui_lamp(UI *ui, float cx, float cy, Color c);
bool ui_hovered(const UI *ui, Rect r);

#endif
