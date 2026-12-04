/*
 * video_wall.c - feature 12: control-room video wall and andon board drawn into
 * textures with the immediate-mode UI, shown on the screen nodes of the scene.
 */
#include "video_wall.h"

#include <glad/gl.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

/* Texture sizes match the physical screens: the wall is 3 x 2 tiles of
 * 1.16 x 0.66 m (each tile shows one sixth of the texture), the andon board
 * 2.4 x 0.9 m. Layout is in points; VW_UI_SCALE texels per point. */
#define VW_UI_SCALE 2.0f
#define WALL_W 960.0f  /* points */
#define WALL_H 364.0f
#define WALL_COLS 3
#define WALL_ROWS 2
#define ANDON_W 512.0f
#define ANDON_H 192.0f
#define PAD 6.0f
#define TITLE_H 26.0f
#define MIMIC_MARGIN 26.0f
#define CURVE_SAMPLES 8
#define EVENT_ROWS 6
#define SCREEN_BLACK_R 0.035f /* panel-free background of the displays */

/* Screenshot cameras: offsets from the screen centre in metres (GL frame). */
#define WALL_VIEW_DISTANCE 4.3f
#define WALL_VIEW_RISE 0.05f
#define ANDON_VIEW_DISTANCE 4.4f
#define ANDON_VIEW_DROP 1.7f
#define ANDON_VIEW_SIDE 1.6f /* step east so the aisle column under the same truss does not hide the board */
#define OEE_WINDOW true      /* OEE over the rolling window (feature 6), not since start */
#define FPY_TARGET 0.90f     /* first-pass yield below this is shown amber */
#define OEE_TARGET 0.60f     /* OEE below this is shown amber */

static const InputState NO_INPUT; /* the screens are not interactive */

static Color andon_color(AndonState s)
{
    switch (s) {
    case ANDON_RUNNING: return UI_GREEN;
    case ANDON_WAITING: return UI_AMBER;
    case ANDON_FAULT: return UI_RED;
    default: return UI_BLUE;
    }
}

static bool create_target(VideoWall *vw, VwTarget t, int w, int h)
{
    vw->width[t] = w;
    vw->height[t] = h;
    glGenTextures(1, &vw->tex[t]);
    glBindTexture(GL_TEXTURE_2D, vw->tex[t]);
    /* sRGB storage: the UI writes display values, sampling returns linear light like
     * the image textures; no GL_FRAMEBUFFER_SRGB, so writes are stored unchanged. */
    glTexImage2D(GL_TEXTURE_2D, 0, GL_SRGB8_ALPHA8, w, h, 0, GL_RGBA, GL_UNSIGNED_BYTE, NULL);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR_MIPMAP_LINEAR); /* trilinear */
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
    glGenerateMipmap(GL_TEXTURE_2D);
    glGenFramebuffers(1, &vw->fbo[t]);
    glBindFramebuffer(GL_FRAMEBUFFER, vw->fbo[t]);
    glFramebufferTexture2D(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_TEXTURE_2D, vw->tex[t], 0);
    bool ok = glCheckFramebufferStatus(GL_FRAMEBUFFER) == GL_FRAMEBUFFER_COMPLETE;
    glBindFramebuffer(GL_FRAMEBUFFER, 0);
    if (!ok) fprintf(stderr, "[video_wall] framebuffer %d (%dx%d) incomplete\n", (int)t, w, h);
    return ok;
}

bool video_wall_init(VideoWall *vw, const char *root)
{
    memset(vw, 0, sizeof(*vw));
    if (!ui_init(&vw->ui, root, VW_UI_SCALE)) {
        fprintf(stderr, "[video_wall] UI context for the screens failed\n");
        return false;
    }
    vw->ui.flip_y = true;
    vw_schedule_init(&vw->schedule, VIDEO_WALL_UPDATE_HZ);
    return create_target(vw, VW_TARGET_WALL, (int)(WALL_W * VW_UI_SCALE), (int)(WALL_H * VW_UI_SCALE)) &&
           create_target(vw, VW_TARGET_ANDON, (int)(ANDON_W * VW_UI_SCALE), (int)(ANDON_H * VW_UI_SCALE));
}

void video_wall_shutdown(VideoWall *vw)
{
    glDeleteFramebuffers(VW_TARGET_COUNT, vw->fbo);
    glDeleteTextures(VW_TARGET_COUNT, vw->tex);
    if (vw->ui.prog) ui_shutdown(&vw->ui);
}

static void set_override(FactoryScene *s, NodeRef r, unsigned tex)
{
    if (r.model >= 0 && r.node >= 0) s->models[r.model].nodes[r.node].emissive_texture_override = tex;
}

void video_wall_bind(const VideoWall *vw, FactoryScene *s)
{
    set_override(s, s->video_wall_screen, vw->tex[VW_TARGET_WALL]);
    set_override(s, s->andon_screen[0], vw->tex[VW_TARGET_ANDON]);
    set_override(s, s->andon_screen[1], vw->tex[VW_TARGET_ANDON]);
}

/* ------------------------------------------------------------------ */
/* Shared pieces                                                        */
/* ------------------------------------------------------------------ */

static void clock_text(double seconds, char *buf, size_t n)
{
    long t = (long)seconds;
    snprintf(buf, n, "%02ld:%02ld:%02ld", t / 3600, (t / 60) % 60, t % 60);
}

static void tile_panel(UI *ui, Rect r, const char *title)
{
    ui_fill(ui, r, UI_PANEL_DARK);
    ui_frame(ui, r, UI_BORDER, 1.0f);
    ui_fill(ui, ui_rect_make(r.x + 1, r.y + TITLE_H, r.w - 2, 1), UI_BORDER);
    ui_text(ui, r.x + 10, r.y + 6, FONT_BOLD, UI_YELLOW, title);
}

static const char *station_code(StationId id)
{
    static const char *codes[STATION_COUNT] = {"RAW", "R1", "CNC", "R2", "ASM", "INSP", "SORT", "PACK", "PAL", "CONV"};
    return codes[id];
}

/* ------------------------------------------------------------------ */
/* Video wall: 3 x 2 tiles of 320 x 182 points                          */
/* ------------------------------------------------------------------ */

static void draw_mimic(UI *ui, const Simulation *s, Rect r)
{
    tile_panel(ui, r, "LINE 1 MIMIC");
    ui_text_right(ui, r.x + r.w - 10, r.y + 6, FONT_SMALL, UI_TEXT_DIM, "plan view, north up");
    const FactoryLayout *L = &s->layout;
    Vec3 st[STATION_COUNT];
    mimic_station_points(L, st);
    Vec3 pts[STATION_COUNT + 2 * CONV_COUNT];
    int n = 0;
    for (int i = STATION_RAW_STORAGE; i <= STATION_PALLETIZER; ++i) pts[n++] = st[i];
    for (int c = 0; c < CONV_COUNT; ++c) {
        pts[n++] = conveyor_point(&s->conveyors[c], 0.0f);
        pts[n++] = conveyor_point(&s->conveyors[c], s->conveyors[c].length);
    }
    Rect area = ui_rect_make(r.x, r.y + TITLE_H, r.w, r.h - TITLE_H);
    MimicMap m = mimic_fit(pts, n, area.x, area.y, area.w, area.h, MIMIC_MARGIN);

    /* Conveyors: lines, brighter while running. */
    for (int c = 0; c < CONV_COUNT; ++c) {
        const Conveyor *cv = &s->conveyors[c];
        int samples = cv->curved ? CURVE_SAMPLES : 1;
        float px = 0, py = 0;
        for (int k = 0; k <= samples; ++k) {
            float x, y;
            mimic_map_point(&m, conveyor_point(cv, cv->length * (float)k / (float)samples), &x, &y);
            if (k > 0) ui_line(ui, px, py, x, y, 5.0f, cv->running ? UI_STEEL : UI_PANEL);
            if (k > 0) ui_line(ui, px, py, x, y, 1.0f, cv->running ? UI_TEXT_DIM : UI_BORDER);
            px = x;
            py = y;
        }
    }
    /* Products as dots in their category colour, wherever they are on the line. */
    for (int i = 0; i < SIM_MAX_PRODUCTS; ++i) {
        const Product *p = &s->products[i];
        if (!p->active || p->stage == STAGE_COMPLETED || p->stage == STAGE_REJECTED) continue;
        float x, y, cat[4];
        mimic_map_point(&m, mat4_get_translation(p->transform), &x, &y);
        scene_category_color(p->category, cat);
        ui_circle(ui, x, y, 3.6f, ui_rgba(0.02f, 0.02f, 0.02f, 1));
        ui_circle(ui, x, y, 2.6f, ui_rgba(cat[0], cat[1], cat[2], 1));
    }
    /* Stations: boxes coloured by machine state, robots above, machines and labels below. */
    for (int i = STATION_RAW_STORAGE; i <= STATION_PALLETIZER; ++i) {
        float x, y;
        mimic_map_point(&m, st[i], &x, &y);
        bool robot = i == STATION_ROBOT01 || i == STATION_ROBOT02;
        bool beside = i == STATION_CNC || i == STATION_ASSEMBLY; /* north of their robot */
        Color c = andon_color(andon_state(s->station[i].state, s->run));
        const char *code = station_code((StationId)i);
        float w = ui_text_width(ui, FONT_SMALL, code) + 10, h = 15;
        float bx = x - w * 0.5f, by = robot ? y + 7 : beside ? y - h - 3 : y - h * 0.5f;
        if (i == STATION_PACKAGING) bx = x - w - 8;   /* west of the south-running C4 */
        if (i == STATION_PALLETIZER) by = y + 5;       /* below: it is the east-most point */
        ui_fill(ui, ui_rect_make(bx, by, w, h), c);
        ui_frame(ui, ui_rect_make(bx, by, w, h), ui_rgba(0.02f, 0.02f, 0.02f, 1), 1.0f);
        ui_text(ui, bx + 5, by + 1, FONT_SMALL, ui_rgba(0.04f, 0.04f, 0.04f, 1), code);
    }
}

static void kpi_box(UI *ui, Rect r, const char *label, const char *value, Color c)
{
    ui_fill(ui, r, UI_PANEL);
    ui_frame(ui, r, UI_BORDER, 1.0f);
    ui_text(ui, r.x + 8, r.y + 5, FONT_SMALL, UI_TEXT_DIM, label);
    ui_text(ui, r.x + 8, r.y + 20, FONT_LARGE, c, value);
}

static void draw_kpis(UI *ui, const Simulation *s, Rect r)
{
    tile_panel(ui, r, "LINE KPI");
    const SimCounters *c = &s->counters;
    char v[6][24];
    snprintf(v[0], sizeof(v[0]), "%.2f", sim_production_rate(s));
    snprintf(v[1], sizeof(v[1]), "%d", c->completed);
    snprintf(v[2], sizeof(v[2]), "%d", c->rejected);
    float fpy = vw_first_pass_yield(c);
    if (fpy < 0.0f) snprintf(v[3], sizeof(v[3]), "--");
    else snprintf(v[3], sizeof(v[3]), "%.1f%%", 100.0f * fpy);
    snprintf(v[4], sizeof(v[4]), "%d", c->pallets_shipped);
    OeeFigures oee = oee_line(s, OEE_WINDOW);
    snprintf(v[5], sizeof(v[5]), "%.1f%%", 100.0f * oee.oee);
    const char *labels[6] = {"RATE / MIN", "COMPLETED", "REJECTED", "FIRST-PASS YIELD", "PALLETS", "OEE (10 MIN)"};
    Color colors[6] = {UI_YELLOW, UI_GREEN, UI_RED, fpy >= FPY_TARGET || fpy < 0 ? UI_GREEN : UI_AMBER, UI_TEXT,
                       oee.oee >= OEE_TARGET ? UI_GREEN : UI_AMBER};
    float bw = (r.w - 3 * PAD) / 2, bh = (r.h - TITLE_H - 4 * PAD) / 3;
    for (int i = 0; i < 6; ++i)
        kpi_box(ui, ui_rect_make(r.x + PAD + (float)(i % 2) * (bw + PAD), r.y + TITLE_H + PAD + (float)(i / 2) * (bh + PAD), bw, bh),
                labels[i], v[i], colors[i]);
}

static void draw_throughput(UI *ui, const Simulation *s, Rect r)
{
    tile_panel(ui, r, "THROUGHPUT");
    const float window_min = SIM_THROUGHPUT_BINS * SIM_THROUGHPUT_BIN_SECONDS / 60.0f;
    ui_textf(ui, r.x + 120, r.y + 7, FONT_SMALL, UI_TEXT_DIM, "parts per %.0f s, last %.0f min",
             SIM_THROUGHPUT_BIN_SECONDS, window_min);
    int series[SIM_THROUGHPUT_BINS];
    int peak = vw_throughput_series(&s->counters, series);
    if (peak < 1) peak = 1;
    Rect chart = ui_rect_make(r.x + 30, r.y + TITLE_H + 10, r.w - 42, r.h - TITLE_H - 32);
    for (int g = 0; g <= 2; ++g) { /* grid at 0, half and full scale; labelled where the value is whole */
        float y = chart.y + chart.h * (1.0f - (float)g / 2.0f);
        ui_fill(ui, ui_rect_make(chart.x, y, chart.w, 1), UI_BORDER);
        if ((peak * g) % 2 == 0) ui_textf(ui, r.x + 8, y - 8, FONT_SMALL, UI_TEXT_DIM, "%d", peak * g / 2);
    }
    float bw = chart.w / SIM_THROUGHPUT_BINS;
    for (int i = 0; i < SIM_THROUGHPUT_BINS; ++i) {
        float h = chart.h * (float)series[i] / (float)peak;
        Color c = i == SIM_THROUGHPUT_BINS - 1 ? UI_YELLOW : UI_BLUE; /* newest bin still filling */
        ui_fill(ui, ui_rect_make(chart.x + bw * (float)i + 1, chart.y + chart.h - h, bw - 2, h), c);
    }
    ui_textf(ui, chart.x, chart.y + chart.h + 4, FONT_SMALL, UI_TEXT_DIM, "-%.0f min", window_min);
    ui_text_right(ui, chart.x + chart.w, chart.y + chart.h + 4, FONT_SMALL, UI_TEXT_DIM, "now");
}

static void draw_alarms(UI *ui, const Simulation *s, Rect r)
{
    tile_panel(ui, r, "ALARMS AND EVENTS");
    float y = r.y + TITLE_H + 6;
    int active = 0;
    for (int b = 0; b < ALARM_COUNT; ++b) {
        if (!(s->alarms & (1u << b))) continue;
        ui_fill(ui, ui_rect_make(r.x + 6, y - 1, r.w - 12, 18), ui_alpha(UI_RED, 0.85f));
        ui_text(ui, r.x + 12, y, FONT_BOLD, UI_TEXT, sim_alarm_name(1u << b));
        y += 20;
        active++;
    }
    if (!active) {
        ui_fill(ui, ui_rect_make(r.x + 6, y - 1, r.w - 12, 18), ui_alpha(UI_GREEN, 0.25f));
        ui_text(ui, r.x + 12, y, FONT_BOLD, UI_GREEN, "NO ACTIVE ALARMS");
        y += 20;
    }
    y += 4;
    for (int i = 0; i < EVENT_ROWS && y < r.y + r.h - 16; ++i) {
        const SimEvent *e = sim_event(s, i);
        if (!e) break;
        char t[16];
        clock_text(e->time, t, sizeof(t));
        Color c = e->severity == EVENT_ALARM ? UI_RED : e->severity == EVENT_WARNING ? UI_AMBER : UI_TEXT;
        ui_text(ui, r.x + 8, y, FONT_MONO, UI_TEXT_DIM, t);
        char line[40];
        snprintf(line, sizeof(line), "%.33s", e->text);
        ui_text(ui, r.x + 76, y, FONT_SMALL, c, line);
        y += 17;
    }
}

static void draw_clock(UI *ui, const Simulation *s, Rect r)
{
    tile_panel(ui, r, "SIMULATION CLOCK");
    char t[16];
    clock_text(s->time, t, sizeof(t));
    ui_text(ui, r.x + 12, r.y + TITLE_H + 8, FONT_LARGE, UI_TEXT, t);
    Color rc = s->run == SIM_RUNNING ? UI_GREEN : s->run == SIM_ESTOP ? UI_RED : s->run == SIM_PAUSED ? UI_AMBER : UI_BLUE;
    Rect badge = ui_rect_make(r.x + r.w - 104, r.y + TITLE_H + 12, 92, 24);
    ui_fill(ui, badge, rc);
    ui_text_center(ui, badge, FONT_BOLD, ui_rgba(0.04f, 0.04f, 0.04f, 1), sim_run_state_name(s->run));
    float y = r.y + TITLE_H + 52, x = r.x + 12, w = r.w - 24;
    char v[32];
    snprintf(v, sizeof(v), "%.1f s", s->settings.spawn_interval);
    ui_text(ui, x, y, FONT_BODY, UI_TEXT_DIM, "Takt time (release interval)");
    ui_text_right(ui, x + w, y, FONT_BOLD, UI_TEXT, v);
    y += 22;
    snprintf(v, sizeof(v), "%.1f s", sim_average_cycle_time(s));
    ui_text(ui, x, y, FONT_BODY, UI_TEXT_DIM, "Mean lead time");
    ui_text_right(ui, x + w, y, FONT_BOLD, UI_TEXT, v);
    y += 26;
    int count[ANDON_STATE_COUNT] = {0};
    for (int i = STATION_RAW_STORAGE; i <= STATION_PALLETIZER; ++i) count[andon_state(s->station[i].state, s->run)]++;
    float cw = w / ANDON_STATE_COUNT;
    for (int k = 0; k < ANDON_STATE_COUNT; ++k) {
        Rect cell = ui_rect_make(x + cw * (float)k, y, cw - 4, 34);
        ui_fill(ui, cell, ui_alpha(andon_color((AndonState)k), 0.25f));
        ui_frame(ui, cell, andon_color((AndonState)k), 1.0f);
        ui_textf(ui, cell.x + 6, cell.y + 2, FONT_BOLD, UI_TEXT, "%d", count[k]);
        ui_text(ui, cell.x + 6, cell.y + 18, FONT_SMALL, UI_TEXT_DIM, andon_state_name((AndonState)k));
    }
}

static void draw_wall(UI *ui, const Simulation *s)
{
    float tw = WALL_W / WALL_COLS, th = WALL_H / WALL_ROWS;
#define TILE(c, r, span) ui_rect_make(tw * (c) + PAD, th * (r) + PAD, tw * (span) - 2 * PAD, th - 2 * PAD)
    draw_mimic(ui, s, TILE(0, 0, 2));
    draw_kpis(ui, s, TILE(2, 0, 1));
    draw_throughput(ui, s, TILE(0, 1, 1));
    draw_alarms(ui, s, TILE(1, 1, 1));
    draw_clock(ui, s, TILE(2, 1, 1));
#undef TILE
}

/* ------------------------------------------------------------------ */
/* Andon board: one column per station                                  */
/* ------------------------------------------------------------------ */

static void draw_andon(UI *ui, const Simulation *s)
{
    const float header = 26;
    char t[16];
    clock_text(s->time, t, sizeof(t));
    ui_fill(ui, ui_rect_make(0, 0, ANDON_W, header), UI_PANEL_DARK);
    ui_text(ui, 8, 5, FONT_BOLD, UI_YELLOW, "LINE 1 ANDON");
    ui_textf(ui, 128, 5, FONT_BOLD, UI_TEXT, "TAKT %.1f s", s->settings.spawn_interval);
    ui_textf(ui, 250, 5, FONT_BOLD, UI_GREEN, "GOOD %d", s->counters.completed);
    ui_text_right(ui, ANDON_W - 8, 5, FONT_MONO, UI_TEXT, t);
    const int first = STATION_ROBOT01, last = STATION_PALLETIZER;
    const int cols = last - first + 1;
    float cw = ANDON_W / (float)cols, top = header + 3;
    for (int i = first; i <= last; ++i) {
        const StationStatus *st = &s->station[i];
        AndonState a = andon_state(st->state, s->run);
        Color c = andon_color(a);
        float x = cw * (float)(i - first) + 2, w = cw - 4;
        Rect lamp = ui_rect_make(x, top, w, 70);
        ui_fill(ui, lamp, c);
        ui_text_center(ui, ui_rect_make(x, top + 4, w, 26), FONT_TITLE, ui_rgba(0.03f, 0.03f, 0.03f, 1),
                       station_code((StationId)i));
        ui_text_center(ui, ui_rect_make(x, top + 36, w, 24), FONT_SMALL, ui_rgba(0.03f, 0.03f, 0.03f, 1),
                       andon_state_name(a));
        float ct = vw_station_cycle_time(st);
        Rect info = ui_rect_make(x, top + 74, w, ANDON_H - top - 76);
        ui_fill(ui, info, UI_PANEL_DARK);
        ui_frame(ui, info, UI_BORDER, 1.0f);
        ui_text(ui, x + 5, info.y + 4, FONT_SMALL, UI_TEXT_DIM, "CYCLE");
        char v[16];
        if (ct > 0.0f) snprintf(v, sizeof(v), "%.1f", ct);
        else snprintf(v, sizeof(v), "--");
        ui_text(ui, x + 5, info.y + 17, FONT_TITLE, ct > s->settings.spawn_interval ? UI_AMBER : UI_TEXT, v);
        ui_text(ui, x + 5, info.y + 44, FONT_SMALL, UI_TEXT_DIM, "GOOD");
        ui_textf(ui, x + 5, info.y + 57, FONT_TITLE, UI_TEXT, "%d", st->cycles);
    }
}

/* ------------------------------------------------------------------ */

static void render_target(VideoWall *vw, VwTarget t, const Simulation *s)
{
    UI *ui = &vw->ui;
    float w = (float)vw->width[t] / VW_UI_SCALE, h = (float)vw->height[t] / VW_UI_SCALE;
    ui_begin(ui, w, h, VW_UI_SCALE, &NO_INPUT);
    if (t == VW_TARGET_WALL) draw_wall(ui, s);
    else draw_andon(ui, s);
    glBindFramebuffer(GL_FRAMEBUFFER, vw->fbo[t]);
    glClearColor(SCREEN_BLACK_R, SCREEN_BLACK_R, SCREEN_BLACK_R, 1.0f);
    glClear(GL_COLOR_BUFFER_BIT);
    ui_end(ui, vw->width[t], vw->height[t]);
    glBindTexture(GL_TEXTURE_2D, vw->tex[t]);
    glGenerateMipmap(GL_TEXTURE_2D);
}

void video_wall_update(VideoWall *vw, const Simulation *s, double now)
{
    if (!vw_schedule_due(&vw->schedule, now)) return;
    glDisable(GL_SCISSOR_TEST);
    for (int t = 0; t < VW_TARGET_COUNT; ++t) render_target(vw, (VwTarget)t, s);
    glBindFramebuffer(GL_FRAMEBUFFER, 0);
    vw->updates++;
}

void video_wall_camera(const FactoryScene *s, VwTarget target, Camera *cam)
{
    NodeRef r = target == VW_TARGET_WALL ? s->video_wall_screen : s->andon_screen[0];
    Vec3 c = aabb_center(model_node_bounds(&s->models[r.model], r.node));
    /* The wall faces east (+X), the andon's first face south (+Z in GL). */
    Vec3 eye = target == VW_TARGET_WALL ? vec3(c.x + WALL_VIEW_DISTANCE, c.y + WALL_VIEW_RISE, c.z)
                                        : vec3(c.x + ANDON_VIEW_SIDE, c.y - ANDON_VIEW_DROP, c.z + ANDON_VIEW_DISTANCE);
    camera_set_free(cam, eye, c);
}
