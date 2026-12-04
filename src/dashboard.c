/*
 * dashboard.c - control and monitoring dashboard (SCADA-style) and the
 * 2D factory floor map, whose geometry is clipped with Cohen-Sutherland.
 */
#include <math.h>
#include <stdio.h>
#include <string.h>

#include "application.h"
#include "clipping.h"

#define TOP_BAR 46.0f
#define STATUS_BAR 26.0f

static Color state_color(MachineState st)
{
    switch (st) {
    case MACHINE_WORKING: return UI_GREEN;
    case MACHINE_WAITING: return UI_AMBER;
    case MACHINE_FAULT:
    case MACHINE_STOPPED: return UI_RED;
    case MACHINE_MAINTENANCE: return UI_BLUE;
    case MACHINE_SETUP: return UI_YELLOW;
    default: return UI_BLUE;
    }
}

static void kpi_tile(UI *ui, Rect r, const char *label, const char *value, const char *unit, Color c)
{
    ui_fill(ui, r, UI_PANEL);
    ui_frame(ui, r, UI_BORDER, 1.0f);
    ui_text(ui, r.x + 12, r.y + 9, FONT_SMALL, UI_TEXT_DIM, label);
    float vw = ui_text(ui, r.x + 12, r.y + 28, FONT_LARGE, c, value);
    if (unit) ui_text(ui, r.x + 18 + vw, r.y + 44, FONT_SMALL, UI_TEXT_DIM, unit);
}

typedef struct {
    UI *ui;
    ClipRect window;
    float ox, oz, scale;
    ClipStats *stats;
} MapContext;

/* World XZ segment -> map pixels, clipped to the map window before drawing. */
static void map_segment(MapContext *m, float ax, float az, float bx, float bz, float thickness, Color c)
{
    float x0 = m->ox + ax * m->scale, y0 = m->oz + az * m->scale;
    float x1 = m->ox + bx * m->scale, y1 = m->oz + bz * m->scale;
    ClipOutcome out;
    if (cs_clip_line(&x0, &y0, &x1, &y1, &m->window, &out)) {
        ui_line(m->ui, x0, y0, x1, y1, thickness, c);
        if (out == CLIP_CLIPPED) m->stats->clipped++;
        else m->stats->accepted++;
    } else {
        m->stats->rejected++;
    }
}

static void map_box(MapContext *m, AABB b, float t, Color c)
{
    map_segment(m, b.min.x, b.min.z, b.max.x, b.min.z, t, c);
    map_segment(m, b.max.x, b.min.z, b.max.x, b.max.z, t, c);
    map_segment(m, b.max.x, b.max.z, b.min.x, b.max.z, t, c);
    map_segment(m, b.min.x, b.max.z, b.min.x, b.min.z, t, c);
}

void dashboard_floor_map(Application *app, Rect r, ClipStats *stats, float zoom, float cx, float cz)
{
    UI *ui = &app->ui;
    const FactoryScene *sc = &app->scene;
    const Simulation *s = &app->sim;
    memset(stats, 0, sizeof(*stats));
    ui_fill(ui, r, UI_PANEL_DARK);
    ui_frame(ui, r, UI_BORDER, 1.0f);
    MapContext m;
    m.ui = ui;
    m.window = (ClipRect){r.x + 1, r.y + 1, r.x + r.w - 1, r.y + r.h - 1};
    m.scale = fminf(r.w / 56.0f, r.h / 38.0f) * zoom;
    m.ox = r.x + r.w * 0.5f - cx * m.scale;
    m.oz = r.y + r.h * 0.5f - cz * m.scale;
    m.stats = stats;

    for (float gx = -24.0f; gx <= 24.0f; gx += 4.0f)
        map_segment(&m, gx, sc->building.min.z, gx, sc->building.max.z, 1.0f, ui_alpha(UI_BORDER, 0.5f));
    for (float gz = -16.0f; gz <= 16.0f; gz += 4.0f)
        map_segment(&m, sc->building.min.x, gz, sc->building.max.x, gz, 1.0f, ui_alpha(UI_BORDER, 0.5f));
    map_box(&m, sc->building, 2.0f, UI_TEXT_DIM);
    for (int z = 0; z < sc->zone_count; ++z) {
        const SceneZone *zn = &sc->zones[z];
        if (!aabb_is_valid(zn->bounds)) continue;
        Color c = zn->station >= 0 ? state_color(s->station[zn->station].state) : UI_STEEL;
        map_box(&m, zn->bounds, 1.0f, ui_alpha(c, 0.8f));
    }
    for (int k = 0; k < CONV_COUNT; ++k) {
        const Conveyor *cv = &s->conveyors[k];
        int n = cv->curved ? 10 : 1;
        for (int i = 0; i < n; ++i) {
            Vec3 a = conveyor_point(cv, cv->length * (float)i / (float)n);
            Vec3 b = conveyor_point(cv, cv->length * (float)(i + 1) / (float)n);
            map_segment(&m, a.x, a.z, b.x, b.z, 3.0f, ui_alpha(UI_BLUE, 0.9f));
        }
    }
    for (int k = 0; k < ROBOT_COUNT; ++k) {
        Vec3 b = s->robots[k].base_position;
        Vec3 t = mat4_get_translation(s->robots[k].frames[KIN_DOF]);
        map_segment(&m, b.x, b.z, t.x, t.z, 2.0f, UI_YELLOW);
    }
    /* Products: points are inside the window when their region code is 0. */
    for (int i = 0; i < SIM_MAX_PRODUCTS; ++i) {
        const Product *p = &s->products[i];
        if (!p->active) continue;
        Vec3 pos = mat4_get_translation(p->transform);
        float px = m.ox + pos.x * m.scale, pz = m.oz + pos.z * m.scale;
        if (cs_outcode(px, pz, &m.window) != CS_INSIDE) continue;
        Color c = p->stage == STAGE_REJECTED ? UI_RED : p->stage == STAGE_COMPLETED ? UI_GREEN : UI_TEXT;
        ui_fill(ui, ui_rect_make(px - 2.5f, pz - 2.5f, 5, 5), c);
    }

    /* Map interaction */
    if (ui_hovered(ui, r)) {
        ui_capture(ui, r);
        if (app->input.scroll != 0.0) {
            app->map_zoom *= powf(1.15f, (float)app->input.scroll);
            if (app->map_zoom < 0.6f) app->map_zoom = 0.6f;
            if (app->map_zoom > 6.0f) app->map_zoom = 6.0f;
            app->input.scroll = 0.0;
        }
        if (app->input.button_down[0]) {
            app->map_cx -= (float)app->input.mouse_dx / m.scale;
            app->map_cz -= (float)app->input.mouse_dy / m.scale;
        }
    }
}

void screen_dashboard_ui(Application *app)
{
    UI *ui = &app->ui;
    Simulation *s = &app->sim;
    const SimCounters *c = &s->counters;
    float W = ui->width, H = ui->height;
    float x0 = 12, top = TOP_BAR + 10, gap = 10;
    /* The window behind the panels is cleared to UI_BG; the live view is a hole for the 3D pass. */

    /* Page tabs */
    static const char *page_names[DASH_PAGE_COUNT] = {"LINE OVERVIEW", "OEE AND MAINTENANCE", "ENERGY", "ORDERS"};
    const float tab_w = 220, tab_h = 30;
    for (int i = 0; i < DASH_PAGE_COUNT; ++i)
        if (ui_button(ui, ui_rect_make(x0 + (tab_w + 6) * (float)i, top, tab_w, tab_h), page_names[i],
                      app->dash_page == (DashboardPage)i ? BUTTON_SELECTED : BUTTON_NORMAL))
            app->dash_page = (DashboardPage)i;
    top += tab_h + gap;
    if (app->dash_page != DASH_LINE) {
        Rect area = ui_rect_make(x0, top, W - 2 * x0, H - STATUS_BAR - 10 - top);
        app->view_rect = ui_rect_make(0, TOP_BAR, 1, 1); /* no live view unless the page sets one */
        switch (app->dash_page) {
        case DASH_OEE: dashboard_page_oee(app, area); break;
        case DASH_ENERGY: dashboard_page_energy(app, area); break;
        case DASH_ORDERS: dashboard_page_orders(app, area); break;
        default: break;
        }
        return;
    }

    /* KPI row */
    char v[8][32];
    int done = c->passed + c->failed;
    snprintf(v[0], 32, "%d", c->spawned);
    snprintf(v[1], 32, "%d", c->completed);
    snprintf(v[2], 32, "%d", c->rejected);
    snprintf(v[3], 32, "%d", sim_products_in_process(s));
    snprintf(v[4], 32, "%.2f", sim_production_rate(s));
    snprintf(v[5], 32, "%.0f", sim_average_cycle_time(s));
    snprintf(v[6], 32, "%.1f", done ? 100.0f * (float)c->passed / (float)done : 100.0f);
    snprintf(v[7], 32, "%d", c->pallets_shipped);
    const char *labels[8] = {"TOTAL PRODUCTS", "COMPLETED", "REJECTED", "IN PROCESS", "PRODUCTION RATE",
                             "AVG CYCLE TIME", "FIRST PASS YIELD", "PALLETS SHIPPED"};
    const char *units[8] = {NULL, NULL, NULL, NULL, "per min", "s", "%", NULL};
    Color colors[8] = {UI_TEXT, UI_GREEN, UI_RED, UI_TEXT, UI_YELLOW, UI_TEXT, UI_GREEN, UI_TEXT};
    float tw = (W - 2 * x0 - 7 * gap) / 8.0f;
    for (int i = 0; i < 8; ++i)
        kpi_tile(ui, ui_rect_make(x0 + (tw + gap) * (float)i, top, tw, 74), labels[i], v[i], units[i], colors[i]);

    float row2 = top + 74 + gap;
    float colA = 520, colB = 330;
    float colC = W - 2 * x0 - colA - colB - 2 * gap;
    float h2 = 336;

    /* Machine status table */
    Rect ms = ui_rect_make(x0, row2, colA, h2);
    ui_panel(ui, ms, "MACHINE STATUS");
    float y = ms.y + 32;
    ui_text(ui, ms.x + 30, y, FONT_SMALL, UI_TEXT_DIM, "MACHINE");
    ui_text(ui, ms.x + 196, y, FONT_SMALL, UI_TEXT_DIM, "STATE");
    ui_text(ui, ms.x + 276, y, FONT_SMALL, UI_TEXT_DIM, "DETAIL");
    ui_text_right(ui, ms.x + ms.w - 70, y, FONT_SMALL, UI_TEXT_DIM, "CYCLES");
    ui_text_right(ui, ms.x + ms.w - 12, y, FONT_SMALL, UI_TEXT_DIM, "UTIL");
    y += 20;
    for (int i = 0; i < STATION_COUNT; ++i) {
        const StationStatus *st = &s->station[i];
        if (i % 2 == 0) ui_fill(ui, ui_rect_make(ms.x + 1, y - 3, ms.w - 2, 28), ui_alpha(UI_PANEL_DARK, 0.6f));
        ui_lamp(ui, ms.x + 16, y + 8, state_color(st->state));
        ui_text(ui, ms.x + 30, y, FONT_BODY, UI_TEXT, sim_station_name((StationId)i));
        ui_text(ui, ms.x + 196, y, FONT_BOLD, state_color(st->state), sim_machine_state_name(st->state));
        char detail[40];
        snprintf(detail, sizeof(detail), "%.28s", st->detail);
        ui_text(ui, ms.x + 276, y, FONT_SMALL, UI_TEXT_DIM, detail);
        char cyc[16], util[16];
        snprintf(cyc, sizeof(cyc), "%d", st->cycles);
        snprintf(util, sizeof(util), "%.0f%%", 100.0f * sim_utilisation(s, (StationId)i));
        ui_text_right(ui, ms.x + ms.w - 70, y, FONT_MONO, UI_TEXT, cyc);
        ui_text_right(ui, ms.x + ms.w - 12, y, FONT_MONO, UI_TEXT, util);
        y += 28;
    }

    /* Controls and settings */
    Rect cp = ui_rect_make(x0 + colA + gap, row2, colB, h2);
    ui_panel(ui, cp, "CONTROLS");
    float cx = cp.x + 12, cw = cp.w - 24;
    y = cp.y + 34;
    app_draw_sim_controls(app, cx, y, cw);
    y += 38;
    SimSettings *set = &s->settings;
    bool changed = false;
    changed |= ui_slider(ui, 200, ui_rect_make(cx, y, cw, 30), "Conveyor speed", &set->conveyor_speed, 0.10f, 0.80f, "%.2f m/s");
    y += 38;
    changed |= ui_slider(ui, 201, ui_rect_make(cx, y, cw, 30), "Robot speed", &set->robot_speed, 0.5f, 2.0f, "%.2fx");
    y += 38;
    ui_slider(ui, 202, ui_rect_make(cx, y, cw, 30), "Raw part release interval", &set->spawn_interval, 8.0f, 40.0f, "%.0f s");
    y += 38;
    ui_slider(ui, 203, ui_rect_make(cx, y, cw, 30), "Machining defect rate", &set->defect_rate, 0.0f, 0.6f, "%.2f");
    y += 38;
    ui_slider(ui, 204, ui_rect_make(cx, y, cw, 30), "CNC machining time", &set->machining_time, 2.0f, 12.0f, "%.1f s");
    y += 40;
    if (changed) sim_apply_settings(s);
    ui_text(ui, cx, y, FONT_SMALL, UI_TEXT_DIM, "Settings apply immediately; Reset restarts the line.");

    /* Live 3D view (the renderer draws into this rectangle) */
    Rect lv = ui_rect_make(x0 + colA + colB + 2 * gap, row2, colC, h2);
    ui_capture(ui, ui_rect_make(lv.x, lv.y, lv.w, 26));
    ui_fill(ui, ui_rect_make(lv.x, lv.y, lv.w, 26), UI_PANEL_DARK);
    ui_frame(ui, lv, UI_BORDER, 1.0f);
    ui_text(ui, lv.x + 10, lv.y + 5, FONT_BOLD, UI_YELLOW, "LIVE VIEW");
    app->view_rect = ui_rect_make(lv.x + 1, lv.y + 26, lv.w - 2, lv.h - 27);

    /* Row 3: throughput, alarms and events, floor map */
    float row3 = row2 + h2 + gap;
    float h3 = H - STATUS_BAR - 10 - row3;
    Rect tp = ui_rect_make(x0, row3, colA, h3);
    ui_panel(ui, tp, "THROUGHPUT (COMPLETED PER 30 S)");
    Rect chart = ui_rect_make(tp.x + 40, tp.y + 36, tp.w - 56, h3 - 86);
    int peak = 4;
    for (int i = 0; i < SIM_THROUGHPUT_BINS; ++i) if (c->throughput[i] > peak) peak = c->throughput[i];
    for (int g = 0; g <= 4; ++g) {
        float gy = chart.y + chart.h - chart.h * (float)g / 4.0f;
        ui_fill(ui, ui_rect_make(chart.x, gy, chart.w, 1), ui_alpha(UI_BORDER, 0.7f));
        ui_textf(ui, tp.x + 10, gy - 7, FONT_SMALL, UI_TEXT_DIM, "%d", peak * g / 4);
    }
    float bw = chart.w / SIM_THROUGHPUT_BINS;
    for (int i = 0; i < SIM_THROUGHPUT_BINS; ++i) {
        int bin = (c->throughput_head + 1 + i) % SIM_THROUGHPUT_BINS; /* oldest first, newest at the right */
        float bh = chart.h * (float)c->throughput[bin] / (float)peak;
        bool current = i == SIM_THROUGHPUT_BINS - 1;
        ui_fill(ui, ui_rect_make(chart.x + bw * (float)i + 2, chart.y + chart.h - bh, bw - 4, bh),
                current ? UI_YELLOW : ui_alpha(UI_BLUE, 0.9f));
    }
    float ly = chart.y + chart.h + 10;
    ui_text(ui, chart.x, ly, FONT_SMALL, UI_TEXT_DIM, "-10 min");
    ui_text_right(ui, chart.x + chart.w, ly, FONT_SMALL, UI_TEXT_DIM, "now");
    float cxp = chart.x + 120;
    for (int k = 0; k < PRODUCT_CATEGORY_COUNT; ++k) {
        float col[4];
        scene_category_color(k, col);
        ui_fill(ui, ui_rect_make(cxp, ly + 3, 9, 9), ui_rgba(col[0], col[1], col[2], 1));
        cxp += 14 + ui_textf(ui, cxp + 14, ly, FONT_SMALL, UI_TEXT, "%s: %d", product_category_name(k),
                             c->completed_by_category[k]) + 14;
    }

    Rect al = ui_rect_make(x0 + colA + gap, row3, colB, h3);
    ui_panel(ui, al, "ALARMS AND EVENTS");
    y = al.y + 32;
    int active = 0;
    for (int i = 0; i < ALARM_COUNT; ++i) {
        unsigned bit = 1u << i;
        if (!(s->alarms & bit)) continue;
        bool severe = !(bit == ALARM_INFEED_FULL || bit == ALARM_PALLET_EXCHANGE);
        ui_fill(ui, ui_rect_make(al.x + 6, y - 2, al.w - 12, 20), ui_alpha(severe ? UI_RED : UI_AMBER, 0.2f));
        ui_text(ui, al.x + 12, y, FONT_BOLD, severe ? UI_RED : UI_AMBER, sim_alarm_name(bit));
        y += 22;
        active++;
    }
    if (!active) {
        ui_text(ui, al.x + 12, y, FONT_BOLD, UI_GREEN, "No active alarms");
        y += 22;
    }
    y += 4;
    ui_fill(ui, ui_rect_make(al.x + 6, y, al.w - 12, 1), UI_BORDER);
    y += 6;
    int max_rows = (int)((al.y + al.h - y - 6) / 17.0f);
    for (int i = 0; i < max_rows; ++i) {
        const SimEvent *e = sim_event(s, i);
        if (!e) break;
        Color col = e->severity == EVENT_ALARM ? UI_RED : e->severity == EVENT_WARNING ? UI_AMBER : UI_TEXT_DIM;
        int t = (int)e->time;
        ui_textf(ui, al.x + 10, y, FONT_MONO, UI_TEXT_DIM, "%02d:%02d", t / 60, t % 60);
        char text[96];
        snprintf(text, sizeof(text), "%s", e->text);
        float avail = al.w - 66;
        size_t len = strlen(text);
        while (len > 4 && ui_text_width(ui, FONT_SMALL, text) > avail) text[--len] = '\0';
        ui_text(ui, al.x + 56, y, FONT_SMALL, col, text);
        y += 17;
    }

    Rect fm = ui_rect_make(x0 + colA + colB + 2 * gap, row3, colC, h3);
    ui_panel(ui, fm, "FACTORY FLOOR MAP");
    ui_textf(ui, fm.x + 170, fm.y + 6, FONT_SMALL, UI_TEXT_DIM, "clip: %d in  %d clipped  %d out   scroll zoom, drag pan",
             app->map_stats.accepted, app->map_stats.clipped, app->map_stats.rejected);
    dashboard_floor_map(app, ui_rect_make(fm.x + 8, fm.y + 32, fm.w - 16, fm.h - 40), &app->map_stats, app->map_zoom,
                        app->map_cx, app->map_cz);
}
