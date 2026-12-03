/*
 * ui_oee.c - dashboard page "OEE AND MAINTENANCE": line and station OEE,
 * downtime Pareto, reliability (MTBF, MTTR), condition monitoring trends with
 * ISO 10816 zone lines and the fitted trend, remaining useful life and the
 * work order list. Every number comes from the simulation (src/oee.c,
 * src/maintenance.c).
 */
#include <math.h>
#include <stdio.h>
#include <string.h>

#include "application.h"

#define GAP 10.0f
#define ROW1_H 232.0f
#define ROW2_H 192.0f
#define LINE_PANEL_W 340.0f
#define PARETO_W 560.0f
#define RELIABILITY_W 430.0f
#define TREND_PAST_S 180.0f   /* sparkline history shown */
#define TREND_FUTURE_S 60.0f  /* extrapolated fit shown */
#define OEE_WORLD_CLASS 0.85f /* common benchmark, drawn as a tick on the OEE bars */
#define ORDER_ROWS_MAX 9

/* Page state: which OEE window is shown (false = since reset). */
static bool g_rolling_window = false;

static Color oee_color(float v)
{
    return v >= OEE_WORLD_CLASS ? UI_GREEN : v >= 0.6f ? UI_YELLOW : v >= 0.4f ? UI_AMBER : UI_RED;
}

static Color zone_color(VibrationZone z)
{
    switch (z) {
    case VIB_ZONE_A: return UI_GREEN;
    case VIB_ZONE_B: return UI_BLUE;
    case VIB_ZONE_C: return UI_AMBER;
    default: return UI_RED;
    }
}

static void factor_bar(UI *ui, float x, float y, float w, const char *label, float v, Color c)
{
    ui_text(ui, x, y, FONT_SMALL, UI_TEXT_DIM, label);
    ui_bar(ui, ui_rect_make(x + 16, y + 2, w - 70, 11), v, c);
    ui_textf(ui, x + w - 50, y, FONT_MONO, UI_TEXT, "%5.1f%%", 100.0f * v);
}

static void line_panel(Application *app, Rect r)
{
    UI *ui = &app->ui;
    const Simulation *s = &app->sim;
    ui_panel(ui, r, "LINE OEE");
    float bw = 112;
    if (ui_button(ui, ui_rect_make(r.x + r.w - 2 * bw - 14, r.y + 34, bw, 24), "SINCE RESET",
                  g_rolling_window ? BUTTON_NORMAL : BUTTON_SELECTED))
        g_rolling_window = false;
    if (ui_button(ui, ui_rect_make(r.x + r.w - bw - 8, r.y + 34, bw, 24), "LAST 10 MIN",
                  g_rolling_window ? BUTTON_SELECTED : BUTTON_NORMAL))
        g_rolling_window = true;

    OeeFigures f = oee_line(s, g_rolling_window);
    OeeAccum a = oee_line_accum(s, g_rolling_window);
    float x = r.x + 14, y = r.y + 34;
    ui_textf(ui, x, y, FONT_LARGE, oee_color(f.oee), "%.1f%%", 100.0f * f.oee);
    ui_text(ui, x, y + 34, FONT_SMALL, UI_TEXT_DIM, "OEE = A x P x Q");
    y += 62;
    float w = r.w - 28;
    factor_bar(ui, x, y, w, "A", f.availability, UI_BLUE);
    factor_bar(ui, x, y + 22, w, "P", f.performance, UI_BLUE);
    factor_bar(ui, x, y + 44, w, "Q", f.quality, UI_BLUE);
    y += 72;
    ui_fill(ui, ui_rect_make(r.x + 6, y, r.w - 12, 1), UI_BORDER);
    y += 8;
    ui_textf(ui, x, y, FONT_SMALL, UI_TEXT_DIM, "Planned %.1f min   run %.1f min", a.planned / 60.0, a.run / 60.0);
    ui_textf(ui, x, y + 17, FONT_SMALL, UI_TEXT_DIM, "Good %.0f of %.0f units   ideal cycle %.1f s", a.good, a.total,
             oee_line_ideal_cycle(s));
}

static void station_panel(Application *app, Rect r)
{
    UI *ui = &app->ui;
    const Simulation *s = &app->sim;
    ui_panel(ui, r, g_rolling_window ? "STATION OEE (LAST 10 MIN)" : "STATION OEE (SINCE RESET)");
    int ids[OEE_STATIONS], n = 0;
    for (int i = 0; i < STATION_COUNT; ++i)
        if (oee_station_ideal_cycle(i) > 0.0f) ids[n++] = i;
    const int cols = 4;
    int rows = (n + cols - 1) / cols;
    float cw = (r.w - 16 - (float)(cols - 1) * 8) / (float)cols;
    float ch = (r.h - 40 - (float)(rows - 1) * 8) / (float)rows;
    for (int k = 0; k < n; ++k) {
        int id = ids[k];
        Rect c = ui_rect_make(r.x + 8 + (float)(k % cols) * (cw + 8), r.y + 32 + (float)(k / cols) * (ch + 8), cw, ch);
        ui_fill(ui, c, UI_PANEL_DARK);
        ui_frame(ui, c, UI_BORDER, 1.0f);
        const StationStatus *st = &s->station[id];
        OeeFigures f = oee_station(s, id, g_rolling_window);
        ui_text(ui, c.x + 8, c.y + 6, FONT_BOLD, UI_TEXT, sim_station_name((StationId)id));
        char v[16];
        snprintf(v, sizeof(v), "%.0f%%", 100.0f * f.oee);
        ui_text_right(ui, c.x + c.w - 8, c.y + 4, FONT_TITLE, oee_color(f.oee), v);
        ui_textf(ui, c.x + 8, c.y + 23, FONT_SMALL, st->state == MACHINE_MAINTENANCE ? UI_BLUE : UI_TEXT_DIM, "%s",
                 sim_machine_state_name(st->state));
        float y = c.y + 40, w = c.w - 16;
        factor_bar(ui, c.x + 8, y, w, "A", f.availability, UI_BLUE);
        factor_bar(ui, c.x + 8, y + 16, w, "P", f.performance, UI_BLUE);
        factor_bar(ui, c.x + 8, y + 32, w, "Q", f.quality, UI_BLUE);
    }
}

static void pareto_panel(Application *app, Rect r)
{
    UI *ui = &app->ui;
    const Simulation *s = &app->sim;
    ui_panel(ui, r, "DOWNTIME PARETO (STATION MINUTES)");
    double sum[DOWN_REASON_COUNT] = {0};
    for (int i = 0; i < STATION_COUNT; ++i) {
        if (i == STATION_RAW_STORAGE) continue; /* the release point paces the line, it is never down */
        OeeAccum a = oee_station_accum(s, i, g_rolling_window);
        for (int k = 0; k < DOWN_REASON_COUNT; ++k) sum[k] += a.down[k] / 60.0;
    }
    int order[DOWN_REASON_COUNT];
    for (int k = 0; k < DOWN_REASON_COUNT; ++k) {
        int j = k;
        while (j > 0 && sum[order[j - 1]] < sum[k]) { order[j] = order[j - 1]; --j; }
        order[j] = k;
    }
    double total = 0.0;
    for (int k = 0; k < DOWN_REASON_COUNT; ++k) total += sum[k];
    double peak = sum[order[0]] > 1.0 ? sum[order[0]] : 1.0;

    Rect chart = ui_rect_make(r.x + 46, r.y + 38, r.w - 96, r.h - 76);
    for (int g = 0; g <= 4; ++g) {
        float gy = chart.y + chart.h - chart.h * (float)g / 4.0f;
        ui_fill(ui, ui_rect_make(chart.x, gy, chart.w, 1), ui_alpha(UI_BORDER, 0.7f));
        ui_textf(ui, r.x + 8, gy - 7, FONT_SMALL, UI_TEXT_DIM, "%.0f", peak * g / 4.0);
        ui_textf(ui, chart.x + chart.w + 6, gy - 7, FONT_SMALL, UI_TEXT_DIM, "%d%%", 25 * g);
    }
    float bw = chart.w / DOWN_REASON_COUNT;
    double cum = 0.0;
    float px = 0, py = 0;
    for (int k = 0; k < DOWN_REASON_COUNT; ++k) {
        int reason = order[k];
        float bh = (float)(chart.h * sum[reason] / peak);
        float bx = chart.x + bw * (float)k + 8;
        ui_fill(ui, ui_rect_make(bx, chart.y + chart.h - bh, bw - 16, bh),
                reason == DOWN_MAINTENANCE ? UI_BLUE : reason == DOWN_FAULT || reason == DOWN_ESTOP ? UI_RED
                                                                                                    : UI_STEEL);
        ui_frame(ui, ui_rect_make(bx, chart.y + chart.h - bh, bw - 16, bh), UI_BORDER, 1.0f);
        ui_textf(ui, bx, chart.y + chart.h - bh - 16, FONT_MONO, UI_TEXT, "%.1f", sum[reason]);
        ui_text(ui, bx, chart.y + chart.h + 6, FONT_SMALL, UI_TEXT_DIM, oee_downtime_name((DowntimeReason)reason));
        cum += sum[reason];
        float cx = bx + (bw - 16) * 0.5f;
        float cy = chart.y + chart.h - (float)(total > 0.0 ? cum / total : 0.0) * chart.h;
        if (k > 0) ui_line(ui, px, py, cx, cy, 2.0f, UI_YELLOW);
        ui_circle(ui, cx, cy, 3.0f, UI_YELLOW);
        px = cx;
        py = cy;
    }
}

static void reliability_panel(Application *app, Rect r)
{
    UI *ui = &app->ui;
    const Simulation *s = &app->sim;
    ui_panel(ui, r, "RELIABILITY (SINCE RESET)");
    float y = r.y + 32;
    ui_text(ui, r.x + 10, y, FONT_SMALL, UI_TEXT_DIM, "STATION");
    ui_text_right(ui, r.x + 220, y, FONT_SMALL, UI_TEXT_DIM, "FAILURES");
    ui_text_right(ui, r.x + 296, y, FONT_SMALL, UI_TEXT_DIM, "MTBF");
    ui_text_right(ui, r.x + 360, y, FONT_SMALL, UI_TEXT_DIM, "MTTR");
    ui_text_right(ui, r.x + r.w - 10, y, FONT_SMALL, UI_TEXT_DIM, "SERVICE");
    y += 17;
    for (int i = 0; i < STATION_COUNT; ++i) {
        if (i == STATION_RAW_STORAGE) continue;
        OeeAccum a = oee_station_accum(s, i, false);
        float mtbf = oee_mtbf(s, i), mttr = oee_mttr(s, i);
        char name[24], b[24], t[24];
        snprintf(name, sizeof(name), "%.22s", sim_station_name((StationId)i));
        ui_text(ui, r.x + 10, y, FONT_SMALL, UI_TEXT, name);
        ui_textf(ui, r.x + 196, y, FONT_MONO, UI_TEXT, "%2d", s->twin.oee.failures[i]);
        /* Without a failure the MTBF is at least the run time so far. */
        if (mtbf < 0.0f) snprintf(b, sizeof(b), ">%.1fm", a.run / 60.0);
        else snprintf(b, sizeof(b), "%.1fm", mtbf / 60.0f);
        if (mttr < 0.0f) snprintf(t, sizeof(t), "-");
        else snprintf(t, sizeof(t), "%.0fs", mttr);
        ui_text_right(ui, r.x + 296, y, FONT_MONO, UI_TEXT, b);
        ui_text_right(ui, r.x + 360, y, FONT_MONO, UI_TEXT, t);
        char m[16];
        snprintf(m, sizeof(m), "%.0fs", a.down[DOWN_MAINTENANCE]);
        ui_text_right(ui, r.x + r.w - 10, y, FONT_MONO, UI_BLUE, m);
        y += 16;
    }
}

static void orders_panel(Application *app, Rect r)
{
    UI *ui = &app->ui;
    const Simulation *s = &app->sim;
    const Maintenance *m = &s->twin.maint;
    ui_panel(ui, r, "WORK ORDERS");
    ui_textf(ui, r.x + 130, r.y + 6, FONT_SMALL, UI_TEXT_DIM, "%d raised, dispatch %s", m->order_count,
             m->auto_dispatch ? "automatic" : "technician");
    float y = r.y + 32;
    ui_text(ui, r.x + 10, y, FONT_SMALL, UI_TEXT_DIM, "ORDER");
    ui_text(ui, r.x + 76, y, FONT_SMALL, UI_TEXT_DIM, "ASSET");
    ui_text(ui, r.x + 220, y, FONT_SMALL, UI_TEXT_DIM, "TYPE");
    ui_text(ui, r.x + 300, y, FONT_SMALL, UI_TEXT_DIM, "STATUS");
    ui_text_right(ui, r.x + r.w - 10, y, FONT_SMALL, UI_TEXT_DIM, "RAISED");
    y += 18;
    int shown = 0;
    for (int id = m->order_count; id >= 1 && shown < ORDER_ROWS_MAX; --id, ++shown) {
        const WorkOrder *o = maint_order(s, id);
        if (!o) break;
        Color sc = o->status == ORDER_DONE ? UI_GREEN : o->status == ORDER_IN_PROGRESS ? UI_BLUE : UI_AMBER;
        if (shown % 2 == 0) ui_fill(ui, ui_rect_make(r.x + 1, y - 2, r.w - 2, 18), ui_alpha(UI_PANEL_DARK, 0.6f));
        ui_textf(ui, r.x + 10, y, FONT_MONO, UI_TEXT, "WO-%04d", o->id);
        ui_text(ui, r.x + 76, y, FONT_SMALL, UI_TEXT, maint_asset_name(o->asset));
        ui_text(ui, r.x + 220, y, FONT_SMALL, o->kind == ORDER_BREAKDOWN ? UI_RED : UI_TEXT,
                o->kind == ORDER_BREAKDOWN ? "Breakdown" : "Planned");
        ui_text(ui, r.x + 300, y, FONT_BOLD, sc, maint_order_status_name(o->status));
        int t = (int)o->raised;
        ui_textf(ui, r.x + r.w - 52, y, FONT_MONO, UI_TEXT_DIM, "%02d:%02d", t / 60, t % 60);
        y += 18;
    }
    if (shown == 0) {
        ui_text(ui, r.x + 10, y, FONT_BODY, UI_GREEN, "No work orders: every asset RUL above the horizon");
        y += 20;
    }
    ui_text(ui, r.x + 10, r.y + r.h - 22, FONT_SMALL, UI_TEXT_DIM,
            "Orders open when the RUL falls below 4 min; service runs when the asset is idle.");
}

/* Vibration history with zone lines, the least-squares fit and its extrapolation. */
static void sparkline(UI *ui, Rect r, const AssetHealth *h, const IsoZones *z, double now)
{
    ui_fill(ui, r, UI_PANEL_DARK);
    ui_frame(ui, r, UI_BORDER, 1.0f);
    float vmax = z->cd * 1.15f;
    double t0 = now - TREND_PAST_S, t1 = now + TREND_FUTURE_S;
    float sx = r.w / (float)(t1 - t0);
#define SPARK_X(t) (r.x + (float)((t) - t0) * sx)
#define SPARK_Y(v) (r.y + r.h - 2 - (r.h - 4) * fminf(1.0f, fmaxf(0.0f, (float)(v) / vmax)))
    ui_fill(ui, ui_rect_make(SPARK_X(now), r.y + 1, 1, r.h - 2), ui_alpha(UI_BORDER, 0.9f));
    ui_fill(ui, ui_rect_make(r.x + 1, SPARK_Y(z->bc), r.w - 2, 1), ui_alpha(UI_AMBER, 0.8f));
    ui_fill(ui, ui_rect_make(r.x + 1, SPARK_Y(z->cd), r.w - 2, 1), ui_alpha(UI_RED, 0.9f));
    if (h->fit.valid && h->sample_count > 1) {
        int nfit = h->sample_count < MAINT_FIT_WINDOW ? h->sample_count : MAINT_FIT_WINDOW;
        int k0 = (h->sample_head - nfit + MAINT_HISTORY) % MAINT_HISTORY;
        double fa = h->sample_time[k0] > t0 ? h->sample_time[k0] : t0;
        double va = h->fit.intercept + h->fit.slope * fa, vb = h->fit.intercept + h->fit.slope * t1;
        ui_line(ui, SPARK_X(fa), SPARK_Y(va), SPARK_X(t1), SPARK_Y(vb), 1.0f, ui_alpha(UI_YELLOW, 0.75f));
    }
    float px = 0, py = 0;
    bool first = true;
    for (int i = 0; i < h->sample_count; ++i) {
        int k = (h->sample_head - h->sample_count + i + MAINT_HISTORY) % MAINT_HISTORY;
        if (h->sample_time[k] < t0) continue;
        float x = SPARK_X(h->sample_time[k]), y = SPARK_Y(h->samples[k]);
        if (!first) ui_line(ui, px, py, x, y, 1.5f, UI_TEXT);
        px = x;
        py = y;
        first = false;
    }
#undef SPARK_X
#undef SPARK_Y
}

static void assets_panel(Application *app, Rect r)
{
    UI *ui = &app->ui;
    const Simulation *s = &app->sim;
    const Maintenance *m = &s->twin.maint;
    ui_panel(ui, r, "CONDITION MONITORING AND REMAINING USEFUL LIFE");
    ui_text(ui, r.x + 360, r.y + 6, FONT_SMALL, UI_TEXT_DIM,
            "vibration RMS, last 3 min and fitted trend +1 min; amber zone B/C, red zone C/D (ISO 10816-1)");
    float y = r.y + 32;
    const float c_wear = r.x + 190, c_vib = r.x + 340, c_temp = r.x + 440, c_spark = r.x + 520;
    float spark_w = r.w - (c_spark - r.x) - 200;
    float c_rul = c_spark + spark_w + 16;
    ui_text(ui, r.x + 30, y, FONT_SMALL, UI_TEXT_DIM, "ASSET");
    ui_text(ui, c_wear, y, FONT_SMALL, UI_TEXT_DIM, "WEAR");
    ui_text(ui, c_vib, y, FONT_SMALL, UI_TEXT_DIM, "VIBRATION");
    ui_text(ui, c_temp, y, FONT_SMALL, UI_TEXT_DIM, "BEARING");
    ui_text(ui, c_spark, y, FONT_SMALL, UI_TEXT_DIM, "TREND");
    ui_text(ui, c_rul, y, FONT_SMALL, UI_TEXT_DIM, "RUL");
    y += 18;
    float row_h = (r.y + r.h - 6 - y) / (float)ASSET_COUNT;
    for (int a = 0; a < ASSET_COUNT; ++a) {
        const AssetHealth *h = &m->asset[a];
        const IsoZones *z = maint_asset_zones((AssetId)a);
        VibrationZone zone = maint_zone(z, h->vibration);
        float cy = y + row_h * 0.5f - 8;
        Color lamp = h->mode == ASSET_BROKEN ? UI_RED : h->mode == ASSET_IN_MAINTENANCE ? UI_BLUE : zone_color(zone);
        ui_lamp(ui, r.x + 16, cy + 8, lamp);
        ui_text(ui, r.x + 30, cy, FONT_BODY, UI_TEXT, maint_asset_name((AssetId)a));
        ui_bar(ui, ui_rect_make(c_wear, cy + 3, 90, 11), h->wear, h->wear > 0.8f ? UI_RED : h->wear > 0.6f ? UI_AMBER : UI_STEEL);
        ui_textf(ui, c_wear + 96, cy, FONT_MONO, UI_TEXT, "%.2f", h->wear);
        ui_textf(ui, c_vib, cy, FONT_MONO, zone_color(zone), "%.2f mm/s %s", h->vibration, maint_zone_name(zone));
        ui_textf(ui, c_temp, cy, FONT_MONO, UI_TEXT, "%.1f C", h->temperature);
        sparkline(ui, ui_rect_make(c_spark, y + 2, spark_w, row_h - 4), h, z, s->time);
        char rul[40];
        if (h->mode == ASSET_IN_MAINTENANCE) snprintf(rul, sizeof(rul), "SERVICE %.0f s", h->mode_timer);
        else if (h->mode == ASSET_BROKEN) snprintf(rul, sizeof(rul), "REPAIR %.0f s", h->mode_timer);
        else if (h->rul >= MAINT_RUL_INFINITE) snprintf(rul, sizeof(rul), h->fit.valid ? "no rising trend" : "learning trend");
        else if (h->rul > 3600.0f) snprintf(rul, sizeof(rul), "%.1f h", h->rul / 3600.0f);
        else snprintf(rul, sizeof(rul), "%.1f min", h->rul / 60.0f);
        Color rc = h->mode != ASSET_RUNNING ? UI_BLUE : h->rul < 240.0f ? UI_RED : h->rul < 900.0f ? UI_AMBER : UI_TEXT;
        ui_text(ui, c_rul, cy, FONT_BOLD, rc, rul);
        y += row_h;
    }
}

void dashboard_page_oee(Application *app, Rect area)
{
    float x = area.x, y = area.y, w = area.w;
    line_panel(app, ui_rect_make(x, y, LINE_PANEL_W, ROW1_H));
    station_panel(app, ui_rect_make(x + LINE_PANEL_W + GAP, y, w - LINE_PANEL_W - GAP, ROW1_H));
    y += ROW1_H + GAP;
    pareto_panel(app, ui_rect_make(x, y, PARETO_W, ROW2_H));
    reliability_panel(app, ui_rect_make(x + PARETO_W + GAP, y, RELIABILITY_W, ROW2_H));
    float ox = x + PARETO_W + RELIABILITY_W + 2 * GAP;
    orders_panel(app, ui_rect_make(ox, y, area.x + w - ox, ROW2_H));
    y += ROW2_H + GAP;
    assets_panel(app, ui_rect_make(x, y, w, area.y + area.h - y));
}
