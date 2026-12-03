/*
 * ui_energy.c - dashboard page "ENERGY" (feature 7): live power by asset,
 * ten-minute power trend, energy totals, kWh per part, rolling 15-minute
 * peak demand, CO2 and cost, the energy-saving mode and the floor traffic
 * heat map in a live 3D view with its legend.
 */
#include <math.h>
#include <stdio.h>

#include "application.h"

#define KPI_H 74.0f
#define GAP 10.0f
#define ROW_H 21.0f
#define NAME_W 118.0f
#define VALUE_W 132.0f
#define LEGEND_STEPS 48
#define TREND_MIN_SCALE_W 5000.0f /* chart top never below 5 kW */
#define BAR_MIN_SCALE_W 1000.0f
#define W_PER_KW 1000.0f

static void kpi(UI *ui, Rect r, const char *label, const char *value, const char *unit, Color c)
{
    ui_fill(ui, r, UI_PANEL);
    ui_frame(ui, r, UI_BORDER, 1.0f);
    ui_text(ui, r.x + 12, r.y + 9, FONT_SMALL, UI_TEXT_DIM, label);
    float vw = ui_text(ui, r.x + 12, r.y + 28, FONT_LARGE, c, value);
    if (unit) ui_text(ui, r.x + 18 + vw, r.y + 44, FONT_SMALL, UI_TEXT_DIM, unit);
}

static void kpi_row(Application *app, Rect area)
{
    const EnergyMeter *m = &app->sim.energy;
    char v[8][32];
    snprintf(v[0], 32, "%.1f", m->total_w / W_PER_KW);
    snprintf(v[1], 32, "%.2f", energy_total_kwh(m));
    snprintf(v[2], 32, "%.3f", energy_kwh_per_part(m, app->sim.counters.completed));
    snprintf(v[3], 32, "%.1f", m->demand_w / W_PER_KW);
    snprintf(v[4], 32, "%.1f", m->peak_demand_w / W_PER_KW);
    snprintf(v[5], 32, "%.2f", energy_co2_kg(m));
    snprintf(v[6], 32, "%.2f", energy_cost_eur(m));
    snprintf(v[7], 32, "%.2f", energy_saved_kwh(m));
    static const char *labels[8] = {"POWER NOW", "ENERGY USED", "ENERGY PER GOOD PART", "DEMAND (15 MIN)",
                                    "PEAK DEMAND (15 MIN)", "CO2 EMITTED", "ENERGY COST", "SAVED BY STANDBY"};
    static const char *units[8] = {"kW", "kWh", "kWh/part", "kW", "kW", "kg", "EUR", "kWh"};
    Color colors[8] = {UI_YELLOW, UI_TEXT, UI_TEXT, UI_TEXT, UI_AMBER, UI_TEXT, UI_TEXT, UI_GREEN};
    float tw = (area.w - 7 * GAP) / 8.0f;
    for (int i = 0; i < 8; ++i)
        kpi(&app->ui, ui_rect_make(area.x + (tw + GAP) * (float)i, area.y, tw, KPI_H), labels[i], v[i], units[i],
            colors[i]);
}

static void asset_bars(Application *app, Rect p)
{
    UI *ui = &app->ui;
    const EnergyMeter *m = &app->sim.energy;
    ui_panel(ui, p, "POWER BY ASSET");
    float scale = BAR_MIN_SCALE_W;
    for (int i = 0; i < m->asset_count; ++i) scale = fmaxf(scale, m->asset[i].display_w);
    float x = p.x + 12, y = p.y + 34, w = p.w - 24;
    ui_text(ui, x, y, FONT_SMALL, UI_TEXT_DIM, "ASSET");
    ui_text_right(ui, x + w - 64, y, FONT_SMALL, UI_TEXT_DIM, "kW");
    ui_text_right(ui, x + w, y, FONT_SMALL, UI_TEXT_DIM, "kWh");
    y += 20;
    float bar_w = w - NAME_W - VALUE_W;
    for (int i = 0; i < m->asset_count && y + ROW_H <= p.y + p.h - 26; ++i) {
        const EnergyAsset *a = &m->asset[i];
        ui_text(ui, x, y + 2, FONT_SMALL, UI_TEXT, a->name);
        ui_bar(ui, ui_rect_make(x + NAME_W, y + 3, bar_w, 12), a->display_w / scale, a->standby ? UI_BLUE : UI_AMBER);
        if (a->standby) ui_text(ui, x + NAME_W + bar_w + 6, y + 2, FONT_SMALL, UI_BLUE, "STBY");
        char buf[32];
        snprintf(buf, sizeof(buf), "%.2f", a->display_w / W_PER_KW);
        ui_text_right(ui, x + w - 64, y + 2, FONT_MONO, UI_TEXT, buf);
        snprintf(buf, sizeof(buf), "%.3f", a->energy_j / 3.6e6);
        ui_text_right(ui, x + w, y + 2, FONT_MONO, UI_TEXT_DIM, buf);
        y += ROW_H;
    }
    ui_textf(ui, x, p.y + p.h - 22, FONT_SMALL, UI_TEXT_DIM, "Bar scale %.1f kW   blue: standby", scale / W_PER_KW);
}

static void trend_chart(Application *app, Rect p)
{
    UI *ui = &app->ui;
    const EnergyMeter *m = &app->sim.energy;
    ui_panel(ui, p, "POWER TREND (LAST 10 MIN)");
    Rect c = ui_rect_make(p.x + 46, p.y + 36, p.w - 60, p.h - 70);
    float top = TREND_MIN_SCALE_W;
    for (int i = 0; i < m->trend_count; ++i) top = fmaxf(top, energy_trend_sample(m, i, true));
    top = ceilf(top / (5.0f * W_PER_KW)) * 5.0f * W_PER_KW;
    for (int g = 0; g <= 4; ++g) {
        float gy = c.y + c.h - c.h * (float)g / 4.0f;
        ui_fill(ui, ui_rect_make(c.x, gy, c.w, 1), ui_alpha(UI_BORDER, 0.7f));
        ui_textf(ui, p.x + 8, gy - 7, FONT_SMALL, UI_TEXT_DIM, "%.0f", top * (float)g / 4.0f / W_PER_KW);
    }
    float dx = c.w / (float)(ENERGY_TREND_SAMPLES - 1);
    for (int pass = 0; pass < 2; ++pass) {
        bool baseline = pass == 0;
        if (baseline && !m->saving_mode) continue;
        Color col = baseline ? ui_alpha(UI_TEXT_DIM, 0.8f) : UI_YELLOW;
        for (int i = 0; i + 1 < m->trend_count; ++i) {
            float x0 = c.x + c.w - dx * (float)i, x1 = x0 - dx;
            float y0 = c.y + c.h - c.h * energy_trend_sample(m, i, baseline) / top;
            float y1 = c.y + c.h - c.h * energy_trend_sample(m, i + 1, baseline) / top;
            ui_line(ui, x0, y0, x1, y1, baseline ? 1.0f : 1.6f, col);
        }
    }
    float ly = c.y + c.h + 8;
    ui_text(ui, c.x, ly, FONT_SMALL, UI_TEXT_DIM, "-10 min");
    ui_text_right(ui, c.x + c.w, ly, FONT_SMALL, UI_TEXT_DIM, "now");
    float lx = c.x + 80;
    ui_fill(ui, ui_rect_make(lx, ly + 6, 16, 2), UI_YELLOW);
    lx += 22 + ui_text(ui, lx + 22, ly, FONT_SMALL, UI_TEXT, "total kW") + 18;
    if (m->saving_mode) {
        ui_fill(ui, ui_rect_make(lx, ly + 6, 16, 1), UI_TEXT_DIM);
        ui_text(ui, lx + 22, ly, FONT_SMALL, UI_TEXT, "without energy saving");
    }
}

static void saving_panel(Application *app, Rect p)
{
    UI *ui = &app->ui;
    EnergyMeter *m = &app->sim.energy;
    ui_panel(ui, p, "ENERGY-SAVING MODE");
    float x = p.x + 12, y = p.y + 36, w = p.w - 24;
    ui_toggle(ui, ui_rect_make(x, y, 200, 20), "Energy-saving mode", &m->saving_mode);
    y += 26;
    ui_textf(ui, x, y, FONT_SMALL, UI_TEXT_DIM, "Machines idle for more than %.0f s drop to standby power.",
             (double)ENERGY_STANDBY_DELAY_S);
    y += 16;
    ui_text(ui, x, y, FONT_SMALL, UI_TEXT_DIM, "Production is not affected; only power changes.");
    y += 24;
    int standby = 0;
    for (int i = 0; i < m->asset_count; ++i) standby += m->asset[i].standby;
    float saving_w = m->baseline_w - m->total_w;
    char buf[64];
    snprintf(buf, sizeof(buf), "%.2f kW (%.0f%%)", saving_w / W_PER_KW,
             m->baseline_w > 0.0f ? 100.0f * saving_w / m->baseline_w : 0.0f);
    ui_text(ui, x, y, FONT_BODY, UI_TEXT, "Saving now");
    ui_text_right(ui, x + w, y, FONT_BOLD, UI_GREEN, buf);
    y += 20;
    snprintf(buf, sizeof(buf), "%.3f kWh  %.2f EUR", energy_saved_kwh(m),
             energy_saved_kwh(m) * ENERGY_TARIFF_EUR_PER_KWH);
    ui_text(ui, x, y, FONT_BODY, UI_TEXT, "Saved since reset");
    ui_text_right(ui, x + w, y, FONT_BOLD, UI_GREEN, buf);
    y += 20;
    snprintf(buf, sizeof(buf), "%d", standby);
    ui_text(ui, x, y, FONT_BODY, UI_TEXT, "Assets in standby");
    ui_text_right(ui, x + w, y, FONT_BOLD, UI_TEXT, buf);
    y += 24;
    ui_textf(ui, x, y, FONT_SMALL, UI_TEXT_DIM, "Grid %.2f kg CO2/kWh, tariff %.2f EUR/kWh, meter time %02d:%02d",
             ENERGY_GRID_KG_CO2_PER_KWH, ENERGY_TARIFF_EUR_PER_KWH, (int)m->time / 60, (int)m->time % 60);
}

static void heatmap_panel(Application *app, Rect p)
{
    UI *ui = &app->ui;
    ui_capture(ui, ui_rect_make(p.x, p.y, p.w, 26));
    ui_fill(ui, ui_rect_make(p.x, p.y, p.w, 26), UI_PANEL_DARK);
    ui_frame(ui, p, UI_BORDER, 1.0f);
    ui_text(ui, p.x + 10, p.y + 5, FONT_BOLD, UI_YELLOW, "FLOOR TRAFFIC HEAT MAP");
    ui_toggle(ui, ui_rect_make(p.x + p.w - 110, p.y + 3, 100, 20), "Heat map", &app->show_heatmap);

    /* Legend strip at the bottom; the live 3D view fills the rest. */
    const float legend_h = 46;
    Rect lg = ui_rect_make(p.x + 1, p.y + p.h - legend_h, p.w - 2, legend_h - 1);
    ui_capture(ui, lg);
    ui_fill(ui, lg, UI_PANEL_DARK);
    ui_fill(ui, ui_rect_make(lg.x, lg.y, lg.w, 1), UI_BORDER);
    app->view_rect = ui_rect_make(p.x + 1, p.y + 26, p.w - 2, p.h - 27 - legend_h);

    float bx = lg.x + 12, bw = fminf(260.0f, lg.w * 0.45f), by = lg.y + 8;
    for (int i = 0; i < LEGEND_STEPS; ++i) {
        float t = ((float)i + 0.5f) / LEGEND_STEPS, rgb[3];
        heatmap_ramp_color(t, rgb);
        ui_fill(ui, ui_rect_make(bx + bw * (float)i / LEGEND_STEPS, by, bw / LEGEND_STEPS + 0.5f, 12),
                ui_rgba(rgb[0], rgb[1], rgb[2], 1.0f));
    }
    ui_frame(ui, ui_rect_make(bx, by, bw, 12), UI_BORDER, 1.0f);
    float top = app->heatmap_gl.normaliser;
    ui_text(ui, bx, by + 15, FONT_SMALL, UI_TEXT_DIM, "0");
    ui_textf(ui, bx + bw * 0.25f - 8, by + 15, FONT_SMALL, UI_TEXT_DIM, "%.0f", top / 16.0f); /* t = 1/4: v = t^2 */
    char hi[32];
    snprintf(hi, sizeof(hi), "%.0f s", top);
    ui_text_right(ui, bx + bw, by + 15, FONT_SMALL, UI_TEXT_DIM, hi);
    ui_textf(ui, bx + bw + 16, by - 1, FONT_SMALL, UI_TEXT, "Presence (s), square-root scale, %.0f s half-life",
             (double)HEATMAP_HALF_LIFE_S);
    ui_text(ui, bx + bw + 16, by + 15, FONT_SMALL, UI_TEXT_DIM, "Products, robot tools, workers; 0.5 m cells");
}

void dashboard_page_energy(Application *app, Rect area)
{
    kpi_row(app, area);
    float top = area.y + KPI_H + GAP;
    float h = area.y + area.h - top;
    float col_a = fminf(480.0f, area.w * 0.33f);
    float col_b = fminf(470.0f, area.w * 0.32f);
    float col_c = area.w - col_a - col_b - 2 * GAP;
    asset_bars(app, ui_rect_make(area.x, top, col_a, h));
    float trend_h = h * 0.56f;
    trend_chart(app, ui_rect_make(area.x + col_a + GAP, top, col_b, trend_h));
    saving_panel(app, ui_rect_make(area.x + col_a + GAP, top + trend_h + GAP, col_b, h - trend_h - GAP));
    heatmap_panel(app, ui_rect_make(area.x + col_a + col_b + 2 * GAP, top, col_c, h));
}
