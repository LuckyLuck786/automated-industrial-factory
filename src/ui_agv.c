/*
 * ui_agv.c - AGV fleet panel (Production and Overview screens, zone "AGV Fleet").
 */
#include "ui_agv.h"

#include <math.h>
#include <stdio.h>

#define ROW_HEIGHT 58.0f
#define ROW_TEXT 36.0f
#define PAD 12.0f
#define BAR_TEXT_W 70.0f

static Color state_colour(AgvState st)
{
    switch (st) {
    case AGV_ST_DRIVING: case AGV_ST_PIVOT: case AGV_ST_LIFT: case AGV_ST_LOWER: return UI_GREEN;
    case AGV_ST_SLOW: case AGV_ST_WAIT_TRAFFIC: case AGV_ST_WAIT_LOAD: return UI_AMBER;
    case AGV_ST_STOPPED: return UI_RED;
    case AGV_ST_CHARGING: return UI_STEEL;
    default: return UI_BLUE;
    }
}

static Color battery_colour(float b)
{
    return b >= 0.5f ? UI_GREEN : (b >= AGV_BATTERY_LOW ? UI_AMBER : UI_RED);
}

void ui_agv_panel(UI *ui, Rect r, const AgvFleet *f)
{
    ui_panel(ui, r, "AGV Fleet");
    float x = r.x + PAD, w = r.w - 2.0f * PAD, y = r.y + 34.0f;
    if (!f->active) {
        ui_text(ui, x, y, FONT_BODY, UI_TEXT_DIM, "No AGV roadmap in the layout");
        return;
    }
    char buf[64];
    for (int i = 0; i < AGV_COUNT; ++i) {
        const Agv *a = &f->agv[i];
        Color sc = state_colour(a->state);
        ui_lamp(ui, x + 4, y + 8, sc);
        ui_textf(ui, x + 16, y, FONT_BOLD, UI_TEXT, "AGV%02d", i + 1);
        ui_text_right(ui, x + w, y, FONT_SMALL, UI_TEXT_DIM,
                      a->task == AGV_TASK_NONE ? (a->charging ? "On dock" : "No task") : agv_task_name(a->task));
        y += 18.0f;
        ui_text(ui, x + 16, y, FONT_SMALL, sc, agv_state_name(a->state));
        snprintf(buf, sizeof(buf), "%.2f m/s", fabsf(a->speed));
        ui_text_right(ui, x + w, y, FONT_SMALL, UI_TEXT, buf);
        y += 18.0f;
        ui_bar(ui, ui_rect_make(x + 16, y + 2, w - BAR_TEXT_W, 10), a->battery, battery_colour(a->battery));
        snprintf(buf, sizeof(buf), "%.0f %%", a->battery * 100.0f);
        ui_text_right(ui, x + w, y - 2, FONT_SMALL, battery_colour(a->battery), buf);
        y += ROW_HEIGHT - ROW_TEXT;
    }
    snprintf(buf, sizeof(buf), "Pallets %d   Raw bins %d   Queue %d", f->pallets_delivered, f->raw_delivered,
             f->raw_pending);
    ui_text(ui, x, y, FONT_SMALL, UI_TEXT_DIM, buf);
}
