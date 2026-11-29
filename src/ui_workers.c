/*
 * ui_workers.c - robot safety state (Robot Lab) and the workers panel (Overview).
 */
#include "ui_workers.h"

#include <math.h>
#include <stdio.h>

#define RING_SEGMENTS 48
#define RING_HEIGHT 0.03f
#define ROW_HEIGHT 19.0f

static Color safety_color(SafetyState st)
{
    return st == SAFETY_STOP ? UI_RED : st == SAFETY_REDUCED ? UI_AMBER : UI_GREEN;
}

float ui_workers_robot_safety(Application *app, int robot, float x, float y, float w)
{
    UI *ui = &app->ui;
    const Workers *ws = &app->sim.workers;
    SafetyState st = workers_safety_state(ws, robot);
    char text[96];
    if (st == SAFETY_STOP)
        snprintf(text, sizeof(text), "PROTECTIVE STOP");
    else if (st == SAFETY_REDUCED)
        snprintf(text, sizeof(text), "SAFE SPEED %.0f percent, person at %.1f m", SAFETY_REDUCED_SCALE * 100.0f,
                 ws->separation[robot]);
    else
        snprintf(text, sizeof(text), "FULL SPEED");
    ui_text(ui, x, y, FONT_BOLD, UI_TEXT_DIM, "SAFETY (SPEED AND SEPARATION MONITORING)");
    y += 20;
    ui_lamp(ui, x + 5, y + 8, safety_color(st));
    ui_text(ui, x + 16, y, FONT_BODY, safety_color(st), text);
    y += ROW_HEIGHT + 2;
    ui_text(ui, x, y, FONT_BODY, UI_TEXT_DIM, "Speed scale");
    ui_textf(ui, x + 120, y, FONT_MONO, UI_TEXT, "%5.0f %%", workers_speed_scale(ws, robot) * 100.0f);
    ui_bar(ui, ui_rect_make(x + 200, y + 4, w - 200, 8), workers_speed_scale(ws, robot), safety_color(st));
    y += ROW_HEIGHT;
    ui_text(ui, x, y, FONT_BODY, UI_TEXT_DIM, "Nearest person");
    if (ws->count > 0) ui_textf(ui, x + 120, y, FONT_MONO, UI_TEXT, "%5.1f m", ws->separation[robot]);
    ui_text_right(ui, x + w, y, FONT_SMALL, UI_TEXT_DIM, "stop < 1.5 m, 30 percent < 3.0 m");
    y += ROW_HEIGHT;
    ui_text(ui, x, y, FONT_BODY, UI_TEXT_DIM, "Gate light curtain");
    ui_text(ui, x + 120, y, FONT_MONO, ws->curtain_blocked[robot] ? UI_RED : UI_GREEN,
            ws->curtain_blocked[robot] ? "INTERRUPTED" : "CLEAR");
    ui_textf(ui, x + w - 70, y, FONT_SMALL, UI_TEXT_DIM, "%d trips", ws->curtain_trips[robot]);
    return y + ROW_HEIGHT + 6;
}

void ui_workers_lab_overlay(Application *app, int robot)
{
    const Workers *ws = &app->sim.workers;
    if (ws->count == 0) return;
    Vec3 b = app->sim.robots[robot].base_position;
    const float radius[2] = {SAFETY_STOP_DISTANCE, SAFETY_REDUCED_DISTANCE};
    const Vec4 color[2] = {vec4(1.0f, 0.25f, 0.2f, 0.9f), vec4(1.0f, 0.7f, 0.1f, 0.9f)};
    for (int k = 0; k < 2; ++k) {
        Vec3 pts[RING_SEGMENTS + 1];
        for (int i = 0; i <= RING_SEGMENTS; ++i) {
            float a = 2.0f * MATH_PI * (float)i / (float)RING_SEGMENTS;
            pts[i] = vec3(b.x + radius[k] * cosf(a), RING_HEIGHT, b.z + radius[k] * sinf(a));
        }
        renderer_polyline(&app->renderer, pts, RING_SEGMENTS + 1, color[k], false);
    }
    for (int i = 0; i < ws->count; ++i) {
        Vec3 p = ws->w[i].position;
        float d = sqrtf((p.x - b.x) * (p.x - b.x) + (p.z - b.z) * (p.z - b.z));
        if (d < SAFETY_REDUCED_DISTANCE + 1.0f)
            renderer_line(&app->renderer, vec3(b.x, RING_HEIGHT, b.z), vec3(p.x, RING_HEIGHT, p.z),
                          d < SAFETY_STOP_DISTANCE ? color[0] : color[1], false);
    }
}

void ui_workers_panel(Application *app, Rect r)
{
    UI *ui = &app->ui;
    const Workers *ws = &app->sim.workers;
    const WorkerLayout *L = &app->sim.layout.workers;
    ui_panel(ui, r, "PEOPLE ON THE FLOOR");
    float x = r.x + 12, y = r.y + 32;
    for (int i = 0; i < ws->count; ++i) {
        const Worker *w = &ws->w[i];
        ui_text(ui, x, y, FONT_BOLD, UI_TEXT, L->routes[i].role);
        ui_text_right(ui, r.x + r.w - 12, y, FONT_SMALL, UI_TEXT_DIM, workers_location(ws, L, i));
        y += 16;
        ui_text(ui, x, y, FONT_SMALL, w->state == WORKER_WAIT_ACCESS ? UI_AMBER : UI_TEXT_DIM, w->task);
        y += 18;
    }
    for (int c = 0; c < WORKER_CELLS; ++c) {
        SafetyState st = workers_safety_state(ws, c);
        ui_lamp(ui, x + 5, y + 8, safety_color(st));
        ui_textf(ui, x + 16, y, FONT_SMALL, UI_TEXT, "Robot %02d", c + 1);
        ui_text_right(ui, r.x + r.w - 12, y, FONT_SMALL, safety_color(st),
                      st == SAFETY_STOP ? "PROTECTIVE STOP" : st == SAFETY_REDUCED ? "SAFE SPEED 30 percent" : "FULL SPEED");
        y += 18;
    }
}
