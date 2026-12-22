/*
 * application.c - window, main loop, global controls and the overview,
 * production-line and cinematic screens.
 *
 * The simulation advances in fixed SIM_DT steps from an accumulator, so its
 * behaviour does not depend on the frame rate; rendering interpolates
 * nothing and simply shows the latest state.
 */
#if !defined(_WIN32) && !defined(_POSIX_C_SOURCE)
#define _POSIX_C_SOURCE 200809L /* popen and mkdir under strict C11 */
#endif
#include "application.h"

#include <glad/gl.h>
#include <GLFW/glfw3.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#ifdef _WIN32
#include <direct.h>
#define make_dir(path) _mkdir(path)
#else
#include <sys/stat.h>
#define make_dir(path) mkdir(path, 0755)
#endif

#include "stb_image_write.h"
#include "transformations.h"
#include "ui_agv.h"
#include "ui_workers.h"
#include "ui_asrs.h"
#include "ui_welding.h"
#include "ui_overhead.h"

#define TOP_BAR 46.0f
#define STATUS_BAR 26.0f
#define MAX_SIM_STEPS_PER_FRAME 64

static const char *SCREEN_NAMES[SCREEN_COUNT] = {"1 Overview", "2 Robot Lab", "3 Production", "4 Dashboard",
                                                 "5 Cinematic", "6 Algorithms"};

/* ------------------------------------------------------------------ */
/* Cinematic shot list (offsets relative to each zone's anchor)         */
/* ------------------------------------------------------------------ */

typedef struct {
    const char *title;
    const char *caption;
    int zone; /* -1 = whole building */
    Vec3 eye_from, eye_to, look_offset;
} Shot;

static const Shot SHOTS[] = {
    {"Complete factory", "Ten production zones connected by 40 m of conveyors", -1,
     {38, 30, 30}, {-30, 26, 34}, {0, 0, 0}},
    {"Raw material storage", "Raw castings leave the pallet racks on infeed conveyor C1", STATION_RAW_STORAGE,
     {8.5f, 3.2f, 6.0f}, {5.0f, 2.4f, 8.5f}, {2.0f, -2.5f, 0}},
    {"Robotic pickup", "Robot 01 grips a casting with its two-jaw box gripper", STATION_ROBOT01,
     {-2.4f, 1.4f, 3.2f}, {1.8f, 1.6f, 3.4f}, {0, -0.4f, 0}},
    {"CNC machining", "The spindle plunges at 8000 rpm behind the closed door", STATION_CNC,
     {-1.6f, 0.6f, 3.2f}, {1.4f, 0.5f, 3.0f}, {0, -0.3f, -0.6f}},
    {"Robotic assembly", "Robot 02 fits a coloured cap from the feeder magazine", STATION_ROBOT02,
     {2.6f, 1.5f, 2.8f}, {-2.2f, 1.7f, 3.0f}, {0, -0.4f, 0}},
    {"Quality inspection", "Camera and scan light check every part for surface defects", STATION_INSPECTION,
     {2.2f, 0.6f, 2.0f}, {-1.4f, 0.5f, 2.2f}, {0, -0.7f, 0}},
    {"Automated sorting", "Failed parts are pushed down the chute into the reject bin", STATION_SORTER,
     {2.0f, 1.2f, 2.6f}, {-1.6f, 1.4f, 2.4f}, {0, -0.5f, -0.6f}},
    {"Packaging", "A carton is erected around each part and sealed with tape", STATION_PACKAGING,
     {2.6f, 0.9f, 1.8f}, {2.2f, 1.1f, -2.0f}, {0, -0.6f, 0}},
    {"Finished goods", "The gantry palletises cartons for the finished goods store", STATION_PALLETIZER,
     {-2.5f, 2.2f, -3.0f}, {3.5f, 2.8f, -3.5f}, {0, -0.8f, 0}},
};
#define SHOT_COUNT ((int)(sizeof(SHOTS) / sizeof(SHOTS[0])))
#define SHOT_SECONDS 7.0f

/* ------------------------------------------------------------------ */
/* Helpers                                                              */
/* ------------------------------------------------------------------ */

static int bit_count(unsigned v)
{
    int n = 0;
    for (; v; v &= v - 1) ++n;
    return n;
}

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

static Color run_color(SimRunState s)
{
    switch (s) {
    case SIM_RUNNING: return UI_GREEN;
    case SIM_PAUSED: return UI_AMBER;
    case SIM_ESTOP: return UI_RED;
    default: return UI_BLUE;
    }
}

static OrbitPose overview_pose(const Application *app)
{
    OrbitPose p;
    Vec3 c = aabb_center(app->scene.building);
    p.target = vec3(c.x, 0.0f, c.z);
    p.yaw = DEG2RAD(35.0f);
    p.pitch = DEG2RAD(35.264f);
    p.distance = 58.0f;
    return p;
}

static OrbitPose robot_pose(const Application *app, int r)
{
    OrbitPose p;
    Vec3 b = app->sim.robots[r].base_position;
    p.target = vec3(b.x, 1.1f, b.z - 0.4f);
    p.yaw = DEG2RAD(28.0f);
    p.pitch = DEG2RAD(31.0f); /* high enough to look over the 1.9 m cell fence */
    p.distance = 5.4f;
    return p;
}

void app_set_screen(Application *app, Screen s)
{
    if (app->screen == SCREEN_ROBOT_LAB && s != SCREEN_ROBOT_LAB && app->lab_manual) {
        /* leaving manual mode restores the automatic pose */
        app->sim.robots[app->lab_robot] = app->lab_saved_robot;
        app->lab_manual = false;
    }
    app->screen = s;
    switch (s) {
    case SCREEN_OVERVIEW: camera_fly_to(&app->camera, overview_pose(app), 1.4f); break;
    case SCREEN_ROBOT_LAB: camera_fly_to(&app->camera, robot_pose(app, app->lab_robot), 1.4f); break;
    case SCREEN_PRODUCTION:
        if (app->prod_zone >= 0) camera_fly_to(&app->camera, app->scene.zones[app->prod_zone].view, 1.4f);
        break;
    case SCREEN_DASHBOARD: camera_fly_to(&app->camera, overview_pose(app), 0.8f); break;
    case SCREEN_CINEMATIC:
        app->shot = 0;
        app->shot_time = 0.0f;
        break;
    case SCREEN_ALGORITHMS: break;
    default: break;
    }
}

/* ------------------------------------------------------------------ */
/* Shared bars and controls                                             */
/* ------------------------------------------------------------------ */

void app_draw_sim_controls(Application *app, float x, float y, float w)
{
    UI *ui = &app->ui;
    Simulation *s = &app->sim;
    float bw = (w - 8) / 3.0f;
    bool running = s->run == SIM_RUNNING;
    if (ui_button(ui, ui_rect_make(x, y, bw, 28), s->run == SIM_READY ? "START" : running ? "PAUSE" : "RESUME",
                  s->run == SIM_ESTOP ? BUTTON_DISABLED : BUTTON_PRIMARY) && s->run != SIM_ESTOP)
        sim_command(s, SIM_CMD_TOGGLE);
    if (ui_button(ui, ui_rect_make(x + bw + 4, y, bw, 28), "RESET", BUTTON_NORMAL)) sim_command(s, SIM_CMD_RESET);
    if (s->run == SIM_ESTOP) {
        if (ui_button(ui, ui_rect_make(x + 2 * (bw + 4), y, bw, 28), "RELEASE", BUTTON_SELECTED))
            sim_command(s, SIM_CMD_ESTOP_RELEASE);
    } else if (ui_button(ui, ui_rect_make(x + 2 * (bw + 4), y, bw, 28), "E-STOP", BUTTON_DANGER)) {
        sim_command(s, SIM_CMD_ESTOP);
    }
}

static void draw_top_bar(Application *app)
{
    UI *ui = &app->ui;
    Simulation *s = &app->sim;
    Rect bar = ui_rect_make(0, 0, ui->width, TOP_BAR);
    ui_capture(ui, bar);
    ui_fill(ui, bar, UI_PANEL_DARK);
    ui_fill(ui, ui_rect_make(0, TOP_BAR - 1, ui->width, 1), UI_BORDER);
    ui_text(ui, 14, 7, FONT_TITLE, UI_TEXT, "AUTOMATED INDUSTRIAL FACTORY");
    ui_text(ui, 14, 27, FONT_SMALL, UI_TEXT_DIM, "Robotic manufacturing, inspection, sorting and packaging");

    /* Tabs share the space between the title and the run-state controls. */
    float x = 300.0f;
    x = 318.0f;
    float tab_w = (ui->width - x - 400.0f) / (float)SCREEN_COUNT - 4.0f;
    if (tab_w > 150.0f) tab_w = 150.0f;
    for (int i = 0; i < SCREEN_COUNT; ++i) {
        if (ui_button(ui, ui_rect_make(x, 8, tab_w, 30), SCREEN_NAMES[i],
                      app->screen == (Screen)i ? BUTTON_SELECTED : BUTTON_NORMAL))
            app_set_screen(app, (Screen)i);
        x += tab_w + 4;
    }

    float right = ui->width - 14;
    const float scales[3] = {1.0f, 2.0f, 4.0f};
    const char *labels[3] = {"1x", "2x", "4x"};
    for (int i = 2; i >= 0; --i) {
        right -= 36;
        if (ui_button(ui, ui_rect_make(right, 9, 34, 28), labels[i],
                      app->time_scale == scales[i] ? BUTTON_SELECTED : BUTTON_NORMAL))
            app->time_scale = scales[i];
    }
    int secs = (int)s->time;
    char tbuf[32];
    snprintf(tbuf, sizeof(tbuf), "T+ %02d:%02d:%02d", secs / 3600, (secs / 60) % 60, secs % 60);
    right -= 12;
    ui_text_right(ui, right, 15, FONT_MONO, UI_TEXT, tbuf);
    right -= ui_text_width(ui, FONT_MONO, tbuf) + 14;
    const char *st = sim_run_state_name(s->run);
    float cw = ui_text_width(ui, FONT_BOLD, st) + 30;
    Rect chip = ui_rect_make(right - cw, 10, cw, 26);
    ui_fill(ui, chip, ui_alpha(run_color(s->run), 0.18f));
    ui_frame(ui, chip, run_color(s->run), 1.0f);
    ui_lamp(ui, chip.x + 12, chip.y + 13, run_color(s->run));
    ui_text(ui, chip.x + 22, chip.y + 6, FONT_BOLD, UI_TEXT, st);
}

static void draw_status_bar(Application *app)
{
    UI *ui = &app->ui;
    Rect bar = ui_rect_make(0, ui->height - STATUS_BAR, ui->width, STATUS_BAR);
    ui_capture(ui, bar);
    ui_fill(ui, bar, UI_PANEL_DARK);
    ui_fill(ui, ui_rect_make(0, bar.y, ui->width, 1), UI_BORDER);
    ui_textf(ui, 12, bar.y + 6, FONT_MONO, UI_TEXT_DIM,
             "%5.1f fps   %4d draws   %6.0fk tris   %s %s   in process %d   alarms %d",
             app->fps, app->renderer.draw_calls, app->renderer.triangles / 1000.0f,
             app->camera.free_mode ? "free" : "orbit", app->camera.orthographic ? "ortho" : "persp",
             sim_products_in_process(&app->sim), bit_count(app->sim.alarms));
    ui_text_right(ui, ui->width - 12, bar.y + 6, FONT_SMALL, UI_TEXT_DIM,
                  "Drag rotate   Shift-drag / right-drag pan   Scroll zoom   WASD move   1-6 screens   "
                  "Space start/pause   R reset   E e-stop   T top   O ortho   G debug   F12 screenshot   Esc exit");
}

/* ------------------------------------------------------------------ */
/* Overview                                                             */
/* ------------------------------------------------------------------ */

static void kpi_line(UI *ui, float x, float y, float w, const char *label, const char *value, Color c)
{
    ui_text(ui, x, y, FONT_BODY, UI_TEXT_DIM, label);
    ui_text_right(ui, x + w, y, FONT_BOLD, c, value);
}

static void zone_info_panel(Application *app, Rect r, int zone)
{
    UI *ui = &app->ui;
    const SceneZone *z = &app->scene.zones[zone];
    if (strcmp(z->prefix, AGV_ZONE_PREFIX) == 0) {
        ui_agv_panel(ui, r, &app->sim.agv);
        return;
    }
    ui_panel(ui, r, z->name);
    float y = r.y + 34;
    if (z->station >= 0) {
        const StationStatus *st = &app->sim.station[z->station];
        ui_lamp(ui, r.x + 16, y + 8, state_color(st->state));
        ui_text(ui, r.x + 28, y, FONT_BOLD, state_color(st->state), sim_machine_state_name(st->state));
        y += 22;
        ui_text(ui, r.x + 12, y, FONT_BODY, UI_TEXT, st->detail);
        y += 22;
        char buf[64];
        int prod = st->product;
        if (prod >= 0 && app->sim.products[prod].active) {
            const Product *p = &app->sim.products[prod];
            snprintf(buf, sizeof(buf), "P-%04d  %s", p->id, product_category_name(p->category));
            kpi_line(ui, r.x + 12, y, r.w - 24, "Product", buf, UI_TEXT);
            y += 20;
            kpi_line(ui, r.x + 12, y, r.w - 24, "Stage", product_stage_name(p->stage), UI_YELLOW);
            y += 20;
        } else {
            kpi_line(ui, r.x + 12, y, r.w - 24, "Product", "none", UI_TEXT_DIM);
            y += 20;
        }
        snprintf(buf, sizeof(buf), "%d", st->cycles);
        kpi_line(ui, r.x + 12, y, r.w - 24, "Cycles completed", buf, UI_TEXT);
        y += 20;
        snprintf(buf, sizeof(buf), "%.0f %%", 100.0f * sim_utilisation(&app->sim, (StationId)z->station));
        kpi_line(ui, r.x + 12, y, r.w - 24, "Utilisation", buf, UI_TEXT);
        y += 26;
    } else if (strcmp(z->prefix, LOADER_ZONE_PREFIX) == 0 && app->sim.loader.layout.present) {
        const InfeedLoader *l = &app->sim.loader;
        char buf[32];
        ui_text(ui, r.x + 12, y, FONT_BOLD, UI_GREEN, loader_phase_name(l->phase));
        y += 26;
        snprintf(buf, sizeof(buf), "%d / %d", l->castings, LOADER_TOTE_CASTINGS);
        kpi_line(ui, r.x + 12, y, r.w - 24, "Castings in tote", buf, UI_TEXT);
        y += 20;
        snprintf(buf, sizeof(buf), "%d", l->parts_loaded);
        kpi_line(ui, r.x + 12, y, r.w - 24, "Loaded onto C1", buf, UI_TEXT);
        y += 20;
        snprintf(buf, sizeof(buf), "%d / %d", l->stack_count, LOADER_STACK_MAX);
        kpi_line(ui, r.x + 12, y, r.w - 24, "Empty totes stacked", buf, UI_TEXT);
        y += 26;
    } else {
        ui_text(ui, r.x + 12, y, FONT_BODY, UI_TEXT_DIM, "Facility zone (no automated state)");
        y += 26;
    }
    if (ui_button(ui, ui_rect_make(r.x + 12, y, r.w - 24, 28), "Inspect in production view", BUTTON_NORMAL)) {
        app->prod_zone = zone;
        app_set_screen(app, SCREEN_PRODUCTION);
    }
}

static void draw_labels(Application *app)
{
    UI *ui = &app->ui;
    for (int i = 0; i < app->scene.zone_count; ++i) {
        const SceneZone *z = &app->scene.zones[i];
        float sx, sy;
        if (!camera_project(&app->camera, z->label_pos, app->view_rect.w, app->view_rect.h, &sx, &sy)) continue;
        sx += app->view_rect.x;
        sy += app->view_rect.y;
        float w = ui_text_width(ui, FONT_SMALL, z->name) + (z->station >= 0 ? 26 : 14);
        Rect tag = ui_rect_make(sx - w * 0.5f, sy - 22, w, 20);
        bool selected = i == app->selected_zone;
        ui_fill(ui, tag, ui_alpha(UI_PANEL_DARK, 0.88f));
        ui_frame(ui, tag, selected ? UI_YELLOW : UI_BORDER, 1.0f);
        ui_line(ui, sx, tag.y + tag.h, sx, sy, 1.0f, ui_alpha(UI_TEXT_DIM, 0.7f));
        float tx = tag.x + 7;
        if (z->station >= 0) {
            ui_lamp(ui, tag.x + 11, tag.y + 10, state_color(app->sim.station[z->station].state));
            tx += 12;
        }
        ui_text(ui, tx, tag.y + 4, FONT_SMALL, UI_TEXT, z->name);
        if (ui_hovered(ui, tag) && ui->mouse_pressed) app->selected_zone = i;
        ui_capture(ui, tag);
    }
}

void screen_overview_ui(Application *app)
{
    UI *ui = &app->ui;
    Simulation *s = &app->sim;
    if (app->show_labels) draw_labels(app);

    Rect p = ui_rect_make(12, TOP_BAR + 12, 300, 454);
    ui_panel(ui, p, "PRODUCTION SUMMARY");
    float x = p.x + 12, w = p.w - 24, y = p.y + 34;
    char buf[64];
    snprintf(buf, sizeof(buf), "%d", s->counters.spawned);
    kpi_line(ui, x, y, w, "Parts released", buf, UI_TEXT); y += 20;
    snprintf(buf, sizeof(buf), "%d", s->counters.completed);
    kpi_line(ui, x, y, w, "Completed", buf, UI_GREEN); y += 20;
    snprintf(buf, sizeof(buf), "%d", s->counters.rejected);
    kpi_line(ui, x, y, w, "Rejected", buf, UI_RED); y += 20;
    snprintf(buf, sizeof(buf), "%d", sim_products_in_process(s));
    kpi_line(ui, x, y, w, "In process", buf, UI_TEXT); y += 20;
    snprintf(buf, sizeof(buf), "%.2f / min", sim_production_rate(s));
    kpi_line(ui, x, y, w, "Production rate", buf, UI_YELLOW); y += 26;

    ui_text(ui, x, y, FONT_BOLD, UI_TEXT_DIM, "MACHINES");
    y += 20;
    for (int i = STATION_ROBOT01; i <= STATION_PALLETIZER; ++i) {
        const StationStatus *st = &s->station[i];
        ui_lamp(ui, x + 5, y + 8, state_color(st->state));
        ui_text(ui, x + 16, y, FONT_BODY, UI_TEXT, sim_station_name((StationId)i));
        ui_text_right(ui, x + w, y, FONT_SMALL, state_color(st->state), sim_machine_state_name(st->state));
        y += 19;
    }
    y += 8;
    app_draw_sim_controls(app, x, y, w);
    y += 38;
    ui_toggle(ui, ui_rect_make(x, y, 140, 20), "Station labels", &app->show_labels);
    ui_toggle(ui, ui_rect_make(x + 150, y, 140, 20), "Flow arrows", &app->show_flow);
    y += 24;
    ui_toggle(ui, ui_rect_make(x, y, 140, 20), "Roof", &app->renderer.settings.show_roof);
    ui_toggle(ui, ui_rect_make(x + 150, y, 140, 20), "Debug boxes", &app->show_debug);
    y += 24;
    ui_toggle(ui, ui_rect_make(x, y, 140, 20), "Heat map", &app->show_heatmap); /* feature 7 */

    if (app->selected_zone >= 0)
        zone_info_panel(app, ui_rect_make(ui->width - 312, TOP_BAR + 12, 300, 250), app->selected_zone);
    ui_workers_panel(app, ui_rect_make(12, p.y + p.h + 10, 300, 214));
}

/* ------------------------------------------------------------------ */
/* Production line                                                      */
/* ------------------------------------------------------------------ */

void screen_production_ui(Application *app)
{
    UI *ui = &app->ui;
    Simulation *s = &app->sim;
    FactoryScene *sc = &app->scene;
    Rect p = ui_rect_make(12, TOP_BAR + 12, 250, 40 + 32.0f * (float)sc->zone_count);
    ui_panel(ui, p, "PRODUCTION STATIONS");
    for (int i = 0; i < sc->zone_count; ++i) {
        Rect b = ui_rect_make(p.x + 10, p.y + 34 + 32.0f * (float)i, p.w - 20, 28);
        if (ui_button(ui, b, "", app->prod_zone == i ? BUTTON_SELECTED : BUTTON_NORMAL)) {
            app->prod_zone = i;
            app->follow_product = false;
            camera_fly_to(&app->camera, sc->zones[i].view, 1.3f);
        }
        if (sc->zones[i].station >= 0) ui_lamp(ui, b.x + 12, b.y + 14, state_color(s->station[sc->zones[i].station].state));
        ui_text(ui, b.x + 24, b.y + 7, FONT_BODY, UI_TEXT, sc->zones[i].name);
    }
    if (ui_welding_is_zone(sc, app->prod_zone)) ui_welding_panel(app, ui_rect_make(ui->width - 332, TOP_BAR + 12, 320, 250));
    else if (ui_asrs_is_zone(sc, app->prod_zone)) ui_asrs_panel(app, ui_rect_make(ui->width - 332, TOP_BAR + 12, 320, 250));
    else if (ui_overhead_is_zone(sc, app->prod_zone))
        ui_overhead_panel(app, ui_rect_make(ui->width - 332, TOP_BAR + 12, 320, 250));
    else if (app->prod_zone >= 0) zone_info_panel(app, ui_rect_make(ui->width - 332, TOP_BAR + 12, 320, 250), app->prod_zone);

    /* Product tracking table */
    Rect t = ui_rect_make(ui->width - 332, TOP_BAR + 274, 320, 330);
    ui_panel(ui, t, "PRODUCT TRACKING");
    float y = t.y + 32;
    ui_text(ui, t.x + 10, y, FONT_SMALL, UI_TEXT_DIM, "ID");
    ui_text(ui, t.x + 70, y, FONT_SMALL, UI_TEXT_DIM, "TYPE");
    ui_text(ui, t.x + 150, y, FONT_SMALL, UI_TEXT_DIM, "STAGE");
    y += 18;
    int rows = 0;
    for (int i = 0; i < SIM_MAX_PRODUCTS && rows < 13; ++i) {
        const Product *pr = &s->products[i];
        if (!pr->active || pr->stage == STAGE_COMPLETED || pr->stage == STAGE_REJECTED) continue;
        Rect row = ui_rect_make(t.x + 4, y - 2, t.w - 8, 20);
        bool followed = app->follow_product && app->follow_index == i;
        if (followed) ui_fill(ui, row, ui_alpha(UI_YELLOW, 0.15f));
        if (ui_hovered(ui, row) && ui->mouse_pressed) {
            app->follow_product = true;
            app->follow_index = i;
        }
        float cat[4];
        scene_category_color(pr->category, cat);
        ui_fill(ui, ui_rect_make(t.x + 10, y + 3, 8, 8), ui_rgba(cat[0], cat[1], cat[2], 1));
        ui_textf(ui, t.x + 22, y, FONT_MONO, UI_TEXT, "%04d", pr->id);
        ui_text(ui, t.x + 70, y, FONT_SMALL, UI_TEXT, product_category_name(pr->category));
        ui_text(ui, t.x + 150, y, FONT_SMALL, pr->defect && pr->inspected ? UI_RED : UI_TEXT, product_stage_name(pr->stage));
        y += 20;
        rows++;
    }
    ui_text(ui, t.x + 10, t.y + t.h - 22, FONT_SMALL, UI_TEXT_DIM,
            app->follow_product ? "Camera following the highlighted product" : "Click a row to follow a product");
}

/* ------------------------------------------------------------------ */
/* Cinematic                                                            */
/* ------------------------------------------------------------------ */

static Vec3 shot_anchor(const Application *app, const Shot *sh)
{
    if (sh->zone < 0) {
        Vec3 c = aabb_center(app->scene.building);
        return vec3(c.x, 0.0f, c.z);
    }
    int z = scene_zone_for_station(&app->scene, sh->zone);
    if (z < 0) return vec3(0, 1, 0);
    return app->scene.zones[z].view.target;
}

void screen_cinematic_update(Application *app, float dt)
{
    if (!app->cinematic_paused) app->shot_time += dt;
    if (app->shot_time >= SHOT_SECONDS) {
        app->shot_time = 0.0f;
        app->shot = (app->shot + 1) % SHOT_COUNT;
    }
    const Shot *sh = &SHOTS[app->shot];
    Vec3 a = shot_anchor(app, sh);
    float t = ease_smoothstep(app->shot_time / SHOT_SECONDS);
    Vec3 e0 = vec3_add(a, sh->eye_from), e1 = vec3_add(a, sh->eye_to);
    /* Camera dolly along a cubic Bezier lifted between the key positions. */
    Bezier3 path = bezier_lifted_arc(e0, e1, vec3(0, 1, 0), 0.15f * vec3_distance(e0, e1));
    camera_set_free(&app->camera, bezier_eval(&path, t), vec3_add(a, sh->look_offset));
}

void screen_cinematic_ui(Application *app)
{
    UI *ui = &app->ui;
    const Shot *sh = &SHOTS[app->shot];
    float w = 640, h = 92;
    Rect r = ui_rect_make((ui->width - w) * 0.5f, ui->height - STATUS_BAR - h - 18, w, h);
    ui_capture(ui, r);
    ui_fill(ui, r, ui_alpha(UI_PANEL_DARK, 0.9f));
    ui_frame(ui, r, UI_BORDER, 1.0f);
    ui_textf(ui, r.x + 16, r.y + 12, FONT_SMALL, UI_YELLOW, "SHOT %d OF %d", app->shot + 1, SHOT_COUNT);
    ui_text(ui, r.x + 16, r.y + 28, FONT_TITLE, UI_TEXT, sh->title);
    ui_text(ui, r.x + 16, r.y + 52, FONT_BODY, UI_TEXT_DIM, sh->caption);
    ui_bar(ui, ui_rect_make(r.x + 16, r.y + r.h - 12, r.w - 32, 4), app->shot_time / SHOT_SECONDS, UI_YELLOW);
    float bx = r.x + r.w - 16 - 3 * 74;
    if (ui_button(ui, ui_rect_make(bx, r.y + 12, 70, 26), "PREV", BUTTON_NORMAL)) {
        app->shot = (app->shot + SHOT_COUNT - 1) % SHOT_COUNT;
        app->shot_time = 0;
    }
    if (ui_button(ui, ui_rect_make(bx + 74, r.y + 12, 70, 26), app->cinematic_paused ? "PLAY" : "HOLD", BUTTON_NORMAL))
        app->cinematic_paused = !app->cinematic_paused;
    if (ui_button(ui, ui_rect_make(bx + 148, r.y + 12, 70, 26), "NEXT", BUTTON_NORMAL)) {
        app->shot = (app->shot + 1) % SHOT_COUNT;
        app->shot_time = 0;
    }
}

/* ------------------------------------------------------------------ */
/* Input and camera control                                             */
/* ------------------------------------------------------------------ */

static void handle_keys(Application *app, float dt)
{
    InputState *in = &app->input;
    for (int i = 0; i < SCREEN_COUNT; ++i)
        if (in->key_pressed[GLFW_KEY_1 + i]) app_set_screen(app, (Screen)i);
    if (in->key_pressed[GLFW_KEY_SPACE]) sim_command(&app->sim, SIM_CMD_TOGGLE);
    if (in->key_pressed[GLFW_KEY_R]) sim_command(&app->sim, SIM_CMD_RESET);
    if (in->key_pressed[GLFW_KEY_E])
        sim_command(&app->sim, app->sim.run == SIM_ESTOP ? SIM_CMD_ESTOP_RELEASE : SIM_CMD_ESTOP);
    if (in->key_pressed[GLFW_KEY_G]) app->show_debug = !app->show_debug;
    if (in->key_pressed[GLFW_KEY_L]) app->show_labels = !app->show_labels;
    if (in->key_pressed[GLFW_KEY_F]) app->show_flow = !app->show_flow;
    if (in->key_pressed[GLFW_KEY_O]) app->camera.orthographic = !app->camera.orthographic;
    if (in->key_pressed[GLFW_KEY_F12]) app->screenshot_requested = true;
    if (in->key_pressed[GLFW_KEY_T]) {
        OrbitPose p = app->camera.orbit;
        p.pitch = DEG2RAD(88.0f);
        p.yaw = 0.0f;
        camera_fly_to(&app->camera, p, 0.8f);
    }
    if (in->key_pressed[GLFW_KEY_ESCAPE]) {
        if (app->screen == SCREEN_CINEMATIC) app_set_screen(app, SCREEN_OVERVIEW);
        else glfwSetWindowShouldClose(app->window, GLFW_TRUE);
    }
    if (app->screen == SCREEN_CINEMATIC || app->camera.flying) return;
    float speed = app->camera.orbit.distance * 0.6f * dt;
    float right = 0, fwd = 0;
    if (in->key_down[GLFW_KEY_W]) fwd += speed;
    if (in->key_down[GLFW_KEY_S]) fwd -= speed;
    if (in->key_down[GLFW_KEY_D]) right += speed;
    if (in->key_down[GLFW_KEY_A]) right -= speed;
    if (right != 0 || fwd != 0) {
        if (app->camera.free_mode) camera_set_orbit(&app->camera, app->camera.orbit);
        camera_pan(&app->camera, right, fwd);
    }
}

static void handle_mouse(Application *app)
{
    InputState *in = &app->input;
    UI *ui = &app->ui;
    if (app->screen == SCREEN_CINEMATIC) return;
    bool over_view = ui_contains(app->view_rect, (float)in->mouse_x, (float)in->mouse_y);
    if (!ui->wants_mouse && over_view) {
        if (in->button_pressed[0]) {
            app->drag_rotate = !in->shift;
            app->drag_pan = in->shift;
            app->drag_distance = 0;
        }
        if (in->button_pressed[1] || in->button_pressed[2]) app->drag_pan = true;
        if (in->scroll != 0.0) {
            if (app->camera.free_mode && !app->camera.flying) camera_set_orbit(&app->camera, app->camera.orbit);
            camera_zoom(&app->camera, powf(0.88f, (float)in->scroll));
        }
    }
    if (!in->button_down[0] && !in->button_down[1] && !in->button_down[2]) {
        if (in->button_released[0] && app->drag_rotate && app->drag_distance < 4.0f && app->screen == SCREEN_OVERVIEW) {
            /* Click: pick the station under the cursor with a ray-AABB test. */
            float nx = ((float)in->mouse_x - app->view_rect.x) / app->view_rect.w * 2.0f - 1.0f;
            float ny = 1.0f - ((float)in->mouse_y - app->view_rect.y) / app->view_rect.h * 2.0f;
            Vec3 o, d;
            camera_ray(&app->camera, nx, ny, &o, &d);
            app->selected_zone = scene_pick_zone(&app->scene, o, d);
        }
        app->drag_rotate = app->drag_pan = false;
    }
    float dx = (float)in->mouse_dx, dy = (float)in->mouse_dy;
    app->drag_distance += fabsf(dx) + fabsf(dy);
    if ((app->drag_rotate || app->drag_pan) && (dx != 0 || dy != 0) && !app->camera.flying) {
        if (app->camera.free_mode) camera_set_orbit(&app->camera, app->camera.orbit);
        if (app->drag_rotate) camera_rotate(&app->camera, -dx * 0.006f, dy * 0.006f);
        else {
            float k = app->camera.orbit.distance * 0.0016f;
            camera_pan(&app->camera, -dx * k, dy * k);
        }
    }
}

/* ------------------------------------------------------------------ */
/* 3D overlays                                                          */
/* ------------------------------------------------------------------ */

static void draw_flow_arrows(Application *app)
{
    Renderer *r = &app->renderer;
    Vec4 c = vec4(0.25f, 0.75f, 1.0f, 0.9f);
    for (int k = 0; k < CONV_COUNT; ++k) {
        const Conveyor *cv = &app->sim.conveyors[k];
        Vec3 prev = vec3_add(conveyor_point(cv, 0), vec3(0, 0.45f, 0));
        int n = cv->curved ? 16 : 2;
        for (int i = 1; i <= n; ++i) {
            Vec3 p = vec3_add(conveyor_point(cv, cv->length * (float)i / (float)n), vec3(0, 0.45f, 0));
            renderer_line(r, prev, p, c, false);
            prev = p;
        }
        for (float s = 0.8f; s < cv->length; s += 1.6f) {
            Vec3 p = vec3_add(conveyor_point(cv, s), vec3(0, 0.45f, 0));
            Vec3 d = conveyor_direction(cv, s);
            Vec3 side = vec3_normalize(vec3_cross(d, vec3(0, 1, 0)));
            Vec3 back = vec3_sub(p, vec3_scale(d, 0.22f));
            renderer_line(r, p, vec3_add(back, vec3_scale(side, 0.14f)), c, false);
            renderer_line(r, p, vec3_sub(back, vec3_scale(side, 0.14f)), c, false);
        }
    }
}

static void draw_debug(Application *app)
{
    Renderer *r = &app->renderer;
    const FactoryLayout *L = &app->sim.layout;
    for (int i = 0; i < L->obstacle_count; ++i) renderer_aabb(r, L->obstacles[i], vec4(0.6f, 0.6f, 0.65f, 0.6f), false);
    agv_scene_debug(&app->sim, r);
    for (int k = 0; k < ROBOT_COUNT; ++k) {
        const Robot *rb = &app->sim.robots[k];
        for (int l = 0; l < ROBOT_LINK_COUNT; ++l)
            renderer_obb(r, &rb->link_obb[l], rb->collision && rb->collision_link == l ? vec4(1, 0.2f, 0.2f, 1)
                                                                                        : vec4(0.3f, 0.9f, 0.4f, 1), true);
        if (rb->path_count > 1) renderer_polyline(r, rb->path_preview, rb->path_count, vec4(1, 0.8f, 0.1f, 1), true);
    }
    for (int i = 0; i < app->scene.zone_count; ++i)
        if (i == app->selected_zone && aabb_is_valid(app->scene.zones[i].bounds))
            renderer_aabb(r, app->scene.zones[i].bounds, vec4(0.95f, 0.72f, 0.05f, 1), true);
}

static void add_inspection_beam(Application *app)
{
    const MachineAnimation *a = &app->sim.anim;
    if (app->sim.station[STATION_INSPECTION].phase == 0 && a->inspect_result == 0) return;
    NodeRef ref = app->scene.scan_light;
    const ModelNode *n = &app->scene.models[ref.model].nodes[ref.node];
    Vec3 p = mat4_get_translation(n->world);
    float half = 0.42f, floor_y = app->sim.layout.inspect_point.y + 0.02f;
    Vec3 corners[4] = {vec3(p.x, p.y - 0.02f, p.z - half), vec3(p.x, p.y - 0.02f, p.z + half),
                       vec3(p.x, floor_y, p.z + half), vec3(p.x, floor_y, p.z - half)};
    Vec3 color = a->inspect_result == 1 ? vec3(0.3f, 1.0f, 0.45f) : a->inspect_result == 2 ? vec3(1.0f, 0.25f, 0.2f)
                                                                                           : vec3(0.45f, 0.75f, 1.0f);
    renderer_beam(&app->renderer, corners, color, 0.55f);
}

/* ------------------------------------------------------------------ */
/* Frame                                                                */
/* ------------------------------------------------------------------ */

static void save_screenshot(Application *app, const char *name)
{
    char dir[1100], path[1200];
    snprintf(dir, sizeof(dir), "%s/screenshots", app->root);
    make_dir(dir);
    snprintf(path, sizeof(path), "%s/%s.png", dir, name);
    int w = app->fb_w, h = app->fb_h;
    unsigned char *px = malloc((size_t)w * (size_t)h * 3);
    if (!px) return;
    glPixelStorei(GL_PACK_ALIGNMENT, 1);
    glReadBuffer(GL_BACK);
    glReadPixels(0, 0, w, h, GL_RGB, GL_UNSIGNED_BYTE, px);
    stbi_flip_vertically_on_write(1);
    if (stbi_write_png(path, w, h, 3, px, w * 3)) printf("[app] saved %s\n", path);
    else fprintf(stderr, "[app] could not write %s\n", path);
    free(px);
}

static void update_capture(Application *app, float dt)
{
    /* --screenshots: visit each screen, wait for the camera to settle, capture. */
    static const struct { Screen screen; int zone_station; int algo; const char *name; } plan[] = {
        {SCREEN_OVERVIEW, -1, 0, "01_factory_overview"},
        {SCREEN_ROBOT_LAB, -1, 0, "02_robot_laboratory"},
        {SCREEN_PRODUCTION, STATION_CNC, 0, "03_production_cnc"},
        {SCREEN_PRODUCTION, STATION_INSPECTION, 0, "04_production_inspection"},
        {SCREEN_DASHBOARD, -1, 0, "05_dashboard"},
        {SCREEN_CINEMATIC, -1, 0, "06_cinematic"},
        {SCREEN_ALGORITHMS, -1, 3, "07_algorithms_kinematics"},
        {SCREEN_ALGORITHMS, -1, 6, "08_algorithms_clipping"},
        {SCREEN_PRODUCTION, STATION_PALLETIZER, 0, "09_production_palletiser"},
        {SCREEN_ROBOT_LAB, -2, 0, "10_robot_lab_manual_ik"},
        {SCREEN_PRODUCTION, -3, 0, "11_production_asrs"},
        {SCREEN_DASHBOARD, -4, 0, "12_dashboard_energy"}, /* feature 7: energy page, heat map on */
        {SCREEN_PRODUCTION, -5, 0, "13_production_welding"},
        {SCREEN_DASHBOARD, -9, 0, "14_dashboard_oee"}, /* feature 6: OEE and maintenance page */
        {SCREEN_PRODUCTION, -10, 0, "15_production_finishing"}, /* feature 5 */
        {SCREEN_PRODUCTION, -8, VW_TARGET_WALL, "16_control_room_video_wall"}, /* feature 12 */
        {SCREEN_PRODUCTION, -8, VW_TARGET_ANDON, "17_andon_board"},
        {SCREEN_DASHBOARD, -6, 0, "18_dashboard_orders"}, /* feature 08: orders, dispatch and changeovers */
        {SCREEN_CINEMATIC, -7, 0, "19_cinematic_sunset"}, /* feature 11: 18:30 */
        {SCREEN_PRODUCTION, -11, 0, "20_infeed_loader"},
    };
    const int count = (int)(sizeof(plan) / sizeof(plan[0]));
    AutoCapture *c = &app->capture;
    if (c->screen < 0) return;
    if (c->timer == 0.0f) {
        if (plan[c->index].zone_station >= 0) app->prod_zone = scene_zone_for_station(&app->scene, plan[c->index].zone_station);
        if (plan[c->index].zone_station == -3) app->prod_zone = ui_asrs_zone(&app->scene);
        if (plan[c->index].zone_station == -5) { /* feature 04: close view of the welding cell */
            app->prod_zone = ui_welding_zone(&app->scene);
            if (app->prod_zone >= 0) camera_set_orbit(&app->camera, app->scene.zones[app->prod_zone].view);
        }
        if (plan[c->index].zone_station == -11) {
            app->show_heatmap = false;
            for (int i = 0; i < app->scene.zone_count; ++i)
                if (strcmp(app->scene.zones[i].prefix, LOADER_ZONE_PREFIX) == 0) app->prod_zone = i;
        }
        if (plan[c->index].zone_station == -10) app->prod_zone = ui_overhead_zone(&app->scene);
        app->algo_page = plan[c->index].algo;
        /* feature 11: -7 captures at sunset, every other view at the default time */
        app->daylight.hours = plan[c->index].zone_station == -7 ? SHAFTS_CAPTURE_SUNSET_HOURS : DAYLIGHT_DEFAULT_HOURS;
        app_set_screen(app, plan[c->index].screen);
        if (plan[c->index].screen == SCREEN_CINEMATIC) { app->shot = 2; app->shot_time = 3.0f; }
        if (plan[c->index].screen == SCREEN_OVERVIEW) app->selected_zone = scene_zone_for_station(&app->scene, STATION_CNC);
        if (plan[c->index].zone_station == -2) screen_robot_lab_demo_move(app);
        app->dash_page = plan[c->index].zone_station == -9 ? DASH_OEE : DASH_LINE;
        if (plan[c->index].zone_station == -4) { app->dash_page = DASH_ENERGY; app->show_heatmap = true; }
        if (plan[c->index].zone_station == -8) { /* feature 12: close camera on a live screen */
            app->prod_zone = -1;
            if (app->sim.run == SIM_PAUSED) sim_command(&app->sim, SIM_CMD_RESUME); /* robot-lab capture paused it */
            video_wall_camera(&app->scene, (VwTarget)plan[c->index].algo, &app->camera);
        }
        if (plan[c->index].zone_station == -6) app->dash_page = DASH_ORDERS; /* feature 08 */
        if (plan[c->index].zone_station == -7) { app->shot = 0; app->shot_time = 4.0f; app->show_heatmap = false; } /* feature 11 */
    }
    c->timer += dt;
    /* The loader shot waits for a casting in mid-air. */
    const InfeedLoader *ld = &app->sim.loader;
    bool hold = plan[c->index].zone_station == -11 && ld->layout.present &&
                !(ld->phase == LOADER_CARRY_PART && ld->t > 0.5f * ld->duration);
    if (c->timer > 2.2f && !hold) {
        save_screenshot(app, plan[c->index].name);
        c->timer = 0.0f;
        if (++c->index >= count) glfwSetWindowShouldClose(app->window, GLFW_TRUE);
    }
}

static void frame(Application *app, float dt)
{
    InputState *in = &app->input;
    glfwGetWindowSize(app->window, &app->win_w, &app->win_h);
    glfwGetFramebufferSize(app->window, &app->fb_w, &app->fb_h);
    if (app->win_w <= 0 || app->win_h <= 0 || app->fb_w <= 0 || app->fb_h <= 0) return; /* minimised */
    app->scale = (float)app->fb_w / (float)app->win_w;

    handle_keys(app, dt);

    /* Fixed-timestep simulation: independent of the rendering frame rate. */
    app->accumulator += dt * app->time_scale;
    int steps = 0;
    bool manual_hold = app->screen == SCREEN_ROBOT_LAB && app->lab_manual;
    while (app->accumulator >= SIM_DT && steps < MAX_SIM_STEPS_PER_FRAME) {
        if (!manual_hold) sim_step(&app->sim, SIM_DT);
        app->accumulator -= SIM_DT;
        steps++;
    }
    if (steps == MAX_SIM_STEPS_PER_FRAME) app->accumulator = 0.0;
    if (app->screen == SCREEN_ROBOT_LAB) screen_robot_lab_update(app, dt);
    if (app->screen == SCREEN_CINEMATIC) screen_cinematic_update(app, dt);
    if (app->screen == SCREEN_PRODUCTION && app->follow_product) {
        const Product *p = &app->sim.products[app->follow_index];
        if (p->active && !app->camera.flying) {
            Vec3 pos = mat4_get_translation(p->transform);
            app->camera.orbit.target = vec3_lerp(app->camera.orbit.target, vec3(pos.x, pos.y + 0.3f, pos.z),
                                                 fminf(1.0f, dt * 3.0f));
            if (app->camera.free_mode) camera_set_orbit(&app->camera, app->camera.orbit);
        } else if (!p->active) {
            app->follow_product = false;
        }
    }
    scene_apply(&app->scene, &app->sim, (float)app->wall_time);

    /* 1. build the interface (it decides where the 3D view goes and eats clicks) */
    UI *ui = &app->ui;
    ui_begin(ui, (float)app->win_w, (float)app->win_h, app->scale, in);
    app->view_rect = ui_rect_make(0, TOP_BAR, (float)app->win_w, (float)app->win_h - TOP_BAR - STATUS_BAR);
    switch (app->screen) {
    case SCREEN_OVERVIEW: screen_overview_ui(app); break;
    case SCREEN_ROBOT_LAB: screen_robot_lab_ui(app); break;
    case SCREEN_PRODUCTION: screen_production_ui(app); break;
    case SCREEN_DASHBOARD: screen_dashboard_ui(app); break;
    case SCREEN_CINEMATIC: screen_cinematic_ui(app); break;
    case SCREEN_ALGORITHMS: screen_algorithms_ui(app); break;
    default: break;
    }
    draw_top_bar(app);
    draw_status_bar(app);
    handle_mouse(app);
    if (app->capture.screen >= 0) update_capture(app, dt);

    /* 2. render the factory into the 3D viewport */
    Rect v = app->view_rect;
    camera_update(&app->camera, dt, v.w / v.h);
    int vx = (int)(v.x * app->scale), vw = (int)(v.w * app->scale), vh = (int)(v.h * app->scale);
    int vy = app->fb_h - (int)((v.y + v.h) * app->scale);
    Renderer *r = &app->renderer;
    ui_welding_frame(app, dt); /* feature 04: sparks and arc light, before the lights are selected */
    daylight_clock_advance(&app->daylight, dt); /* feature 11: sun, sky and lamps for the time of day */
    shafts_apply_daylight(&r->shafts, r, app->daylight.hours);
    renderer_begin(r, &app->camera, vx, vy, vw, vh, (float)app->wall_time);
    int highlight = (app->screen == SCREEN_PRODUCTION && app->follow_product) ? app->follow_index : -1;
    scene_submit_products(&app->scene, &app->sim, r, highlight);
    ui_welding_submit(app); /* feature 04: welded frames and cooling beads */
    add_inspection_beam(app);
    if (app->show_flow && app->screen == SCREEN_OVERVIEW) draw_flow_arrows(app);
    if (app->show_debug) draw_debug(app);
    if (app->screen == SCREEN_ROBOT_LAB) screen_robot_lab_overlay(app);
    if (app->screen == SCREEN_ALGORITHMS) screen_algorithms_overlay(app);
    renderer_draw_shadows(r, scene_model_list(&app->scene), MODEL_COUNT - 1);
    renderer_draw_ssao(r, scene_model_list(&app->scene), MODEL_COUNT - 1); /* SSAO (feature 09) */
    video_wall_update(&app->video_wall, &app->sim, app->wall_time); /* feature 12: render-to-texture screens */
    heatmap_render_update(&app->heatmap_gl, &app->sim.heatmap, app->wall_time); /* feature 7 */
    r->heatmap_overlay = app->show_heatmap ? &app->heatmap_gl : NULL;
    renderer_draw(r, scene_model_list(&app->scene), MODEL_COUNT - 1); /* feature 10: off-screen HDR + post */
    glBindFramebuffer(GL_FRAMEBUFFER, 0);
    glViewport(0, 0, app->fb_w, app->fb_h);
    glDisable(GL_SCISSOR_TEST);
    glClearColor(UI_BG.r, UI_BG.g, UI_BG.b, 1.0f);
    glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);
    renderer_composite(r); /* feature 10: tone-mapped scene into the 3D viewport */

    /* 3. interface on top */
    renderer_pass_begin(r, RENDER_PASS_UI);
    ui_end(ui, app->fb_w, app->fb_h);
    renderer_pass_end(r);
    if (app->screenshot_requested) {
        char name[64];
        snprintf(name, sizeof(name), "screenshot_%ld", app->frame);
        save_screenshot(app, name);
        app->screenshot_requested = false;
    }
}

/* ------------------------------------------------------------------ */
/* Start-up                                                             */
/* ------------------------------------------------------------------ */

/* Pipe raw frames into ffmpeg (no intermediate image files). */
static FILE *open_video(const Application *app, const char *path)
{
    char cmd[2048];
    snprintf(cmd, sizeof(cmd),
             "ffmpeg -loglevel error -y -f rawvideo -pix_fmt rgb24 -s %dx%d -r 30 -i - "
             "-vf vflip,scale=1280:-2 -c:v libx264 -preset slow -pix_fmt yuv420p -crf 30 \"%s\"",
             app->fb_w, app->fb_h, path);
#ifdef _WIN32
    return _popen(cmd, "wb");
#else
    return popen(cmd, "w");
#endif
}

static int close_video(FILE *f)
{
#ifdef _WIN32
    return _pclose(f);
#else
    return pclose(f);
#endif
}

static void glfw_error(int code, const char *msg) { fprintf(stderr, "[glfw] error %d: %s\n", code, msg); }

static int selftest(Application *app, float seconds)
{
    Simulation *s = &app->sim;
    sim_command(s, SIM_CMD_START);
    int collisions[ROBOT_COUNT] = {0}, ik[ROBOT_COUNT] = {0};
    int first_obstacle[ROBOT_COUNT] = {-1, -1};
    bool weld_reported = false;
    for (int i = 0; i < (int)(seconds / SIM_DT); ++i) {
        sim_step(s, SIM_DT);
        for (int r = 0; r < ROBOT_COUNT; ++r) {
            if (s->robots[r].collision) {
                collisions[r]++;
                if (first_obstacle[r] < 0) {
                    first_obstacle[r] = s->robots[r].collision_obstacle;
                    printf("[selftest] t=%.1f Robot0%d link %d touches %s during %s\n", s->time, r + 1,
                           s->robots[r].collision_link, s->layout.obstacle_name[first_obstacle[r]],
                           robot_step_name(s->robots[r].step));
                }
            }
            if (s->alarms & (r == 0 ? ALARM_R1_IK : ALARM_R2_IK)) ik[r]++;
        }
        if (s->welding.robot.collision && !weld_reported) { /* feature 04 */
            weld_reported = true;
            printf("[selftest] t=%.1f Robot03 link %d touches cell obstacle %d during %s\n", s->time,
                   s->welding.robot.collision_link, s->welding.robot.collision_obstacle,
                   welding_robot_state_name(s->welding.robot_state));
        }
    }
    const SimCounters *c = &s->counters;
    printf("[selftest] %.0f s simulated: released %d, completed %d, rejected %d, in process %d, pallets %d, "
           "rate %.2f/min\n", seconds, c->spawned, c->completed, c->rejected, sim_products_in_process(s),
           c->pallets_shipped, sim_production_rate(s));
    printf("[selftest] AS/RS: %d cycles (%d dual), avg %.1f s, stock %d, requests %d, bins out %d\n", s->asrs.cycles,
           s->asrs.cycles_by_type[ASRS_CYCLE_DUAL], asrs_average_cycle_time(&s->asrs), asrs_stock(&s->asrs),
           s->asrs.requests, s->asrs.taken + s->asrs.expired);
    printf("[selftest] Infeed loader: %d castings loaded, %d totes emptied, %d left in the tote\n",
           s->loader.parts_loaded, s->loader.totes_emptied, s->loader.castings);
    printf("[selftest] AGV: pallets delivered %d, raw bins %d (AS/RS taken %d, expired %d), %.0f m driven, battery "
           "%.0f/%.0f/%.0f %%\n", s->agv.pallets_delivered, s->agv.raw_delivered, s->asrs.taken, s->asrs.expired,
           s->agv.distance_total, s->agv.agv[0].battery * 100.0f, s->agv.agv[1].battery * 100.0f,
           s->agv.agv[2].battery * 100.0f);
    const Overhead *oh = &s->overhead; /* feature 5 */
    printf("[selftest] Overhead: fed %d, loaded %d, coated %d, unloaded %d, shipped %d, in system %d, carriers loaded "
           "%d of %d\n", oh->counters.fed, oh->counters.loaded, oh->counters.coated, oh->counters.unloaded,
           oh->counters.shipped, overhead_frames_in_system(oh), overhead_loaded_count(oh), oh->carrier_count);
    for (int r = 0; r < ROBOT_COUNT; ++r)
        printf("[selftest] Robot0%d: %d cycles, collision ticks %d, IK alarm ticks %d\n", r + 1, s->robots[r].cycles,
               collisions[r], ik[r]);
    const WeldingCell *wc = &s->welding; /* feature 04 */
    printf("[selftest] Robot03 (welding): %d frames welded, %d delivered, %d seams, arc %.0f s, wire %.1f m, "
           "collision ticks %d, seam IK max %.3f mm, move IK max %.3f mm\n", wc->frames_welded, wc->frames_delivered,
           wc->seams_welded, wc->arc_time, wc->wire_used, wc->collision_steps, wc->max_weld_error * 1000.0f,
           wc->max_track_error * 1000.0f);
    bool weld_ok = !wc->layout.present ||
                   (wc->frames_welded > 0 && wc->collision_steps == 0 && !wc->ik_alarm &&
                    wc->max_weld_error < WELD_IK_TOLERANCE &&
                    wc->frames_started == welding_frames_in_cell(wc) + wc->frames_taken + wc->frames_cleared);
    bool pass = weld_ok && c->completed > 0 && collisions[0] == 0 && collisions[1] == 0 && ik[0] == 0 && ik[1] == 0 &&
                c->spawned == c->completed + c->rejected + sim_products_in_process(s) &&
                oh->counters.fed == overhead_frames_in_system(oh) + oh->counters.shipped;
    {
        const Maintenance *mt = &s->twin.maint;
        int services = 0, breakdowns = 0;
        for (int a = 0; a < ASSET_COUNT; ++a) {
            services += mt->asset[a].services;
            breakdowns += mt->asset[a].breakdowns;
        }
        OeeFigures lo = oee_line(s, false);
        printf("[selftest] OEE line %.1f%% (A %.1f%% P %.1f%% Q %.1f%%), work orders %d, services %d, breakdowns %d\n",
               100.0f * lo.oee, 100.0f * lo.availability, 100.0f * lo.performance, 100.0f * lo.quality,
               mt->order_count, services, breakdowns);
    }
    {
        OrderKpis ok; /* feature 08 */
        orders_kpis(&s->orders, s->time, s->run_time, &ok);
        printf("[selftest] Orders (%s%s): done %d, open %d (late %d), on time %.0f%%, lead %.0f s, CNC tool changes %d, "
               "cap purges %d, setup %.1f%%\n", dispatch_rule_name(s->orders.policy.rule),
               s->orders.policy.batching ? " + batching" : "", ok.completed, ok.open, ok.late_open, ok.on_time_pct,
               ok.avg_lead_time, ok.cnc_changeovers, ok.cap_changeovers, ok.setup_share);
    }
    printf("[selftest] %s\n", pass ? "PASS" : "FAIL");
    return pass ? 0 : 1;
}

/*
 * --bench: visit fixed views with fixed content (constant time step), vsync off
 * so the display refresh does not cap the result. "fps" is frames rendered per
 * second of wall time. "gpu ms" is the GPU cost of one frame from timer queries
 * on separate profiled frames (the queries split GPU work, so they are kept out
 * of the frame-rate measurement).
 */
#define BENCH_WARMUP_FRAMES 60
#define BENCH_THROUGHPUT_FRAMES 300
#define BENCH_PROFILE_FRAMES 60
#define BENCH_DT (1.0f / 60.0f)

static double bench_frames(Application *app, int frames, double gpu_ms[RENDER_PASS_COUNT])
{
    Renderer *r = &app->renderer;
    r->profile = gpu_ms != NULL;
    if (gpu_ms) memset(gpu_ms, 0, sizeof(double) * RENDER_PASS_COUNT);
    double start = glfwGetTime();
    for (int f = 0; f < frames && !glfwWindowShouldClose(app->window); ++f) {
        input_begin_frame(&app->input);
        glfwPollEvents();
        app->wall_time += BENCH_DT;
        frame(app, BENCH_DT);
        glfwSwapBuffers(app->window);
        app->frame++;
        if (gpu_ms) {
            double pass[RENDER_PASS_COUNT];
            renderer_pass_times_ms(r, pass);
            for (int i = 0; i < RENDER_PASS_COUNT; ++i) gpu_ms[i] += pass[i] / frames;
        }
    }
    glFinish();
    r->profile = false;
    return glfwGetTime() - start;
}

static int bench(Application *app)
{
    static const struct {
        Screen screen;
        int zone_station;
        const char *name;
    } views[] = {
        {SCREEN_OVERVIEW, -1, "overview"},
        {SCREEN_PRODUCTION, STATION_CNC, "production_cnc"},
        {SCREEN_ROBOT_LAB, -1, "robot_lab"},
        {SCREEN_DASHBOARD, -1, "dashboard"},
        {SCREEN_CINEMATIC, -1, "cinematic"},
    };
    static const char *pass_name[RENDER_PASS_COUNT] = {"shadow", "opaque", "blend", "ui", "ssao"};
    const int view_count = (int)(sizeof(views) / sizeof(views[0]));
    printf("[bench] framebuffer %dx%d, vsync off, %d frames per view (GPU ms from %d profiled frames)\n",
           app->fb_w, app->fb_h, BENCH_THROUGHPUT_FRAMES, BENCH_PROFILE_FRAMES);
    printf("[bench] %-15s %6s %9s %9s", "view", "fps", "frame ms", "gpu ms");
    for (int i = 0; i < RENDER_PASS_COUNT; ++i) printf(" %7s", pass_name[i]);
    printf(" %6s %7s\n", "draws", "ktris");
    double total_ms = 0.0, total_gpu = 0.0;
    for (int v = 0; v < view_count; ++v) {
        if (views[v].zone_station >= 0) app->prod_zone = scene_zone_for_station(&app->scene, views[v].zone_station);
        app_set_screen(app, views[v].screen);
        if (views[v].screen == SCREEN_CINEMATIC) { app->shot = 2; app->shot_time = 3.0f; }
        bench_frames(app, BENCH_WARMUP_FRAMES, NULL);
        double gpu[RENDER_PASS_COUNT], gpu_sum = 0.0;
        bench_frames(app, BENCH_PROFILE_FRAMES, gpu);
        for (int i = 0; i < RENDER_PASS_COUNT; ++i) gpu_sum += gpu[i];
        double ms = bench_frames(app, BENCH_THROUGHPUT_FRAMES, NULL) * 1000.0 / BENCH_THROUGHPUT_FRAMES;
        if (glfwWindowShouldClose(app->window)) return 1;
        printf("[bench] %-15s %6.1f %9.2f %9.2f", views[v].name, 1000.0 / ms, ms, gpu_sum);
        for (int i = 0; i < RENDER_PASS_COUNT; ++i) printf(" %7.2f", gpu[i]);
        printf(" %6d %7.0f\n", app->renderer.draw_calls, app->renderer.triangles / 1000.0);
        total_ms += ms;
        total_gpu += gpu_sum;
    }
    printf("[bench] mean frame %.2f ms (%.1f fps), mean GPU %.2f ms\n", total_ms / view_count,
           1000.0 * view_count / total_ms, total_gpu / view_count);
    return 0;
}

int app_run(const AppOptions *opt)
{
    static Application app; /* large: keep it off the stack */
    memset(&app, 0, sizeof(app));
    snprintf(app.root, sizeof(app.root), "%s", opt->root);
    app.time_scale = 1.0f;
    app.show_labels = true;
    app.show_flow = false;
    app.selected_zone = -1;
    app.prod_zone = -1;
    app.lab_collision_guard = true;
    app.capture.screen = opt->screenshots ? 0 : -1;
    app.map_zoom = 1.0f;
    app.clip_window = (ClipRect){-12.0f, -10.0f, 12.0f, 8.0f};

    glfwSetErrorCallback(glfw_error);
    if (!glfwInit()) {
        fprintf(stderr, "[app] GLFW initialisation failed\n");
        return 1;
    }
    glfwWindowHint(GLFW_CONTEXT_VERSION_MAJOR, 3);
    glfwWindowHint(GLFW_CONTEXT_VERSION_MINOR, 3);
    glfwWindowHint(GLFW_OPENGL_PROFILE, GLFW_OPENGL_CORE_PROFILE);
    glfwWindowHint(GLFW_OPENGL_FORWARD_COMPAT, GLFW_TRUE);
    glfwWindowHint(GLFW_SAMPLES, 0); /* feature 10: the scene target is multisampled, not the window */
    if (opt->selftest_seconds > 0) glfwWindowHint(GLFW_VISIBLE, GLFW_FALSE);
    app.window = glfwCreateWindow(opt->width, opt->height, "Automated Industrial Factory - C / OpenGL", NULL, NULL);
    if (!app.window) {
        fprintf(stderr, "[app] could not create an OpenGL 3.3 core window\n");
        glfwTerminate();
        return 1;
    }
    glfwMakeContextCurrent(app.window);
    glfwSwapInterval(opt->bench ? 0 : 1);
    if (!gladLoadGL((GLADloadfunc)glfwGetProcAddress)) {
        fprintf(stderr, "[app] could not load OpenGL functions\n");
        return 1;
    }
    printf("[app] OpenGL %s | %s\n", glGetString(GL_VERSION), glGetString(GL_RENDERER));
    glEnable(GL_MULTISAMPLE);
    input_attach(&app.input, app.window);

    int status = 1;
    FILE *video = NULL;
    unsigned char *video_frame = NULL;
    long video_frames = 0;
    glfwGetFramebufferSize(app.window, &app.fb_w, &app.fb_h);
    glfwGetWindowSize(app.window, &app.win_w, &app.win_h);
    app.scale = app.win_w > 0 ? (float)app.fb_w / (float)app.win_w : 1.0f;
    if (!renderer_init(&app.renderer, app.root) || !ui_init(&app.ui, app.root, app.scale) ||
        !scene_load(&app.scene, app.root) || !scene_build_layout(&app.scene, &app.layout)) {
        fprintf(stderr, "[app] start-up failed, see messages above\n");
        goto done;
    }
    lighting_init(&app.renderer.lighting, app.scene.building);
    for (int i = 0; i < 64; ++i) {
        char name[32];
        snprintf(name, sizeof(name), "Lamp_%02d", i);
        bool found = false;
        Vec3 p = scene_marker(&app.scene, name, &found);
        if (found) lighting_add_lamp(&app.renderer.lighting, p);
    }
    app.layout.hall = app.scene.building; /* feature 7: heat map grid and lighting load */
    app.layout.high_bay_lamps = app.renderer.lighting.lamp_count;
    daylight_clock_init(&app.daylight); /* feature 11: skylight markers, lamp and glass materials */
    if (!shafts_bind_scene(&app.renderer.shafts, &app.scene.models[MODEL_FACTORY], app.scene.building,
                           app.renderer.lighting.lamp_color))
        goto done;
    if (!heatmap_render_init(&app.heatmap_gl, app.root)) goto done;
    if (!video_wall_init(&app.video_wall, app.root)) goto done; /* feature 12 */
    video_wall_bind(&app.video_wall, &app.scene);
    SimSettings settings = sim_default_settings();
    sim_init(&app.sim, &app.layout, &settings);
    if (!opt->selftest_seconds && !ui_welding_init(&app)) goto done; /* feature 04 */

    if (opt->selftest_seconds > 0) {
        status = selftest(&app, opt->selftest_seconds);
        goto done;
    }
    sim_command(&app.sim, SIM_CMD_START);
    if (opt->screenshots || opt->bench) {
        /* Pre-run the line so the screenshots and the benchmark show a busy factory. */
        for (int i = 0; i < (int)(300.0f / SIM_DT); ++i) sim_step(&app.sim, SIM_DT);
    }
    camera_init(&app.camera);
    camera_set_orbit(&app.camera, overview_pose(&app));
    app.screen = SCREEN_OVERVIEW;
    if (opt->screen > 0 && opt->screen <= SCREEN_COUNT) app_set_screen(&app, (Screen)(opt->screen - 1));
    if (opt->bench) {
        status = bench(&app);
        goto done;
    }

    if (opt->record_path) {
        for (int i = 0; i < (int)(300.0f / SIM_DT); ++i) sim_step(&app.sim, SIM_DT);
        app_set_screen(&app, SCREEN_CINEMATIC);
        glfwGetFramebufferSize(app.window, &app.fb_w, &app.fb_h);
        video = open_video(&app, opt->record_path);
        video_frame = malloc((size_t)app.fb_w * (size_t)app.fb_h * 3);
        if (!video || !video_frame) {
            fprintf(stderr, "[app] cannot start ffmpeg for %s\n", opt->record_path);
            goto done;
        }
        video_frames = (long)(opt->record_seconds * 30.0f);
        printf("[app] recording %ld frames to %s\n", video_frames, opt->record_path);
    }

    double last = glfwGetTime();
    while (!glfwWindowShouldClose(app.window)) {
        input_begin_frame(&app.input);
        glfwPollEvents();
        double now = glfwGetTime();
        float dt = (float)(now - last);
        last = now;
        if (dt > 0.1f) dt = 0.1f;
        if (video) dt = 1.0f / 30.0f; /* fixed time step: the video is independent of render speed */
        app.wall_time += dt;
        app.fps_frames++;
        app.fps_timer += dt;
        if (app.fps_timer >= 0.5f) {
            app.fps = (float)app.fps_frames / app.fps_timer;
            app.fps_frames = 0;
            app.fps_timer = 0;
        }
        frame(&app, dt);
        if (video) {
            glPixelStorei(GL_PACK_ALIGNMENT, 1);
            glReadBuffer(GL_BACK);
            glReadPixels(0, 0, app.fb_w, app.fb_h, GL_RGB, GL_UNSIGNED_BYTE, video_frame);
            fwrite(video_frame, 1, (size_t)app.fb_w * (size_t)app.fb_h * 3, video);
            if (app.frame + 1 >= video_frames) glfwSetWindowShouldClose(app.window, GLFW_TRUE);
        }
        glfwSwapBuffers(app.window);
        app.frame++;
        if (opt->frames > 0 && app.frame >= opt->frames) break;
    }
    status = 0;

done:
    if (video) {
        int rc = close_video(video);
        printf("[app] video %s (%ld frames, ffmpeg status %d)\n", rc == 0 ? "written" : "FAILED", app.frame, rc);
        if (rc != 0) status = 1;
    }
    free(video_frame);
    ui_welding_shutdown(&app); /* feature 04 */
    scene_free(&app.scene);
    video_wall_shutdown(&app.video_wall); /* feature 12 */
    ui_shutdown(&app.ui);
    heatmap_render_shutdown(&app.heatmap_gl);
    renderer_shutdown(&app.renderer);
    glfwDestroyWindow(app.window);
    glfwTerminate();
    return status;
}
