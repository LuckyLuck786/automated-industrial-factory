#ifndef FACTORY_APPLICATION_H
#define FACTORY_APPLICATION_H

/*
 * Application: window, main loop with a fixed simulation timestep, the six
 * screens and their user interface.
 */

#include <stdbool.h>

#include "camera.h"
#include "clipping.h"
#include "factory_scene.h"
#include "input.h"
#include "heatmap_render.h"
#include "renderer.h"
#include "simulation.h"
#include "ui.h"
#include "ui_welding.h"
#include "video_wall.h"

struct GLFWwindow;

typedef enum {
    SCREEN_OVERVIEW,
    SCREEN_ROBOT_LAB,
    SCREEN_PRODUCTION,
    SCREEN_DASHBOARD,
    SCREEN_CINEMATIC,
    SCREEN_ALGORITHMS,
    SCREEN_COUNT
} Screen;

typedef struct {
    int screen;            /* -1 = not capturing */
    float timer;
    int index;
} AutoCapture;

typedef struct {
    int accepted, clipped, rejected;
} ClipStats;

/* Dashboard pages: the line overview plus one page per extra subsystem. */
typedef enum { DASH_LINE, DASH_OEE, DASH_ENERGY, DASH_ORDERS, DASH_PAGE_COUNT } DashboardPage;

typedef struct Application {
    struct GLFWwindow *window;
    char root[1024];
    InputState input;
    UI ui;
    Renderer renderer;
    Camera camera;
    FactoryScene scene;
    FactoryLayout layout;
    Simulation sim;
    VideoWall video_wall; /* feature 12: control-room video wall and andon board */
    WeldingView weld_view; /* feature 04: sparks and arc light */

    Screen screen;
    float time_scale;
    double accumulator;
    double wall_time;
    float fps, fps_timer;
    int fps_frames;
    long frame;
    int win_w, win_h, fb_w, fb_h;
    float scale;
    Rect view_rect;        /* 3D viewport in logical coordinates */
    bool drag_rotate, drag_pan;
    float drag_distance;

    /* overview */
    int selected_zone;
    bool show_labels, show_flow, show_debug;
    bool show_heatmap;       /* feature 7: floor traffic heat map overlay */
    HeatmapOverlay heatmap_gl;

    /* robot laboratory */
    int lab_robot;
    bool lab_manual;
    Robot lab_saved_robot; /* automatic state restored when leaving manual mode */
    int lab_matrix;        /* 0..5 = A_i, 6 = T_0^6 */
    Vec3 lab_target;
    float lab_target_yaw;
    bool lab_moving;
    float lab_move_time, lab_move_duration;
    Bezier3 lab_path;
    IkResult lab_ik;
    bool lab_collision_guard;

    /* production line */
    int prod_zone;
    bool follow_product;
    int follow_index;

    /* cinematic */
    int shot;
    float shot_time;
    bool cinematic_paused;

    /* algorithms */
    int algo_page;
    ClipRect clip_window;
    ClipStats clip_stats;

    /* dashboard */
    DashboardPage dash_page;
    float map_zoom;
    float map_cx, map_cz;
    ClipStats map_stats;

    /* feature 11: visual time of day (not the simulation clock) */
    DaylightClock daylight;

    /* capture */
    bool screenshot_requested;
    AutoCapture capture;
    long exit_after_frames;
    int start_screen;
} Application;

typedef struct {
    const char *root;
    int screen;
    bool screenshots;
    long frames;
    float selftest_seconds;
    bool bench;               /* fixed-view frame rate and GPU cost benchmark */
    const char *record_path;  /* encode the cinematic tour to this MP4 via ffmpeg */
    float record_seconds;
    int width, height;
} AppOptions;

int app_run(const AppOptions *options);

/* Screens (application.c, screens.c, dashboard.c) */
void app_set_screen(Application *app, Screen s);
void screen_overview_ui(Application *app);
void screen_robot_lab_ui(Application *app);
void screen_robot_lab_update(Application *app, float dt);
void screen_robot_lab_overlay(Application *app);
void screen_robot_lab_demo_move(Application *app); /* manual mode + IK move to the fixture (capture mode) */
void screen_production_ui(Application *app);
void screen_cinematic_ui(Application *app);
void screen_cinematic_update(Application *app, float dt);
void screen_algorithms_ui(Application *app);
void screen_algorithms_overlay(Application *app);
void screen_dashboard_ui(Application *app);
void dashboard_floor_map(Application *app, Rect r, ClipStats *stats, float zoom, float cx, float cz);
/* Extra dashboard pages, one file each. `area` is the content rectangle below the
 * page tabs; a page that wants the 3D live view sets app->view_rect inside it. */
void dashboard_page_oee(Application *app, Rect area);    /* src/ui_oee.c */
void dashboard_page_energy(Application *app, Rect area); /* src/ui_energy.c */
void dashboard_page_orders(Application *app, Rect area); /* src/ui_orders.c */
void app_draw_sim_controls(Application *app, float x, float y, float w);

#endif
