/*
 * screens.c - Robot Laboratory and Algorithm Demonstration screens.
 */
#include <math.h>
#include <stdarg.h>
#include <stdio.h>
#include <string.h>

#include "application.h"
#include "bezier.h"
#include "clipping.h"
#include "transformations.h"
#include "ui_workers.h"

#define TOP_BAR 46.0f
#define STATUS_BAR 26.0f

static const char *JOINT_NAMES[KIN_DOF] = {"J1 base", "J2 shoulder", "J3 elbow", "J4 wrist roll", "J5 wrist pitch",
                                           "J6 tool roll"};

static void draw_matrix(UI *ui, float x, float y, const char *title, Mat4 m)
{
    ui_text(ui, x, y, FONT_SMALL, UI_TEXT_DIM, title);
    y += 16;
    ui_fill(ui, ui_rect_make(x, y, 2, 64), UI_TEXT_DIM);
    ui_fill(ui, ui_rect_make(x + 232, y, 2, 64), UI_TEXT_DIM);
    for (int r = 0; r < 4; ++r)
        ui_textf(ui, x + 6, y + 2 + 15.5f * (float)r, FONT_MONO, UI_TEXT, "%7.3f %7.3f %7.3f %7.3f", mat4_get(m, r, 0),
                 mat4_get(m, r, 1), mat4_get(m, r, 2), mat4_get(m, r, 3));
}

static void row(UI *ui, float x, float y, float w, const char *label, Color c, const char *fmt, ...)
{
    char buf[128];
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(buf, sizeof(buf), fmt, ap);
    va_end(ap);
    ui_text(ui, x, y, FONT_BODY, UI_TEXT_DIM, label);
    ui_text_right(ui, x + w, y, FONT_MONO, c, buf);
}

/* ------------------------------------------------------------------ */
/* Robot laboratory                                                     */
/* ------------------------------------------------------------------ */

static Robot *lab_robot(Application *app) { return &app->sim.robots[app->lab_robot]; }

static void lab_enter_manual(Application *app)
{
    if (app->lab_manual) return;
    sim_command(&app->sim, SIM_CMD_PAUSE);
    app->lab_saved_robot = *lab_robot(app);
    app->lab_manual = true;
    app->lab_moving = false;
    Robot *r = lab_robot(app);
    app->lab_target = mat4_get_translation(r->frames[KIN_DOF]);
    app->lab_target_yaw = robot_tool_yaw(r);
}

static void lab_leave_manual(Application *app)
{
    if (!app->lab_manual) return;
    *lab_robot(app) = app->lab_saved_robot;
    app->lab_manual = false;
    app->lab_moving = false;
}

static void lab_start_move(Application *app)
{
    Robot *r = lab_robot(app);
    Vec3 from = mat4_get_translation(r->frames[KIN_DOF]);
    float d = vec3_distance(from, app->lab_target);
    app->lab_path = bezier_lifted_arc(from, app->lab_target, vec3(0, 1, 0), 0.25f + 0.2f * d);
    app->lab_move_time = 0.0f;
    app->lab_move_duration = 1.2f + d * 0.8f;
    app->lab_moving = true;
}

void screen_robot_lab_demo_move(Application *app)
{
    lab_enter_manual(app);
    Robot *r = lab_robot(app);
    const FactoryLayout *L = &app->sim.layout;
    Vec3 fixture = app->lab_robot == 0 ? L->cnc_fixture : L->asm_fixture;
    app->lab_target = vec3_add(fixture, vec3(0, L->product_size.y * 0.5f + 0.15f, 0));
    app->lab_target_yaw = robot_tool_yaw(r);
    lab_start_move(app);
}

void screen_robot_lab_update(Application *app, float dt)
{
    if (!app->lab_manual) return;
    Robot *r = lab_robot(app);
    float q_before[KIN_DOF];
    memcpy(q_before, r->q, sizeof(q_before));
    if (app->lab_moving) {
        app->lab_move_time += dt;
        float t = ease_smootherstep(app->lab_move_time / app->lab_move_duration);
        Vec3 p = bezier_eval(&app->lab_path, t);
        IkParams params = r->ik;
        params.max_iterations = 60;
        app->lab_ik = kin_inverse(&r->geom, r->base, robot_tool_pose(p, app->lab_target_yaw), r->q, &params);
        if (app->lab_move_time >= app->lab_move_duration) app->lab_moving = false;
    }
    robot_update_kinematics(r);
    gripper_update(&r->gripper, dt, r->frames[KIN_DOF - 1], NULL);
    robot_check_collisions(r, app->sim.layout.obstacles, app->sim.layout.obstacle_count);
    if (r->collision && app->lab_collision_guard) {
        /* Collision guard: refuse the motion that would hit a factory structure. */
        memcpy(r->q, q_before, sizeof(q_before));
        robot_update_kinematics(r);
        app->lab_moving = false;
    }
}

void screen_robot_lab_ui(Application *app)
{
    UI *ui = &app->ui;
    Robot *r = lab_robot(app);
    const FactoryLayout *L = &app->sim.layout;
    float W = ui->width;
    Rect p = ui_rect_make(W - 412, TOP_BAR + 10, 400, ui->height - TOP_BAR - STATUS_BAR - 20);
    ui_panel(ui, p, "ROBOTIC ARM LABORATORY");
    float x = p.x + 12, w = p.w - 24, y = p.y + 34;

    for (int i = 0; i < ROBOT_COUNT; ++i) {
        char label[32];
        snprintf(label, sizeof(label), "ROBOT %02d", i + 1);
        if (ui_button(ui, ui_rect_make(x + (w / 2 + 2) * (float)i, y, w / 2 - 2, 26), label,
                      app->lab_robot == i ? BUTTON_SELECTED : BUTTON_NORMAL) && app->lab_robot != i) {
            lab_leave_manual(app);
            app->lab_robot = i;
            app_set_screen(app, SCREEN_ROBOT_LAB);
        }
    }
    y += 32;
    if (ui_button(ui, ui_rect_make(x, y, w / 2 - 2, 26), "AUTOMATIC", app->lab_manual ? BUTTON_NORMAL : BUTTON_SELECTED))
        lab_leave_manual(app);
    if (ui_button(ui, ui_rect_make(x + w / 2 + 2, y, w / 2 - 2, 26), "MANUAL JOG",
                  app->lab_manual ? BUTTON_SELECTED : BUTTON_NORMAL))
        lab_enter_manual(app);
    y += 32;
    r = lab_robot(app);
    ui_text(ui, x, y, FONT_SMALL, UI_TEXT_DIM,
            app->lab_manual ? "Manual: production paused, joints driven by the sliders or IK"
                            : "Automatic: joints driven by the production sequencer");
    y += 20;

    /* Joint table */
    for (int j = 0; j < KIN_DOF; ++j) {
        float deg = RAD2DEG(r->q[j]);
        if (app->lab_manual) {
            float v = deg;
            char label[48];
            snprintf(label, sizeof(label), "%s", JOINT_NAMES[j]);
            if (ui_slider(ui, 100 + j, ui_rect_make(x, y, w, 30), label, &v, RAD2DEG(r->geom.min_angle[j]),
                          RAD2DEG(r->geom.max_angle[j]), "%7.1f deg")) {
                r->q[j] = DEG2RAD(v);
                app->lab_moving = false;
            }
            y += 34;
        } else {
            ui_text(ui, x, y, FONT_BODY, UI_TEXT_DIM, JOINT_NAMES[j]);
            ui_textf(ui, x + 120, y, FONT_MONO, UI_TEXT, "%7.1f deg", deg);
            float lo = r->geom.min_angle[j], hi = r->geom.max_angle[j];
            ui_bar(ui, ui_rect_make(x + 230, y + 4, w - 230, 8), (r->q[j] - lo) / (hi - lo), ui_alpha(UI_BLUE, 0.9f));
            y += 20;
        }
    }
    y += 6;

    Mat4 tcp = r->frames[KIN_DOF];
    Vec3 pos = mat4_get_translation(tcp), ax = mat4_get_column3(tcp, 0);
    ui_text(ui, x, y, FONT_BOLD, UI_TEXT_DIM, "END EFFECTOR (FORWARD KINEMATICS)");
    y += 20;
    row(ui, x, y, w, "Position (m)", UI_TEXT, "%7.3f %7.3f %7.3f", pos.x, pos.y, pos.z); y += 19;
    row(ui, x, y, w, "Approach axis", UI_TEXT, "%6.2f %6.2f %6.2f", ax.x, ax.y, ax.z); y += 19;
    row(ui, x, y, w, "Tool yaw", UI_TEXT, "%7.1f deg", RAD2DEG(robot_tool_yaw(r))); y += 19;
    row(ui, x, y, w, "Gripper opening", UI_TEXT, "%5.0f mm %s", r->gripper.width * 1000.0f,
        r->gripper.contact ? "CONTACT" : ""); y += 19;
    row(ui, x, y, w, "Sequencer step", UI_YELLOW, "%s", robot_step_name(r->step)); y += 19;
    if (r->collision) {
        row(ui, x, y, w, "Collision", UI_RED, "link J%d vs %s", r->collision_link + 2,
            L->obstacle_name[r->collision_obstacle]);
    } else {
        row(ui, x, y, w, "Collision", UI_GREEN, "CLEAR (%d obstacles)", L->obstacle_count);
    }
    y += 19;
    IkResult ik = app->lab_manual ? app->lab_ik : r->last_ik;
    row(ui, x, y, w, "IK (damped least squares)", ik.converged ? UI_GREEN : UI_AMBER, "%s, %d it",
        ik.converged ? "converged" : "searching", ik.iterations); y += 19;
    row(ui, x, y, w, "IK error", UI_TEXT, "%5.2f mm %6.4f rad", ik.position_error * 1000.0f, ik.rotation_error);
    y += 26;
    y = ui_workers_robot_safety(app, app->lab_robot, x, y, w);

    if (app->lab_manual) {
        ui_text(ui, x, y, FONT_BOLD, UI_TEXT_DIM, "IK TARGET");
        y += 20;
        row(ui, x, y, w, "Target (m)", UI_YELLOW, "%7.3f %7.3f %7.3f", app->lab_target.x, app->lab_target.y,
            app->lab_target.z);
        y += 22;
        const char *jog[6] = {"X-", "X+", "Y-", "Y+", "Z-", "Z+"};
        float bw = (w - 5 * 4) / 6.0f;
        for (int i = 0; i < 6; ++i) {
            if (ui_button(ui, ui_rect_make(x + (bw + 4) * (float)i, y, bw, 24), jog[i], BUTTON_NORMAL)) {
                float d = (i % 2) ? 0.05f : -0.05f;
                if (i < 2) app->lab_target.x += d;
                else if (i < 4) app->lab_target.y += d;
                else app->lab_target.z += d;
            }
        }
        y += 30;
        Vec3 presets[4];
        const char *names[4] = {"Home", "Infeed", "Fixture", "Outfeed"};
        presets[0] = mat4_get_translation(kin_forward_tcp(&r->geom, r->base, r->q_home));
        int in_conv = app->lab_robot == 0 ? CONV_C1 : CONV_C2;
        int out_conv = app->lab_robot == 0 ? CONV_C2 : CONV_C3;
        Vec3 up = vec3(0, L->product_size.y * 0.5f + 0.15f, 0);
        presets[1] = vec3_add(L->conveyor_end[in_conv], vec3_add(up, vec3(-0.2f, 0, 0)));
        presets[2] = vec3_add(app->lab_robot == 0 ? L->cnc_fixture : L->asm_fixture, up);
        presets[3] = vec3_add(L->conveyor_start[out_conv], vec3_add(up, vec3(0.4f, 0, 0)));
        float pw = (w - 3 * 4) / 4.0f;
        for (int i = 0; i < 4; ++i)
            if (ui_button(ui, ui_rect_make(x + (pw + 4) * (float)i, y, pw, 24), names[i], BUTTON_NORMAL)) {
                app->lab_target = presets[i];
            }
        y += 30;
        if (ui_button(ui, ui_rect_make(x, y, w / 2 - 2, 28), "MOVE (BEZIER + IK)", BUTTON_PRIMARY)) lab_start_move(app);
        if (ui_button(ui, ui_rect_make(x + w / 2 + 2, y, w / 4 - 4, 28), "OPEN", BUTTON_NORMAL)) gripper_open(&r->gripper);
        if (ui_button(ui, ui_rect_make(x + 3 * w / 4 + 2, y, w / 4 - 2, 28), "CLOSE", BUTTON_NORMAL))
            gripper_command(&r->gripper, 0.24f);
        y += 34;
        ui_toggle(ui, ui_rect_make(x, y, w, 20), "Collision guard (block moves into obstacles)",
                  &app->lab_collision_guard);
    }

    /* Transformation matrices of the chain */
    Rect mp = ui_rect_make(12, ui->height - STATUS_BAR - 222, 520, 210);
    ui_panel(ui, mp, "HOMOGENEOUS TRANSFORMATIONS");
    const char *tabs[7] = {"A1", "A2", "A3", "A4", "A5", "A6", "T0-6"};
    for (int i = 0; i < 7; ++i)
        if (ui_button(ui, ui_rect_make(mp.x + 10 + 52.0f * (float)i, mp.y + 32, 48, 22), tabs[i],
                      app->lab_matrix == i ? BUTTON_SELECTED : BUTTON_NORMAL))
            app->lab_matrix = i;
    float my = mp.y + 62;
    if (app->lab_matrix < 6) {
        int j = app->lab_matrix;
        Mat4 a = kin_joint_local(&r->geom, j, r->q[j]);
        ui_textf(ui, mp.x + 12, my, FONT_MONO, UI_YELLOW, "A%d = T(%.2f, %.2f, %.2f) * R(axis %+.0f %+.0f %+.0f, %.1f deg)",
                 j + 1, r->geom.offset[j].x, r->geom.offset[j].y, r->geom.offset[j].z, r->geom.axis[j].x,
                 r->geom.axis[j].y, r->geom.axis[j].z, RAD2DEG(r->q[j]));
        draw_matrix(ui, mp.x + 12, my + 20, "Local joint matrix Ai", a);
        draw_matrix(ui, mp.x + 262, my + 20, "World frame T0-i = T0-(i-1) Ai", r->frames[j]);
    } else {
        ui_text(ui, mp.x + 12, my, FONT_MONO, UI_YELLOW, "T0-6 = Base * A1 * A2 * A3 * A4 * A5 * A6 * T_tcp");
        draw_matrix(ui, mp.x + 12, my + 20, "End effector T0-6", tcp);
        draw_matrix(ui, mp.x + 262, my + 20, "Robot base (world)", r->base);
    }
    ui_text(ui, mp.x + 12, mp.y + mp.h - 22, FONT_SMALL, UI_TEXT_DIM,
            "Column-major 4x4 homogeneous matrices; the last column is the translation.");
}

void screen_robot_lab_overlay(Application *app)
{
    Renderer *rd = &app->renderer;
    Robot *r = lab_robot(app);
    ui_workers_lab_overlay(app, app->lab_robot);
    for (int j = 0; j < KIN_DOF; ++j) renderer_axes(rd, r->frames[j], 0.22f, true);
    renderer_axes(rd, r->frames[KIN_DOF], 0.35f, true);
    for (int j = 0; j + 1 < KIN_DOF; ++j)
        renderer_line(rd, mat4_get_translation(r->frames[j]), mat4_get_translation(r->frames[j + 1]),
                      vec4(1, 1, 1, 0.8f), true);
    for (int l = 0; l < ROBOT_LINK_COUNT; ++l)
        renderer_obb(rd, &r->link_obb[l], r->collision && r->collision_link == l ? vec4(1, 0.2f, 0.2f, 1)
                                                                                 : vec4(0.3f, 0.9f, 0.45f, 0.8f), false);
    for (int s = 0; s < 2; ++s) {
        OBB jaw = gripper_jaw_obb(&r->gripper, r->frames[KIN_DOF - 1], s);
        renderer_obb(rd, &jaw, r->gripper.contact ? vec4(1, 0.8f, 0.1f, 1) : vec4(0.35f, 0.6f, 1, 1), true);
    }
    if (r->collision && r->collision_obstacle >= 0)
        renderer_aabb(rd, app->sim.layout.obstacles[r->collision_obstacle], vec4(1, 0.25f, 0.2f, 1), true);
    if (app->lab_manual) {
        Mat4 target = robot_tool_pose(app->lab_target, app->lab_target_yaw);
        renderer_axes(rd, target, 0.3f, true);
        if (app->lab_moving) {
            Vec3 pts[33];
            for (int i = 0; i <= 32; ++i) pts[i] = bezier_eval(&app->lab_path, (float)i / 32.0f);
            renderer_polyline(rd, pts, 33, vec4(1, 0.8f, 0.1f, 1), true);
        }
    } else if (r->path_count > 1) {
        renderer_polyline(rd, r->path_preview, r->path_count, vec4(1, 0.8f, 0.1f, 1), true);
    }
}

/* ------------------------------------------------------------------ */
/* Algorithm demonstration                                              */
/* ------------------------------------------------------------------ */

static const char *ALGO_PAGES[8] = {"Transforms", "Hierarchy", "Bezier", "Kinematics",
                                    "Projection", "Collision", "Clipping", "Depth/Light"};

static int demo_product(const Simulation *s)
{
    for (int pass = 0; pass < 2; ++pass)
        for (int i = 0; i < SIM_MAX_PRODUCTS; ++i) {
            const Product *p = &s->products[i];
            if (!p->active) continue;
            if (pass == 0 && !(p->holder == HOLDER_CONVEYOR && p->holder_index == CONV_C3)) continue;
            return i;
        }
    return -1;
}

/* Determinant by Gaussian elimination (for the manipulability measure). */
static float determinant(int n, float *A)
{
    float det = 1.0f;
    for (int c = 0; c < n; ++c) {
        int piv = c;
        for (int r = c + 1; r < n; ++r)
            if (fabsf(A[r * n + c]) > fabsf(A[piv * n + c])) piv = r;
        if (fabsf(A[piv * n + c]) < 1e-12f) return 0.0f;
        if (piv != c) {
            for (int k = 0; k < n; ++k) {
                float t = A[c * n + k]; A[c * n + k] = A[piv * n + k]; A[piv * n + k] = t;
            }
            det = -det;
        }
        det *= A[c * n + c];
        for (int r = c + 1; r < n; ++r) {
            float f = A[r * n + c] / A[c * n + c];
            for (int k = c; k < n; ++k) A[r * n + k] -= f * A[c * n + k];
        }
    }
    return det;
}

static void para(UI *ui, float x, float *y, const char *text)
{
    ui_text(ui, x, *y, FONT_SMALL, UI_TEXT_DIM, text);
    *y += 16;
}

static void clip_demo(Application *app, Rect area)
{
    UI *ui = &app->ui;
    const FactoryScene *sc = &app->scene;
    ClipRect win = app->clip_window;
    /* world (x, z) -> panel coordinates */
    float sx = area.w / 56.0f, sz = area.h / 38.0f, s = fminf(sx, sz);
    float ox = area.x + area.w * 0.5f, oz = area.y + area.h * 0.5f;
#define MX(wx) (ox + (wx) * s)
#define MZ(wz) (oz + (wz) * s)
    ui_fill(ui, area, UI_PANEL_DARK);
    ui_frame(ui, area, UI_BORDER, 1.0f);
    ClipRect r = {MX(win.xmin), MZ(win.ymin), MX(win.xmax), MZ(win.ymax)};
    app->clip_stats.accepted = app->clip_stats.clipped = app->clip_stats.rejected = 0;

    float segs[256][4];
    int n = 0;
    AABB b = sc->building;
    float bx[5] = {b.min.x, b.max.x, b.max.x, b.min.x, b.min.x}, bz[5] = {b.min.z, b.min.z, b.max.z, b.max.z, b.min.z};
    for (int i = 0; i < 4; ++i) { segs[n][0] = bx[i]; segs[n][1] = bz[i]; segs[n][2] = bx[i + 1]; segs[n][3] = bz[i + 1]; n++; }
    for (int c = 0; c < CONV_COUNT; ++c) {
        const Conveyor *cv = &app->sim.conveyors[c];
        int k = cv->curved ? 8 : 1;
        for (int i = 0; i < k && n < 256; ++i) {
            Vec3 p0 = conveyor_point(cv, cv->length * (float)i / (float)k);
            Vec3 p1 = conveyor_point(cv, cv->length * (float)(i + 1) / (float)k);
            segs[n][0] = p0.x; segs[n][1] = p0.z; segs[n][2] = p1.x; segs[n][3] = p1.z; n++;
        }
    }
    for (int z = 0; z < sc->zone_count && n < 252; ++z) {
        AABB zb = sc->zones[z].bounds;
        if (!aabb_is_valid(zb)) continue;
        float xs[5] = {zb.min.x, zb.max.x, zb.max.x, zb.min.x, zb.min.x}, zs[5] = {zb.min.z, zb.min.z, zb.max.z, zb.max.z, zb.min.z};
        for (int i = 0; i < 4; ++i) { segs[n][0] = xs[i]; segs[n][1] = zs[i]; segs[n][2] = xs[i + 1]; segs[n][3] = zs[i + 1]; n++; }
    }
    for (int i = 0; i < n; ++i) {
        float x0 = MX(segs[i][0]), y0 = MZ(segs[i][1]), x1 = MX(segs[i][2]), y1 = MZ(segs[i][3]);
        ui_line(ui, x0, y0, x1, y1, 1.0f, ui_alpha(UI_TEXT_DIM, 0.25f)); /* unclipped, faint */
        ClipOutcome out;
        if (cs_clip_line(&x0, &y0, &x1, &y1, &r, &out)) {
            ui_line(ui, x0, y0, x1, y1, 2.0f, out == CLIP_CLIPPED ? UI_YELLOW : UI_GREEN);
            if (out == CLIP_CLIPPED) app->clip_stats.clipped++;
            else app->clip_stats.accepted++;
        } else {
            app->clip_stats.rejected++;
        }
    }
    ui_frame(ui, ui_rect_make(r.xmin, r.ymin, r.xmax - r.xmin, r.ymax - r.ymin), UI_BLUE, 1.5f);
#undef MX
#undef MZ
}

void screen_algorithms_ui(Application *app)
{
    UI *ui = &app->ui;
    Simulation *s = &app->sim;
    Renderer *rd = &app->renderer;
    float W = ui->width;
    Rect p = ui_rect_make(W - 492, TOP_BAR + 10, 480, ui->height - TOP_BAR - STATUS_BAR - 20);
    ui_panel(ui, p, "ALGORITHM DEMONSTRATION");
    float x = p.x + 12, w = p.w - 24, y = p.y + 34;
    float tw = (w - 3 * 4) / 4.0f;
    for (int i = 0; i < 8; ++i)
        if (ui_button(ui, ui_rect_make(x + (tw + 4) * (float)(i % 4), y + 28.0f * (float)(i / 4), tw, 24),
                      ALGO_PAGES[i], app->algo_page == i ? BUTTON_SELECTED : BUTTON_NORMAL))
            app->algo_page = i;
    y += 64;

    switch (app->algo_page) {
    case 0: {
        int i = demo_product(s);
        para(ui, x, &y, "Product pose M = T * Ry(yaw) * S, applied to every vertex: p' = M p");
        if (i < 0) { para(ui, x, &y, "Waiting for a product on the line..."); break; }
        const Product *pr = &s->products[i];
        Vec3 t = mat4_get_translation(pr->transform);
        float yaw = atan2f(-pr->transform.m[2], pr->transform.m[0]);
        float sy = pr->box_scale > 0 ? pr->box_scale : 1.0f;
        ui_textf(ui, x, y, FONT_BOLD, UI_YELLOW, "P-%04d  %s  (%s)", pr->id, product_category_name(pr->category),
                 product_stage_name(pr->stage));
        y += 22;
        draw_matrix(ui, x, y, "Translation T", transform_translation_v(t));
        draw_matrix(ui, x + 236, y, "Rotation Ry(yaw)", transform_rotation_y(yaw));
        y += 92;
        draw_matrix(ui, x, y, "Scaling S (carton forming)", transform_scaling(1, sy, 1));
        Mat4 m = transform_trs(t, transform_rotation_y(yaw), vec3(1, sy, 1));
        draw_matrix(ui, x + 236, y, "Composite M = T R S", m);
        y += 92;
        Vec3 corner = vec3(0.15f, 0.20f, 0.12f), wc = mat4_transform_point(m, corner);
        ui_textf(ui, x, y, FONT_MONO, UI_TEXT, "corner (%.2f, %.2f, %.2f) -> (%.2f, %.2f, %.2f)", corner.x, corner.y,
                 corner.z, wc.x, wc.y, wc.z);
        y += 24;
        draw_matrix(ui, x, y, "CNC spindle Ry(angle)", transform_rotation_y(s->anim.cnc_spindle_angle));
        draw_matrix(ui, x + 236, y, "Belt roller R(-Z, travel / r)",
                    transform_rotation_axis(vec3(0, 0, -1), fmodf(s->conveyors[CONV_C1].travel / 0.05f, 2 * MATH_PI)));
        break;
    }
    case 1: {
        const Robot *r = &s->robots[0];
        para(ui, x, &y, "Each part's world matrix = parent's world matrix * its local matrix.");
        para(ui, x, &y, "Robot 01 chain: Base -> J1 -> J2 -> J3 -> J4 -> J5 -> J6 -> jaws / TCP");
        y += 6;
        for (int j = 0; j < KIN_DOF; ++j) {
            Vec3 o = mat4_get_translation(r->frames[j]);
            row(ui, x, y, w, JOINT_NAMES[j], UI_TEXT, "q=%7.1f  at %6.2f %6.2f %6.2f", RAD2DEG(r->q[j]), o.x, o.y, o.z);
            y += 19;
        }
        Vec3 o = mat4_get_translation(r->frames[KIN_DOF]);
        row(ui, x, y, w, "TCP", UI_YELLOW, "at %6.2f %6.2f %6.2f", o.x, o.y, o.z);
        y += 26;
        draw_matrix(ui, x, y, "J3 world = Base A1 A2 A3", r->frames[2]);
        draw_matrix(ui, x + 236, y, "Left jaw local (slides on Z)", gripper_jaw_local(&r->gripper, 0));
        y += 92;
        para(ui, x, &y, "Moving J2 moves every child: the elbow, wrist, gripper and the part it holds.");
        break;
    }
    case 2: {
        const Conveyor *cv = &s->conveyors[CONV_CV];
        const Bezier3 *b = &cv->path.curve;
        para(ui, x, &y, "Cubic Bezier: B(t) = (1-t)^3 P0 + 3(1-t)^2 t P1 + 3(1-t) t^2 P2 + t^3 P3");
        para(ui, x, &y, "Used for the roller curve CV, robot lifts, camera flights and the cinematic.");
        y += 6;
        for (int i = 0; i < 4; ++i) {
            char label[8];
            snprintf(label, sizeof(label), "P%d", i);
            row(ui, x, y, w, label, UI_TEXT, "%7.3f %7.3f %7.3f", b->p[i].x, b->p[i].y, b->p[i].z);
            y += 19;
        }
        Vec3 bern = bezier_eval(b, 0.5f), cast = bezier_eval_casteljau(b, 0.5f), tan = bezier_tangent(b, 0.5f);
        row(ui, x, y, w, "B(0.5) Bernstein", UI_GREEN, "%7.3f %7.3f %7.3f", bern.x, bern.y, bern.z); y += 19;
        row(ui, x, y, w, "B(0.5) de Casteljau", UI_GREEN, "%7.3f %7.3f %7.3f", cast.x, cast.y, cast.z); y += 19;
        row(ui, x, y, w, "B'(0.5) tangent", UI_TEXT, "%7.3f %7.3f %7.3f", tan.x, tan.y, tan.z); y += 19;
        row(ui, x, y, w, "Arc length (64-sample LUT)", UI_YELLOW, "%.3f m", cv->length); y += 19;
        row(ui, x, y, w, "Quarter circle 2 pi r / 4", UI_TEXT, "%.3f m", 2 * MATH_PI * 1.6f / 4); y += 26;
        para(ui, x, &y, "Products move at constant speed by inverting s(t) with the lookup table.");
        para(ui, x, &y, "3D view: control polygon (grey), curve (cyan), robot trajectory (yellow).");
        if (!app->camera.flying && ui_button(ui, ui_rect_make(x, y + 6, 200, 26), "Fly camera to curve", BUTTON_NORMAL)) {
            OrbitPose pose = {vec3_lerp(b->p[0], b->p[3], 0.5f), DEG2RAD(30), DEG2RAD(50), 6.0f};
            camera_fly_to(&app->camera, pose, 1.2f);
        }
        break;
    }
    case 3: {
        const Robot *r = &s->robots[0];
        para(ui, x, &y, "Forward: T0-6 = Base A1(q1) ... A6(q6) T_tcp");
        para(ui, x, &y, "Inverse: dq = J^T (J J^T + lambda^2 I)^-1 e   (damped least squares)");
        y += 4;
        row(ui, x, y, w, "q (deg)", UI_TEXT, "%5.0f %5.0f %5.0f %5.0f %5.0f %5.0f", RAD2DEG(r->q[0]), RAD2DEG(r->q[1]),
            RAD2DEG(r->q[2]), RAD2DEG(r->q[3]), RAD2DEG(r->q[4]), RAD2DEG(r->q[5]));
        y += 22;
        float J[6][KIN_DOF];
        kin_jacobian(&r->geom, r->base, r->q, J);
        ui_text(ui, x, y, FONT_SMALL, UI_TEXT_DIM, "Geometric Jacobian J (rows vx vy vz wx wy wz)");
        y += 16;
        for (int i = 0; i < 6; ++i) {
            ui_textf(ui, x, y, FONT_MONO, i < 3 ? UI_TEXT : UI_TEXT_DIM, "%7.3f %7.3f %7.3f %7.3f %7.3f %7.3f", J[i][0],
                     J[i][1], J[i][2], J[i][3], J[i][4], J[i][5]);
            y += 15.5f;
        }
        float A[36];
        for (int a = 0; a < 6; ++a)
            for (int c = 0; c < 6; ++c) {
                float sum = 0;
                for (int k = 0; k < KIN_DOF; ++k) sum += J[a][k] * J[c][k];
                A[a * 6 + c] = sum;
            }
        float manip = sqrtf(fmaxf(0.0f, determinant(6, A)));
        y += 8;
        row(ui, x, y, w, "Manipulability sqrt(det J J^T)", manip < 0.01f ? UI_AMBER : UI_GREEN, "%.4f", manip); y += 19;
        row(ui, x, y, w, "Damping lambda", UI_TEXT, "%.3f", r->ik.damping); y += 19;
        row(ui, x, y, w, "Last solve", r->last_ik.converged ? UI_GREEN : UI_AMBER, "%d it, %.2f mm, %.4f rad",
            r->last_ik.iterations, r->last_ik.position_error * 1000, r->last_ik.rotation_error); y += 19;
        row(ui, x, y, w, "Joint limits respected", kin_within_limits(&r->geom, r->q) ? UI_GREEN : UI_RED, "%s",
            kin_within_limits(&r->geom, r->q) ? "yes" : "no");
        y += 19;
        row(ui, x, y, w, "Sequencer step", UI_YELLOW, "%s", robot_step_name(r->step));
        break;
    }
    case 4: {
        Camera *c = &app->camera;
        para(ui, x, &y, "View V = lookAt(eye, target, up); projection P from fov, aspect, near, far.");
        para(ui, x, &y, "Clip = P V M p; NDC = clip / w; depth in [-1, 1] feeds the Z-buffer.");
        y += 4;
        row(ui, x, y, w, "Eye", UI_TEXT, "%7.2f %7.2f %7.2f", c->eye.x, c->eye.y, c->eye.z); y += 19;
        row(ui, x, y, w, "Aspect / near / far", UI_TEXT, "%.3f / %.2f / %.0f", c->aspect, c->znear, c->zfar); y += 22;
        draw_matrix(ui, x, y, "View matrix V", c->view);
        draw_matrix(ui, x + 236, y, c->orthographic ? "Orthographic P" : "Perspective P", c->projection);
        y += 92;
        float fov = RAD2DEG(c->fov_y);
        if (ui_slider(ui, 300, ui_rect_make(x, y, w, 30), "Field of view", &fov, 20.0f, 90.0f, "%.0f deg"))
            c->fov_y = DEG2RAD(fov);
        y += 36;
        if (ui_slider(ui, 301, ui_rect_make(x, y, w, 30), "Near plane", &c->znear, 0.05f, 5.0f, "%.2f m")) {}
        y += 36;
        ui_toggle(ui, ui_rect_make(x, y, w, 20), "Orthographic projection", &c->orthographic);
        break;
    }
    case 5: {
        para(ui, x, &y, "AABB: interval overlap on x, y and z.");
        para(ui, x, &y, "OBB: separating axis theorem, 15 candidate axes (3 + 3 + 9 cross products).");
        y += 4;
        for (int k = 0; k < ROBOT_COUNT; ++k) {
            const Robot *r = &s->robots[k];
            char label[32];
            snprintf(label, sizeof(label), "Robot %02d links vs world", k + 1);
            row(ui, x, y, w, label, r->collision ? UI_RED : UI_GREEN, "%d OBB tests, %s", ROBOT_LINK_COUNT * s->layout.obstacle_count,
                r->collision ? "HIT" : "clear");
            y += 19;
            snprintf(label, sizeof(label), "Robot %02d jaw contact", k + 1);
            row(ui, x, y, w, label, r->gripper.contact ? UI_YELLOW : UI_TEXT_DIM, "%s (%.0f mm)",
                r->gripper.contact ? "CONTACT" : "open", r->gripper.width * 1000.0f);
            y += 19;
        }
        row(ui, x, y, w, "Obstacles from Blender", UI_TEXT, "%d flagged nodes", s->layout.obstacle_count); y += 26;
        para(ui, x, &y, "Grasp: jaws close until their OBBs touch the part's OBB.");
        para(ui, x, &y, "Conveyors keep a minimum gap between parts (queueing).");
        para(ui, x, &y, "Clicking a station casts a ray and tests it against AABBs (slab method).");
        para(ui, x, &y, "3D view: obstacles grey, links green/red, jaws blue/yellow.");
        break;
    }
    case 6: {
        para(ui, x, &y, "Cohen-Sutherland: 4-bit region codes; trivially accept, reject or clip.");
        Rect area = ui_rect_make(x, y + 4, w, 240);
        clip_demo(app, area);
        y += 252;
        row(ui, x, y, w, "Accepted (inside)", UI_GREEN, "%d", app->clip_stats.accepted); y += 19;
        row(ui, x, y, w, "Clipped to window", UI_YELLOW, "%d", app->clip_stats.clipped); y += 19;
        row(ui, x, y, w, "Rejected", UI_TEXT_DIM, "%d", app->clip_stats.rejected); y += 22;
        ClipRect *cw = &app->clip_window;
        float cx = (cw->xmin + cw->xmax) * 0.5f, cz = (cw->ymin + cw->ymax) * 0.5f, hw = (cw->xmax - cw->xmin) * 0.5f;
        bool ch = false;
        ch |= ui_slider(ui, 310, ui_rect_make(x, y, w / 2 - 6, 30), "Window centre x", &cx, -26.0f, 26.0f, "%.1f");
        ch |= ui_slider(ui, 311, ui_rect_make(x + w / 2 + 6, y, w / 2 - 6, 30), "Window centre z", &cz, -17.0f, 17.0f, "%.1f");
        y += 36;
        ch |= ui_slider(ui, 312, ui_rect_make(x, y, w, 30), "Window half width", &hw, 2.0f, 26.0f, "%.1f m");
        if (ch) {
            float hh = hw * 0.75f;
            *cw = (ClipRect){cx - hw, cz - hh, cx + hw, cz + hh};
        }
        break;
    }
    case 7: {
        RenderSettings *rs = &rd->settings;
        para(ui, x, &y, "Hidden-surface removal: OpenGL Z-buffer. Every fragment's depth is");
        para(ui, x, &y, "compared with the stored depth (GL_LESS); nearer fragments overwrite.");
        para(ui, x, &y, "Transparent glass is drawn after opaque geometry with depth writes off.");
        y += 6;
        const char *views[5] = {"Shaded", "Normals", "Depth", "Albedo", "AO only"};
        float vw = (w - 16) / 5.0f;
        for (int i = 0; i < 5; ++i)
            if (ui_button(ui, ui_rect_make(x + (vw + 4) * (float)i, y, vw, 26), views[i],
                          rs->debug_view == i ? BUTTON_SELECTED : BUTTON_NORMAL))
                rs->debug_view = i;
        y += 36;
        para(ui, x, &y, "Blinn-Phong: I = ka Ia + kd (N.L) Il + ks (N.H)^n Il, per light");
        y += 4;
        ui_toggle(ui, ui_rect_make(x, y, w, 20), "Ambient (hemisphere sky / ground)", &rs->ambient); y += 24;
        ui_toggle(ui, ui_rect_make(x, y, w, 20), "Ambient occlusion (SSAO, 16 samples, half res)", &rs->ssao); y += 24;
        ui_toggle(ui, ui_rect_make(x, y, w, 20), "Diffuse (Lambert N.L)", &rs->diffuse); y += 24;
        ui_toggle(ui, ui_rect_make(x, y, w, 20), "Specular (Blinn-Phong N.H)", &rs->specular); y += 24;
        ui_toggle(ui, ui_rect_make(x, y, w, 20), "Shadow mapping (4096 px, 3x3 PCF)", &rs->shadows); y += 24;
        ui_toggle(ui, ui_rect_make(x, y, w, 20), "Wireframe (polygon mode)", &rs->wireframe); y += 24;
        /* feature 10: normal mapping, HDR bloom, floor reflections */
        ui_toggle(ui, ui_rect_make(x, y, w, 20), "Normal maps (tangent space, TBN)", &rs->normal_maps); y += 24;
        ui_toggle(ui, ui_rect_make(x, y, w, 20), "Bloom (HDR, 5-level chain)", &rs->bloom); y += 24;
        ui_toggle(ui, ui_rect_make(x, y, w, 20), "Floor reflections (SSR, half res)", &rs->reflections); y += 30;
        shafts_ui(ui, &app->daylight, rd, x, &y, w); /* feature 11: time of day, light shafts, cascades */
        y += 4;
        row(ui, x, y, w, "Point lights active", UI_TEXT, "%d of %d lamps", rd->lighting.point_count, rd->lighting.lamp_count); y += 19;
        row(ui, x, y, w, "Draw calls / triangles", UI_TEXT, "%d / %d", rd->draw_calls, rd->triangles); y += 19;
        break;
    }
    default: break;
    }
}

void screen_algorithms_overlay(Application *app)
{
    Renderer *rd = &app->renderer;
    Simulation *s = &app->sim;
    switch (app->algo_page) {
    case 0: {
        int i = demo_product(s);
        if (i >= 0) {
            renderer_axes(rd, s->products[i].transform, 0.5f, true);
            OBB b = obb_from_transform(s->products[i].transform, vec3(0, s->layout.product_size.y * 0.5f, 0),
                                       vec3_scale(s->layout.product_size, 0.5f));
            renderer_obb(rd, &b, vec4(1, 0.8f, 0.1f, 1), true);
        }
        break;
    }
    case 1: {
        const Robot *r = &s->robots[0];
        for (int j = 0; j <= KIN_DOF; ++j) renderer_axes(rd, r->frames[j], 0.25f, true);
        for (int j = 0; j < KIN_DOF; ++j)
            renderer_line(rd, mat4_get_translation(r->frames[j]), mat4_get_translation(r->frames[j + 1]),
                          vec4(1, 1, 1, 1), true);
        break;
    }
    case 2: {
        const Bezier3 *b = &s->conveyors[CONV_CV].path.curve;
        Vec3 lift = vec3(0, 0.6f, 0);
        Vec3 poly[4];
        for (int i = 0; i < 4; ++i) poly[i] = vec3_add(b->p[i], lift);
        renderer_polyline(rd, poly, 4, vec4(0.7f, 0.7f, 0.7f, 1), true);
        Vec3 pts[41];
        for (int i = 0; i <= 40; ++i) pts[i] = vec3_add(bezier_eval(b, (float)i / 40.0f), lift);
        renderer_polyline(rd, pts, 41, vec4(0.3f, 0.85f, 1, 1), true);
        for (int i = 0; i < 4; ++i) renderer_axes(rd, transform_translation_v(poly[i]), 0.12f, true);
        for (int k = 0; k < ROBOT_COUNT; ++k)
            if (s->robots[k].path_count > 1)
                renderer_polyline(rd, s->robots[k].path_preview, s->robots[k].path_count, vec4(1, 0.8f, 0.1f, 1), true);
        break;
    }
    case 3:
        for (int j = 0; j <= KIN_DOF; ++j) renderer_axes(rd, s->robots[0].frames[j], 0.25f, true);
        break;
    case 5:
        for (int i = 0; i < s->layout.obstacle_count; ++i)
            renderer_aabb(rd, s->layout.obstacles[i], vec4(0.65f, 0.65f, 0.7f, 0.7f), false);
        for (int k = 0; k < ROBOT_COUNT; ++k) {
            const Robot *r = &s->robots[k];
            for (int l = 0; l < ROBOT_LINK_COUNT; ++l)
                renderer_obb(rd, &r->link_obb[l], r->collision ? vec4(1, 0.2f, 0.2f, 1) : vec4(0.3f, 0.9f, 0.45f, 1), true);
            for (int sd = 0; sd < 2; ++sd) {
                OBB jaw = gripper_jaw_obb(&r->gripper, r->frames[KIN_DOF - 1], sd);
                renderer_obb(rd, &jaw, r->gripper.contact ? vec4(1, 0.8f, 0.1f, 1) : vec4(0.35f, 0.6f, 1, 1), true);
            }
        }
        break;
    default: break;
    }
}
