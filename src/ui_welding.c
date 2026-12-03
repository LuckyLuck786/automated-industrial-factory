/*
 * ui_welding.c - welding cell binding, posing, bead and spark rendering and
 * the Production-screen panel (feature 04).
 */
#include "ui_welding.h"

#include <glad/gl.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "application.h"
#include "transformations.h"

#define CLAMP_OPEN_ANGLE DEG2RAD(70.0f)  /* toggle clamp arm lifted when open */
#define SPARK_RATE 900.0f                /* particles per second while the arc burns */
#define SPARK_SPEED_MIN 1.2f
#define SPARK_SPEED_MAX 4.2f
#define SPARK_SPREAD DEG2RAD(75.0f)
#define SPARK_STREAK_TIME 0.018f         /* streak length = speed * this */
#define SPARK_SEED 0x5EEDu
#define SPARK_VERTEX_FLOATS 8            /* position 3, colour 4, side 1 */
#define ARC_LIGHT_RANGE 5.0f
#define ARC_LIGHT_LIFT 0.05f             /* light sits just above the weld pool */
#define BEAD_TINT 0.55f

static const float ARC_LIGHT_COLOR[3] = {2.6f, 3.0f, 3.6f}; /* bluish white */

/* ------------------------------------------------------------------ */
/* Binding and layout                                                   */
/* ------------------------------------------------------------------ */

static NodeRef find(const FactoryScene *s, const char *name, bool *ok)
{
    for (int m = 0; m < MODEL_COUNT; ++m) {
        int n = model_find_node(&s->models[m], name);
        if (n >= 0) return (NodeRef){m, n};
    }
    fprintf(stderr, "[welding] required node '%s' not found in the exported models\n", name);
    *ok = false;
    return (NodeRef){-1, -1};
}

static ModelNode *node(FactoryScene *s, NodeRef r)
{
    return (r.model >= 0 && r.node >= 0) ? &s->models[r.model].nodes[r.node] : NULL;
}

static const ModelNode *cnode(const FactoryScene *s, NodeRef r)
{
    return (r.model >= 0 && r.node >= 0) ? &s->models[r.model].nodes[r.node] : NULL;
}

bool welding_scene_bind(FactoryScene *s)
{
    bool ok = true;
    WeldingNodes *w = &s->weld;
    static const char *joints[KIN_DOF] = {"J1_Turret", "J2_UpperArm", "J3_Elbow", "J4_Forearm", "J5_Wrist", "J6_Flange"};
    char name[48];
    w->robot_base = find(s, "Robot03_Base", &ok);
    for (int j = 0; j < KIN_DOF; ++j) {
        snprintf(name, sizeof(name), "Robot03_%s", joints[j]);
        w->joint[j] = find(s, name, &ok);
    }
    w->tcp = find(s, "Robot03_TCP", &ok);
    w->torch = find(s, "Robot03_Torch", &ok);
    w->lamp = find(s, "Robot03_StatusLamp", &ok);
    w->turntable = find(s, "Weld_Turntable", &ok);
    w->shuttle = find(s, "Weld_Shuttle", &ok);
    w->fork = find(s, "Weld_ShuttleFork", &ok);
    for (int f = 0; f < WELD_FIXTURES; ++f)
        for (int k = 0; k < WELD_CLAMPS_PER_FIXTURE; ++k) {
            snprintf(name, sizeof(name), "Weld_Clamp_%d%d", f, k);
            w->clamp[f][k] = find(s, name, &ok);
        }
    const Model *pm = &s->models[MODEL_PRODUCTS];
    int frame = model_find_node(pm, "Weld_Frame"), bead = model_find_node(pm, "Weld_Bead");
    if (frame < 0 || bead < 0) {
        fprintf(stderr, "[welding] products.glb is missing Weld_Frame or Weld_Bead\n");
        return false;
    }
    w->mesh_frame = pm->nodes[frame].mesh;
    w->mesh_bead = pm->nodes[bead].mesh;
    w->bead_length = 2.0f * aabb_half(model_node_local_bounds(pm, bead)).x;
    return ok;
}

static Vec3 marker(const FactoryScene *s, const char *name, bool *ok)
{
    bool found = false;
    Vec3 p = scene_marker(s, name, &found);
    if (!found) {
        fprintf(stderr, "[welding] layout marker '%s' not found\n", name);
        *ok = false;
    }
    return p;
}

static bool is_pure_translation(Mat4 m)
{
    Mat4 t = m;
    t.m[12] = t.m[13] = t.m[14] = 0.0f;
    return mat4_near_equal(t, mat4_identity(), 1e-4f);
}

bool welding_scene_layout(const FactoryScene *s, WeldingLayout *L)
{
    bool ok = true;
    memset(L, 0, sizeof(*L));
    const WeldingNodes *w = &s->weld;
    const Model *rm = &s->models[MODEL_ROBOTS];

    /* Robot03: same structure as Robot01/02, torch TCP from the model. */
    const ModelNode *base = cnode(s, w->robot_base);
    if (!base) return false;
    L->robot_base = base->world;
    robot_set_structure(&L->robot_geometry);
    for (int j = 0; j < KIN_DOF; ++j) {
        const ModelNode *n = cnode(s, w->joint[j]);
        if (!is_pure_translation(n->rest_local)) {
            fprintf(stderr, "[welding] %s has a rest rotation; joints must be pure offsets\n", n->name);
            ok = false;
        }
        L->robot_geometry.offset[j] = mat4_get_translation(n->rest_local);
    }
    L->robot_geometry.tcp_offset = mat4_get_translation(cnode(s, w->tcp)->rest_local);
    for (int k = 0; k < ROBOT_LINK_COUNT; ++k) L->robot_link_box[k] = model_node_local_bounds(rm, w->joint[k + 1].node);
    const ModelNode *torch = cnode(s, w->torch);
    AABB tb = aabb_transform(model_node_local_bounds(rm, w->torch.node), torch->rest_local);
    L->robot_link_box[ROBOT_LINK_COUNT - 1] = aabb_merge(L->robot_link_box[ROBOT_LINK_COUNT - 1], tb);
    L->has_link_boxes = true;

    L->turntable = marker(s, "Spot_Weld_Turntable", &ok);
    L->fixture[0] = marker(s, "Spot_Weld_Fixture0", &ok);
    L->fixture[1] = marker(s, "Spot_Weld_Fixture1", &ok);
    L->stand = marker(s, "Spot_Weld_Stand", &ok);
    L->shuttle_rest = mat4_get_translation(cnode(s, w->shuttle)->world);

    /* Workpiece template: size, feet height and seam markers in its own frame. */
    const Model *pm = &s->models[MODEL_PRODUCTS];
    L->frame_size = vec3_scale(aabb_half(model_node_local_bounds(pm, model_find_node(pm, "Weld_Frame"))), 2.0f);
    int rb = model_find_node(pm, "Weld_Frame_RailBottom");
    if (rb < 0) { fprintf(stderr, "[welding] Weld_Frame_RailBottom missing\n"); ok = false; }
    else L->frame_foot_height = mat4_get_translation(pm->nodes[rb].world).y;
    L->shuttle_insert_drop = L->fixture[0].y + L->frame_foot_height - L->shuttle_rest.y;
    for (int j = 0; j < WELD_MAX_SEAMS; ++j) {
        char a[48], b[48];
        snprintf(a, sizeof(a), "Weld_Frame_Seam%d_A", j);
        snprintf(b, sizeof(b), "Weld_Frame_Seam%d_B", j);
        int na = model_find_node(pm, a), nb = model_find_node(pm, b);
        if (na < 0 || nb < 0) break;
        L->seam_a[j] = mat4_get_translation(pm->nodes[na].world);
        L->seam_b[j] = mat4_get_translation(pm->nodes[nb].world);
        L->seam_count++;
    }
    if (L->seam_count == 0) { fprintf(stderr, "[welding] Weld_Frame has no seam markers\n"); ok = false; }

    /* Static cell obstacles: every obstacle-flagged Weld_* node. Turntable
     * mounted parts (screen, fixtures, clamps) move with the table. */
    for (int m = 0; m < MODEL_ROBOTS; ++m) {
        const Model *md = &s->models[m];
        for (int i = 0; i < md->node_count; ++i) {
            const ModelNode *n = &md->nodes[i];
            if (strncmp(n->name, WELD_ZONE_PREFIX, strlen(WELD_ZONE_PREFIX)) != 0) continue;
            AABB b = model_node_bounds(md, i);
            if (!aabb_is_valid(b)) continue;
            bool table = strncmp(n->name, "Weld_Screen", 11) == 0 || strncmp(n->name, "Weld_Fixture", 12) == 0 ||
                         strncmp(n->name, "Weld_Clamp_", 11) == 0;
            if (table && L->table_box_count < WELD_MAX_TABLE_BOXES) L->table_box[L->table_box_count++] = b;
            else if (n->obstacle && L->obstacle_count < WELD_MAX_OBSTACLES) L->obstacles[L->obstacle_count++] = b;
        }
    }
    L->present = ok;
    printf("[welding] layout: %d seams, %d cell obstacles, %d turntable obstacles, torch TCP %.3f m\n", L->seam_count,
           L->obstacle_count, L->table_box_count, vec3_length(L->robot_geometry.tcp_offset));
    return ok;
}

/* ------------------------------------------------------------------ */
/* Posing                                                               */
/* ------------------------------------------------------------------ */

static void set_local(FactoryScene *s, NodeRef r, Mat4 delta)
{
    ModelNode *n = node(s, r);
    if (n) n->local = mat4_multiply(n->rest_local, delta);
}

void welding_scene_apply(FactoryScene *s, const Simulation *sim, float time)
{
    const WeldingCell *w = &sim->welding;
    WeldingNodes *wn = &s->weld;
    if (!w->layout.present) return;
    for (int j = 0; j < KIN_DOF; ++j)
        set_local(s, wn->joint[j], transform_rotation_axis(w->robot.geom.axis[j], w->robot.q[j]));
    set_local(s, wn->turntable, transform_rotation_y(w->table_angle));
    for (int f = 0; f < WELD_FIXTURES; ++f)
        for (int k = 0; k < WELD_CLAMPS_PER_FIXTURE; ++k)
            set_local(s, wn->clamp[f][k], transform_rotation_axis(vec3(0, 0, 1), CLAMP_OPEN_ANGLE * (1.0f - w->clamp[f])));
    Vec3 d = vec3_sub(w->shuttle_pos, w->layout.shuttle_rest);
    set_local(s, wn->shuttle, transform_translation(d.x, 0.0f, d.z));
    set_local(s, wn->fork, transform_translation(0.0f, d.y, 0.0f));
    ModelNode *lamp = node(s, wn->lamp);
    if (lamp) {
        MachineState st = sim->run == SIM_ESTOP ? MACHINE_STOPPED
                        : w->robot_state != WR_HOME ? MACHINE_WORKING
                        : (w->stand_count >= WELD_STAND_CAPACITY ? MACHINE_WAITING : MACHINE_IDLE);
        lamp->emissive_set = true;
        scene_state_color(st, time, lamp->emissive);
    }
}

/* ------------------------------------------------------------------ */
/* Frames, beads, sparks and the arc light                              */
/* ------------------------------------------------------------------ */

static void submit_bead(Renderer *r, const Model *pm, const WeldingNodes *wn, Vec3 a, Vec3 b, Vec3 normal,
                        const float *glow)
{
    Vec3 x = vec3_sub(b, a);
    float len = vec3_length(x);
    if (len <= 1e-5f) return;
    x = vec3_scale(x, 1.0f / len);
    Vec3 z = vec3_normalize(vec3_cross(x, normal));
    Vec3 y = vec3_cross(z, x);
    Mat4 m = transform_from_basis(x, y, z, vec3_scale(vec3_add(a, b), 0.5f));
    m = mat4_multiply(m, transform_scaling(len / wn->bead_length, 1.0f, 1.0f));
    const float tint[4] = {BEAD_TINT, BEAD_TINT, BEAD_TINT, 1.0f};
    renderer_submit(r, pm, wn->mesh_bead, m, glow ? (const float[4]){1, 1, 1, 1} : tint, glow, false);
}

void ui_welding_submit(Application *app)
{
    const WeldingCell *w = &app->sim.welding;
    const WeldingNodes *wn = &app->scene.weld;
    if (!w->layout.present) return;
    Renderer *r = &app->renderer;
    const Model *pm = &app->scene.models[MODEL_PRODUCTS];
    const float white[4] = {1, 1, 1, 1};
    for (int i = 0; i < WELD_MAX_FRAMES; ++i) {
        const WeldFrame *f = &w->frames[i];
        if (!f->active) continue;
        renderer_submit(r, pm, wn->mesh_frame, f->transform, white, NULL, true);
        Vec3 normal = vec3_normalize(mat4_get_column3(f->transform, 1));
        for (int j = 0; j < w->layout.seam_count; ++j) {
            Vec3 a, b;
            welding_seam_world(w, f, j, &a, &b);
            /* Bead grows from the end the robot started at. */
            const float *bt = f->bead_time[j];
            if (f->seam_reversed[j]) { Vec3 t = a; a = b; b = t; }
            /* Cooled prefix as one instance, glowing segments one by one. */
            int k = 0;
            while (k < WELD_BEAD_SEGMENTS && bt[k] >= 0.0f && (float)w->time - bt[k] >= WELD_COOL_TIME) ++k;
            if (k > 0) submit_bead(r, pm, wn, a, vec3_lerp(a, b, (float)k / WELD_BEAD_SEGMENTS), normal, NULL);
            for (; k < WELD_BEAD_SEGMENTS && bt[k] >= 0.0f; ++k) {
                float glow[3];
                welding_bead_glow((float)w->time - bt[k], glow);
                submit_bead(r, pm, wn, vec3_lerp(a, b, (float)k / WELD_BEAD_SEGMENTS),
                            vec3_lerp(a, b, (float)(k + 1) / WELD_BEAD_SEGMENTS), normal, glow);
            }
        }
    }
}

static void build_streaks(WeldingView *v, Vec3 eye)
{
    v->vert_count = 0;
    for (int i = 0; i < v->sparks.count; ++i) {
        const Particle *p = &v->sparks.p[i];
        Vec3 head = p->position, tail = vec3_sub(p->position, vec3_scale(p->velocity, SPARK_STREAK_TIME));
        Vec3 dir = vec3_sub(head, tail);
        Vec3 side = vec3_cross(dir, vec3_sub(eye, head));
        float sl = vec3_length(side);
        if (sl < 1e-6f) continue;
        side = vec3_scale(side, p->size * 0.5f / sl);
        float c[4];
        particles_color(p->age / p->life, c);
        Vec3 q[4] = {vec3_sub(tail, side), vec3_add(tail, side), vec3_add(head, side), vec3_sub(head, side)};
        const float sides[4] = {-1, 1, 1, -1};
        const int idx[6] = {0, 1, 2, 0, 2, 3};
        for (int k = 0; k < 6; ++k) {
            float *o = v->verts + (size_t)v->vert_count * SPARK_VERTEX_FLOATS;
            o[0] = q[idx[k]].x; o[1] = q[idx[k]].y; o[2] = q[idx[k]].z;
            o[3] = c[0]; o[4] = c[1]; o[5] = c[2]; o[6] = c[3];
            o[7] = sides[idx[k]];
            v->vert_count++;
        }
    }
}

/* Renderer effect hook: runs inside the HDR blend pass (depth test on, no depth writes). */
static void draw_sparks(void *ctx, const Renderer *r)
{
    WeldingView *v = ctx;
    build_streaks(v, r->camera_pos);
    if (v->vert_count == 0) return;
    glUseProgram(v->prog);
    glUniformMatrix4fv(glGetUniformLocation(v->prog, "u_view_projection"), 1, GL_FALSE, r->view_projection.m);
    glBlendFuncSeparate(GL_ONE, GL_ONE, GL_ZERO, GL_ONE); /* additive colour, keep the target alpha */
    glBindVertexArray(v->vao);
    glBindBuffer(GL_ARRAY_BUFFER, v->vbo);
    glBufferSubData(GL_ARRAY_BUFFER, 0, (GLsizeiptr)((size_t)v->vert_count * SPARK_VERTEX_FLOATS * sizeof(float)), v->verts);
    glDrawArrays(GL_TRIANGLES, 0, v->vert_count);
    glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
    glBindVertexArray(0);
}

bool ui_welding_init(Application *app)
{
    WeldingView *v = &app->weld_view;
    memset(v, 0, sizeof(*v));
    particles_init(&v->sparks, SPARK_SEED);
    const WeldingLayout *L = &app->layout.welding;
    particles_add_plane(&v->sparks, 0.0f, 1.0f, 0.0f, 0.0f, 0.0f); /* floor (infinite) */
    if (L->present) {
        Vec3 c = L->turntable;
        float half = vec3_distance(L->fixture[0], L->fixture[1]); /* deck radius is about one fixture spacing */
        particles_add_plane(&v->sparks, c.y, c.x - half, c.x + half, c.z - half, c.z + half);
        Vec3 f = L->fixture[1];
        Vec3 hs = vec3_scale(L->frame_size, 0.5f);
        particles_add_plane(&v->sparks, f.y + L->frame_size.y, f.x - hs.x, f.x + hs.x, f.z - hs.z, f.z + hs.z);
    }
    v->prog = renderer_load_program(app->root, "particles.vert", "particles.frag");
    if (!v->prog) {
        fprintf(stderr, "[welding] particle shaders failed to build\n");
        return false;
    }
    size_t bytes = (size_t)PARTICLE_CAPACITY * 6 * SPARK_VERTEX_FLOATS * sizeof(float);
    v->verts = malloc(bytes);
    if (!v->verts) {
        fprintf(stderr, "[welding] out of memory for spark vertices\n");
        return false;
    }
    glGenVertexArrays(1, &v->vao);
    glGenBuffers(1, &v->vbo);
    glBindVertexArray(v->vao);
    glBindBuffer(GL_ARRAY_BUFFER, v->vbo);
    glBufferData(GL_ARRAY_BUFFER, (GLsizeiptr)bytes, NULL, GL_DYNAMIC_DRAW);
    GLsizei stride = SPARK_VERTEX_FLOATS * sizeof(float);
    glEnableVertexAttribArray(0);
    glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, stride, (void *)0);
    glEnableVertexAttribArray(1);
    glVertexAttribPointer(1, 4, GL_FLOAT, GL_FALSE, stride, (void *)(3 * sizeof(float)));
    glEnableVertexAttribArray(2);
    glVertexAttribPointer(2, 1, GL_FLOAT, GL_FALSE, stride, (void *)(7 * sizeof(float)));
    glBindVertexArray(0);
    app->renderer.effect_fn = draw_sparks;
    app->renderer.effect_ctx = v;
    return true;
}

void ui_welding_shutdown(Application *app)
{
    WeldingView *v = &app->weld_view;
    if (v->vbo) glDeleteBuffers(1, &v->vbo);
    if (v->vao) glDeleteVertexArrays(1, &v->vao);
    if (v->prog) glDeleteProgram(v->prog);
    free(v->verts);
    v->verts = NULL;
    app->renderer.effect_fn = NULL;
}

void ui_welding_frame(Application *app, float dt)
{
    WeldingView *v = &app->weld_view;
    const WeldingCell *w = &app->sim.welding;
    bool running = app->sim.run == SIM_RUNNING;
    bool arc = w->layout.present && w->arc_on && running;
    if (running) {
        if (arc) {
            /* Sparks leave the pool away from the torch, mostly upwards and backwards. */
            Vec3 dir = vec3_normalize(vec3_add(vec3_scale(w->torch_axis, -1.0f), vec3(0, 0.6f, 0)));
            particles_emit(&v->sparks, w->arc_point, dir, SPARK_SPREAD, SPARK_SPEED_MIN, SPARK_SPEED_MAX, SPARK_RATE, dt);
        }
        particles_update(&v->sparks, dt);
    }
    /* Arc flicker: sum of incommensurate sines, never dark while the arc burns. */
    float t = (float)app->wall_time;
    v->flicker = 0.75f + 0.15f * sinf(t * 97.0f) + 0.10f * sinf(t * 151.0f + 1.3f);
    Vec3 color = vec3(ARC_LIGHT_COLOR[0] * v->flicker, ARC_LIGHT_COLOR[1] * v->flicker, ARC_LIGHT_COLOR[2] * v->flicker);
    lighting_set_extra_light(&app->renderer.lighting, arc, vec3_add(w->arc_point, vec3(0, ARC_LIGHT_LIFT, 0)), color,
                             ARC_LIGHT_RANGE);
}

/* ------------------------------------------------------------------ */
/* Panel                                                                */
/* ------------------------------------------------------------------ */

bool ui_welding_is_zone(const FactoryScene *s, int zone)
{
    return zone >= 0 && zone < s->zone_count && strcmp(s->zones[zone].prefix, WELD_ZONE_PREFIX) == 0;
}

int ui_welding_zone(const FactoryScene *s)
{
    for (int i = 0; i < s->zone_count; ++i)
        if (ui_welding_is_zone(s, i)) return i;
    return -1;
}

static void pair(UI *ui, float x, float y, float w, const char *label, const char *value, Color c)
{
    ui_text(ui, x, y, FONT_SMALL, UI_TEXT_DIM, label);
    ui_text_right(ui, x + w, y, FONT_BOLD, c, value);
}

void ui_welding_panel(Application *app, Rect r)
{
    UI *ui = &app->ui;
    const WeldingCell *w = &app->sim.welding;
    ui_panel(ui, r, "ROBOTIC WELDING CELL");
    float x = r.x + 12, wd = r.w - 24, y = r.y + 34;
    if (!w->layout.present) {
        ui_text(ui, x, y, FONT_BODY, UI_TEXT_DIM, "No welding cell in this layout");
        return;
    }
    Color sc = w->arc_on ? UI_YELLOW : (w->robot_state != WR_HOME || w->table_state != WT_IDLE) ? UI_GREEN : UI_BLUE;
    ui_lamp(ui, x + 4, y + 8, sc);
    ui_text(ui, x + 16, y, FONT_BOLD, sc, welding_status_text(w));
    ui_text_right(ui, x + wd, y + 2, FONT_SMALL, w->arc_on ? UI_YELLOW : UI_TEXT_DIM, w->arc_on ? "ARC ON" : "ARC OFF");
    y += 22;
    float hw = (wd - 16) * 0.5f;
    char buf[48];
    int seam_shown = w->robot_state == WR_HOME ? 0 : w->seam + 1;
    snprintf(buf, sizeof(buf), "%d / %d", seam_shown > w->seam_total ? w->seam_total : seam_shown,
             w->seam_total ? w->seam_total : w->layout.seam_count);
    pair(ui, x, y, hw, "Seam", buf, UI_TEXT);
    snprintf(buf, sizeof(buf), "%.1f s", w->arc_time);
    pair(ui, x + hw + 16, y, hw, "Arc time", buf, UI_TEXT);
    y += 18;
    snprintf(buf, sizeof(buf), "%.2f m", w->wire_used);
    pair(ui, x, y, hw, "Wire used", buf, UI_TEXT);
    snprintf(buf, sizeof(buf), "%d", w->frames_delivered);
    pair(ui, x + hw + 16, y, hw, "Frames done", buf, UI_YELLOW);
    y += 18;
    snprintf(buf, sizeof(buf), "%d / %d", w->stand_count, WELD_STAND_CAPACITY);
    pair(ui, x, y, hw, "Stand", buf, w->stand_count >= WELD_STAND_CAPACITY ? UI_AMBER : UI_TEXT);
    pair(ui, x + hw + 16, y, hw, "Shuttle", welding_shuttle_state_name(w->shuttle_state), UI_TEXT);
    y += 18;
    snprintf(buf, sizeof(buf), "%.0f deg", RAD2DEG(fmodf(w->table_angle, 2.0f * MATH_PI)));
    pair(ui, x, y, hw, "Positioner", buf, UI_TEXT);
    snprintf(buf, sizeof(buf), "%.2f mm", w->max_weld_error * 1000.0f);
    pair(ui, x + hw + 16, y, hw, "Seam IK max", buf, w->max_weld_error < WELD_IK_TOLERANCE ? UI_GREEN : UI_RED);
    y += 18;
    pair(ui, x, y, hw, "Light curtain", w->op_state == WO_LOADING ? "OPERATOR IN" : "CLEAR",
         w->op_state == WO_LOADING ? UI_AMBER : UI_GREEN);
    snprintf(buf, sizeof(buf), "%d", w->collision_steps);
    pair(ui, x + hw + 16, y, hw, "Collisions", buf, w->collision_steps ? UI_RED : UI_GREEN);
    y += 24;
    ui_text(ui, x, y, FONT_SMALL, UI_TEXT_DIM, "ROBOT 03 JOINTS (deg)");
    y += 16;
    ui_textf(ui, x, y, FONT_MONO, UI_TEXT, "%+6.1f %+6.1f %+6.1f", RAD2DEG(w->robot.q[0]), RAD2DEG(w->robot.q[1]),
             RAD2DEG(w->robot.q[2]));
    y += 16;
    ui_textf(ui, x, y, FONT_MONO, UI_TEXT, "%+6.1f %+6.1f %+6.1f", RAD2DEG(w->robot.q[3]), RAD2DEG(w->robot.q[4]),
             RAD2DEG(w->robot.q[5]));
}
