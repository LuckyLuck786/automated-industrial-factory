/*
 * ui_asrs.c - AS/RS node binding, marker layout, node posing and the
 * Production-screen panel (crane state, axes, cycles, rack occupancy map).
 */
#include "ui_asrs.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

#include "application.h"
#include "transformations.h"

static const char SIDE_CODE[ASRS_SIDES] = {'S', 'N'};

#define MAP_CELL_W 16.0f
#define MAP_CELL_H 10.0f
#define MAP_GAP 2.0f

static NodeRef find(const FactoryScene *s, const char *name, bool *ok)
{
    for (int m = 0; m < MODEL_COUNT; ++m) {
        int n = model_find_node(&s->models[m], name);
        if (n >= 0) return (NodeRef){m, n};
    }
    fprintf(stderr, "[asrs] required node '%s' not found in the exported models\n", name);
    *ok = false;
    return (NodeRef){-1, -1};
}

static ModelNode *node(FactoryScene *s, NodeRef r)
{
    return (r.model >= 0 && r.node >= 0) ? &s->models[r.model].nodes[r.node] : NULL;
}

static void slot_key(int i, char *buf, size_t n)
{
    int level = i % ASRS_LEVELS, bay = (i / ASRS_LEVELS) % ASRS_BAYS, side = i / (ASRS_LEVELS * ASRS_BAYS);
    snprintf(buf, n, "%c%d_L%d", SIDE_CODE[side], bay, level);
}

bool asrs_scene_bind(FactoryScene *s)
{
    bool ok = true;
    AsrsNodes *a = &s->asrs;
    a->mast = find(s, "ASRS_Crane_Mast", &ok);
    a->carriage = find(s, "ASRS_Crane_Carriage", &ok);
    a->fork_mid = find(s, "ASRS_Crane_ForkMid", &ok);
    a->fork_top = find(s, "ASRS_Crane_ForkTop", &ok);
    a->load = find(s, "ASRS_Crane_Load", &ok);
    a->lamp = find(s, "ASRS_StatusLamp", &ok);
    char name[48], key[16];
    for (int i = 0; i < ASRS_SLOT_COUNT; ++i) {
        slot_key(i, key, sizeof(key));
        snprintf(name, sizeof(name), "ASRS_Bin_%s", key);
        a->bin[i] = find(s, name, &ok);
    }
    for (int i = 0; i < ASRS_POOL_BINS; ++i) {
        snprintf(name, sizeof(name), "ASRS_Pool_%d", i);
        a->pool[i] = find(s, name, &ok);
    }
    /* The Blender slot grid must match ASRS_BAYS x ASRS_LEVELS exactly. */
    if (model_find_node(&s->models[MODEL_FACTORY], "Spot_ASRS_S7_L0") >= 0 ||
        model_find_node(&s->models[MODEL_FACTORY], "Spot_ASRS_S0_L6") >= 0) {
        fprintf(stderr, "[asrs] the model has more rack slots than ASRS_BAYS x ASRS_LEVELS\n");
        ok = false;
    }
    return ok;
}

static Vec3 marker(const FactoryScene *s, const char *name, bool *ok)
{
    bool found = false;
    Vec3 p = scene_marker(s, name, &found);
    if (!found) {
        fprintf(stderr, "[asrs] layout marker '%s' not found in factory.glb\n", name);
        *ok = false;
    }
    return p;
}

bool asrs_scene_layout(const FactoryScene *s, AsrsLayout *L)
{
    bool ok = true;
    memset(L, 0, sizeof(*L));
    char name[48], key[16];
    for (int i = 0; i < ASRS_SLOT_COUNT; ++i) {
        slot_key(i, key, sizeof(key));
        snprintf(name, sizeof(name), "Spot_ASRS_%s", key);
        L->slot[i] = marker(s, name, &ok);
    }
    L->home = marker(s, "Spot_ASRS_Home", &ok);
    L->out_drop = marker(s, "Spot_ASRS_PD_Drop", &ok);
    L->out_end = marker(s, "Spot_ASRS_PD", &ok);
    L->in_entry = marker(s, "Spot_ASRS_In_Entry", &ok);
    L->in_pick = marker(s, "Spot_ASRS_In_Pick", &ok);
    L->present = ok;
    return ok;
}

static void set_delta(FactoryScene *s, NodeRef r, Vec3 d)
{
    ModelNode *n = node(s, r);
    if (n) n->local = mat4_multiply(n->rest_local, transform_translation_v(d));
}

static MachineState crane_state(const Simulation *sim)
{
    if (sim->run == SIM_ESTOP) return MACHINE_STOPPED;
    if (sim->run != SIM_RUNNING) return MACHINE_IDLE;
    if (sim->asrs.phase == ASRS_WAIT_LANE) return MACHINE_WAITING;
    return sim->asrs.phase == ASRS_IDLE ? MACHINE_IDLE : MACHINE_WORKING;
}

static void lane_bins(FactoryScene *s, const AsrsLane *lane, Vec3 a, Vec3 b, int first)
{
    for (int k = 0; k < ASRS_LANE_CAPACITY; ++k) {
        ModelNode *n = node(s, s->asrs.pool[first + k]);
        if (!n) continue;
        n->visible = k < lane->count;
        if (n->visible) n->local = transform_translation_v(asrs_lane_point(lane, k, a, b));
    }
}

void asrs_scene_apply(FactoryScene *s, const Simulation *sim, float time)
{
    const Asrs *a = &sim->asrs;
    const AsrsNodes *nd = &s->asrs;
    if (!a->layout.present) return;
    const Vec3 home = a->layout.home;
    float half_fork = 0.5f * a->axis[ASRS_AXIS_FORK].pos; /* two telescopic stages share the stroke */
    set_delta(s, nd->mast, vec3(a->axis[ASRS_AXIS_TRAVEL].pos - home.x, 0, 0));
    set_delta(s, nd->carriage, vec3(0, a->axis[ASRS_AXIS_LIFT].pos - home.y, 0));
    set_delta(s, nd->fork_mid, vec3(0, 0, -half_fork)); /* fork + = Blender +Y = world -Z */
    set_delta(s, nd->fork_top, vec3(0, 0, -half_fork));
    ModelNode *load = node(s, nd->load);
    if (load) load->visible = a->held_bin >= 0;
    for (int i = 0; i < ASRS_SLOT_COUNT; ++i) {
        ModelNode *n = node(s, nd->bin[i]);
        if (n) n->visible = a->slots[i].bin >= 0;
    }
    lane_bins(s, &a->out_lane, a->layout.out_drop, a->layout.out_end, 0);
    lane_bins(s, &a->in_lane, a->layout.in_entry, a->layout.in_pick, ASRS_LANE_CAPACITY);
    ModelNode *lamp = node(s, nd->lamp);
    if (lamp) {
        lamp->emissive_set = true;
        scene_state_color(crane_state(sim), time, lamp->emissive);
    }
}

bool ui_asrs_is_zone(const FactoryScene *s, int zone)
{
    return zone >= 0 && zone < s->zone_count && strcmp(s->zones[zone].prefix, ASRS_ZONE_PREFIX) == 0;
}

int ui_asrs_zone(const FactoryScene *s)
{
    for (int i = 0; i < s->zone_count; ++i)
        if (ui_asrs_is_zone(s, i)) return i;
    return -1;
}

/* ------------------------------------------------------------------ */
/* Panel                                                                */
/* ------------------------------------------------------------------ */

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

static void pair(UI *ui, float x, float y, float w, const char *label, const char *value, Color c)
{
    ui_text(ui, x, y, FONT_SMALL, UI_TEXT_DIM, label);
    ui_text_right(ui, x + w, y, FONT_BOLD, c, value);
}

static void rack_map(UI *ui, const Asrs *a, int side, float x, float y)
{
    ui_text(ui, x, y, FONT_SMALL, UI_TEXT_DIM, side == 0 ? "SOUTH ROW" : "NORTH ROW");
    y += 16;
    for (int bay = 0; bay < ASRS_BAYS; ++bay) {
        for (int level = 0; level < ASRS_LEVELS; ++level) {
            const AsrsSlot *sl = &a->slots[asrs_slot_index(side, bay, level)];
            Rect c = ui_rect_make(x + (float)bay * (MAP_CELL_W + MAP_GAP),
                                  y + (float)(ASRS_LEVELS - 1 - level) * (MAP_CELL_H + MAP_GAP), MAP_CELL_W, MAP_CELL_H);
            ui_fill(ui, c, sl->bin >= 0 ? UI_BLUE : UI_PANEL_DARK);
            ui_frame(ui, c, sl->reserved ? UI_YELLOW : UI_BORDER, 1.0f);
        }
    }
    /* Crane position under the grid: the bay columns are evenly spaced, so interpolate. */
    Vec3 first = a->layout.slot[asrs_slot_index(side, 0, 0)];
    Vec3 last = a->layout.slot[asrs_slot_index(side, ASRS_BAYS - 1, 0)];
    float span = last.x - first.x;
    float t = span != 0.0f ? (a->axis[ASRS_AXIS_TRAVEL].pos - first.x) / span : 0.0f;
    float cx = x + MAP_CELL_W * 0.5f + t * (float)(ASRS_BAYS - 1) * (MAP_CELL_W + MAP_GAP);
    float gy = y + (float)ASRS_LEVELS * (MAP_CELL_H + MAP_GAP) + 1.0f;
    ui_fill(ui, ui_rect_make(cx - 5.0f, gy, 10.0f, 3.0f), UI_YELLOW);
}

void ui_asrs_panel(Application *app, Rect r)
{
    UI *ui = &app->ui;
    const Asrs *a = &app->sim.asrs;
    ui_panel(ui, r, "AS/RS HIGH-BAY STORE");
    float x = r.x + 12, w = r.w - 24, y = r.y + 34;
    if (!a->layout.present) {
        ui_text(ui, x, y, FONT_BODY, UI_TEXT_DIM, "No AS/RS in this layout");
        return;
    }
    MachineState st = crane_state(&app->sim);
    ui_lamp(ui, x + 4, y + 8, state_color(st));
    ui_text(ui, x + 16, y, FONT_BOLD, state_color(st), asrs_phase_name(a->phase));
    ui_text_right(ui, x + w, y + 2, FONT_SMALL, UI_TEXT_DIM, asrs_cycle_name(a->cycle));
    y += 22;
    ui_textf(ui, x, y, FONT_MONO, UI_TEXT, "X %7.2f  Z %5.2f  Y %+5.2f m", a->axis[ASRS_AXIS_TRAVEL].pos,
             a->axis[ASRS_AXIS_LIFT].pos, a->axis[ASRS_AXIS_FORK].pos);
    y += 20;
    float hw = (w - 16) * 0.5f;
    char buf[32];
    snprintf(buf, sizeof(buf), "%d", a->cycles);
    pair(ui, x, y, hw, "Cycles", buf, UI_TEXT);
    snprintf(buf, sizeof(buf), "%.1f s", asrs_average_cycle_time(a));
    pair(ui, x + hw + 16, y, hw, "Avg cycle", buf, UI_YELLOW);
    y += 18;
    int stock = asrs_stock(a);
    snprintf(buf, sizeof(buf), "%d / %d", stock, ASRS_SLOT_COUNT);
    pair(ui, x, y, hw, "Stock", buf, stock <= ASRS_REORDER_POINT ? UI_AMBER : UI_TEXT);
    snprintf(buf, sizeof(buf), "%d", a->pending_retrievals);
    pair(ui, x + hw + 16, y, hw, "Requests", buf, UI_TEXT);
    y += 18;
    snprintf(buf, sizeof(buf), "%d%s", a->in_lane.count, a->replenishing ? " repl." : "");
    pair(ui, x, y, hw, "Inbound", buf, a->replenishing ? UI_AMBER : UI_TEXT);
    pair(ui, x + hw + 16, y, hw, "P&D bin", asrs_bin_ready(a) ? "READY" : "none", asrs_bin_ready(a) ? UI_GREEN : UI_TEXT_DIM);
    y += 24;
    float map_w = (float)ASRS_BAYS * (MAP_CELL_W + MAP_GAP);
    rack_map(ui, a, 1, x, y);
    rack_map(ui, a, 0, x + map_w + 24, y);
}
