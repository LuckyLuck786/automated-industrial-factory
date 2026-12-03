/*
 * ui_overhead.c - overhead conveyor node binding, marker layout, node posing
 * and the finishing-line panel on the Production screen.
 */
#include "ui_overhead.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

#include "application.h"
#include "transformations.h"

#define FAN_SPEED 9.0f /* rad/s while the line runs */
#define PANEL_BAR_H 12.0f
#define ZONE_VIEW_BACK 2.5f     /* camera target north of the booth label (booth centre), m */
#define ZONE_VIEW_HEIGHT 2.6f
#define ZONE_VIEW_DISTANCE 11.0f
#define ZONE_VIEW_YAW_DEG -60.0f /* eye west-south-west, looking into the open booth front */
#define ZONE_VIEW_PITCH_DEG 20.0f

/* Frame colours (linear RGB tints on the white frame material). */
static const float RAW_STEEL[3] = {0.30f, 0.31f, 0.32f};
static const float COAT_BLUE[3] = {0.05f, 0.17f, 0.40f};

static NodeRef find(const FactoryScene *s, const char *name, bool *ok)
{
    for (int m = 0; m < MODEL_COUNT; ++m) {
        int n = model_find_node(&s->models[m], name);
        if (n >= 0) return (NodeRef){m, n};
    }
    fprintf(stderr, "[overhead] required node '%s' not found in the exported models\n", name);
    *ok = false;
    return (NodeRef){-1, -1};
}

static ModelNode *node(FactoryScene *s, NodeRef r)
{
    return (r.model >= 0 && r.node >= 0) ? &s->models[r.model].nodes[r.node] : NULL;
}

bool overhead_scene_bind(FactoryScene *s)
{
    bool ok = true;
    OverheadNodes *o = &s->overhead;
    char name[64];
    o->carrier_count = 0;
    for (int i = 0; i < OVERHEAD_MAX_CARRIERS; ++i) {
        snprintf(name, sizeof(name), "Overhead_Carrier_%02d", i);
        if (model_find_node(&s->models[MODEL_MACHINES], name) < 0) break;
        o->carrier[i] = find(s, name, &ok);
        snprintf(name, sizeof(name), "Overhead_Carrier_%02d_Frame", i);
        o->frame[i] = find(s, name, &ok);
        o->carrier_count++;
    }
    if (o->carrier_count == 0) {
        fprintf(stderr, "[overhead] required node 'Overhead_Carrier_00' not found in the exported models\n");
        ok = false;
    }
    /* The zone spans the whole loop and its roof hangers; look at the booth and the east half instead. */
    int zone = ui_overhead_zone(s);
    if (zone >= 0) {
        bool found = false;
        Vec3 label = scene_marker(s, "Label_Finishing", &found);
        if (found) {
            s->zones[zone].view.target = vec3(label.x, ZONE_VIEW_HEIGHT, label.z - ZONE_VIEW_BACK);
            s->zones[zone].view.distance = ZONE_VIEW_DISTANCE;
            s->zones[zone].view.pitch = DEG2RAD(ZONE_VIEW_PITCH_DEG);
            s->zones[zone].view.yaw = DEG2RAD(ZONE_VIEW_YAW_DEG);
        }
    }
    o->load_frame = find(s, "Overhead_LoadFrame", &ok);
    o->unload_frame = find(s, "Overhead_UnloadFrame", &ok);
    for (int k = 0; k < OVERHEAD_RACK_SLOTS; ++k) {
        snprintf(name, sizeof(name), "Overhead_RackFrame_%d", k);
        o->rack[k] = find(s, name, &ok);
    }
    for (int k = 0; k < OVERHEAD_FAN_COUNT; ++k) {
        snprintf(name, sizeof(name), "Overhead_BoothFan_%d", k);
        o->fan[k] = find(s, name, &ok);
    }
    return ok;
}

static Vec3 marker(const FactoryScene *s, const char *name, bool *ok)
{
    bool found = false;
    Vec3 p = scene_marker(s, name, &found);
    if (!found) {
        fprintf(stderr, "[overhead] layout marker '%s' not found in factory.glb\n", name);
        *ok = false;
    }
    return p;
}

bool overhead_scene_layout(const FactoryScene *s, OverheadLayout *L)
{
    bool ok = true;
    memset(L, 0, sizeof(*L));
    char name[48];
    for (int k = 0; k < OVERHEAD_MAX_SEGMENTS; ++k) {
        snprintf(name, sizeof(name), "Path_OH_S%d_P0", k);
        if (k > 0 && model_find_node(&s->models[MODEL_FACTORY], name) < 0) break;
        for (int j = 0; j < 4; ++j) {
            snprintf(name, sizeof(name), "Path_OH_S%d_P%d", k, j);
            L->segment[k].p[j] = marker(s, name, &ok);
        }
        L->segment_count++;
    }
    const char *keys[OVERHEAD_DROP_COUNT] = {"Load", "Unload"};
    for (int d = 0; d < OVERHEAD_DROP_COUNT; ++d) {
        snprintf(name, sizeof(name), "Spot_OH_%s_In", keys[d]);
        L->drop[d].in = marker(s, name, &ok);
        snprintf(name, sizeof(name), "Spot_OH_%s_FlatA", keys[d]);
        L->drop[d].flat_a = marker(s, name, &ok);
        snprintf(name, sizeof(name), "Spot_OH_%s_FlatB", keys[d]);
        L->drop[d].flat_b = marker(s, name, &ok);
        snprintf(name, sizeof(name), "Spot_OH_%s_Out", keys[d]);
        L->drop[d].out = marker(s, name, &ok);
    }
    L->booth_in = marker(s, "Spot_OH_Booth_In", &ok);
    L->coat_stop = marker(s, "Spot_OH_Coat", &ok);
    L->booth_out = marker(s, "Spot_OH_Booth_Out", &ok);
    if (!ok) return false;

    /* Validate now so a bad layout fails start-up, and check the carrier models match. */
    static Overhead check;
    if (!overhead_init(&check, L)) return false;
    if (check.carrier_count != s->overhead.carrier_count) {
        fprintf(stderr, "[overhead] loop of %.2f m needs %d carriers, the model has %d\n", check.length,
                check.carrier_count, s->overhead.carrier_count);
        return false;
    }
    printf("[overhead] loop %.2f m, %d carriers, %d dogs at %.3f m\n", check.length, check.carrier_count,
           check.dog_count, check.dog_pitch);
    return true;
}

static void frame_tint(ModelNode *n, bool visible, float coat)
{
    if (!n) return;
    n->visible = visible;
    for (int i = 0; i < 3; ++i) n->tint[i] = RAW_STEEL[i] + (COAT_BLUE[i] - RAW_STEEL[i]) * coat;
    n->tint[3] = 1.0f;
}

void overhead_scene_apply(FactoryScene *s, const Simulation *sim)
{
    const Overhead *o = &sim->overhead;
    OverheadNodes *nd = &s->overhead;
    if (!o->enabled) return;
    for (int i = 0; i < o->carrier_count && i < nd->carrier_count; ++i) {
        ModelNode *c = node(s, nd->carrier[i]);
        if (c) c->local = overhead_carrier_transform(o, i);
        frame_tint(node(s, nd->frame[i]), o->carrier[i].frame, o->carrier[i].coat);
    }
    frame_tint(node(s, nd->load_frame), o->load_stand, 0.0f);
    frame_tint(node(s, nd->unload_frame), o->unload_stand, 1.0f);
    for (int k = 0; k < OVERHEAD_RACK_SLOTS; ++k) frame_tint(node(s, nd->rack[k]), k < o->rack_count, 1.0f);
    float angle = sim->run == SIM_RUNNING ? fmodf((float)sim->time * FAN_SPEED, 2.0f * MATH_PI) : 0.0f;
    for (int k = 0; k < OVERHEAD_FAN_COUNT; ++k) {
        ModelNode *f = node(s, nd->fan[k]);
        if (f) f->local = mat4_multiply(f->rest_local, transform_rotation_y(angle));
    }
}

bool ui_overhead_is_zone(const FactoryScene *s, int zone)
{
    return zone >= 0 && zone < s->zone_count && strcmp(s->zones[zone].prefix, OVERHEAD_ZONE_PREFIX) == 0;
}

int ui_overhead_zone(const FactoryScene *s)
{
    for (int i = 0; i < s->zone_count; ++i)
        if (ui_overhead_is_zone(s, i)) return i;
    return -1;
}

/* ------------------------------------------------------------------ */
/* Panel                                                                */
/* ------------------------------------------------------------------ */

static void pair(UI *ui, float x, float y, float w, const char *label, const char *value, Color c)
{
    ui_text(ui, x, y, FONT_SMALL, UI_TEXT_DIM, label);
    ui_text_right(ui, x + w, y, FONT_BOLD, c, value);
}

/* The loop unrolled into a bar: carriers as ticks (blue coated, steel raw, outline empty), stations marked. */
static void loop_strip(UI *ui, const Overhead *o, float x, float y, float w)
{
    Rect bar = ui_rect_make(x, y, w, PANEL_BAR_H);
    ui_fill(ui, bar, UI_PANEL_DARK);
    ui_frame(ui, bar, UI_BORDER, 1.0f);
    float booth0 = x + w * o->booth_s_in / o->length;
    float booth1 = x + w * o->drop[OVERHEAD_DROP_UNLOAD].s_out / o->length;
    ui_fill(ui, ui_rect_make(booth0, y + 1, booth1 - booth0, PANEL_BAR_H - 2), UI_PANEL);
    for (int st = 0; st < OVERHEAD_STATION_COUNT; ++st) {
        float sx = x + w * o->stop_s[st] / o->length;
        ui_line(ui, sx, y - 4, sx, y + PANEL_BAR_H + 4, 1.0f, UI_YELLOW);
        float ly = (st == OVERHEAD_COAT) ? y - 20 : y + PANEL_BAR_H + 4; /* coat and unload are close: alternate */
        ui_text(ui, sx - 10, ly, FONT_SMALL, UI_TEXT_DIM, overhead_station_name(st));
    }
    for (int i = 0; i < o->carrier_count; ++i) {
        const OverheadCarrier *c = &o->carrier[i];
        float cx = x + w * c->s / o->length;
        Rect t = ui_rect_make(cx - 2, y + 2, 4, PANEL_BAR_H - 4);
        if (c->frame) ui_fill(ui, t, c->coat >= 1.0f ? UI_BLUE : UI_STEEL);
        else ui_frame(ui, t, UI_TEXT_DIM, 1.0f);
    }
}

void ui_overhead_panel(Application *app, Rect r)
{
    UI *ui = &app->ui;
    const Overhead *o = &app->sim.overhead;
    ui_panel(ui, r, "FINISHING LINE");
    float x = r.x + 12, w = r.w - 24, y = r.y + 34;
    if (!o->enabled) {
        ui_text(ui, x, y, FONT_BODY, UI_TEXT_DIM, "No overhead conveyor in this layout");
        return;
    }
    bool running = app->sim.run == SIM_RUNNING;
    ui_lamp(ui, x + 4, y + 8, running ? UI_GREEN : UI_BLUE);
    ui_textf(ui, x + 16, y, FONT_BOLD, running ? UI_GREEN : UI_TEXT, "CHAIN %.2f m/s", running ? o->chain_speed : 0.0f);
    ui_textf(ui, x + w * 0.55f, y + 2, FONT_SMALL, UI_TEXT_DIM, "loop %.1f m", o->length);
    y += 24;
    float hw = (w - 16) * 0.5f;
    char buf[32];
    int loaded = overhead_loaded_count(o);
    snprintf(buf, sizeof(buf), "%d", loaded);
    pair(ui, x, y, hw, "Carriers loaded", buf, UI_TEXT);
    snprintf(buf, sizeof(buf), "%d", o->carrier_count - loaded);
    pair(ui, x + hw + 16, y, hw, "Empty", buf, UI_TEXT);
    y += 18;
    snprintf(buf, sizeof(buf), "%d", o->counters.coated);
    pair(ui, x, y, hw, "Frames coated", buf, UI_YELLOW);
    snprintf(buf, sizeof(buf), "%d", o->counters.unloaded);
    pair(ui, x + hw + 16, y, hw, "Unloaded", buf, UI_TEXT);
    y += 18;
    snprintf(buf, sizeof(buf), "%d", overhead_queue(o, OVERHEAD_LOAD));
    pair(ui, x, y, hw, "Queue load", buf, UI_TEXT);
    snprintf(buf, sizeof(buf), "%d", overhead_queue(o, OVERHEAD_UNLOAD));
    pair(ui, x + hw + 16, y, hw, "Queue unload", buf, UI_TEXT);
    y += 18;
    snprintf(buf, sizeof(buf), "%d", overhead_queue(o, OVERHEAD_COAT));
    pair(ui, x, y, hw, "Queue coat", buf, UI_TEXT);
    pair(ui, x + hw + 16, y, hw, "Load stand", o->load_stand ? "FRAME" : "free", o->load_stand ? UI_GREEN : UI_TEXT_DIM);
    y += 18;
    snprintf(buf, sizeof(buf), "%d / %d%s", o->rack_count, OVERHEAD_RACK_SLOTS, o->rack_timer > 0.0f ? " swap" : "");
    pair(ui, x, y, hw, "Rack", buf, o->rack_timer > 0.0f ? UI_AMBER : UI_TEXT);
    snprintf(buf, sizeof(buf), "%d", o->counters.shipped);
    pair(ui, x + hw + 16, y, hw, "Shipped", buf, UI_TEXT);
    y += 44;
    loop_strip(ui, o, x, y, w);
}
