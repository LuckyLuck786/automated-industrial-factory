/*
 * agv_scene.c - binds the AGV fleet to the exported models (see agv_scene.h).
 */
#include "agv_scene.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

#include "factory_scene.h"
#include "transformations.h"

#define NODE_PREFIX "Spot_AGV_"
#define BUFFER_PREFIX "Spot_AGV_FGBuffer"
#define LANE_PREFIX "AGVLane_"
#define OVERLAY_Y 0.03f
#define PATH_SAMPLES 6

static AgvRef find_agv_ref(const FactoryScene *s, const char *name)
{
    AgvRef r = {-1, -1};
    for (int m = 0; m < MODEL_COUNT; ++m) {
        int n = model_find_node(&s->models[m], name);
        if (n >= 0) { r.model = m; r.node = n; return r; }
    }
    return r;
}

static AgvRef require_ref(const FactoryScene *s, const char *name, bool *ok)
{
    AgvRef r = find_agv_ref(s, name);
    if (r.node < 0) {
        fprintf(stderr, "[scene] required node '%s' not found in the exported models\n", name);
        *ok = false;
    }
    return r;
}

static ModelNode *ref_node(FactoryScene *s, AgvRef r)
{
    return r.node >= 0 ? &s->models[r.model].nodes[r.node] : NULL;
}

bool agv_scene_bind(FactoryScene *s)
{
    bool ok = true;
    AgvSceneNodes *a = &s->agv;
    char name[64];
    for (int i = 0; i < AGV_COUNT; ++i) {
        snprintf(name, sizeof(name), "AGV%02d_Body", i + 1);
        a->body[i] = require_ref(s, name, &ok);
        snprintf(name, sizeof(name), "AGV%02d_Deck", i + 1);
        a->deck[i] = require_ref(s, name, &ok);
        snprintf(name, sizeof(name), "AGV%02d_Light", i + 1);
        a->light[i] = require_ref(s, name, &ok);
        snprintf(name, sizeof(name), "AGV%02d_Battery", i + 1);
        a->battery[i] = require_ref(s, name, &ok);
    }
    for (int k = 0; k < AGV_PALLET_POOL; ++k) {
        snprintf(name, sizeof(name), "AGV_Pallet_%d", k);
        a->pallet[k] = require_ref(s, name, &ok);
    }
    for (int k = 0; k < AGV_BIN_POOL; ++k) {
        snprintf(name, sizeof(name), "AGV_Bin_%d", k);
        a->bin[k] = require_ref(s, name, &ok);
    }
    const ModelNode *deck = ok ? &s->models[a->deck[0].model].nodes[a->deck[0].node] : NULL;
    if (deck && deck->travel <= 0.0f) {
        fprintf(stderr, "[scene] AGV01_Deck has no 'travel' (lift stroke) property\n");
        ok = false;
    }
    a->deck_travel = deck ? deck->travel : 0.0f;
    return ok;
}

static Vec3 local_size(const FactoryScene *s, AgvRef r)
{
    return vec3_scale(aabb_half(model_node_local_bounds(&s->models[r.model], r.node)), 2.0f);
}

bool agv_scene_layout(const FactoryScene *s, FactoryLayout *L)
{
    AgvRoadmap *m = &L->agv_map;
    agv_roadmap_clear(m);
    const Model *fm = &s->models[MODEL_FACTORY];
    size_t np = strlen(NODE_PREFIX), bp = strlen(BUFFER_PREFIX), lp = strlen(LANE_PREFIX);
    bool ok = true;
    for (int i = 0; i < fm->node_count; ++i) {
        const ModelNode *n = &fm->nodes[i];
        if (strncmp(n->name, BUFFER_PREFIX, bp) == 0) {
            if (m->fg_buffer_count < AGV_FG_BUFFER_SLOTS) m->fg_buffer[m->fg_buffer_count++] = mat4_get_translation(n->world);
        } else if (strncmp(n->name, NODE_PREFIX, np) == 0) {
            if (agv_roadmap_add_node(m, n->name + np, mat4_get_translation(n->world)) < 0) ok = false;
        }
    }
    for (int i = 0; i < fm->node_count; ++i) {
        const char *name = fm->nodes[i].name;
        if (strncmp(name, LANE_PREFIX, lp) != 0) continue;
        char from[AGV_NAME_MAX], to[AGV_NAME_MAX];
        const char *sep = strchr(name + lp, '_');
        if (!sep || (size_t)(sep - (name + lp)) >= sizeof(from) || strlen(sep + 1) >= sizeof(to)) {
            fprintf(stderr, "[agv] lane marker '%s' is not AGVLane_<from>_<to>\n", name);
            ok = false;
            continue;
        }
        snprintf(from, sizeof(from), "%.*s", (int)(sep - (name + lp)), name + lp);
        snprintf(to, sizeof(to), "%s", sep + 1);
        if (!agv_roadmap_add_lane(m, from, to)) ok = false;
    }
    if (m->node_count == 0) {
        fprintf(stderr, "[agv] no Spot_AGV_* roadmap markers in factory.glb\n");
        return false;
    }

    AgvGeometry *g = &m->geom;
    const AgvSceneNodes *a = &s->agv;
    Vec3 body = local_size(s, a->body[0]);
    g->half_length = 0.5f * body.x;
    g->half_width = 0.5f * body.z;
    AABB deck = model_node_local_bounds(&s->models[a->deck[0].model], a->deck[0].node);
    g->deck_top = deck.max.y;
    g->lift = a->deck_travel;
    g->pallet_size = local_size(s, a->pallet[0]);
    g->bin_size = local_size(s, a->bin[0]);
    g->box_size = L->box_size;
    m->pallet_deck = L->pallet_origin;
    g->stand_top = L->pallet_origin.y - g->pallet_size.y;

    agv_roadmap_fit_corners(m, L->obstacles, L->obstacle_count);
    char err[192];
    if (!ok || !agv_roadmap_validate(m, L->obstacles, (const char(*)[32])L->obstacle_name, L->obstacle_count, err,
                                     sizeof(err))) {
        if (ok) fprintf(stderr, "[agv] roadmap check failed: %s\n", err);
        return false;
    }
    printf("[agv] roadmap: %d nodes, %d lanes, clear of %d obstacles; AGV %.2f x %.2f m, deck %.2f m + %.2f m lift\n",
           m->node_count, m->lane_count, L->obstacle_count, 2.0f * g->half_length, 2.0f * g->half_width, g->deck_top,
           g->lift);
    return true;
}

void agv_state_rgb(AgvState st, float time, float out[3])
{
    float blink = fmodf(time, 1.0f) < 0.5f ? 1.0f : 0.15f;
    float pulse = 0.6f + 0.4f * sinf(time * 3.0f);
    switch (st) {
    case AGV_ST_DRIVING: case AGV_ST_PIVOT: case AGV_ST_LIFT: case AGV_ST_LOWER:
        out[0] = 0.10f; out[1] = 1.30f; out[2] = 0.30f; break;
    case AGV_ST_SLOW: case AGV_ST_WAIT_TRAFFIC: case AGV_ST_WAIT_LOAD:
        out[0] = 1.40f; out[1] = 0.70f; out[2] = 0.05f; break;
    case AGV_ST_STOPPED:
        out[0] = 1.60f * blink; out[1] = 0.08f * blink; out[2] = 0.06f * blink; break;
    case AGV_ST_CHARGING:
        out[0] = 0.10f * pulse; out[1] = 0.90f * pulse; out[2] = 1.30f * pulse; break;
    default:
        out[0] = 0.15f; out[1] = 0.45f; out[2] = 1.30f; break;
    }
}

static void place_item(FactoryScene *s, AgvRef r, const AgvLoadItem *it)
{
    ModelNode *n = ref_node(s, r);
    if (!n) return;
    n->visible = it->state != AGV_POOL_HIDDEN;
    if (n->visible) n->local = it->pose;
}

void agv_scene_apply(FactoryScene *s, const Simulation *sim, float time)
{
    const AgvFleet *f = &sim->agv;
    AgvSceneNodes *a = &s->agv;
    for (int k = 0; k < AGV_PALLET_POOL; ++k) place_item(s, a->pallet[k], &f->pallets[k]);
    for (int k = 0; k < AGV_BIN_POOL; ++k) place_item(s, a->bin[k], &f->bins[k]);
    if (!f->active) return;
    for (int i = 0; i < AGV_COUNT; ++i) {
        const Agv *v = &f->agv[i];
        ModelNode *body = ref_node(s, a->body[i]);
        if (body) body->local = agv_pose(v);
        ModelNode *deck = ref_node(s, a->deck[i]);
        if (deck) deck->local = mat4_multiply(deck->rest_local, transform_translation(0, v->lift * a->deck_travel, 0));
        ModelNode *light = ref_node(s, a->light[i]);
        if (light) {
            light->emissive_set = true;
            agv_state_rgb(v->state, time, light->emissive);
        }
        ModelNode *bat = ref_node(s, a->battery[i]);
        if (bat) {
            bat->emissive_set = true;
            float b = v->battery;
            if (b >= 0.5f) { bat->emissive[0] = 0.1f; bat->emissive[1] = 1.3f; bat->emissive[2] = 0.3f; }
            else if (b >= AGV_BATTERY_LOW) { bat->emissive[0] = 1.4f; bat->emissive[1] = 0.7f; bat->emissive[2] = 0.05f; }
            else { bat->emissive[0] = 1.6f; bat->emissive[1] = 0.08f; bat->emissive[2] = 0.06f; }
        }
    }
}

void agv_scene_submit(const FactoryScene *s, const Simulation *sim, Renderer *r)
{
    const AgvFleet *f = &sim->agv;
    if (!f->active) return;
    const Model *pm = &s->models[MODEL_PRODUCTS];
    float tint[4] = {1, 1, 1, 1};
    for (int k = 0; k < AGV_BIN_POOL; ++k) {
        const AgvLoadItem *it = &f->bins[k];
        if (it->state == AGV_POOL_HIDDEN) continue;
        for (int c = 0; c < it->castings; ++c)
            renderer_submit(r, pm, s->mesh_raw, agv_casting_pose(it, c, sim->layout.product_size), tint, NULL, true);
    }
    for (int k = 0; k < AGV_PALLET_POOL; ++k) {
        const AgvLoadItem *it = &f->pallets[k];
        if (it->state == AGV_POOL_HIDDEN || it->state == AGV_POOL_PALLETISER) continue; /* those cartons are products */
        for (int c = 0; c < it->cartons; ++c) renderer_submit(r, pm, s->mesh_box, agv_carton_pose(f, it, c), tint, NULL, true);
    }
}

static void quad_lines(Renderer *r, const Vec3 q[4], Vec4 c)
{
    for (int i = 0; i < 4; ++i) {
        Vec3 a = q[i], b = q[(i + 1) % 4];
        a.y = b.y = OVERLAY_Y;
        renderer_line(r, a, b, c, true);
    }
}

void agv_scene_debug(const Simulation *sim, Renderer *r)
{
    const AgvFleet *f = &sim->agv;
    if (!f->active) return;
    static const Vec4 owner_color[AGV_COUNT] = {{0.2f, 0.9f, 0.4f, 1}, {1.0f, 0.55f, 0.1f, 1}, {0.85f, 0.35f, 1.0f, 1}};
    const AgvRoadmap *m = &f->map;
    for (int l = 0; l < m->lane_count; ++l) {
        const AgvLane *ln = &m->lanes[l];
        if (ln->from > ln->to) continue; /* one line per segment */
        int o = f->segment_owner[ln->segment];
        Vec3 a = m->nodes[ln->from].pos, b = m->nodes[ln->to].pos;
        a.y = b.y = OVERLAY_Y;
        renderer_line(r, a, b, o >= 0 ? owner_color[o] : vec4(0.3f, 0.6f, 1.0f, 0.8f), true);
    }
    for (int n = 0; n < m->node_count; ++n) {
        int o = f->node_owner[n];
        Vec3 p = m->nodes[n].pos;
        Vec4 c = o >= 0 ? owner_color[o] : vec4(0.3f, 0.6f, 1.0f, 0.8f);
        renderer_line(r, vec3(p.x - 0.2f, OVERLAY_Y, p.z), vec3(p.x + 0.2f, OVERLAY_Y, p.z), c, true);
        renderer_line(r, vec3(p.x, OVERLAY_Y, p.z - 0.2f), vec3(p.x, OVERLAY_Y, p.z + 0.2f), c, true);
    }
    for (int i = 0; i < AGV_COUNT; ++i) {
        const Agv *v = &f->agv[i];
        Vec3 q[4];
        agv_field_corners(f, v, AGV_WARN_FIELD, q);
        quad_lines(r, q, v->field_hit >= 1.0f ? vec4(1.0f, 0.7f, 0.1f, 1) : vec4(1.0f, 0.85f, 0.3f, 0.6f));
        agv_field_corners(f, v, AGV_PROTECT_FIELD, q);
        quad_lines(r, q, v->field_hit >= 2.0f ? vec4(1.0f, 0.1f, 0.1f, 1) : vec4(1.0f, 0.3f, 0.3f, 0.7f));
        OBB fp = agv_footprint(f, v);
        renderer_obb(r, &fp, owner_color[i], false);
        if (!v->running) continue;
        /* Smoothed path of the current run (lines and Bezier fillets). */
        for (int p = 0; p < v->piece_count; ++p) {
            const AgvPiece *pc = &v->pieces[p];
            if (!pc->curve) {
                renderer_line(r, vec3(pc->a.x, OVERLAY_Y + 0.01f, pc->a.z), vec3(pc->b.x, OVERLAY_Y + 0.01f, pc->b.z),
                              owner_color[i], true);
                continue;
            }
            Vec3 prev = bezier_eval(&pc->path.curve, 0.0f);
            for (int k = 1; k <= PATH_SAMPLES; ++k) {
                Vec3 cur = bezier_eval(&pc->path.curve, (float)k / PATH_SAMPLES);
                renderer_line(r, vec3(prev.x, OVERLAY_Y + 0.01f, prev.z), vec3(cur.x, OVERLAY_Y + 0.01f, cur.z),
                              owner_color[i], true);
                prev = cur;
            }
        }
    }
}
