/*
 * factory_scene.c - model <-> simulation binding.
 */
#include "factory_scene.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

#include "transformations.h"
#include "ui_asrs.h"
#include "ui_welding.h"
#include "ui_overhead.h"

static const char *MODEL_FILES[MODEL_COUNT] = {"factory.glb", "machines.glb", "robot.glb", "products.glb"};

Model *const *scene_model_list(FactoryScene *s)
{
    static Model *list[MODEL_COUNT - 1];
    for (int i = 0; i < MODEL_COUNT - 1; ++i) list[i] = &s->models[i]; /* product templates are drawn as instances */
    return list;
}

static NodeRef find_ref(const FactoryScene *s, const char *name)
{
    NodeRef r = {-1, -1};
    for (int m = 0; m < MODEL_COUNT; ++m) {
        int n = model_find_node(&s->models[m], name);
        if (n >= 0) { r.model = m; r.node = n; return r; }
    }
    return r;
}

static ModelNode *node_of(FactoryScene *s, NodeRef r)
{
    return (r.model >= 0 && r.node >= 0) ? &s->models[r.model].nodes[r.node] : NULL;
}

static const ModelNode *cnode_of(const FactoryScene *s, NodeRef r)
{
    return (r.model >= 0 && r.node >= 0) ? &s->models[r.model].nodes[r.node] : NULL;
}

Vec3 scene_marker(const FactoryScene *s, const char *name, bool *found)
{
    NodeRef r = find_ref(s, name);
    const ModelNode *n = cnode_of(s, r);
    if (found) *found = n != NULL;
    return n ? mat4_get_translation(n->world) : vec3(0, 0, 0);
}

static NodeRef require(const FactoryScene *s, const char *name, bool *ok)
{
    NodeRef r = find_ref(s, name);
    if (r.node < 0) {
        fprintf(stderr, "[scene] required node '%s' not found in the exported models\n", name);
        *ok = false;
    }
    return r;
}

static AABB prefix_bounds(const FactoryScene *s, const char *prefix)
{
    AABB b = aabb_empty();
    size_t n = strlen(prefix);
    for (int m = 0; m < MODEL_PRODUCTS; ++m) {
        const Model *md = &s->models[m];
        for (int i = 0; i < md->node_count; ++i) {
            if (strncmp(md->nodes[i].name, prefix, n) != 0) continue;
            AABB nb = model_node_bounds(md, i);
            if (aabb_is_valid(nb)) b = aabb_merge(b, nb);
        }
    }
    return b;
}

static void add_zone(FactoryScene *s, const char *name, int station, const char *prefix, const char *label_marker)
{
    if (s->zone_count >= SCENE_MAX_ZONES) {
        fprintf(stderr, "[scene] more than %d zones: \"%s\" not added, raise SCENE_MAX_ZONES\n", SCENE_MAX_ZONES, name);
        return;
    }
    SceneZone *z = &s->zones[s->zone_count++];
    snprintf(z->name, sizeof(z->name), "%s", name);
    snprintf(z->prefix, sizeof(z->prefix), "%s", prefix);
    z->station = station;
    z->bounds = prefix_bounds(s, prefix);
    bool found = false;
    z->label_pos = label_marker ? scene_marker(s, label_marker, &found) : vec3(0, 0, 0);
    if (!found && aabb_is_valid(z->bounds)) {
        /* No marker: float the tag above the south (camera-facing) edge of the zone. */
        Vec3 c = aabb_center(z->bounds);
        z->label_pos = vec3(c.x, z->bounds.max.y + 0.4f, z->bounds.max.z);
    }
    Vec3 c = aabb_is_valid(z->bounds) ? aabb_center(z->bounds) : z->label_pos;
    float radius = aabb_is_valid(z->bounds) ? vec3_length(aabb_half(z->bounds)) : 3.0f;
    z->view.target = vec3(c.x, fminf(c.y, 1.2f), c.z);
    z->view.yaw = DEG2RAD(30.0f);
    z->view.pitch = DEG2RAD(28.0f);
    z->view.distance = fmaxf(4.5f, radius * 2.0f);
}

bool scene_load(FactoryScene *s, const char *root)
{
    memset(s, 0, sizeof(*s));
    for (int m = 0; m < MODEL_COUNT; ++m) {
        char path[1024];
        snprintf(path, sizeof(path), "%s/blender/exports/%s", root, MODEL_FILES[m]);
        if (!model_load(&s->models[m], path)) {
            fprintf(stderr, "[scene] missing model %s. Run the Blender generator (see README).\n", path);
            return false;
        }
    }
    bool ok = true;
    const char *joints[KIN_DOF] = {"J1_Turret", "J2_UpperArm", "J3_Elbow", "J4_Forearm", "J5_Wrist", "J6_Flange"};
    for (int r = 0; r < ROBOT_COUNT; ++r) {
        char name[64];
        snprintf(name, sizeof(name), "Robot%02d_Base", r + 1);
        s->robot_base[r] = require(s, name, &ok);
        for (int j = 0; j < KIN_DOF; ++j) {
            snprintf(name, sizeof(name), "Robot%02d_%s", r + 1, joints[j]);
            s->robot_joint[r][j] = require(s, name, &ok);
        }
        snprintf(name, sizeof(name), "Robot%02d_GripperLeft", r + 1);
        s->robot_jaw[r][0] = require(s, name, &ok);
        snprintf(name, sizeof(name), "Robot%02d_GripperRight", r + 1);
        s->robot_jaw[r][1] = require(s, name, &ok);
        snprintf(name, sizeof(name), "Robot%02d_StatusLamp", r + 1);
        s->robot_lamp[r] = require(s, name, &ok);
    }
    s->loader.carriage = require(s, "Loader_Carriage", &ok);
    s->loader.head = require(s, "Loader_Head", &ok);
    s->loader.stage = require(s, "Loader_Stage", &ok);
    s->loader.tool = require(s, "Loader_Tool", &ok);
    s->cnc_door = require(s, "CNC01_Door", &ok);
    s->cnc_head = require(s, "CNC01_SpindleHead", &ok);
    s->cnc_spindle = require(s, "CNC01_Spindle", &ok);
    s->cnc_magazine = require(s, "CNC01_ToolMagazine", &ok);
    s->scan_light = require(s, "Inspection01_ScanLight", &ok);
    s->pusher = require(s, "Sorter01_Pusher", &ok);
    s->sealer = require(s, "Packaging01_Sealer", &ok);
    s->gantry_bridge = require(s, "Palletizer01_Bridge", &ok);
    s->gantry_carriage = require(s, "Palletizer01_Carriage", &ok);
    s->gantry_head = require(s, "Palletizer01_Head", &ok);
    for (int i = 0; i < STATION_COUNT; ++i) s->lamp[i].model = s->lamp[i].node = -1;
    s->lamp[STATION_CNC] = require(s, "CNC01_StatusLamp", &ok);
    s->lamp[STATION_ASSEMBLY] = require(s, "Assembly01_StatusLamp", &ok);
    s->lamp[STATION_INSPECTION] = require(s, "Inspection01_StatusLamp", &ok);
    s->lamp[STATION_SORTER] = require(s, "Sorter01_StatusLamp", &ok);
    s->lamp[STATION_PACKAGING] = require(s, "Packaging01_StatusLamp", &ok);
    s->lamp[STATION_PALLETIZER] = require(s, "Palletizer01_StatusLamp", &ok);
    s->control_lamp = require(s, "ControlRoom_StatusLamp", &ok);
    s->video_wall_screen = require(s, "ControlRoom_VideoWallScreen", &ok); /* feature 12 */
    s->andon_screen[0] = require(s, "Andon_ScreenSouth", &ok);
    s->andon_screen[1] = require(s, "Andon_ScreenNorth", &ok);
    const ModelNode *door = cnode_of(s, s->cnc_door);
    s->door_travel = (door && door->travel > 0.0f) ? door->travel : 1.4f;

    /* Conveyor belts and rollers by name prefix. */
    const char *conv_prefix[CONV_COUNT] = {"C1_", "C2_", "C3_", "CV_", "C4_"};
    const Model *fm = &s->models[MODEL_FACTORY];
    for (int c = 0; c < CONV_COUNT; ++c) {
        s->belt[c] = -1;
        for (int i = 0; i < fm->node_count; ++i) {
            const ModelNode *n = &fm->nodes[i];
            if (strncmp(n->name, conv_prefix[c], 3) != 0) continue;
            if (n->scroll > 0.0f) { s->belt[c] = i; s->belt_tile[c] = n->scroll; }
            if (n->roller > 0.0f && s->roller_count[c] < SCENE_MAX_ROLLERS) {
                s->rollers[c][s->roller_count[c]++] = i;
                s->roller_radius[c] = n->roller;
            }
        }
    }

    const Model *pm = &s->models[MODEL_PRODUCTS];
    int idx;
    s->mesh_raw = (idx = model_find_node(pm, "Product_Raw")) >= 0 ? pm->nodes[idx].mesh : -1;
    s->mesh_machined = (idx = model_find_node(pm, "Product_Machined")) >= 0 ? pm->nodes[idx].mesh : -1;
    s->mesh_cap = (idx = model_find_node(pm, "Product_Cap")) >= 0 ? pm->nodes[idx].mesh : -1;
    s->mesh_box = (idx = model_find_node(pm, "Product_Box")) >= 0 ? pm->nodes[idx].mesh : -1;
    s->mesh_defect = (idx = model_find_node(pm, "Product_DefectMark")) >= 0 ? pm->nodes[idx].mesh : -1;
    if (s->mesh_raw < 0 || s->mesh_machined < 0 || s->mesh_cap < 0 || s->mesh_box < 0) {
        fprintf(stderr, "[scene] products.glb is missing product templates\n");
        ok = false;
    }

    int floor = model_find_node(fm, "Factory_Floor");
    s->building = floor >= 0 ? model_node_bounds(fm, floor) : aabb_make(vec3(-26, 0, -17), vec3(26, 10, 17));
    s->building.max.y = 10.0f;

    add_zone(s, "Raw Material Storage", STATION_RAW_STORAGE, "Raw_", "Label_RawStorage");
    add_zone(s, "Robot 01 Picking Cell", STATION_ROBOT01, "Robot01_", "Label_Picking");
    add_zone(s, "CNC Machining 01", STATION_CNC, "CNC01_", "Label_CNC");
    add_zone(s, "Robot 02 Assembly Cell", STATION_ROBOT02, "Robot02_", NULL);
    add_zone(s, "Assembly Station", STATION_ASSEMBLY, "Assembly01_", "Label_Assembly");
    add_zone(s, "Quality Inspection", STATION_INSPECTION, "Inspection01_", "Label_Inspection");
    add_zone(s, "Automated Sorting", STATION_SORTER, "Sorter01_", "Label_Sorting");
    add_zone(s, "Packaging", STATION_PACKAGING, "Packaging01_", "Label_Packaging");
    add_zone(s, "Palletising", STATION_PALLETIZER, "Palletizer01_", "Label_Palletizing");
    add_zone(s, "Finished Goods", -1, "Finished_", "Label_FinishedGoods");
    add_zone(s, "Control Room", -1, "ControlRoom_", "Label_ControlRoom");
    add_zone(s, "Maintenance", -1, "Maintenance_", "Label_Maintenance");
    if (!agv_scene_bind(s)) ok = false;
    add_zone(s, AGV_ZONE_NAME, -1, AGV_ZONE_PREFIX, NULL);
    ok = worker_rig_bind(&s->worker_rig, &s->models[MODEL_MACHINES]) && ok;
    add_zone(s, ASRS_ZONE_NAME, -1, ASRS_ZONE_PREFIX, "Label_ASRS");
    add_zone(s, "Infeed Loader", -1, LOADER_ZONE_PREFIX, NULL);
    if (!asrs_scene_bind(s)) ok = false;
    add_zone(s, WELD_ZONE_NAME, -1, WELD_ZONE_PREFIX, "Label_Welding");
    if (!welding_scene_bind(s)) ok = false;
    add_zone(s, OVERHEAD_ZONE_NAME, -1, OVERHEAD_ZONE_PREFIX, "Label_Finishing");
    if (!overhead_scene_bind(s)) ok = false;
    return ok;
}

void scene_free(FactoryScene *s)
{
    for (int m = 0; m < MODEL_COUNT; ++m) model_free(&s->models[m]);
}

static Vec3 marker_or_fail(const FactoryScene *s, const char *name, bool *ok)
{
    bool found = false;
    Vec3 p = scene_marker(s, name, &found);
    if (!found) {
        fprintf(stderr, "[scene] layout marker '%s' not found in factory.glb\n", name);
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

static Vec3 mesh_size(const Model *m, const char *node)
{
    return vec3_scale(aabb_half(model_node_local_bounds(m, model_find_node(m, node))), 2.0f);
}

bool scene_build_layout(const FactoryScene *s, FactoryLayout *L)
{
    bool ok = true;
    memset(L, 0, sizeof(*L));
    const char *keys[CONV_COUNT] = {"C1", "C2", "C3", NULL, "C4"};
    for (int c = 0; c < CONV_COUNT; ++c) {
        if (!keys[c]) continue;
        char name[64];
        snprintf(name, sizeof(name), "Path_%s_Start", keys[c]);
        L->conveyor_start[c] = marker_or_fail(s, name, &ok);
        snprintf(name, sizeof(name), "Path_%s_End", keys[c]);
        L->conveyor_end[c] = marker_or_fail(s, name, &ok);
    }
    for (int i = 0; i < 4; ++i) {
        char name[32];
        snprintf(name, sizeof(name), "Path_CV_P%d", i);
        L->curve.p[i] = marker_or_fail(s, name, &ok);
    }
    L->cnc_fixture = marker_or_fail(s, "Spot_CNC_Fixture", &ok);
    L->asm_fixture = marker_or_fail(s, "Spot_ASM_Fixture", &ok);
    L->cap_feeder = marker_or_fail(s, "Spot_Cap_Feeder", &ok);
    L->inspect_point = marker_or_fail(s, "Spot_Inspect", &ok);
    L->sorter_point = marker_or_fail(s, "Spot_Sorter", &ok);
    L->reject_chute = marker_or_fail(s, "Spot_Reject_Chute", &ok);
    L->reject_bin = marker_or_fail(s, "Spot_Reject_Bin", &ok);
    L->package_point = marker_or_fail(s, "Spot_Package", &ok);
    L->pallet_origin = marker_or_fail(s, "Spot_Pallet", &ok);
    L->pusher_rest = marker_or_fail(s, "Sorter01_Pusher", &ok);
    L->gantry_home = marker_or_fail(s, "Palletizer01_TCP", &ok);
    L->cnc_tool_pocket = vec3_sub(marker_or_fail(s, "Spot_CNC_ToolPocket", &ok), marker_or_fail(s, "CNC01_Spindle", &ok));

    /* Robots: joint offsets and gripper geometry come straight from the model. */
    const Model *rm = &s->models[MODEL_ROBOTS];
    for (int r = 0; r < ROBOT_COUNT; ++r) {
        const ModelNode *base = cnode_of(s, s->robot_base[r]);
        if (!base) return false;
        L->robot_base[r] = base->world;
        RobotGeometry *g = &L->robot_geometry[r];
        robot_set_structure(g);
        for (int j = 0; j < KIN_DOF; ++j) {
            const ModelNode *n = cnode_of(s, s->robot_joint[r][j]);
            if (!is_pure_translation(n->rest_local)) {
                fprintf(stderr, "[scene] %s has a rest rotation; joints must be pure offsets\n", n->name);
                ok = false;
            }
            g->offset[j] = mat4_get_translation(n->rest_local);
        }
        char name[64];
        snprintf(name, sizeof(name), "Robot%02d_TCP", r + 1);
        int tcp = model_find_node(rm, name);
        if (tcp < 0) { fprintf(stderr, "[scene] %s missing\n", name); return false; }
        g->tcp_offset = mat4_get_translation(rm->nodes[tcp].rest_local);

        const ModelNode *jl = cnode_of(s, s->robot_jaw[r][0]);
        const ModelNode *jr = cnode_of(s, s->robot_jaw[r][1]);
        gripper_init(&L->robot_gripper[r], mat4_get_translation(jl->rest_local), mat4_get_translation(jr->rest_local),
                     model_node_local_bounds(rm, s->robot_jaw[r][0].node),
                     model_node_local_bounds(rm, s->robot_jaw[r][1].node));

        /* Collision boxes of links J2..J6; the gripper housing is merged into J6. */
        for (int k = 0; k < ROBOT_LINK_COUNT; ++k)
            L->robot_link_box[r][k] = model_node_local_bounds(rm, s->robot_joint[r][k + 1].node);
        snprintf(name, sizeof(name), "Robot%02d_GripperHousing", r + 1);
        int housing = model_find_node(rm, name);
        if (housing >= 0) {
            AABB hb = aabb_transform(model_node_local_bounds(rm, housing), rm->nodes[housing].rest_local);
            L->robot_link_box[r][ROBOT_LINK_COUNT - 1] = aabb_merge(L->robot_link_box[r][ROBOT_LINK_COUNT - 1], hb);
        }
    }
    L->has_link_boxes = true;
    if (!asrs_scene_layout(s, &L->asrs)) ok = false;
    L->loader.tool_rest = marker_or_fail(s, "Spot_Loader_Tool", &ok);
    L->loader.stack = marker_or_fail(s, "Spot_Loader_Stack", &ok);
    L->loader.casting_top = mesh_size(&s->models[MODEL_PRODUCTS], "Product_Raw").y;
    L->loader.present = ok;
    if (!welding_scene_layout(s, &L->welding)) ok = false;
    if (!overhead_scene_layout(s, &L->overhead)) ok = false;

    const Model *pm = &s->models[MODEL_PRODUCTS];
    L->product_size = mesh_size(pm, "Product_Machined");
    L->box_size = mesh_size(pm, "Product_Box");
    L->cap_size = mesh_size(pm, "Product_Cap");

    for (int m = 0; m < MODEL_ROBOTS; ++m) {
        const Model *md = &s->models[m];
        for (int i = 0; i < md->node_count; ++i) {
            if (!md->nodes[i].obstacle) continue;
            AABB b = model_node_bounds(md, i);
            if (!aabb_is_valid(b)) continue;
            if (L->obstacle_count >= SIM_MAX_OBSTACLES) {
                fprintf(stderr, "[scene] more than %d obstacles (at %s): raise SIM_MAX_OBSTACLES\n", SIM_MAX_OBSTACLES,
                        md->nodes[i].name);
                ok = false;
                break;
            }
            L->obstacles[L->obstacle_count] = b;
            snprintf(L->obstacle_name[L->obstacle_count], sizeof(L->obstacle_name[0]), "%s", md->nodes[i].name);
            L->obstacle_count++;
        }
    }
    if (ok) ok = worker_rig_build_layout(&s->worker_rig, &s->models[MODEL_FACTORY], &s->models[MODEL_MACHINES], L);
    printf("[scene] layout: %d obstacles, product %.2fx%.2fx%.2f m, carton %.2fx%.2fx%.2f m\n", L->obstacle_count,
           L->product_size.x, L->product_size.y, L->product_size.z, L->box_size.x, L->box_size.y, L->box_size.z);
    if (!agv_scene_layout(s, L)) ok = false;
    return ok;
}

void scene_category_color(int category, float out[4])
{
    static const float colors[3][4] = {{0.12f, 0.36f, 0.85f, 1}, {0.95f, 0.42f, 0.06f, 1}, {0.16f, 0.62f, 0.28f, 1}};
    memcpy(out, colors[(category % 3 + 3) % 3], sizeof(float) * 4);
}

void scene_state_color(MachineState st, float time, float out[3])
{
    float blink = (fmodf(time, 1.0f) < 0.5f) ? 1.0f : 0.15f;
    switch (st) {
    case MACHINE_WORKING: out[0] = 0.10f; out[1] = 1.30f; out[2] = 0.30f; break;
    case MACHINE_WAITING: out[0] = 1.40f; out[1] = 0.70f; out[2] = 0.05f; break;
    case MACHINE_FAULT: out[0] = 1.60f * blink; out[1] = 0.08f * blink; out[2] = 0.06f * blink; break;
    case MACHINE_STOPPED: out[0] = 1.60f; out[1] = 0.08f; out[2] = 0.06f; break;
    case MACHINE_MAINTENANCE: out[0] = 0.10f * blink; out[1] = 0.35f * blink; out[2] = 1.80f * blink; break;
    case MACHINE_SETUP: out[0] = 1.35f; out[1] = 1.15f; out[2] = 0.10f; break;
    default: out[0] = 0.15f; out[1] = 0.45f; out[2] = 1.30f; break;
    }
}

static void set_local(FactoryScene *s, NodeRef r, Mat4 delta)
{
    ModelNode *n = node_of(s, r);
    if (n) n->local = mat4_multiply(n->rest_local, delta);
}

static void set_lamp(FactoryScene *s, NodeRef r, MachineState st, float time)
{
    ModelNode *n = node_of(s, r);
    if (!n) return;
    n->emissive_set = true;
    scene_state_color(st, time, n->emissive);
}

static void slide(FactoryScene *s, NodeRef r, float x, float y, float z)
{
    ModelNode *n = &s->models[r.model].nodes[r.node];
    n->local = mat4_multiply(n->rest_local, transform_translation(x, y, z));
}

static void apply_loader(FactoryScene *s, const InfeedLoader *l)
{
    if (!l->layout.present) return;
    Vec3 d = vec3_sub(l->tool, l->layout.tool_rest);
    slide(s, s->loader.carriage, 0, 0, d.z);
    slide(s, s->loader.head, d.x, 0, 0);
    slide(s, s->loader.stage, 0, 0.5f * d.y, 0); /* two telescopic stages share the stroke */
    slide(s, s->loader.tool, 0, 0.5f * d.y, 0);
}

void scene_apply(FactoryScene *s, const Simulation *sim, float time)
{
    for (int r = 0; r < ROBOT_COUNT; ++r) {
        const Robot *rb = &sim->robots[r];
        for (int j = 0; j < KIN_DOF; ++j)
            set_local(s, s->robot_joint[r][j], transform_rotation_axis(rb->geom.axis[j], rb->q[j]));
        for (int side = 0; side < 2; ++side) {
            ModelNode *jaw = node_of(s, s->robot_jaw[r][side]);
            if (jaw) jaw->local = gripper_jaw_local(&rb->gripper, side);
        }
        set_lamp(s, s->robot_lamp[r], sim->station[r == 0 ? STATION_ROBOT01 : STATION_ROBOT02].state, time);
    }

    const MachineAnimation *a = &sim->anim;
    set_local(s, s->cnc_door, transform_translation(0, a->cnc_door * s->door_travel, 0));
    set_local(s, s->cnc_head, transform_translation_v(a->cnc_head_offset));
    set_local(s, s->cnc_spindle, transform_rotation_y(a->cnc_spindle_angle));
    set_local(s, s->cnc_magazine, transform_rotation_y(sim->orders.magazine_angle));
    set_local(s, s->scan_light, transform_translation(a->scan_offset, 0, 0));
    set_local(s, s->pusher, transform_translation_v(vec3_scale(sim->push_dir, a->pusher_offset)));
    set_local(s, s->sealer, transform_translation(0, a->sealer_offset, 0));
    Vec3 g = vec3_sub(a->gantry_tcp, sim->layout.gantry_home);
    set_local(s, s->gantry_bridge, transform_translation(g.x, 0, 0));
    set_local(s, s->gantry_carriage, transform_translation(0, 0, g.z));
    set_local(s, s->gantry_head, transform_translation(0, g.y, 0));
    for (int i = 0; i < STATION_COUNT; ++i) set_lamp(s, s->lamp[i], sim->station[i].state, time);
    MachineState overall = sim->run == SIM_ESTOP ? MACHINE_STOPPED : sim->run == SIM_RUNNING ? MACHINE_WORKING
                                                                                           : MACHINE_IDLE;
    set_lamp(s, s->control_lamp, overall, time);
    agv_scene_apply(s, sim, time);
    asrs_scene_apply(s, sim, time);
    apply_loader(s, &sim->loader);
    welding_scene_apply(s, sim, time);
    overhead_scene_apply(s, sim);

    /* Conveyors: belts scroll their UVs, rollers spin by travel / radius. */
    Model *fm = &s->models[MODEL_FACTORY];
    for (int c = 0; c < CONV_COUNT; ++c) {
        float travel = sim->conveyors[c].travel;
        if (s->belt[c] >= 0) fm->nodes[s->belt[c]].uv_offset[0] = -fmodf(travel / s->belt_tile[c], 1.0f);
        float angle = fmodf(travel / (s->roller_radius[c] > 0 ? s->roller_radius[c] : 1.0f), 2.0f * MATH_PI);
        Mat4 spin = transform_rotation_axis(vec3(0, 0, -1), angle);
        for (int k = 0; k < s->roller_count[c]; ++k) {
            ModelNode *n = &fm->nodes[s->rollers[c][k]];
            n->local = mat4_multiply(n->rest_local, spin);
        }
    }
    worker_rig_apply(&s->worker_rig, &s->models[MODEL_MACHINES], &sim->workers, time);
    for (int m = 0; m < MODEL_COUNT; ++m) model_update_world(&s->models[m]);
}

void scene_submit_products(const FactoryScene *s, const Simulation *sim, Renderer *r, int highlight)
{
    const Model *pm = &s->models[MODEL_PRODUCTS];
    float h = sim->layout.product_size.y;
    for (int i = 0; i < SIM_MAX_PRODUCTS; ++i) {
        const Product *p = &sim->products[i];
        if (!p->active) continue;
        float tint[4] = {1, 1, 1, 1};
        float glow[3] = {0.9f, 0.7f, 0.05f};
        const float *em = (i == highlight) ? glow : NULL;
        if (p->look == LOOK_BOXED) {
            renderer_submit(r, pm, s->mesh_box, p->transform, tint, em, true);
            continue;
        }
        renderer_submit(r, pm, p->look == LOOK_RAW ? s->mesh_raw : s->mesh_machined, p->transform, tint, em, true);
        if (p->defect && p->look != LOOK_RAW && s->mesh_defect >= 0)
            renderer_submit(r, pm, s->mesh_defect, p->transform, tint, NULL, false);
        if (p->has_cap) {
            float cap[4];
            cap_colour_rgba(variant_get(orders_part_variant(&sim->orders, i))->cap_colour, cap);
            renderer_submit(r, pm, s->mesh_cap, mat4_multiply(p->transform, transform_translation(0, h, 0)), cap, NULL, true);
        }
        if (p->box_scale > 0.0f) {
            /* Carton erecting around the part: a scaling transformation. */
            Mat4 m = mat4_multiply(p->transform, transform_scaling(1.0f, fmaxf(0.04f, p->box_scale), 1.0f));
            renderer_submit(r, pm, s->mesh_box, m, tint, NULL, true);
        }
    }
    if (sim->anim.cap_visible) {
        float cap[4];
        cap_colour_rgba(sim->orders.cap_colour, cap);
        renderer_submit(r, pm, s->mesh_cap, sim->anim.cap_transform, cap, NULL, true);
    }
    agv_scene_submit(s, sim, r);
}

int scene_pick_zone(const FactoryScene *s, Vec3 origin, Vec3 dir)
{
    int best = -1;
    float best_t = 1e30f;
    for (int i = 0; i < s->zone_count; ++i) {
        float t;
        if (aabb_is_valid(s->zones[i].bounds) && ray_aabb(origin, dir, s->zones[i].bounds, &t) && t < best_t) {
            /* Prefer machines over large storage zones when both are hit. */
            float vol = vec3_length(aabb_half(s->zones[i].bounds));
            float score = t + vol * 0.5f;
            if (score < best_t) { best_t = score; best = i; }
        }
    }
    return best;
}

int scene_zone_for_station(const FactoryScene *s, int station)
{
    for (int i = 0; i < s->zone_count; ++i)
        if (s->zones[i].station == station) return i;
    return -1;
}
