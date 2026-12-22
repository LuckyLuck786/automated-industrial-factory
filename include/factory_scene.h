#ifndef FACTORY_SCENE_H
#define FACTORY_SCENE_H

/*
 * Binds the exported Blender models to the simulation:
 *  - builds the FactoryLayout from marker empties, robot joint offsets,
 *    gripper jaws, product template sizes and obstacle-flagged nodes;
 *  - each frame writes simulation state into node transforms (hierarchical
 *    modelling: joints, jaws, doors, spindles, pushers, gantry axes, rollers);
 *  - submits product instances for drawing.
 */

#include "agv_scene.h"
#include "camera.h"
#include "model_loader.h"
#include "renderer.h"
#include "simulation.h"
#include "workers_scene.h"

typedef enum { MODEL_FACTORY, MODEL_MACHINES, MODEL_ROBOTS, MODEL_PRODUCTS, MODEL_COUNT } ModelId;

typedef struct {
    int model, node;
} NodeRef;

#define SCENE_MAX_ROLLERS 160
#define SCENE_MAX_ZONES 24

typedef struct {
    char name[48];
    int station;       /* StationId, or -1 for zones without a state machine */
    char prefix[24];   /* node name prefix in the models */
    Vec3 label_pos;
    AABB bounds;
    OrbitPose view;
} SceneZone;

/* Welding cell nodes (feature 04), bound and posed by src/ui_welding.c */
typedef struct {
    NodeRef robot_base, joint[KIN_DOF], tcp, torch, lamp;
    NodeRef turntable, shuttle, fork;
    NodeRef clamp[WELD_FIXTURES][WELD_CLAMPS_PER_FIXTURE];
    int mesh_frame, mesh_bead;
    float bead_length; /* template length along x */
} WeldingNodes;

/* AS/RS nodes, bound and posed by src/ui_asrs.c */
#define ASRS_POOL_BINS (2 * ASRS_LANE_CAPACITY)
typedef struct {
    NodeRef mast, carriage, fork_mid, fork_top, load, lamp;
    NodeRef bin[ASRS_SLOT_COUNT];
    NodeRef pool[ASRS_POOL_BINS];
} AsrsNodes;

/* Overhead conveyor nodes, bound and posed by src/ui_overhead.c */
#define OVERHEAD_FAN_COUNT 2
typedef struct {
    NodeRef carrier[OVERHEAD_MAX_CARRIERS], frame[OVERHEAD_MAX_CARRIERS];
    int carrier_count;
    NodeRef load_frame, unload_frame, rack[OVERHEAD_RACK_SLOTS], fan[OVERHEAD_FAN_COUNT];
} OverheadNodes;

/* Infeed loader: carriage (beam) > head (cross slide) > stage > tool (telescope) */
typedef struct {
    NodeRef carriage, head, stage, tool;
} LoaderNodes;
#define LOADER_ZONE_PREFIX "Loader_"

typedef struct FactoryScene {
    Model models[MODEL_COUNT];

    NodeRef robot_base[ROBOT_COUNT];
    NodeRef robot_joint[ROBOT_COUNT][KIN_DOF];
    NodeRef robot_jaw[ROBOT_COUNT][2];
    NodeRef robot_lamp[ROBOT_COUNT];

    NodeRef cnc_door, cnc_head, cnc_spindle, scan_light, pusher, sealer;
    NodeRef cnc_magazine; /* feature 08: tool magazine, turns during tool changes */
    NodeRef gantry_bridge, gantry_carriage, gantry_head;
    NodeRef lamp[STATION_COUNT];
    NodeRef control_lamp;
    NodeRef video_wall_screen, andon_screen[2]; /* feature 12: live render-to-texture screens */
    float door_travel;

    int belt[CONV_COUNT];
    float belt_tile[CONV_COUNT];
    int rollers[CONV_COUNT][SCENE_MAX_ROLLERS];
    float roller_radius[CONV_COUNT];
    int roller_count[CONV_COUNT];

    int mesh_raw, mesh_machined, mesh_cap, mesh_box, mesh_defect;

    AgvSceneNodes agv;
    SceneZone zones[SCENE_MAX_ZONES];
    int zone_count;
    AABB building;
    WorkerRig worker_rig;
    AsrsNodes asrs;
    LoaderNodes loader;
    WeldingNodes weld; /* feature 04 */
    OverheadNodes overhead;
} FactoryScene;

bool scene_load(FactoryScene *s, const char *root_dir);
void scene_free(FactoryScene *s);
bool scene_build_layout(const FactoryScene *s, FactoryLayout *out);
void scene_apply(FactoryScene *s, const Simulation *sim, float time);
void scene_submit_products(const FactoryScene *s, const Simulation *sim, Renderer *r, int highlight_product);
int scene_pick_zone(const FactoryScene *s, Vec3 origin, Vec3 dir);
int scene_zone_for_station(const FactoryScene *s, int station);
Vec3 scene_marker(const FactoryScene *s, const char *name, bool *found);
Model *const *scene_model_list(FactoryScene *s);
void scene_category_color(int category, float out[4]);
void scene_state_color(MachineState state, float time, float out[3]);

#endif
