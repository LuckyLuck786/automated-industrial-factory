#ifndef FACTORY_SIMULATION_H
#define FACTORY_SIMULATION_H

/*
 * Deterministic, event-driven production simulation.
 *
 * The simulation advances in fixed steps (SIM_DT) independent of the frame
 * rate and contains no OpenGL code. Every station is a small state machine
 * that accepts a product, processes it and releases it downstream. All
 * randomness (defects) comes from a seeded xorshift generator, so a run is
 * reproducible from its seed.
 */

#include <stdint.h>

#include "agv.h"
#include "asrs.h"
#include "loader.h"
#include "welding.h"
#include "overhead.h"
#include "collision.h"
#include "conveyor.h"
#include "energy.h"
#include "heatmap.h"
#include "oee.h"
#include "orders.h"
#include "production.h"
#include "robot.h"
#include "workers.h"

#define SIM_DT (1.0f / 120.0f)
#define SIM_MAX_PRODUCTS 96
#define SIM_MAX_OBSTACLES 128
#define SIM_EVENT_CAPACITY 64
#define SIM_THROUGHPUT_BINS 20
#define SIM_THROUGHPUT_BIN_SECONDS 30.0f
#define SIM_RECENT_COMPLETIONS 64
#define PALLET_GRID 3
#define PALLET_LAYERS 2
#define PALLET_CAPACITY (PALLET_GRID * PALLET_GRID * PALLET_LAYERS)
#define REJECT_BIN_CAPACITY 12
#define INFEED_MAX_QUEUE 4

typedef enum { CONV_C1, CONV_C2, CONV_C3, CONV_CV, CONV_C4, CONV_COUNT } ConveyorId;
typedef enum { ROBOT_01, ROBOT_02, ROBOT_COUNT } RobotId;
typedef enum { GATE_INSPECT, GATE_SORT, GATE_PACK } GateId;

typedef enum {
    STATION_RAW_STORAGE,
    STATION_ROBOT01,
    STATION_CNC,
    STATION_ROBOT02,
    STATION_ASSEMBLY,
    STATION_INSPECTION,
    STATION_SORTER,
    STATION_PACKAGING,
    STATION_PALLETIZER,
    STATION_CONVEYORS,
    STATION_COUNT
} StationId;

typedef enum {
    MACHINE_IDLE, MACHINE_WORKING, MACHINE_WAITING, MACHINE_FAULT, MACHINE_STOPPED, MACHINE_MAINTENANCE, MACHINE_SETUP
} MachineState;
typedef enum { SIM_READY, SIM_RUNNING, SIM_PAUSED, SIM_ESTOP } SimRunState;
typedef enum {
    SIM_CMD_START,
    SIM_CMD_PAUSE,
    SIM_CMD_RESUME,
    SIM_CMD_TOGGLE,
    SIM_CMD_RESET,
    SIM_CMD_ESTOP,
    SIM_CMD_ESTOP_RELEASE
} SimCommand;
typedef enum { EVENT_INFO, EVENT_WARNING, EVENT_ALARM } EventSeverity;

enum {
    ALARM_ESTOP = 1 << 0,
    ALARM_BIN_FULL = 1 << 1,
    ALARM_R1_COLLISION = 1 << 2,
    ALARM_R2_COLLISION = 1 << 3,
    ALARM_R1_IK = 1 << 4,
    ALARM_R2_IK = 1 << 5,
    ALARM_INFEED_FULL = 1 << 6,
    ALARM_PALLET_EXCHANGE = 1 << 7,
    ALARM_COUNT = 8
};

/* Everything the simulation needs to know about the physical plant. The
 * application fills it from the exported Blender markers; tests build it
 * by hand. */
typedef struct FactoryLayout {
    Vec3 conveyor_start[CONV_COUNT];
    Vec3 conveyor_end[CONV_COUNT];
    Bezier3 curve; /* CONV_CV */

    Mat4 robot_base[ROBOT_COUNT];
    RobotGeometry robot_geometry[ROBOT_COUNT];
    Gripper robot_gripper[ROBOT_COUNT];
    AABB robot_link_box[ROBOT_COUNT][ROBOT_LINK_COUNT];
    bool has_link_boxes;

    Vec3 cnc_fixture;    /* top of the CNC vice table */
    Vec3 asm_fixture;    /* top of the assembly nest */
    Vec3 cap_feeder;     /* top of the cap pick nest */
    Vec3 inspect_point;  /* on C3 */
    Vec3 sorter_point;   /* on C3 */
    Vec3 pusher_rest;    /* pusher plate centre at rest */
    Vec3 reject_chute;   /* top of the reject chute */
    Vec3 reject_bin;     /* bin floor centre */
    Vec3 package_point;  /* on C4 */
    Vec3 pallet_origin;  /* pallet deck centre */
    Vec3 gantry_home;    /* palletiser suction TCP at rest */

    Vec3 product_size;   /* full extents in the part frame (x length, y height, z width) */
    Vec3 box_size;
    Vec3 cap_size;

    AABB obstacles[SIM_MAX_OBSTACLES];
    char obstacle_name[SIM_MAX_OBSTACLES][32];
    int obstacle_count;

    AgvRoadmap agv_map; /* empty: no AGV fleet (palletiser exchanges pallets by itself) */
    WorkerLayout workers; /* walkway graph, schedules, cells and light curtains */
    AsrsLayout asrs; /* AS/RS high-bay store (present = false: none) */
    LoaderLayout loader; /* infeed loader gantry (present = false: none) */
    AABB hall;          /* building floor extent: heat map grid (feature 7) */
    int high_bay_lamps; /* Lamp_* markers: lighting load of the energy model */
    WeldingLayout welding; /* feature 04: welding cell (present = false: none) */
    OverheadLayout overhead; /* overhead conveyor (segment_count = 0: none) */
    Vec3 cnc_tool_pocket;  /* feature 08: spindle head offset that seats the spindle in the magazine pickup pocket */
} FactoryLayout;

typedef struct {
    float conveyor_speed;  /* m/s */
    float spawn_interval;  /* s between raw parts */
    float defect_rate;     /* 0..1 machining defect probability */
    float robot_speed;     /* motion speed scale */
    float machining_time;  /* s */
    uint32_t seed;
} SimSettings;

typedef struct {
    MachineState state;
    int product;   /* product index or -1 */
    int phase;
    float timer;
    int cycles;
    double busy_time;
    char detail[64];
} StationStatus;

typedef struct {
    double time;
    EventSeverity severity;
    char text[96];
} SimEvent;

typedef struct {
    int spawned, completed, rejected, passed, failed, pallets_shipped;
    int completed_by_category[PRODUCT_CATEGORY_COUNT];
    double cycle_time_sum;
    int throughput[SIM_THROUGHPUT_BINS]; /* completions per bin, ring buffer */
    int throughput_head;
    float bin_timer;
    double recent[SIM_RECENT_COMPLETIONS];
    int recent_count;
} SimCounters;

/* Positions of animated machine parts, read by the renderer. */
typedef struct {
    float cnc_door;          /* 0 closed .. 1 open */
    float cnc_spindle_angle; /* radians */
    float cnc_spindle_rpm;
    Vec3 cnc_head_offset;
    float scan_offset;
    int inspect_result;      /* 0 none, 1 pass, 2 fail */
    float pusher_offset;
    float sealer_offset;
    Vec3 gantry_tcp;
    bool cap_visible;
    Mat4 cap_transform;
} MachineAnimation;

typedef enum {
    TASK_NONE,
    TASK_LOAD_CNC,
    TASK_UNLOAD_CNC,
    TASK_LOAD_ASSEMBLY,
    TASK_FETCH_CAP,
    TASK_UNLOAD_ASSEMBLY
} RobotTask;

typedef struct Simulation {
    FactoryLayout layout;
    SimSettings settings;
    SimRunState run;
    double time;
    double run_time;
    uint32_t rng;

    Conveyor conveyors[CONV_COUNT];
    Robot robots[ROBOT_COUNT];
    RobotTask robot_task[ROBOT_COUNT];
    int robot_product[ROBOT_COUNT];
    bool robot_holding[ROBOT_COUNT];
    Mat4 grasp_offset[ROBOT_COUNT];

    Product products[SIM_MAX_PRODUCTS];
    int next_id;

    StationStatus station[STATION_COUNT];
    MachineAnimation anim;

    /* station working data */
    float spawn_timer;
    bool cap_ready, cap_held;
    float cap_refill_timer;
    Mat4 cap_grasp_offset;
    Vec3 push_dir;
    float push_stroke, push_gap;
    Bezier3 chute_curve;
    Vec3 gantry_from, gantry_to;
    float gantry_lift;
    Vec3 gantry_grip_offset;
    int pallet_fill;
    int reject_count;
    float bin_exchange_timer;

    SimCounters counters;
    SimEvent events[SIM_EVENT_CAPACITY];
    int event_head, event_count;
    unsigned alarms;

    AgvFleet agv;
    Workers workers; /* people on the floor and the robots' safety speed scale */
    Asrs asrs; /* high-bay store feeding raw bins (src/asrs.c) */
    InfeedLoader loader; /* tote to C1 (src/loader.c) */
    EnergyMeter energy; /* electrical power and energy per asset (src/energy.c) */
    Heatmap heatmap;    /* floor traffic heat map (src/heatmap.c) */
    WeldingCell welding; /* feature 04: Robot03 welding cell (src/welding.c) */
    DigitalTwin twin; /* OEE and predictive maintenance (src/oee.c, src/maintenance.c) */
    Overhead overhead; /* power-and-free conveyor and finishing booth (src/overhead.c) */
    OrderSystem orders;  /* feature 08: customer orders, dispatch and changeovers (src/orders.c) */
} Simulation;

SimSettings sim_default_settings(void);
void sim_init(Simulation *s, const FactoryLayout *layout, const SimSettings *settings);
void sim_reset(Simulation *s);
void sim_step(Simulation *s, float dt);
void sim_command(Simulation *s, SimCommand cmd);
void sim_apply_settings(Simulation *s);

void sim_log(Simulation *s, EventSeverity severity, const char *fmt, ...);
const SimEvent *sim_event(const Simulation *s, int newest_index); /* 0 = latest, NULL past the end */
int sim_products_in_process(const Simulation *s);
float sim_production_rate(const Simulation *s); /* completed units per minute (last 2 minutes) */
float sim_average_cycle_time(const Simulation *s);
float sim_utilisation(const Simulation *s, StationId id);
Vec3 sim_pallet_slot(const Simulation *s, int k);
int sim_conveyor_count(const Simulation *s, ConveyorId c);
float sim_random(Simulation *s); /* 0..1 from the seeded xorshift stream */

const char *sim_run_state_name(SimRunState state);
const char *sim_machine_state_name(MachineState state);
const char *sim_station_name(StationId id);
const char *sim_alarm_name(unsigned alarm_bit);

#endif
