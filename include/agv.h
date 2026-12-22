#ifndef FACTORY_AGV_H
#define FACTORY_AGV_H

/*
 * AGV fleet: three under-ride automated guided vehicles that move full
 * pallets from the palletiser to finished goods and raw bins from the AS/RS
 * pick-up/drop station to the C1 load point, and charge themselves.
 *
 * Algorithms (all hand-written, no OpenGL):
 *  - guide-path roadmap: nodes and directed lanes read from Blender markers,
 *    checked at load against the layout's obstacle boxes (slab test);
 *  - A* shortest path on the roadmap with the Euclidean heuristic;
 *  - corner smoothing with cubic Bezier fillets, arc-length parameterised;
 *  - traffic control: every mission reserves all its nodes and lane segments
 *    before it starts and releases them behind the vehicle (no hold-and-wait,
 *    so no deadlock);
 *  - differential-drive kinematics, trapezoidal speed profile with a
 *    curvature speed limit;
 *  - safety laser scanner: protective (stop) and warning (slow) fields.
 *
 * Coordinates: OpenGL world (x east, y up, z south); the floor is y = 0.
 * Headings are angles about +Y; heading 0 faces +X.
 */

#include <stdbool.h>

#include "bezier.h"
#include "collision.h"
#include "floor_body.h"
#include "matrix.h"

#define AGV_COUNT 3
#define AGV_MAX_NODES 48
#define AGV_MAX_LANES 96
#define AGV_MAX_ROUTE 64
#define AGV_MAX_PIECES 48
#define AGV_NAME_MAX 24
#define AGV_PALLET_POOL 6
#define AGV_BIN_POOL 6
#define AGV_BIN_FLOOR 0.08f           /* tray plus tote floor, under the castings */
#define AGV_FG_BUFFER_SLOTS 2
#define AGV_MAX_EXTERNAL 32
#define AGV_RAW_QUEUE_MAX 3
#define AGV_EVENT_CAPACITY 16

/* Kinematics and safety (SI units). */
#define AGV_CRUISE_SPEED 1.2f        /* m/s empty, driving forwards */
#define AGV_LOADED_SPEED 0.9f        /* m/s with a pallet or bin */
#define AGV_REVERSE_SPEED 0.6f       /* m/s driving backwards */
#define AGV_ACCEL 0.5f               /* m/s^2 */
#define AGV_DECEL 0.6f               /* m/s^2 */
#define AGV_LATERAL_ACCEL 0.3f       /* m/s^2: curve speed limit v = sqrt(a_lat / kappa) */
#define AGV_PIVOT_RATE 0.9f          /* rad/s rotating in place */
#define AGV_CORNER_RADIUS 1.0f       /* m: largest Bezier fillet cut-back */
#define AGV_MIN_CORNER_CUT 0.15f     /* m: tighter corners than this fail the roadmap check */
#define AGV_PROTECT_FIELD 0.6f       /* m ahead of the bumper: stop */
#define AGV_WARN_FIELD 1.5f          /* m ahead of the bumper: slow down */
#define AGV_WARN_FACTOR 0.3f         /* speed fraction inside the warning field */
#define AGV_FIELD_MARGIN 0.1f        /* m added to the half width of the fields */
#define AGV_ROLL_ON_TIME 2.6f        /* s a tote takes to roll from the AS/RS lane onto the deck */
#define AGV_LIFT_TIME 1.5f           /* s to raise or lower the deck */
#define AGV_MIN_LANE 1.75f           /* m: shortest lane (adjacent stopped AGVs never touch) */
#define AGV_DOCK_TOLERANCE 0.05f     /* m: end-on docking gap counted as touching the machine */
#define AGV_ENVELOPE_HEIGHT 1.3f     /* m: obstacles lower than this block the lanes */

/* Battery (fraction of capacity). */
#define AGV_INITIAL_BATTERY {0.92f, 0.66f, 0.41f}
#define AGV_DRAIN_PER_METRE 0.0012f
#define AGV_DRAIN_PER_LIFT 0.003f
#define AGV_DRAIN_IDLE 0.00008f      /* per second */
#define AGV_CHARGE_RATE 0.0045f      /* per second on a dock */
#define AGV_BATTERY_LOW 0.25f
#define AGV_BATTERY_FULL 0.90f

/* Handoff timing. */
#define AGV_MAGAZINE_TIME 4.0f       /* s: empty pallet from the magazine onto the stand */
#define AGV_FG_TRANSFER_TIME 15.0f   /* s: delivered pallet moved from the drop stand to the outbound buffer */

typedef enum {
    AGV_NODE_WAYPOINT,
    AGV_NODE_DOCK,
    AGV_NODE_PARK,
    AGV_NODE_PALLET_PICK,   /* under the palletiser: an empty AGV may drive under a pallet here */
    AGV_NODE_FINISHED_DROP,
    AGV_NODE_RAW_PICK,
    AGV_NODE_RAW_DROP
} AgvNodeKind;

typedef struct {
    char name[AGV_NAME_MAX];
    Vec3 pos; /* floor point */
    AgvNodeKind kind;
    float max_cut; /* largest corner fillet cut-back that clears the obstacles */
} AgvNode;

typedef struct {
    int from, to;
    int segment; /* physical segment, shared by the lanes a->b and b->a */
    float length;
} AgvLane;

/* Vehicle and load dimensions, measured from the Blender models. */
typedef struct {
    float half_length, half_width; /* chassis footprint */
    float deck_top;                /* deck top with the lift down */
    float lift;                    /* deck stroke */
    float stand_top;               /* rail top of the load stands */
    Vec3 pallet_size;              /* x long side, y height, z short side */
    Vec3 bin_size;
    Vec3 box_size;                 /* carton */
} AgvGeometry;

typedef struct AgvRoadmap {
    AgvNode nodes[AGV_MAX_NODES];
    int node_count;
    AgvLane lanes[AGV_MAX_LANES];
    int lane_count;
    int segment_count;
    Vec3 fg_buffer[AGV_FG_BUFFER_SLOTS];
    int fg_buffer_count;
    Vec3 pallet_deck; /* palletiser pallet deck top centre (Spot_Pallet) */
    AgvGeometry geom;
} AgvRoadmap;

typedef enum { AGV_TASK_NONE, AGV_TASK_PALLET, AGV_TASK_RAW, AGV_TASK_CHARGE, AGV_TASK_PARK } AgvTask;
typedef enum {
    AGV_ST_IDLE,
    AGV_ST_WAIT_TRAFFIC,
    AGV_ST_DRIVING,
    AGV_ST_SLOW,      /* warning field occupied */
    AGV_ST_STOPPED,   /* protective field occupied */
    AGV_ST_PIVOT,
    AGV_ST_LIFT,
    AGV_ST_LOWER,
    AGV_ST_CHARGING,
    AGV_ST_WAIT_LOAD, /* at the AS/RS P&D, no outbound bin yet */
    AGV_ST_COUNT
} AgvState;
typedef enum { AGV_ACT_NONE, AGV_ACT_LIFT_PALLET, AGV_ACT_LOWER_PALLET, AGV_ACT_LIFT_BIN, AGV_ACT_LOWER_BIN } AgvAction;
typedef enum { AGV_LOAD_NONE, AGV_LOAD_PALLET, AGV_LOAD_BIN } AgvLoad;
typedef enum { AGV_SPOT_FILLING, AGV_SPOT_FULL, AGV_SPOT_LIFTED, AGV_SPOT_EMPTY } AgvPalletSpot;
typedef enum { AGV_POOL_HIDDEN, AGV_POOL_PALLETISER, AGV_POOL_CARRIED, AGV_POOL_STAND, AGV_POOL_BUFFER } AgvPoolState;

/* One piece of a run: a straight line or a Bezier corner fillet. */
typedef struct {
    bool curve;
    Vec3 a, b;        /* line end points */
    BezierPath path;  /* fillet with arc-length table */
    float s0, length; /* start and length along the run */
    float vmax;       /* curvature speed limit */
} AgvPiece;

typedef struct {
    int id;
    Vec3 pos;
    float heading;
    float speed;     /* signed along the heading: negative when reversing */
    float omega;     /* yaw rate (differential drive: v_r - v_l = omega * track) */
    float lift;      /* deck 0 down .. 1 up */
    float battery;
    float odometer;
    AgvState state;
    AgvTask task;
    AgvLoad load;
    int load_item;   /* pool index of the pallet or bin carried, -1 none */
    int node;        /* node it stands on or last passed */
    bool charging;
    int home_dock;   /* node index */

    /* mission: node route with an action per node */
    int route[AGV_MAX_ROUTE];
    AgvAction action[AGV_MAX_ROUTE];
    int route_len, cursor;
    bool reserved;   /* mission resources held */
    bool action_done;
    float timer;

    /* current run: continuous drive between two stops */
    AgvPiece pieces[AGV_MAX_PIECES];
    int piece_count;
    float run_length, run_s;
    float node_s[AGV_MAX_ROUTE]; /* arc length where the run passes route[cursor + k] */
    int run_first, run_last;     /* route indices */
    bool running, reverse;
    float pivot_target;
    bool pivoting;
    float field_hit;             /* 0 clear, 1 warning, 2 protective (for the overlay) */
    int tasks_done;
} Agv;

typedef struct {
    AgvPoolState state;
    Mat4 pose;   /* bottom centre */
    int cartons;
    int castings; /* raw castings drawn in a tote */
    int agv;     /* carrier when CARRIED */
    int slot;    /* buffer slot */
    double placed_at;
} AgvLoadItem;

typedef struct {
    char text[96];
    int severity; /* 0 info, 1 warning, 2 alarm (EventSeverity values) */
} AgvEvent;

typedef struct AgvFleet {
    AgvRoadmap map;
    bool active;
    double time;
    Agv agv[AGV_COUNT];
    int node_owner[AGV_MAX_NODES];
    int segment_owner[AGV_MAX_LANES];
    int node_target[AGV_MAX_NODES];  /* mission destination claims */

    /* special nodes */
    int n_pallet, n_finished, n_raw_pick, n_raw_drop, n_park[4], park_count, n_dock[AGV_COUNT], dock_count;

    /* palletiser handoff */
    AgvPalletSpot pallet_spot;
    int spot_pallet;         /* pool index on the palletiser stand */
    int full_cartons;
    float spot_timer;
    bool pallet_assigned;
    int fg_stand_pallet;     /* pool index on the finished-goods stand, -1 none */
    float fg_timer;
    int fg_buffer[AGV_FG_BUFFER_SLOTS]; /* pool index, -1 empty */
    AgvLoadItem pallets[AGV_PALLET_POOL];

    /* raw bins */
    int raw_pending, raw_requested, raw_coalesced, raw_delivered;
    int drop_bin;            /* bin on the C1 drop stand, -1 none */
    bool raw_gated;          /* raw picks wait for a bin from the AS/RS */
    bool raw_source_ready;   /* an outbound bin waits at the P&D */
    bool stand_managed;      /* the infeed loader empties the drop stand: wait until it is clear */
    int bin_castings;        /* castings in a full tote */
    Vec3 raw_source;         /* tote position at the AS/RS lane end */
    bool raw_roll_on;        /* animate the roll from raw_source onto the deck */
    int raw_taken;           /* bins lifted since agv_take_raw_pickups() */
    AgvLoadItem bins[AGV_BIN_POOL];

    int pallets_delivered;
    float distance_total;

    FloorBody external[AGV_MAX_EXTERNAL];
    int external_count;

    AgvEvent events[AGV_EVENT_CAPACITY];
    int event_count;
} AgvFleet;

/* ---- infeed loader handoff ---- */
void agv_manage_stand(AgvFleet *f, int castings_per_bin); /* also puts a first full tote on the stand */
void agv_set_raw_source_point(AgvFleet *f, Vec3 p);
int agv_take_stand_bin(AgvFleet *f);              /* pool index; clears the stand for the next tote */
void agv_free_bin(AgvFleet *f, int item);
Mat4 agv_casting_pose(const AgvLoadItem *bin, int k, Vec3 casting_size); /* bottom centre of casting k */

/* ---- roadmap construction and checks ---- */
void agv_roadmap_clear(AgvRoadmap *m);
AgvNodeKind agv_node_kind_from_name(const char *name);
int agv_roadmap_add_node(AgvRoadmap *m, const char *name, Vec3 pos);           /* index or -1 */
int agv_roadmap_find(const AgvRoadmap *m, const char *name);
bool agv_roadmap_add_lane(AgvRoadmap *m, const char *from, const char *to);   /* fails loudly */
/* Lane lengths, spacing and obstacle clearance (boxes inflated by the AGV half width).
 * Writes a message naming the offending lane and obstacle on failure. */
bool agv_roadmap_validate(const AgvRoadmap *m, const AABB *obstacles, const char (*obstacle_names)[32],
                          int obstacle_count, char *err, int err_size);
/* Shrinks each node's fillet cut-back until its corners clear the inflated obstacles. */
void agv_roadmap_fit_corners(AgvRoadmap *m, const AABB *obstacles, int obstacle_count);
/* 2D segment against an AABB (x/z slab test), boxes inflated by `inflate`. */
bool agv_segment_hits_box(Vec3 a, Vec3 b, AABB box, float inflate);

/* A* on the directed lanes, Euclidean heuristic. A loaded AGV may not pass under the
 * palletiser (pallet-pick node) except as start or goal. Returns the node count, -1 if unreachable. */
int agv_astar(const AgvRoadmap *m, int start, int goal, bool loaded, int *out, int max, float *cost);

/* Cubic Bezier corner fillet: elevates the quadratic with control point at the corner. */
Bezier3 agv_corner_fillet(Vec3 corner, Vec3 dir_in, Vec3 dir_out, float cut);
float agv_bezier_max_curvature(const Bezier3 *b);

/* ---- fleet ---- */
bool agv_fleet_reset(AgvFleet *f, const AgvRoadmap *map, const float initial_battery[AGV_COUNT]);
void agv_step(AgvFleet *f, float dt);

/* Palletiser handoff: full pallet waiting; the spot is clear when the state is FILLING again. */
void agv_pallet_full(AgvFleet *f, int cartons);
AgvPalletSpot agv_pallet_spot(const AgvFleet *f);

/* Interfaces for other features. */
void agv_request_raw_run(AgvFleet *f);
/* AS/RS coupling: with gated = true a raw pick waits until bin_ready; the caller removes
 * the bins the AGVs lifted (agv_take_raw_pickups returns that count and clears it). */
void agv_set_raw_source(AgvFleet *f, bool gated, bool bin_ready);
int agv_take_raw_pickups(AgvFleet *f);
int agv_floor_bodies(const AgvFleet *f, FloorBody *out, int max);
void agv_set_external_bodies(AgvFleet *f, const FloorBody *bodies, int n);

/* Scanner test of one vehicle against a body: 0 clear, 1 warning, 2 protective. */
int agv_scan_body(const AgvFleet *f, const Agv *a, const FloorBody *body);
/* Field outline on the floor (4 corners) for the debug overlay. */
void agv_field_corners(const AgvFleet *f, const Agv *a, float length, Vec3 out[4]);

/* Footprint of a vehicle including its load, for collision tests and drawing. */
OBB agv_footprint(const AgvFleet *f, const Agv *a);
Mat4 agv_pose(const Agv *a);                 /* chassis on the floor */
Mat4 agv_carton_pose(const AgvFleet *f, const AgvLoadItem *pallet, int k);
bool agv_pop_event(AgvFleet *f, AgvEvent *out);

const char *agv_state_name(AgvState s);
const char *agv_task_name(AgvTask t);
float agv_route_cost(const AgvFleet *f, int from, int to, bool loaded); /* -1 unreachable */

#endif
