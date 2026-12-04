#ifndef FACTORY_MAINTENANCE_H
#define FACTORY_MAINTENANCE_H

/*
 * Predictive maintenance (digital twin of the line's wearing assets).
 *
 * Each asset accumulates wear from its load (spindle time, robot joint
 * travel, belt run time, pusher strokes). Simulated condition sensors read
 * vibration RMS (base + k * wear^2 + noise) and bearing temperature (first
 * order thermal model). A least-squares line through the recent vibration
 * samples is extrapolated to the ISO 10816 zone C/D limit to estimate the
 * remaining useful life (RUL). When the RUL falls below a horizon a work
 * order is raised; the asset is serviced when it is idle (MAINTENANCE state,
 * then wear resets). An asset that reaches wear 1 breaks down (FAULT state,
 * longer repair).
 *
 * The station state changes stay inside the simulation. The work order API
 * (maint_next_order / maint_start_order / maint_complete_order) lets another
 * feature (the technician) take over dispatching: set auto_dispatch = false.
 */

#include <stdbool.h>

#include "kinematics.h"

#define MAINT_ROBOTS 2            /* == ROBOT_COUNT (checked in maintenance.c) */
#define MAINT_MAX_ORDERS 16       /* work order ring (newest kept) */
#define MAINT_HISTORY 180         /* vibration samples kept per asset (3 min at 1 Hz) */
#define MAINT_FIT_WINDOW 90       /* samples used by the trend fit */
#define MAINT_SAMPLE_PERIOD 1.0f  /* s between sensor samples */
#define MAINT_RUL_INFINITE 1.0e9f /* no rising trend */

typedef enum {
    ASSET_CNC_SPINDLE,
    ASSET_ROBOT01,
    ASSET_ROBOT02,
    ASSET_CONV_INFEED,   /* C1 drive */
    ASSET_CONV_TRANSFER, /* C2 drive */
    ASSET_CONV_OUTFEED,  /* C3, CV and C4 drive */
    ASSET_PUSHER,        /* sorter pusher cylinder */
    ASSET_COUNT
} AssetId;

typedef enum { VIB_ZONE_A, VIB_ZONE_B, VIB_ZONE_C, VIB_ZONE_D } VibrationZone;
typedef enum { ASSET_RUNNING, ASSET_IN_MAINTENANCE, ASSET_BROKEN } AssetMode;
typedef enum { ORDER_OPEN, ORDER_IN_PROGRESS, ORDER_DONE } OrderStatus;
typedef enum { ORDER_PLANNED, ORDER_BREAKDOWN } OrderKind;

/* ISO 10816-1 zone boundaries, vibration velocity RMS in mm/s. */
typedef struct {
    float ab, bc, cd;
} IsoZones;

typedef struct {
    double slope, intercept; /* v(t) = intercept + slope * t */
    bool valid;
} LinearFit;

typedef struct {
    float wear;        /* 0 new .. 1 failure */
    float load;        /* load units since the last service */
    float inst_load;   /* current load ratio 0..1 (heat input) */
    float vibration;   /* last sample, mm/s RMS */
    float temperature; /* bearing temperature, deg C */
    float rul;         /* s of operation, MAINT_RUL_INFINITE without a rising trend */
    LinearFit fit;
    float samples[MAINT_HISTORY];
    float sample_time[MAINT_HISTORY];
    int sample_head, sample_count; /* ring buffer, head = next write */
    AssetMode mode;
    float mode_timer;  /* s left in maintenance or repair */
    int order;         /* index of the active order in orders[] or -1 */
    int services, breakdowns;
} AssetHealth;

typedef struct {
    int id;
    AssetId asset;
    OrderKind kind;
    OrderStatus status;
    double raised, started, finished;
    float rul_at_raise;
    bool technician_called;
} WorkOrder;

typedef struct Maintenance {
    AssetHealth asset[ASSET_COUNT];
    WorkOrder orders[MAINT_MAX_ORDERS];
    int order_count;   /* orders ever raised; slot = (id - 1) % MAINT_MAX_ORDERS */
    float sample_timer;
    float prev_q[MAINT_ROBOTS][KIN_DOF];
    float prev_pusher;
    bool auto_dispatch; /* true: the simulation starts and completes orders itself */
} Maintenance;

struct Simulation;

/* Pure models (unit-tested). */
LinearFit maint_fit_line(const float *t, const float *v, int n);
float maint_rul(LinearFit fit, double now, float limit); /* s until the fit reaches limit */
float maint_thermal_step(float temp, float ambient, float heat_in, float capacity, float conductance, float dt);
VibrationZone maint_zone(const IsoZones *z, float v);
float maint_vibration_model(AssetId a, float wear); /* noise-free RMS */

/* Asset data. */
const char *maint_asset_name(AssetId a);
int maint_asset_station(AssetId a); /* StationId shown for the asset */
const IsoZones *maint_asset_zones(AssetId a);
const char *maint_zone_name(VibrationZone z);
const char *maint_order_status_name(OrderStatus s);

/* Life cycle, called by the simulation. */
void maint_reset(struct Simulation *s);
void maint_step(struct Simulation *s, float dt);   /* wear, sensors, orders; RUNNING only */
void maint_apply_status(struct Simulation *s);     /* MAINTENANCE / FAULT station states */
bool maint_station_halted(const struct Simulation *s, int station); /* station must not move */

/* Work order queue API. Ids start at 1; -1 = none. */
int maint_next_order(const struct Simulation *s);          /* oldest OPEN order */
const WorkOrder *maint_order(const struct Simulation *s, int id);
bool maint_start_order(struct Simulation *s, int id);      /* false if the asset is busy */
bool maint_complete_order(struct Simulation *s, int id);
Vec3 maint_asset_position(const struct Simulation *s, AssetId a); /* world position for a technician */

#endif
