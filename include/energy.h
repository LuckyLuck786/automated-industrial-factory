#ifndef FACTORY_ENERGY_H
#define FACTORY_ENERGY_H

/*
 * Energy monitoring (feature 7). Each simulation step the meter estimates the
 * electrical power of every asset from the simulation state, integrates
 * energy per asset and in total, keeps a one-second power trend for the last
 * ten minutes and the rolling 15-minute demand with its peak.
 *
 * Energy-saving mode: an asset idle for longer than ENERGY_STANDBY_DELAY_S
 * drops to its standby power. It changes power only, never production. The
 * meter also integrates a baseline (same plant, saving mode off) so the
 * saving can be shown.
 *
 * No OpenGL: part of factory_core, deterministic (fixed step, no wall time).
 */

#include <stdbool.h>

#define ENERGY_MAX_ASSETS 24
#define ENERGY_NAME_LEN 24
#define ENERGY_BUCKET_S 1.0                  /* trend and demand resolution */
#define ENERGY_DEMAND_WINDOW_S 900           /* rolling peak demand window: 15 minutes */
#define ENERGY_TREND_SAMPLES 600             /* 10 minutes of 1 s samples */
#define ENERGY_STANDBY_DELAY_S 30.0f         /* idle time before standby in saving mode */
#define ENERGY_GRID_KG_CO2_PER_KWH 0.25      /* grid carbon intensity (EU order of magnitude) */
#define ENERGY_TARIFF_EUR_PER_KWH 0.20       /* electricity price */
#define ENERGY_ROBOT_JOINTS 6
#define ENERGY_ROBOTS 2

/* Built-in assets; external loads follow them in the asset table. */
typedef enum {
    EA_CONVEYOR_C1,
    EA_CONVEYOR_C2,
    EA_CONVEYOR_C3,
    EA_CONVEYOR_CV,
    EA_CONVEYOR_C4,
    EA_ROBOT01,
    EA_ROBOT02,
    EA_CNC,
    EA_INSPECTION,
    EA_SORTER,
    EA_PACKAGING,
    EA_PALLETISER,
    EA_LIGHTING,
    EA_BASE_LOAD,
    EA_BUILTIN_COUNT
} EnergyAssetId;

typedef struct {
    char name[ENERGY_NAME_LEN];
    int external_id;      /* -1 for built-in assets */
    float power_w;        /* electrical power this step */
    float baseline_w;     /* power this step with saving mode off */
    float display_w;      /* low-pass filtered power for the bars */
    double energy_j;
    double baseline_j;
    float idle_time;      /* seconds since the asset last worked */
    bool standby;         /* drawing standby power this step */
} EnergyAsset;

typedef struct EnergyMeter {
    EnergyAsset asset[ENERGY_MAX_ASSETS];
    int asset_count;
    bool saving_mode;
    bool external_overflow_reported;

    double time;          /* meter clock, advances in every run state */
    double total_j, baseline_j;
    float total_w, baseline_w;

    /* one-second buckets: trend (10 min) and rolling demand (15 min) */
    double bucket_j, bucket_baseline_j, bucket_time;
    float demand_bucket_j[ENERGY_DEMAND_WINDOW_S];
    int demand_head, demand_filled;
    float demand_w, peak_demand_w;
    double peak_time;
    float trend_w[ENERGY_TREND_SAMPLES], trend_baseline_w[ENERGY_TREND_SAMPLES];
    int trend_head, trend_count;

    /* state for numerical differentiation */
    bool robot_valid;
    float robot_q[ENERGY_ROBOTS][ENERGY_ROBOT_JOINTS];
    float robot_w[ENERGY_ROBOTS][ENERGY_ROBOT_JOINTS];
    float spindle_rad_s;
    float pusher_offset;
} EnergyMeter;

struct Simulation;

void energy_reset(EnergyMeter *m);

/* Sets the present power of an external load (AGV charger, welding cell,
 * overhead conveyor), registering it on first use. The value is held until
 * the next call; call it every step before energy_step. sim_reset clears it. */
void energy_add_external_load(EnergyMeter *m, int id, const char *name, float watts);

/* Estimates every built-in asset from the simulation and integrates all assets. */
void energy_step(EnergyMeter *m, const struct Simulation *s, float dt);

/* Integrates the asset powers already set (power_w, baseline_w) over dt.
 * energy_step calls it; tests use it directly with fixed powers. */
void energy_integrate(EnergyMeter *m, float dt);

double energy_total_kwh(const EnergyMeter *m);
double energy_saved_kwh(const EnergyMeter *m);
double energy_kwh_per_part(const EnergyMeter *m, int good_parts); /* 0 when no parts yet */
double energy_co2_kg(const EnergyMeter *m);
double energy_cost_eur(const EnergyMeter *m);
float energy_trend_sample(const EnergyMeter *m, int age, bool baseline); /* age 0 = newest second */

#endif
