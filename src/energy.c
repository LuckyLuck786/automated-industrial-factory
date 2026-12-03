/*
 * energy.c - electrical power model of the factory and energy metering
 * (feature 7). See include/energy.h and docs/features/07_energy_heatmap.md.
 *
 * Power models (W):
 *   conveyor     P = P_rated * (k_empty + k_part * n_parts), P_rated = w_per_m * length
 *   robot        P = P_idle + sum_i |tau_i * omega_i| / eta_drive,
 *                tau_i = I_i * alpha_i + tau_gravity_i (shoulder and elbow only)
 *   CNC          P = P_idle + c_rpm * rpm + max(0, J * omega * alpha) / eta_spindle
 *   sorter       P = P_idle + e_air * |d pusher / dt|   (compressed air per metre of stroke)
 *   others       P_idle, or P_work while the station state is WORKING
 */
#include "energy.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

#include "simulation.h"

#define J_PER_KWH 3.6e6
#define GRAVITY 9.81f

/* Conveyors */
#define CONVEYOR_RATED_W_PER_M 90.0f  /* motor rating per metre of belt */
#define CONVEYOR_MIN_RATED_W 370.0f
#define CONVEYOR_LOAD_EMPTY 0.35f     /* load factor of an empty running belt */
#define CONVEYOR_LOAD_PER_PART 0.06f
#define CONVEYOR_STANDBY_W 15.0f      /* drive enabled, motor stopped */

/* Robots */
#define ROBOT_IDLE_W 450.0f           /* controller, servo hold, cabinet fans */
#define ROBOT_STANDBY_W 120.0f        /* servos off, brakes applied */
#define ROBOT_DRIVE_EFFICIENCY 0.80f
#define ROBOT_ARM_MASS_KG 28.0f       /* upper arm plus forearm, carried by J2 */
#define ROBOT_FOREARM_MASS_KG 11.0f   /* forearm and wrist, carried by J3 */
#define ROBOT_PAYLOAD_KG 2.5f         /* part plus gripper */
#define ROBOT_JOINT_SPEED_LIMIT 4.0f  /* rad/s: larger steps are pose jumps, not motion */
#define ROBOT_JOINT_ACCEL_LIMIT 25.0f /* rad/s^2: drive torque saturation */
static const float ROBOT_JOINT_INERTIA[ENERGY_ROBOT_JOINTS] = {6.0f, 9.0f, 3.5f, 0.25f, 0.15f, 0.05f}; /* kg m^2 */

/* CNC */
#define CNC_IDLE_W 1800.0f            /* control, hydraulics, coolant pump */
#define CNC_STANDBY_W 350.0f
#define CNC_SPINDLE_W_PER_RPM 0.9375f /* 7.5 kW at 8000 rpm */
#define CNC_SPINDLE_INERTIA 0.012f    /* kg m^2, rotor plus tool holder */
#define CNC_SPINDLE_EFFICIENCY 0.90f
#define RPM_TO_RAD_S 0.10471976f      /* 2 pi / 60 */

/* Sorter: double-acting cylinder, 50 mm bore, 6 bar gauge */
#define SORTER_IDLE_W 35.0f
#define SORTER_STANDBY_W 8.0f
#define SORTER_BORE_M 0.050f
#define SORTER_PRESSURE_RATIO 7.0f    /* absolute / atmospheric pressure */
#define AIR_J_PER_M3_FREE 396000.0f   /* compressor: 0.11 kWh per m^3 of free air */

/* Other stations */
#define INSPECTION_IDLE_W 60.0f
#define INSPECTION_LIGHTING_W 180.0f
#define INSPECTION_STANDBY_W 10.0f
#define PACKAGING_IDLE_W 250.0f
#define PACKAGING_WORK_W 1800.0f      /* carton erector and heat sealer */
#define PACKAGING_STANDBY_W 40.0f
#define PALLETISER_IDLE_W 350.0f
#define PALLETISER_WORK_W 1500.0f     /* gantry axes and vacuum pump */
#define PALLETISER_STANDBY_W 50.0f

/* Building */
#define HIGH_BAY_LAMP_W 200.0f        /* LED high-bay luminaire */
#define BASE_LOAD_W 5000.0f           /* ventilation, compressor idle, IT, offices */

#define DISPLAY_TAU_S 0.5f            /* bar smoothing time constant */

static const char *BUILTIN_NAMES[EA_BUILTIN_COUNT] = {
    "Conveyor C1", "Conveyor C2", "Conveyor C3", "Conveyor CV", "Conveyor C4", "Robot 01", "Robot 02",
    "CNC 01", "Inspection", "Sorter (air)", "Packaging", "Palletiser", "High-bay lamps", "Base load",
};

void energy_reset(EnergyMeter *m)
{
    memset(m, 0, sizeof(*m));
    for (int i = 0; i < EA_BUILTIN_COUNT; ++i) {
        snprintf(m->asset[i].name, ENERGY_NAME_LEN, "%s", BUILTIN_NAMES[i]);
        m->asset[i].external_id = -1;
    }
    m->asset_count = EA_BUILTIN_COUNT;
}

void energy_add_external_load(EnergyMeter *m, int id, const char *name, float watts)
{
    if (!(watts >= 0.0f) || !isfinite(watts)) {
        fprintf(stderr, "[energy] external load %d (%s): invalid power %g W ignored\n", id, name ? name : "?",
                (double)watts);
        return;
    }
    EnergyAsset *a = NULL;
    for (int i = EA_BUILTIN_COUNT; i < m->asset_count; ++i)
        if (m->asset[i].external_id == id) a = &m->asset[i];
    if (!a) {
        if (m->asset_count >= ENERGY_MAX_ASSETS) {
            if (!m->external_overflow_reported)
                fprintf(stderr, "[energy] asset table full (%d): external load %d (%s) not metered\n",
                        ENERGY_MAX_ASSETS, id, name ? name : "?");
            m->external_overflow_reported = true;
            return;
        }
        a = &m->asset[m->asset_count++];
        memset(a, 0, sizeof(*a));
        a->external_id = id;
    }
    snprintf(a->name, ENERGY_NAME_LEN, "%s", name ? name : "External");
    a->power_w = a->baseline_w = watts;
}

/* ---- per-asset power ---- */

/* Applies saving mode: `working` resets the idle timer; a long-idle asset draws standby. */
static void set_asset(EnergyMeter *m, int id, bool working, float active_w, float standby_w, float dt)
{
    EnergyAsset *a = &m->asset[id];
    a->idle_time = working ? 0.0f : a->idle_time + dt;
    a->standby = m->saving_mode && !working && a->idle_time > ENERGY_STANDBY_DELAY_S;
    a->baseline_w = active_w;
    a->power_w = a->standby ? standby_w : active_w;
}

static float horizontal_distance(Vec3 a, Vec3 b)
{
    float dx = a.x - b.x, dz = a.z - b.z;
    return sqrtf(dx * dx + dz * dz);
}

static float clampf(float v, float lo, float hi) { return v < lo ? lo : (v > hi ? hi : v); }

/* Mechanical joint power of one robot: sum |tau * omega|, numerical derivatives of q. */
static float robot_mechanical_w(EnergyMeter *m, const Simulation *s, int r, float dt)
{
    const Robot *rb = &s->robots[r];
    Vec3 tcp = mat4_get_translation(rb->frames[KIN_DOF]);
    float payload = s->robot_holding[r] ? ROBOT_PAYLOAD_KG : 0.0f;
    /* Gravity torque about the horizontal shoulder (J2) and elbow (J3) axes. */
    float reach2 = horizontal_distance(mat4_get_translation(rb->frames[1]), tcp);
    float reach3 = horizontal_distance(mat4_get_translation(rb->frames[2]), tcp);
    float tau_g[ENERGY_ROBOT_JOINTS] = {0};
    tau_g[1] = GRAVITY * (ROBOT_ARM_MASS_KG * 0.5f * reach2 + payload * reach2);
    tau_g[2] = GRAVITY * (ROBOT_FOREARM_MASS_KG * 0.5f * reach3 + payload * reach3);

    float p = 0.0f;
    for (int j = 0; j < ENERGY_ROBOT_JOINTS; ++j) {
        float w = m->robot_valid ? (rb->q[j] - m->robot_q[r][j]) / dt : 0.0f;
        if (fabsf(w) > ROBOT_JOINT_SPEED_LIMIT) w = 0.0f; /* teleport (reset, manual restore) */
        float alpha = clampf((w - m->robot_w[r][j]) / dt, -ROBOT_JOINT_ACCEL_LIMIT, ROBOT_JOINT_ACCEL_LIMIT);
        float tau = ROBOT_JOINT_INERTIA[j] * alpha + tau_g[j];
        p += fabsf(tau * w);
        m->robot_q[r][j] = rb->q[j];
        m->robot_w[r][j] = w;
    }
    return p;
}

static void model_assets(EnergyMeter *m, const Simulation *s, float dt)
{
    bool running = s->run == SIM_RUNNING;
    bool estop = s->run == SIM_ESTOP;

    for (int c = 0; c < CONV_COUNT; ++c) {
        const Conveyor *cv = &s->conveyors[c];
        int n = sim_conveyor_count(s, (ConveyorId)c);
        float rated = fmaxf(CONVEYOR_MIN_RATED_W, CONVEYOR_RATED_W_PER_M * cv->length);
        float load = fminf(1.0f, CONVEYOR_LOAD_EMPTY + CONVEYOR_LOAD_PER_PART * (float)n);
        bool moving = running && cv->running && !estop;
        set_asset(m, EA_CONVEYOR_C1 + c, n > 0, moving ? rated * load : CONVEYOR_STANDBY_W, CONVEYOR_STANDBY_W, dt);
    }

    for (int r = 0; r < ROBOT_COUNT && r < ENERGY_ROBOTS; ++r) {
        float mech = robot_mechanical_w(m, s, r, dt);
        bool working = s->robot_task[r] != TASK_NONE || mech > 0.0f;
        float p = estop ? ROBOT_STANDBY_W : ROBOT_IDLE_W + mech / ROBOT_DRIVE_EFFICIENCY;
        set_asset(m, EA_ROBOT01 + r, working, p, ROBOT_STANDBY_W, dt);
    }
    m->robot_valid = true;

    /* CNC: spindle no-load plus cutting power proportional to speed, and the
     * start-up peak J * omega * alpha while the spindle accelerates. */
    float omega = s->anim.cnc_spindle_rpm * RPM_TO_RAD_S;
    float alpha = (omega - m->spindle_rad_s) / dt;
    m->spindle_rad_s = omega;
    float cnc = CNC_IDLE_W;
    if (running) {
        cnc += CNC_SPINDLE_W_PER_RPM * s->anim.cnc_spindle_rpm;
        if (alpha > 0.0f) cnc += CNC_SPINDLE_INERTIA * omega * alpha / CNC_SPINDLE_EFFICIENCY;
    }
    if (estop) cnc = CNC_STANDBY_W;
    set_asset(m, EA_CNC, s->station[STATION_CNC].state == MACHINE_WORKING, cnc, CNC_STANDBY_W, dt);

    bool insp = s->station[STATION_INSPECTION].state == MACHINE_WORKING;
    set_asset(m, EA_INSPECTION, insp,
              estop ? INSPECTION_STANDBY_W : INSPECTION_IDLE_W + (insp ? INSPECTION_LIGHTING_W : 0.0f),
              INSPECTION_STANDBY_W, dt);

    /* Sorter: free air per metre of pusher travel (both directions of a double-acting cylinder). */
    float area = 0.25f * (float)MATH_PI * SORTER_BORE_M * SORTER_BORE_M;
    float air_j_per_m = area * SORTER_PRESSURE_RATIO * AIR_J_PER_M3_FREE;
    float travel = fabsf(s->anim.pusher_offset - m->pusher_offset);
    m->pusher_offset = s->anim.pusher_offset;
    bool sort = s->station[STATION_SORTER].state == MACHINE_WORKING;
    set_asset(m, EA_SORTER, sort, (estop ? SORTER_STANDBY_W : SORTER_IDLE_W) + air_j_per_m * travel / dt,
              SORTER_STANDBY_W, dt);

    bool pack = s->station[STATION_PACKAGING].state == MACHINE_WORKING;
    set_asset(m, EA_PACKAGING, pack, estop ? PACKAGING_STANDBY_W : pack ? PACKAGING_WORK_W : PACKAGING_IDLE_W,
              PACKAGING_STANDBY_W, dt);
    bool pal = s->station[STATION_PALLETIZER].state == MACHINE_WORKING;
    set_asset(m, EA_PALLETISER, pal, estop ? PALLETISER_STANDBY_W : pal ? PALLETISER_WORK_W : PALLETISER_IDLE_W,
              PALLETISER_STANDBY_W, dt);

    float lamps = HIGH_BAY_LAMP_W * (float)s->layout.high_bay_lamps;
    set_asset(m, EA_LIGHTING, true, lamps, lamps, dt);
    set_asset(m, EA_BASE_LOAD, true, BASE_LOAD_W, BASE_LOAD_W, dt);
}

/* ---- integration, trend and demand ---- */

static void close_bucket(EnergyMeter *m)
{
    m->trend_w[m->trend_head] = (float)(m->bucket_j / ENERGY_BUCKET_S);
    m->trend_baseline_w[m->trend_head] = (float)(m->bucket_baseline_j / ENERGY_BUCKET_S);
    m->trend_head = (m->trend_head + 1) % ENERGY_TREND_SAMPLES;
    if (m->trend_count < ENERGY_TREND_SAMPLES) m->trend_count++;

    /* Rolling demand: energy of the last 15 minutes / 15 minutes (load before the
     * meter started counts as zero, like a utility demand meter). */
    m->demand_bucket_j[m->demand_head] = (float)m->bucket_j;
    m->demand_head = (m->demand_head + 1) % ENERGY_DEMAND_WINDOW_S;
    if (m->demand_filled < ENERGY_DEMAND_WINDOW_S) m->demand_filled++;
    double sum = 0.0;
    for (int i = 0; i < m->demand_filled; ++i) sum += m->demand_bucket_j[i];
    m->demand_w = (float)(sum / (ENERGY_DEMAND_WINDOW_S * ENERGY_BUCKET_S));
    if (m->demand_w > m->peak_demand_w) {
        m->peak_demand_w = m->demand_w;
        m->peak_time = m->time;
    }
    m->bucket_j = m->bucket_baseline_j = m->bucket_time = 0.0;
}

void energy_integrate(EnergyMeter *m, float dt)
{
    float k = 1.0f - expf(-dt / DISPLAY_TAU_S);
    m->total_w = m->baseline_w = 0.0f;
    for (int i = 0; i < m->asset_count; ++i) {
        EnergyAsset *a = &m->asset[i];
        a->energy_j += (double)a->power_w * dt;
        a->baseline_j += (double)a->baseline_w * dt;
        a->display_w += (a->power_w - a->display_w) * k;
        m->total_w += a->power_w;
        m->baseline_w += a->baseline_w;
    }
    m->total_j += (double)m->total_w * dt;
    m->baseline_j += (double)m->baseline_w * dt;

    /* Split the step at bucket boundaries so constant power integrates exactly. */
    double remaining = dt;
    while (remaining > 0.0) {
        double take = fmin(remaining, ENERGY_BUCKET_S - m->bucket_time);
        m->bucket_j += m->total_w * take;
        m->bucket_baseline_j += m->baseline_w * take;
        m->bucket_time += take;
        m->time += take;
        remaining -= take;
        if (m->bucket_time >= ENERGY_BUCKET_S - 1e-9) close_bucket(m);
    }
}

void energy_step(EnergyMeter *m, const Simulation *s, float dt)
{
    if (dt <= 0.0f) return;
    model_assets(m, s, dt);
    energy_integrate(m, dt);
}

/* ---- reporting ---- */

double energy_total_kwh(const EnergyMeter *m) { return m->total_j / J_PER_KWH; }
double energy_saved_kwh(const EnergyMeter *m) { return (m->baseline_j - m->total_j) / J_PER_KWH; }
double energy_kwh_per_part(const EnergyMeter *m, int good_parts)
{
    return good_parts > 0 ? energy_total_kwh(m) / good_parts : 0.0;
}
double energy_co2_kg(const EnergyMeter *m) { return energy_total_kwh(m) * ENERGY_GRID_KG_CO2_PER_KWH; }
double energy_cost_eur(const EnergyMeter *m) { return energy_total_kwh(m) * ENERGY_TARIFF_EUR_PER_KWH; }

float energy_trend_sample(const EnergyMeter *m, int age, bool baseline)
{
    if (age < 0 || age >= m->trend_count) return 0.0f;
    int i = (m->trend_head - 1 - age + 2 * ENERGY_TREND_SAMPLES) % ENERGY_TREND_SAMPLES;
    return baseline ? m->trend_baseline_w[i] : m->trend_w[i];
}
