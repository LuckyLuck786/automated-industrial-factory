/* Energy meter and heat map tests (feature 7): integration of constant power,
 * rolling 15-minute peak demand, standby switching in energy-saving mode,
 * heat-map decay half-life and splatting, external loads, and determinism of
 * the whole model running on the production line. */
#include <string.h>

#include "simulation.h"
#include "transformations.h"
#include "test_common.h"

/* Sets every built-in asset to zero, then one asset to `watts`. */
static void set_power(EnergyMeter *m, int asset, float watts)
{
    for (int i = 0; i < m->asset_count; ++i) m->asset[i].power_w = m->asset[i].baseline_w = 0.0f;
    m->asset[asset].power_w = m->asset[asset].baseline_w = watts;
}

static void run_meter(EnergyMeter *m, float seconds, float dt)
{
    int steps = (int)(seconds / dt + 0.5f);
    for (int i = 0; i < steps; ++i) energy_integrate(m, dt);
}

static void test_constant_power_integration(void)
{
    static EnergyMeter m;
    energy_reset(&m);
    set_power(&m, EA_BASE_LOAD, 10000.0f);
    run_meter(&m, 3600.0f, SIM_DT); /* 10 kW for one hour */
    CHECK_NEAR(energy_total_kwh(&m), 10.0, 1e-3);
    CHECK_NEAR(m.asset[EA_BASE_LOAD].energy_j / 3.6e6, 10.0, 1e-3);
    CHECK_NEAR(m.time, 3600.0, 1e-3);
    CHECK_NEAR(energy_co2_kg(&m), 10.0 * ENERGY_GRID_KG_CO2_PER_KWH, 1e-3);
    CHECK_NEAR(energy_cost_eur(&m), 10.0 * ENERGY_TARIFF_EUR_PER_KWH, 1e-3);
    CHECK_NEAR(energy_kwh_per_part(&m, 40), 0.25, 1e-4);
    CHECK(energy_kwh_per_part(&m, 0) == 0.0);
    CHECK_NEAR(energy_trend_sample(&m, 0, false), 10000.0f, 0.5f);
    CHECK_NEAR(energy_trend_sample(&m, ENERGY_TREND_SAMPLES - 1, false), 10000.0f, 0.5f);
    CHECK(m.trend_count == ENERGY_TREND_SAMPLES);
    /* Odd step that straddles bucket boundaries still integrates exactly. */
    energy_reset(&m);
    set_power(&m, EA_LIGHTING, 4800.0f);
    run_meter(&m, 100.0f, 0.3f);
    CHECK_NEAR(m.total_j, 4800.0 * 0.3 * 333, 0.1);
    CHECK_NEAR(energy_trend_sample(&m, 5, false), 4800.0f, 0.5f);
}

static void test_rolling_peak_window(void)
{
    static EnergyMeter m;
    energy_reset(&m);
    set_power(&m, EA_BASE_LOAD, 10000.0f);
    run_meter(&m, 450.0f, SIM_DT);
    CHECK_NEAR(m.demand_w, 5000.0f, 1.0f); /* half the window at 10 kW, before that zero */
    run_meter(&m, 450.0f, SIM_DT);
    CHECK_NEAR(m.demand_w, 10000.0f, 1.0f);
    set_power(&m, EA_BASE_LOAD, 20000.0f);
    run_meter(&m, 450.0f, SIM_DT);
    CHECK_NEAR(m.demand_w, 15000.0f, 2.0f);
    CHECK_NEAR(m.peak_demand_w, 15000.0f, 2.0f);
    set_power(&m, EA_BASE_LOAD, 10000.0f);
    run_meter(&m, 900.0f, SIM_DT);
    CHECK_NEAR(m.demand_w, 10000.0f, 1.0f);   /* the 20 kW block has left the window */
    CHECK_NEAR(m.peak_demand_w, 15000.0f, 2.0f); /* the peak is kept */
    CHECK_NEAR(m.peak_time, 1350.0, 1.5);
    /* A short 60 kW spike adds only its share of the 15 minutes. */
    set_power(&m, EA_BASE_LOAD, 70000.0f);
    run_meter(&m, 15.0f, SIM_DT);
    CHECK_NEAR(m.demand_w, 10000.0f + 60000.0f * 15.0f / 900.0f, 2.0f);
}

/* ---- fixture: the production line in OpenGL coordinates (mirrors test_production.c) ---- */

static FactoryLayout fixture_layout(void)
{
    FactoryLayout L;
    memset(&L, 0, sizeof(L));
    const float y = 0.9f;
    L.conveyor_start[CONV_C1] = vec3(-17.5f, y, -6.0f);
    L.conveyor_end[CONV_C1] = vec3(-9.15f, y, -6.0f);
    L.conveyor_start[CONV_C2] = vec3(-6.95f, y, -6.0f);
    L.conveyor_end[CONV_C2] = vec3(2.85f, y, -6.0f);
    L.conveyor_start[CONV_C3] = vec3(5.15f, y, -6.0f);
    L.conveyor_end[CONV_C3] = vec3(15.0f, y, -6.0f);
    L.curve = bezier_make(vec3(15.0f, y, -6.0f), vec3(15.8837f, y, -6.0f), vec3(16.6f, y, -5.2837f), vec3(16.6f, y, -4.4f));
    L.conveyor_start[CONV_C4] = vec3(16.6f, y, -4.4f);
    L.conveyor_end[CONV_C4] = vec3(16.6f, y, 7.6f);
    Vec3 bases[ROBOT_COUNT] = {{-8.0f, 0, -6.0f}, {4.0f, 0, -6.0f}};
    Vec3 offsets[KIN_DOF] = {{0, 0.37f, 0}, {0.20f, 0.45f, 0}, {0, 0.90f, 0}, {0.30f, 0.12f, 0}, {0.62f, 0, 0}, {0.14f, 0, 0}};
    AABB jaw = aabb_make(vec3(-0.09f, -0.07f, -0.0175f), vec3(0.09f, 0.07f, 0.0175f));
    for (int r = 0; r < ROBOT_COUNT; ++r) {
        L.robot_base[r] = mat4_multiply(transform_translation_v(bases[r]), transform_rotation_y(DEG2RAD(90.0f)));
        for (int i = 0; i < KIN_DOF; ++i) L.robot_geometry[r].offset[i] = offsets[i];
        L.robot_geometry[r].tcp_offset = vec3(0.26f, 0, 0);
        robot_set_structure(&L.robot_geometry[r]);
        gripper_init(&L.robot_gripper[r], vec3(0.25f, 0, -0.1975f), vec3(0.25f, 0, 0.1975f), jaw, jaw);
    }
    L.cnc_fixture = vec3(-8.0f, 0.9f, -7.45f);
    L.asm_fixture = vec3(4.0f, 0.9f, -7.45f);
    L.cap_feeder = vec3(5.15f, 0.9f, -7.15f);
    L.inspect_point = vec3(9.0f, y, -6.0f);
    L.sorter_point = vec3(12.5f, y, -6.0f);
    L.pusher_rest = vec3(12.5f, 1.0f, -5.61f);
    L.reject_chute = vec3(12.5f, 0.88f, -6.37f);
    L.reject_bin = vec3(12.5f, 0.06f, -7.55f);
    L.package_point = vec3(16.6f, y, 1.0f);
    L.pallet_origin = vec3(18.85f, 0.15f, 7.35f);
    L.gantry_home = vec3(16.6f, 1.35f, 7.35f);
    L.product_size = vec3(0.30f, 0.20f, 0.24f);
    L.box_size = vec3(0.36f, 0.27f, 0.30f);
    L.cap_size = vec3(0.12f, 0.07f, 0.12f);
    L.hall = aabb_make(vec3(-26.0f, 0.0f, -17.0f), vec3(26.0f, 10.0f, 17.0f));
    L.high_bay_lamps = 24;
    return L;
}

static void run_sim(Simulation *s, float seconds)
{
    for (int i = 0; i < (int)(seconds / SIM_DT); ++i) sim_step(s, SIM_DT);
}

static void test_standby_switching(void)
{
    FactoryLayout L = fixture_layout();
    SimSettings st = sim_default_settings();
    static Simulation s;
    sim_init(&s, &L, &st);
    s.energy.saving_mode = true;
    /* READY: nothing works, so after the delay every machine is in standby. */
    run_sim(&s, ENERGY_STANDBY_DELAY_S - 1.0f);
    CHECK(!s.energy.asset[EA_CNC].standby);
    float before = s.energy.total_w;
    run_sim(&s, 2.0f);
    CHECK(s.energy.asset[EA_CNC].standby && s.energy.asset[EA_ROBOT01].standby);
    CHECK(s.energy.asset[EA_CONVEYOR_C1].standby);
    CHECK(!s.energy.asset[EA_LIGHTING].standby && !s.energy.asset[EA_BASE_LOAD].standby);
    CHECK(s.energy.total_w < before);
    CHECK(s.energy.baseline_w > s.energy.total_w);
    CHECK(energy_saved_kwh(&s.energy) > 0.0);
    CHECK_NEAR(s.energy.asset[EA_LIGHTING].power_w, 24.0f * 200.0f, 1e-3);

    /* Saving mode changes power only: production matches a run without it. */
    static Simulation a, b;
    sim_init(&a, &L, &st);
    sim_init(&b, &L, &st);
    b.energy.saving_mode = true;
    sim_command(&a, SIM_CMD_START);
    sim_command(&b, SIM_CMD_START);
    run_sim(&a, 300.0f);
    run_sim(&b, 300.0f);
    CHECK(a.counters.completed == b.counters.completed && a.counters.rejected == b.counters.rejected);
    CHECK(memcmp(a.robots[1].q, b.robots[1].q, sizeof(a.robots[1].q)) == 0);
    CHECK(b.energy.total_j < a.energy.total_j);
    CHECK_NEAR(a.energy.total_j, b.energy.baseline_j, 1e-3 * a.energy.total_j);
    printf("    300 s: %.3f kWh, saving mode %.3f kWh, %d parts, peak demand %.1f kW\n",
           energy_total_kwh(&a.energy), energy_total_kwh(&b.energy), a.counters.completed,
           a.energy.peak_demand_w / 1000.0f);

    /* Machining adds spindle energy on top of the CNC idle draw (1.8 kW). */
    const double cnc_idle_w = 1800.0;
    CHECK(a.energy.asset[EA_CNC].energy_j > cnc_idle_w * 300.0);
}

static void test_heatmap_decay_and_splat(void)
{
    static Heatmap hm;
    CHECK(!heatmap_init(&hm, 0, 0, 0, 10, 0.5f));          /* empty extent */
    CHECK(!heatmap_init(&hm, 0, 0, 1000, 10, 0.5f));       /* too many cells */
    CHECK(heatmap_init(&hm, -26, -17, 26, 17, HEATMAP_CELL_M));
    CHECK(hm.w == 104 && hm.h == 68);

    /* Presence at a cell centre lands in that cell only. */
    Vec3 c = vec3(-26.0f + 10.25f, 0, -17.0f + 4.25f); /* centre of cell (20, 8) */
    heatmap_add_presence(&hm, c, 2.0f, 0.5f);
    CHECK_NEAR(hm.value[8 * hm.w + 20], 1.0f, 1e-6);
    CHECK_NEAR(heatmap_max(&hm), 1.0f, 1e-6);
    /* Between four centres the amount splits equally and is conserved. */
    heatmap_clear(&hm);
    heatmap_add_presence(&hm, vec3(c.x + 0.25f, 0, c.z + 0.25f), 1.0f, 1.0f);
    float sum = 0.0f;
    for (int i = 0; i < hm.w * hm.h; ++i) sum += hm.value[i];
    CHECK_NEAR(sum, 1.0f, 1e-6);
    CHECK_NEAR(hm.value[8 * hm.w + 21], 0.25f, 1e-6);
    CHECK_NEAR(heatmap_value_at(&hm, vec3(c.x + 0.25f, 0, c.z + 0.25f)), 0.25f, 1e-6);
    unsigned rev = hm.revision;
    heatmap_add_presence(&hm, vec3(100, 0, 0), 1.0f, 1.0f); /* outside: ignored */
    CHECK(hm.revision == rev);

    /* Decay: one half-life halves every cell, two quarter it. */
    heatmap_clear(&hm);
    heatmap_add_presence(&hm, c, 1.0f, 8.0f);
    int steps = (int)(HEATMAP_HALF_LIFE_S / SIM_DT + 0.5f);
    for (int i = 0; i < steps; ++i) heatmap_decay(&hm, SIM_DT);
    CHECK_NEAR(hm.value[8 * hm.w + 20], 4.0f, 4e-3); /* float decay over 14400 steps */
    for (int i = 0; i < steps; ++i) heatmap_decay(&hm, SIM_DT);
    CHECK_NEAR(hm.value[8 * hm.w + 20], 2.0f, 4e-3);

    /* Constant presence converges to w * T_half / ln 2. */
    heatmap_clear(&hm);
    for (int i = 0; i < (int)(20.0f * HEATMAP_HALF_LIFE_S / SIM_DT); ++i) {
        heatmap_decay(&hm, SIM_DT);
        heatmap_add_presence(&hm, c, 1.0f, SIM_DT);
    }
    CHECK_NEAR(hm.value[8 * hm.w + 20], HEATMAP_HALF_LIFE_S / logf(2.0f), 0.5f);
}

static void test_external_loads(void)
{
    static EnergyMeter m;
    energy_reset(&m);
    for (int i = 0; i < m.asset_count; ++i) m.asset[i].power_w = m.asset[i].baseline_w = 0.0f;
    energy_add_external_load(&m, 7, "AGV chargers", 3000.0f);
    energy_add_external_load(&m, 9, "Welding cell", 12000.0f);
    energy_add_external_load(&m, 7, "AGV chargers", 1500.0f); /* update, not a new asset */
    CHECK(m.asset_count == EA_BUILTIN_COUNT + 2);
    CHECK(strcmp(m.asset[EA_BUILTIN_COUNT].name, "AGV chargers") == 0);
    energy_add_external_load(&m, 9, "Welding cell", -5.0f); /* rejected, keeps 12 kW */
    run_meter(&m, 3600.0f, SIM_DT);
    CHECK_NEAR(energy_total_kwh(&m), 13.5, 1e-3);
    for (int i = 0; i < ENERGY_MAX_ASSETS; ++i) energy_add_external_load(&m, 100 + i, "Spare", 1.0f);
    CHECK(m.asset_count == ENERGY_MAX_ASSETS);
}

static void test_determinism(void)
{
    FactoryLayout L = fixture_layout();
    SimSettings st = sim_default_settings();
    static Simulation a, b;
    sim_init(&a, &L, &st);
    sim_init(&b, &L, &st);
    sim_command(&a, SIM_CMD_START);
    sim_command(&b, SIM_CMD_START);
    run_sim(&a, 300.0f);
    run_sim(&b, 300.0f);
    CHECK(a.energy.total_j == b.energy.total_j);
    CHECK(a.energy.peak_demand_w == b.energy.peak_demand_w);
    for (int i = 0; i < a.energy.asset_count; ++i) CHECK(a.energy.asset[i].energy_j == b.energy.asset[i].energy_j);
    CHECK(memcmp(a.heatmap.value, b.heatmap.value, sizeof(a.heatmap.value)) == 0);

    /* Sum of assets equals the total; every powered machine used energy. */
    double sum = 0.0;
    for (int i = 0; i < a.energy.asset_count; ++i) sum += a.energy.asset[i].energy_j;
    CHECK_NEAR(sum, a.energy.total_j, 1e-6 * a.energy.total_j);
    for (int i = 0; i < EA_BUILTIN_COUNT; ++i) CHECK(a.energy.asset[i].energy_j > 0.0);
    CHECK(a.energy.peak_demand_w > 0.0f);
    /* Traffic: the conveyor line is hot, an empty corner is cold. */
    CHECK(heatmap_value_at(&a.heatmap, vec3(-12.0f, 0, -6.0f)) > 1.0f);
    CHECK(heatmap_value_at(&a.heatmap, vec3(-24.0f, 0, 15.0f)) == 0.0f);
}

int main(void)
{
    RUN(test_constant_power_integration);
    RUN(test_rolling_peak_window);
    RUN(test_standby_switching);
    RUN(test_heatmap_decay_and_splat);
    RUN(test_external_loads);
    RUN(test_determinism);
    return test_summary("energy");
}
