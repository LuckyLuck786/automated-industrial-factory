# Feature 7: energy monitoring and floor traffic heat map

## What it does

- **Energy meter** (`src/energy.c`, `factory_core`). Each simulation step it estimates the electrical
  power of 14 built-in assets from the simulation state: five conveyor drives, two robots, the CNC,
  inspection, the sorter (compressed air), packaging, the palletiser, the high-bay lamps and a base load.
  It integrates energy per asset and in total, keeps a 1 s power trend for 10 minutes, the rolling
  15-minute demand and its peak, and derives kWh per good part, CO2 and cost.
- **Energy-saving mode**: an asset idle for more than 30 s (`ENERGY_STANDBY_DELAY_S`) drops to standby
  power. It changes power only; production is identical (tested). A baseline (same plant, saving off) is
  integrated alongside, so the saving is shown live and in kWh.
- **External loads** for later features: `energy_add_external_load(EnergyMeter*, int id, const char *name, float watts)`.
- **Heat map** (`src/heatmap.c`, `factory_core`): a 0.5 m grid over the hall floor that accumulates the
  presence of products in transport, moving robot tool points and workers (`workers_floor_bodies`), with
  exponential decay (half-life 120 s). `heatmap_add_presence(Heatmap*, Vec3 world_pos, float weight, float dt)`
  is public for AGVs.
- **Overlay** (`src/heatmap_render.c`, `shaders/heatmap.*`): the grid is uploaded to an R32F texture only
  when it changed and at most 4 times per second, sampled bilinearly and drawn as one alpha-blended,
  depth-tested quad 3 cm above the floor inside `renderer_draw` (HDR scene target, before
  `post_end_scene`, linear colour).
- **Dashboard page ENERGY** (`src/ui_energy.c`): KPI row (power now, energy, kWh per good part, demand,
  peak demand, CO2, cost, saved), power-by-asset bars with kW and kWh, 10-minute trend line (plus the
  no-saving baseline when saving is on), energy-saving toggle with the saving, and a live 3D view with
  the heat map and its legend.

## Algorithms

Power models (W), constants named in `src/energy.c`:

- Conveyor: `P = P_rated (k_empty + k_part n)`, `P_rated = max(370, 90 W/m * length)`, `k_empty = 0.35`,
  `k_part = 0.06`, capped at 1; 15 W standby when stopped.
- Robot: `P = P_idle + sum_i |tau_i omega_i| / eta`, `tau_i = I_i alpha_i + tau_g,i`. `omega` and `alpha` are
  backward differences of the joint angles over the step (`omega` above 4 rad/s is treated as a pose jump,
  `alpha` clamped to 25 rad/s^2). Gravity torque on J2 and J3: `tau_g = g (m/2 + m_payload) r_h`, with
  `r_h` the horizontal distance from the joint frame to the tool point. `eta = 0.8`, `P_idle = 450 W`.
- CNC: `P = P_idle + c rpm + max(0, J omega alpha) / eta_s`; the last term is the spindle start-up peak
  (spindle kinetic energy rate, `J = 0.012 kg m^2`), about 6 kW at its maximum.
- Sorter: air energy per metre of pusher travel `e = A (p_abs/p_atm) e_free`, 50 mm bore, 7:1 pressure
  ratio, 0.11 kWh per m^3 of free air; `P = P_idle + e |dx/dt|`.
- Inspection, packaging, palletiser: idle or working power from the station state.
- Lamps: `200 W * layout.high_bay_lamps` (24 `Lamp_*` markers); base load 5 kW.
- Integration: `E += P dt` per asset (double). Steps are split at 1 s bucket boundaries so constant power
  integrates exactly.
- Rolling demand: `D = (energy in the last 900 one-second buckets) / 900 s`; load before the meter started
  counts as zero (utility demand meter). Peak = max D.
- CO2 = kWh * 0.25 kg/kWh, cost = kWh * 0.20 EUR/kWh, kWh/part = kWh / completed parts.
- Heat map: per step `H <- H 2^(-dt/T)` for every cell, then `H += w dt` splatted bilinearly into the four
  cells around the position (amount conserved). Constant presence converges to `w T / ln 2` (173 s).
- Overlay colour: `t = sqrt(v / N)`, `N = max(5 s, grid maximum)`, piecewise-linear ramp
  dark blue, teal, yellow, red (`HEATMAP_RAMP`, shared by shader and legend), alpha fades in below
  `t = 0.12`.

## Files

New: `include/energy.h`, `src/energy.c`, `include/heatmap.h`, `src/heatmap.c`, `include/heatmap_render.h`,
`src/heatmap_render.c`, `shaders/heatmap.vert`, `shaders/heatmap.frag`, `src/ui_energy.c` (page),
`tests/test_energy.c`.

Hooks: `include/simulation.h` (`FactoryLayout.hall`, `FactoryLayout.high_bay_lamps`, `Simulation.energy`,
`Simulation.heatmap`); `src/simulation.c` (`sim_reset`: `energy_reset`, `heatmap_init`; `sim_step`:
`heatmap_sample_simulation` while running, `energy_step` every step); `include/renderer.h`
(`Renderer.heatmap_overlay`); `src/renderer.c` (`renderer_draw`: one overlay call before `draw_lines(r, 0)`);
`include/application.h` (`show_heatmap`, `heatmap_gl`); `src/application.c` (layout hall and lamp count
before `sim_init`, overlay init/shutdown, upload before `renderer_draw`, "Heat map" toggle on the Overview
panel, screenshot `12_dashboard_energy`); `CMakeLists.txt`.

## Controls

- Overview panel: "Heat map" checkbox. Dashboard, ENERGY tab: "Heat map" checkbox and
  "Energy-saving mode" checkbox. No new keys.

## How to verify

```
ctest --test-dir build --output-on-failure      # suite "energy"
./build/factory --selftest 900
./build/factory --screenshots                   # screenshots/12_dashboard_energy.png
```

## Measured results

- `test_energy`: 85 checks, 0 failures. 300 s on the test fixture: 1.411 kWh, 1.367 kWh with saving mode,
  identical production.
- App after the 300 s pre-run: 13.3 kW with the line paused, 1.51 kWh, 0.302 kWh per good part, demand 6.0 kW
  (window still filling), CNC start-up spikes to about 24 kW total in the 1 s trend.
- Selftest 900 s: released 41, completed 25, rejected 6, pallets 1, 0 collisions, 0 IK alarms (the meter and heat map only read the simulation, so line timing is unchanged; main baseline not re-run here).

## Limitations

- Power constants are plausible orders of magnitude, not measured data. Robot gravity torque is a planar
  estimate; braking energy is counted as consumed (no regeneration).
- The heat map is drawn on the floor, so traffic under the conveyor belts is partly hidden by the belts.
- External loads are wiped by `sim_reset`; callers set them every step.

## Viva questions

1. **Why split integration steps at one-second boundaries?** So each bucket receives exactly the energy
   of its own second; constant power then gives exact trend samples and demand, independent of the step size.
2. **How is the 15-minute peak demand computed?** A ring of 900 one-second energy buckets; demand is their
   sum divided by 900 s, updated each second, and the peak is the running maximum.
3. **Why does the heat map converge to w T / ln 2?** Steady state of `dH/dt = w - (ln 2 / T) H`; the decay
   rate of a half-life T is `ln 2 / T`.
4. **Why upload the grid as R32F and filter on the GPU instead of uploading colours?** The raw values are
   interpolated bilinearly before the non-linear colour mapping, giving smooth correct gradients, and the
   normaliser can change without re-uploading colour data; uploads happen at most 4 times per second.
