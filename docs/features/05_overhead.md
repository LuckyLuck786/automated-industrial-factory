# Feature 5: Overhead power-and-free conveyor and finishing booth

## What it does

An overhead power-and-free conveyor carries welded steel frames from the welding cell hand-off stand at (-7.0, -6.2) to a powder-coat booth at x 9.0..12.5, y -10.0..-5.0 and back. The loop has 23 carriers, one every 2.07 m on a 47.5 m loop. Each carrier has front and rear trolleys, a load bar, a spreader and two hooks. The chain never stops. Carriers stop at three stations and queue behind each other:

1. LOAD (west straight, drop section): an empty carrier descends to hook height 1.2 m over the stand. When a frame is on the stand, the hooks take it in 4 s and the carrier rises again.
2. COAT (east straight, inside the booth): the frame stops at the spray guns. It stays at least 3 s and until its coat reaches 100 percent. The coat builds up over 10 s of exposure in the spray zone, and the frame colour blends from raw steel to the coat blue.
3. UNLOAD (east straight, drop section inside the booth): the carrier descends and puts the frame on the unload stand in 4 s. After 6 s, an operator transfer moves the frame to the 6-slot rack. A full rack is swapped after 20 s, and its frames count as shipped.

In standalone mode, a frame appears on the load stand every 30 s if the stand is free. The production line is unchanged.

The model includes the following parts:
- A power-track I-beam at z 4.22..4.40 at constant height.
- A free track below it that dips at both drop sections.
- Yokes between the two tracks.
- Hangers to the roof purlins, and to the booth roof inside the booth.
- A caterpillar drive unit on the north straight and a spring take-up at the south-west turn.
- Two yellow lift frames with hazard floor plates and 1.1 m floor guard rails around the drop sections.
- The booth: white panels, a dry filter wall on the east side, an open west front below 2.6 m, entry and exit openings for the carriers, light strips, two spinning exhaust fans, spray guns and a FINISHING LINE sign.
- The unload stand and the rack.

## Algorithms

**Path.** The loop is a closed list of 8 cubic Bezier segments: 4 straights and 4 quarter turns of radius R = 0.8 m. Each straight has its control points at the thirds, so B(t) is linear and t = s / L exactly. Each quarter turn is P0, P0 + k R d_in, P3 - k R d_out, P3 with k = 0.5523, the usual cubic approximation of a circle. Each segment gets the 64-sample arc-length table from `src/bezier.c`. A position s in [0, L) maps to its segment through the cumulative starts, then to t by binary search and linear interpolation in the table. s is the plan arc length, so the chain speed v = 0.20 m/s is constant in plan.

**Height profile.** The running height is h(s). Each drop section has four arc lengths: s_in, s_a, s_b and s_out.

h = H - (H - h_b) smoothstep((s - s_in) / (s_a - s_in)) on the descent,
h = h_b on the flat bottom,
h = h_b + (H - h_b) smoothstep((s - s_b) / (s_out - s_b)) on the ascent,
h = H elsewhere,

with smoothstep(u) = u^2 (3 - 2u).

H = 4.05 m is the running line, and h_b = 1.42 m puts the hook tips 0.22 m lower, at 1.2 m. h is C1: the slope is zero at every ramp end, so a carrier enters and leaves the drop level. The peak slope is 1.5 (H - h_b) / ramp = 3.3 for the 1.2 m ramps. The station stops at the middle of the flat bottom. Outside the drop sections, the lowest point of a loaded carrier (the frame bottom) is at 3.53 m.

**Power and free.** The chain carries D = 4 N dogs at pitch p = L / D = 0.517 m, and chain position c advances by v dt each step.
- An engaged carrier rides dog k: s = (c + k p) mod L. It is snapped to the dog every step, so there is no drift.
- A free carrier is stopped. The next dog is phi = (s - c) mod p behind it. If phi <= v dt, the dog reaches the carrier during this step, and the wanted advance is v dt - phi.

The wanted advance w_i is v dt for an engaged carrier and 0 for a carrier at a station. It is cut to the distance to a station stop if that station has work for the carrier. Accumulation then gives the actual advance:

a_i = min(w_i, a_ahead + gap_i - d_min), with d_min = 1.30 m (frame length 1.0 m plus clearance).

The carrier with the smallest w is never limited. All a_j >= min w, because each gap - d_min >= 0. The solver starts at that carrier and walks backwards round the loop once, so a single pass settles the advances. A second pass covers a free carrier that cannot take its full dog move: it stays put and does not engage. An engaged carrier with a_i < v dt is knocked off its dog and becomes free. Carriers never pass each other. Every new gap is gap_i + a_ahead - a_i >= d_min, so the invariant gap >= d_min holds at every step.

**Coating.** While a frame is in the spray zone, coat += dt / 10 s. The tint is lerp(raw steel, coat blue, coat), applied to a white frame material.

## Files

- `include/overhead.h`, `src/overhead.c` (factory_core): path, height profile, power-and-free motion, stations, stands and rack, counters.
- `include/ui_overhead.h`, `src/ui_overhead.c` (app): node binding, marker layout, posing (carrier matrices, frame visibility and tint, fan spin), the FINISHING LINE panel.
- `blender/overhead_generator.py`: all modelling. The OH_* constants are in `blender/layout.py`, and 3 materials are added in `blender/materials.py`.
- `tests/test_overhead.c`.
- Hooks in shared files:
  - `simulation.h`: `FactoryLayout.overhead`, `Simulation.overhead`.
  - `simulation.c`: `sim_reset` calls `overhead_init`, and `sim_step` calls `overhead_step`.
  - `factory_scene.h/.c`: `OverheadNodes`, the zone, bind, layout and apply calls.
  - `application.c`: the panel, screenshot `12_production_finishing`, and the self-test line and conservation check.
  - `factory_generator.py`: `build_overhead`.
  - `CMakeLists.txt`.

Markers in factory.glb:
- `Path_OH_S<k>_P<j>`: k 0..7, j 0..3.
- `Spot_OH_{Load,Unload}_{In,FlatA,FlatB,Out}`.
- `Spot_OH_Booth_In`, `Spot_OH_Coat`, `Spot_OH_Booth_Out`.
- `Label_Finishing`.

Required nodes in machines.glb:
- `Overhead_Carrier_NN` and `Overhead_Carrier_NN_Frame`, NN 00..22.
- `Overhead_LoadFrame` and `Overhead_UnloadFrame`.
- `Overhead_RackFrame_0..5`.
- `Overhead_BoothFan_0..1`.

At start-up, the carrier count in the model must equal floor(L / 2.0), or start-up fails and names both numbers.

## Cross-feature contract

- `bool overhead_load_station_free(const Overhead *o)`: the load stand can take a frame.
- `bool overhead_load_frame(Overhead *o)`: puts a frame on the stand. It returns false if the stand is busy.

To wire the welding cell: set `sim->overhead.auto_feed = false` after `overhead_init`. When a frame is finished, call `overhead_load_frame(&sim->overhead)` if `overhead_load_station_free` is true. From then on, the overhead conveyor draws the frame (`Overhead_LoadFrame`, frame bottom at 0.9 m, long axis north-south). The welding cell should stop drawing its own copy.

The load stand table itself belongs to the welding cell. This branch has no table, so the waiting frame appears to float at 0.9 m.

Frame size: 1.0 m (north-south) x 0.6 m x 0.3 m, square tube 50 mm.

## Controls

No new keys. On the Production screen, select "Finishing Line". The panel shows:
- Chain speed and loop length.
- Carriers loaded and empty.
- Frames coated, unloaded and shipped.
- The queue at LOAD, COAT and UNLOAD.
- The load stand state and the rack fill (with "swap" during an exchange).
- An unrolled loop strip with each carrier (blue coated, steel raw, outline empty) and the three stops.

## How to verify

```
ctest --test-dir build --output-on-failure      # test_overhead: 76 checks
./build/factory --selftest 900                    # Overhead line and conservation in the PASS condition
./build/factory --screenshots                     # 12_production_finishing.png
```

## Measured results

- `test_overhead`: 76 checks, 0 failures. The tests cover:
  - Loop length against the analytic perimeter, within 0.01 m.
  - Tangent continuity at every join.
  - Equal spacing by stored s and by independent polyline integration, within 0.01 m.
  - h(s) ends, bottom and slope bound.
  - A 1 h run: minimum gap 1.300 m, 120 frames fed, 115 unloaded, conservation checked every step.
  - A starved run: all 23 carriers queued at the load station, and the chain still moves.
  - The hand-off contract.
  - Bitwise determinism over 900 s.
  - A broken loop is rejected.
- `--selftest 900` (merged main + this branch): PASS. Released 41, completed 25, rejected 6, pallets 1, 0 collisions, 0 IK alarms. Overhead: fed 30, loaded 30, coated 26, unloaded 25, shipped 24, 6 in the system. The line numbers come from merged main; this feature does not touch the line.
- Draw calls: the Production finishing view shows about 1990 draws at 2880x1552. The extra overhead draws come from 23 carriers, up to 31 frames and 2 fans, each an animated node. Carriers and fans have `noshadow` set.

## Limitations

- The drop ramps are steep (peak slope 3.3), because the area is only 7 m north-south. The carriers stay vertical on the ramps.
- At the drop sections, the chain is modelled as driving the dipped free track at chain speed. A real plant would use a separate lift or booster drive.
- The transfer from the unload stand to the rack is a timer: the frame jumps to its rack slot.
- The welding cell owns the load stand table (see Cross-feature contract).
- When no frames arrive, the queue of empty carriers can reach back to the unload stop. This is consistent and never deadlocks, because the queue only holds empty carriers.

## Viva questions

1. **Why parameterise the loop by arc length instead of the Bezier parameter t?** On a quarter turn, equal steps in t are not equal distances, so a constant dt would give a varying speed. Each segment stores (s_i, t_i) samples. The carrier advances s by v dt, and t is found by binary search and interpolation, so the chain speed and the carrier spacing are constant in metres.
2. **Why does smoothstep suit the drop sections?** smoothstep(u) = 3u^2 - 2u^3 has zero slope at u = 0 and u = 1, so h(s) is C1. The carrier starts and ends the drop level, with no kink in the track and no jump in vertical speed. The peak slope is 1.5 times the average, which bounds the vertical speed by 1.5 v (H - h_b) / ramp.
3. **How do you prove that accumulating carriers never overlap?** The new gap is gap_i + a_ahead - a_i, and a_i <= a_ahead + gap_i - d_min, so the new gap is >= d_min. The carrier with the smallest wanted move is never limited, so one backward pass from it settles every advance. The test also measures the minimum gap at every step of a 1 h run (1.300 m).
4. **What makes it power-and-free rather than a plain chain?** The chain always moves, but a carrier is only coupled to it through a dog. Stopping disengages it (it is knocked off its dog), while the chain and the other carriers keep going. Restarting needs the next dog to reach it, so released carriers rejoin on the dog grid, and the spacing stays a multiple of the dog pitch.
