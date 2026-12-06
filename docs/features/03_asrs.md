# Feature 3: Automated Storage and Retrieval System (AS/RS)

## What it does

A high-bay tote store at x -18.0..-11.0, y 11.0..15.0 (Blender). One stacker crane runs in an aisle along X at y = 13.0 between two single-deep galvanised rack rows (south y 11.15..12.35, north y 13.65..14.85), 7 bays x 6 levels per row = 84 slots. Two powered roller P&D lanes pass under level 0 of the south row: the outbound lane at x = -14.5 delivers a bin to the AGV pick-up point (-14.5, 10.7); the inbound lane at x = -15.35 brings replenishment bins to the crane.

Every raw part released by the line spawner requests one retrieval. The crane takes the oldest bin (FIFO) to the outbound lane, the lane carries it to the pick-up point, and in standalone mode the bin is cleared after 8 s if nobody takes it. When stock falls to the reorder point, inbound bins arrive every 12 s and are stored in the closest open slot. Storage and retrieval are combined into dual-command cycles when both are pending. Line spawn timing is unchanged.

## Algorithms

**Trapezoidal velocity profile (per axis).** For a move of distance D with limits v and a:
- if D > v^2 / a (trapezoid): T = D / v + v / a, peak velocity v;
- otherwise (triangle): T = 2 sqrt(D / a), peak velocity v_p = sqrt(D a).
- Position: s(t) = a t^2 / 2 for t < t_a; s(t_a) + v_p (t - t_a) while cruising; D - a (T - t)^2 / 2 while braking, with t_a = v_p / a.

| Axis | v max | a max |
|---|---|---|
| Travel (mast along X) | 3.0 m/s | 2.0 m/s^2 |
| Lift (carriage, Z) | 2.2 m/s | 2.0 m/s^2 |
| Forks (+/-Y, two telescopic stages) | 1.4 m/s | 3.0 m/s^2 |

Travel and lift start together; the forks extend only when both are in position (interlock checked every step).

**Cycle time.** For each stop (pick or deposit) of a cycle:
t_stop = max(t_x, t_z) + 2 t_fork(|y|) + t_z(2c), with fork clearance c = 0.04 m (the lift-off or set-down stroke). A single command has two stops, a dual command four. `asrs_predicted_cycle_time` evaluates the formula; `test_single_cycle_time` checks that the simulated cycle matches it to within step quantisation.

**Storage rule.** Closest open slot by crane travel time max(t_x, t_z) from the inbound pick point; ties go to the lower slot index.

**Retrieval rule.** FIFO: the occupied, unreserved slot with the oldest storage time.

**Scheduling** (when the crane is idle): retrieval pending and an inbound bin waiting gives a dual command (in-lane pick, store, retrieve, out-lane deposit). Retrieval only gives a single retrieval. Inbound only gives a single store. With 2 or more retrievals waiting, storage is deferred so the line is fed first.

**Replenishment.** (s, S) policy on the stock position (racks plus inbound lane plus the bin being stored): on at s = 48, off at S = 66. The lane holds 2 bins (pitch 0.85 m), so a busy crane throttles arrivals.

**Lanes.** 1D bin queues moving at 0.35 m/s with a minimum pitch; a bin can enter only if the last one is 0.85 m clear.

## Files

- `include/asrs.h`, `src/asrs.c` (factory_core): profiles, crane sequencer, slot table, lanes, replenishment.
- `include/ui_asrs.h`, `src/ui_asrs.c` (app): node binding, marker layout, node posing, Production panel.
- `blender/asrs_generator.py`: racks, aisle rails, end fences, lanes, crane, bins, beacon, sign, markers.
- `tests/test_asrs.c`.
- Hooks: `simulation.h` (`FactoryLayout.asrs`, `Simulation.asrs`), `simulation.c` (`sim_reset`: `asrs_init`; `sim_step`: request on release, `asrs_step`), `factory_scene.h/.c` (`AsrsNodes`, zone, bind, layout, apply), `application.c` (panel on the Production screen, screenshot 11, selftest line), `factory_generator.py` (`build_asrs`), `layout.py` (ASRS section), `materials.py` (`M_ToteBlue`), `CMakeLists.txt`.

## Blender to C contract

- Nodes (machines.glb, `dynamic`): `ASRS_Crane_Mast` > `ASRS_Crane_Carriage` > `ASRS_Crane_ForkMid` > `ASRS_Crane_ForkTop` > `ASRS_Crane_Load`; `ASRS_Bin_<S|N><bay>_L<level>` (84, `noshadow`); `ASRS_Pool_0..3` (lane bins); `ASRS_StatusLamp`.
- Static (factory.glb, `obstacle`): `ASRS_RackS`, `ASRS_RackN`, `ASRS_Aisle`, `ASRS_PD_Lanes`; `ASRS_Sign`.
- Markers: `Spot_ASRS_<S|N><bay>_L<level>` (bin seat), `Spot_ASRS_Home` (-14.5, 13.0, 0.75), `Spot_ASRS_PD` (-14.5, 10.7, 0.75), `Spot_ASRS_PD_Drop` (-14.5, 11.75, 0.75), `Spot_ASRS_In_Entry` (-15.35, 10.7, 0.75), `Spot_ASRS_In_Pick` (-15.35, 11.75, 0.75), `Label_ASRS`.
- The loader fails with the node name if any is missing, and also if the model has more slots than `ASRS_BAYS` x `ASRS_LEVELS`.

## AGV contract

`asrs_bin_ready(&sim->asrs)` is true while a bin waits at `Spot_ASRS_PD`; `asrs_take_bin(&sim->asrs)` removes it. `asrs_request_retrieval` is called by `sim_step` on each spawner release. The outbound bin rests on the lane with its centre at (-14.5, 10.7) and bottom at z 0.75; the lane frame ends at y 10.25, so an AGV docks end-on from the south.

## Controls

Production screen (3): select "AS/RS High-Bay Store" in the station list. The panel shows crane phase and cycle type, axis positions (X travel, Z lift, Y fork), cycle count, average cycle time, stock, open requests, inbound lane, P&D bin state and an occupancy map of both rows (blue = bin, yellow frame = reserved, yellow tick = crane bay). The beacon at the P&D shows the crane state.

## Verify

```
ctest --test-dir build --output-on-failure     # test_asrs: 790 checks
./build/factory --selftest 900
./build/factory --screenshots                  # screenshots/11_production_asrs.png
```

## Measured results

- Selftest 900 s: line unchanged (released 43, completed 26, rejected 6, pallets 1, 0 collisions, 0 IK alarms, PASS). AS/RS: 48 cycles (29 dual), average 16.5 s, stock 53, 43 requests, 41 bins delivered.
- 1 h unit run at one request per 20 s: 182 cycles (164 dual), average 19.0 s, stock 48..60, at most 2 waiting retrievals, bin count conserved every step.
- Draw calls: about +80 (crane parts, visible bins; stored bins do not cast shadows). Obstacles 40 to 44.

## Limitations

- One bin per slot; no SKUs. Inbound bins appear at the lane entry (no forklift or AGV delivery yet).
- The crane runs near capacity while replenishing, so stock stays near the reorder point rather than cycling to S.
- Each stored bin is its own draw call (nodes toggled visible).
- `SIM_MAX_OBSTACLES` (now 128) and `SCENE_MAX_ZONES` (now 24) limit the layout; obstacle overflow stops start-up with a message, zone overflow prints one and drops the zone.

## Viva questions

1. **Why does a short move use a triangular profile?** If D < v^2/a the axis reaches the braking point before v; peak velocity is sqrt(D a) and T = 2 sqrt(D/a).
2. **Why is the cycle time max(t_x, t_z) and not the sum?** Travel and lift are independent drives that start together; the crane is in position when the slower one finishes. Forks wait for both, so their times add.
3. **Why closest-open-slot for storage but FIFO for retrieval?** Storage is free to choose, so it minimises travel time; retrieval must rotate stock, so the oldest bin goes first regardless of position.
4. **What does a dual-command cycle save?** One empty return trip: store and retrieve share one round trip from the P&D, so two moves cost one cycle of about 17 s instead of two single cycles of about 12 s each.
