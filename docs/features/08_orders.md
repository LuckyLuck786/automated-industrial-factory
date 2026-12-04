# Feature 08: Customer orders, product variants and changeovers

The line no longer makes Housing A, B and C in a fixed rotation. It makes what customers ordered.
A generator books customer orders for four product variants (SKUs). A dispatch rule picks the order
whose part the raw-part spawner releases next. When the variant changes, the CNC changes its tool
and the assembly cap feeder purges to the new cap colour. Both changeovers take setup time, and the
machines show a SETUP state. The dashboard ORDERS page shows the order book, the dispatch controls,
the variant table, KPIs and a Gantt timeline of run and setup blocks.

## What it does

- **Variants** (`VARIANTS[]` in `src/orders.c`, constants in `include/orders.h`):

  | SKU | Housing | Cap | CNC program | Tolerance | Tool pocket |
  |---|---|---|---|---|---|
  | HSG-A-BL | Housing A | blue | 5.0 s | +/-0.05 mm | T0 |
  | HSG-B-OR | Housing B | orange | 6.5 s | +/-0.04 mm | T2 |
  | HSG-C-GN | Housing C | green | 4.0 s | +/-0.08 mm | T4 |
  | HSG-A-RD | Housing A | red | 6.0 s | +/-0.03 mm | T6 |

  The housing type is the existing product category (mesh and tracking tables). The program time
  sets the CNC cycle and the tolerance sets the defect probability. Caps are drawn in the variant's
  cap colour.
- **Orders**: id (5001, 5002, ...), customer label ("Customer 07"), variant, quantity 2 to 5, due
  time, priority P1 (urgent) to P3. States: QUEUED, IN PRODUCTION, COMPLETED, LATE (open and past
  due).
- **Dispatch**: FIFO, EDD or SPT, chosen at run time, plus an optional batching switch that keeps
  the variant on the line. The spawner releases the variant of the scheduled order. Each part is
  tagged with its order. A part counts as good when it reaches the pallet. A rejected part lowers
  the order's WIP without adding a good part, so the order asks for a replacement.
- **Changeovers**: CNC tool change (9 s): the spindle retracts, travels to the carousel magazine,
  sets the old tool down, the magazine turns to the new pocket, the spindle picks the new tool and
  returns. Cap feeder purge (6 s): the feeder empties and refills with the new colour. Both stations
  show the new `MACHINE_SETUP` state (yellow lamp and text). The OEE model books it as the new
  downtime reason "Setup".
- **KPIs**: on-time delivery, average lead time, average tardiness, open and late orders,
  changeovers (CNC and cap), CNC setup share of run time, WIP in total and per order.

## Algorithms

**Variant process parameters.** With the dashboard settings `T_set` (CNC machining time) and
`d_set` (defect rate), a part of variant v gets

    T_cnc(v) = T_set * p_v / 5.0 s                  (p_v: program time, 5.0 s reference)
    P_defect(v) = min(1, d_set * 0.05 mm / tol_v)   (tighter tolerance, more rejects)

**Order generator.** A second xorshift32 stream, seeded with `seed XOR 0x9E3779B9`, keeps the order
set identical for every dispatch rule. (The defect stream is separate, so a rule change cannot change
which orders arrive.) Six orders are booked at t = 0. After that:

    a_{k+1} = a_k + U(100 s, 190 s)          arrival
    q = U{2..5},  priority p = U{1..3},  variant = U{0..3},  customer = U{1..12}
    due = a + (420 s + 45 s * q + 240 s * u) * s_p,   u = U(0,1),  s_p = {0.75, 1.0, 1.3}

That is about 87 parts per hour, near 80 % of the good-part capacity with changeovers.

**Order state.** The state is derived, not stored:
COMPLETED if `finished >= 0`, else LATE if `t > due`, else IN PRODUCTION if `released > 0`, else QUEUED.

**Release rule** (`orders_next_release`). `need = q - released + rejected` parts are still missing.

1. The current order keeps the line while `need > 0` (its parts go out back to back).
2. Otherwise, a started order with `need > 0` gets a replacement. The oldest start goes first.
3. Otherwise a new order starts. It is the queued order with the smallest key:
   FIFO `a`, EDD `due`, SPT `q * p_v`. Ties go to the earlier arrival, then the lower id.
   With batching, the candidates are only orders of the last released variant, if any exist and
   fewer than `BATCH_MAX_ORDERS = 4` same-variant orders started in a row (no starvation).

The order book table lists the queue with the same comparator (`orders_queue`). So the table order is
the dispatch order.

**Accounting.** `wip = released - good - rejected`. The order completes when `good = q`. At that
moment `wip = 0` because the spawner never releases more than `need`. With finish time `f`:

    lead L = f - a,   tardiness T = max(0, f - due),   on time if f <= due
    on-time % = 100 * N_on_time / N_completed,   mean L,   mean T over all completed orders
    CNC setup share = (closed + open setup seconds) / run time

**CNC tool change.** At `CNC_LOADED`, once Robot 01 is clear, `orders_cnc_setup_begin` compares the
part's variant with the tool in the spindle. If they differ, the CNC enters the new phase `CNC_SETUP`.
The spindle head offset is a keyframed path. It is piecewise linear in space and eased in time with
`s(u) = 3u^2 - 2u^3`:

    h(t) = lerp(K_i, K_{i+1}, s((t - t_i) / (t_{i+1} - t_i)))
    keys: home, clear, over pocket, seated, clear, (magazine turns), seated, clear, over home, home
    pocket P = Spot_CNC_ToolPocket - CNC01_Spindle (rest), clear height y_c = max(0, P_y) + 0.08 m

The magazine turns the short way between pocket angles `theta_k = 2 pi k / 8`:

    delta = remainder(theta_new - theta_old, 2 pi)
    theta(t) = theta_old + delta * s((t/T - 0.40) / 0.22)

`theta` is applied as a rotation about the carousel's vertical axis (`CNC01_ToolMagazine`). The
spindle stops for the change, because its target speed is 0 outside machining.

**Cap feeder purge.** The demand is the variant whose cap is fitted next. It is the first one found
in this list: the uncapped part on the fixture, the part Robot 02 is carrying there, the front part on
C2, the part Robot 01 is unloading to C2, the part in the CNC. If its colour differs from the loaded
colour and no cap is in the gripper, the feeder purges for 6 s. `cap_ready` stays false until the
purge ends. Looking ahead lets the purge overlap transport.

**Gantt log.** A ring buffer of 96 blocks `{start, end, resource, kind, variant}`. CNC machining
opens and closes RUN blocks. Changeovers open and close SETUP blocks. Setup and run seconds are
accumulated when a block closes, so the KPIs survive the ring wrapping.

## Files

New (owned): `include/orders.h`, `src/orders.c` (factory_core), `src/ui_orders.c` (app),
`tests/test_orders.c`, `docs/features/08_orders.md`.

Shared hooks:

| File | Hook |
|---|---|
| `include/simulation.h` | `#include "orders.h"`; `MACHINE_SETUP` after `MACHINE_MAINTENANCE`; `FactoryLayout.cnc_tool_pocket`; `Simulation.orders`; removed `MachineAnimation.cap_category` (now unused) |
| `src/simulation.c` | `sim_reset`: keep `orders.policy`, `orders_reset`. `update_spawner`: `orders_next_release`, `variant_get`, `orders_on_release`, log text. `update_cnc`: `CNC_SETUP` phase, `orders_cnc_setup_begin/update`, Gantt run block, `orders_machining_time`, `orders_defect_rate`. `update_cap_feeder`: `orders_cap_feeder_step`. Sorter reject: `orders_sim_part_rejected`. Palletiser release: `orders_sim_part_good`. `update_status`: "No open orders", CNC and assembly SETUP. `sim_step`: `orders_sim_step`. Name "SETUP". |
| `src/factory_scene.c`, `include/factory_scene.h` | required node `CNC01_ToolMagazine` (turned by `orders.magazine_angle`); marker `Spot_CNC_ToolPocket` into `cnc_tool_pocket`; cap colours from `cap_colour_rgba`; SETUP lamp colour |
| `src/application.c`, `src/dashboard.c`, `src/ui_asrs.c` | `MACHINE_SETUP` colour case (yellow) |
| `src/videowall_layout.c` | `MACHINE_SETUP` maps to andon WAITING |
| `include/oee.h`, `src/oee.c` | downtime reason `DOWN_SETUP` ("Setup") |
| `src/application.c` | selftest line "Orders"; screenshot `18_dashboard_orders` (plan code -6) |
| `blender/machine_generator.py` | `build_cnc_tool_magazine` called from `build_cnc` |
| `blender/layout.py` | section "Feature 08" at the end: `CNC_MAGAZINE_OFFSET`, `_RADIUS`, `_DISC_Z`, `CNC_TOOL_POCKETS` |
| `CMakeLists.txt` | `src/orders.c` in factory_core, `orders` test |

Blender objects (Machines collection): `CNC01_ToolMagazine` (dynamic carousel, 8 tool holders,
yellow tab on pocket 0, centre at CNC fixture + (-0.70, 0.10), disc top z 1.31),
`CNC01_MagazineBracket` (static, from the west wall), and the marker `Spot_CNC_ToolPocket` at the
pickup pocket (x = fixture - 0.53, y = fixture + 0.10, z 1.62).

## Controls

Dashboard (key 4), tab ORDERS:

- **FIFO / EDD / SPT** buttons select the dispatch rule. The change applies to the next order that
  starts and is written to the event log.
- **Batch orders of the variant on the line** checkbox switches batching.
- The choice survives Reset, like the settings sliders. No keyboard keys were added.

The yellow frame in the order book marks the order that gets the next raw part.

## How to verify

```bash
cmake --build build -j4
ctest --test-dir build --output-on-failure      # test_orders: 206 checks
./build/factory --selftest 900                   # see the "Orders" line
./build/factory --screenshots                    # screenshots/18_dashboard_orders.png
```

`tests/test_orders.c` checks the following:
- The variant table is valid: unique pockets and colours.
- FIFO, EDD and SPT start orders in the expected sequence, and the displayed queue equals the
  dispatch order.
- Batching cuts variant switches on a fixed alternating order set from 7 to 1.
- Completion accounting with a reject: one replacement, then 4 released, 3 good, 1 rejected, WIP 0,
  and the lead time and tardiness are correct.
- The generator is deterministic and stays within its bounds.
- The tool change path reaches the pocket, seats the spindle, returns home after 9 s and turns the
  magazine to the right pocket.
- A 900 s line run with orders: released = sum of order releases, good = completed,
  rejects = rejected, the sum of order WIP = parts in process, and runs are deterministic.
- Batching makes no more tool changes than no batching on the same order stream.

## Measured results

Selftest, real layout, 900 s, FIFO without batching:

```
[selftest] 900 s simulated: released 35, completed 21, rejected 4, in process 10, pallets 1, rate 1.50/min
[selftest] Robot01: 61 cycles, collision ticks 0, IK alarm ticks 0
[selftest] Robot02: 85 cycles, collision ticks 0, IK alarm ticks 0
[selftest] Orders (FIFO): done 6, open 6 (late 1), on time 67%, lead 551 s, CNC tool changes 10, cap purges 10, setup 10.0%
[selftest] PASS
```

Main before this feature gave: released 40, completed 26, rejected 5, in process 9. The line releases
fewer parts because of three effects:
- Setups take time.
- HSG-B-OR and HSG-A-RD have longer CNC programs.
- The spawner waits when no open order needs a part.

Parts are conserved (35 = 21 + 4 + 10). The runs had no collisions and no IK alarms.

Dispatch comparison on the unit test line, 3600 s, same seed and order stream:

| Policy | Orders done | Good parts | On time | Mean lead | Mean tardiness | CNC changes | Cap purges | Setup share |
|---|---|---|---|---|---|---|---|---|
| FIFO | 28 | 104 | 36 % | 811 s | 197 s | 45 | 44 | 11.3 % |
| FIFO + batching | 28 | 108 | 57 % | 656 s | 96 s | 34 | 34 | 8.5 % |
| EDD | 29 | 107 | 41 % | 753 s | 130 s | 35 | 35 | 8.8 % |
| EDD + batching | 31 | 111 | 71 % | 565 s | 37 s | 29 | 29 | 7.3 % |
| SPT | 27 | 105 | 59 % | 677 s | 155 s | 39 | 39 | 9.8 % |
| SPT + batching | 30 | 110 | 63 % | 660 s | 154 s | 32 | 32 | 8.0 % |

The CNC cell runs close to saturation, so setup seconds are mostly lost output. Batching removes 17 to 24 % of
the changeovers. That gives more good parts, shorter lead times and better on-time delivery.
EDD with batching is best for due dates. SPT without batching gives the shortest lead among the
rules without batching, as expected from SPT minimising mean flow time.

## Limitations

- **Setup timing.** The tool change starts with the part clamped. There is no look-ahead setup while
  the CNC waits for a part. Setup times are fixed per change and do not depend on the sequence.
- **Maintenance overlap.** Setup seconds are measured in simulation time. If maintenance halts the
  CNC during a tool change, that halt counts as setup.
- **Production screen.** The Product Tracking table still shows the housing type and the housing
  colour swatch, not the SKU.
- **Batching guard.** The guard is a fixed count of 4 orders, not a check of due dates. The demand
  level (about 80 %) is tuned for the default settings. Slower settings overload the line, and all
  rules then lose on-time delivery.
- **Tool display.** The tool in the spindle is not a separate mesh. The swap shows as the head
  motion and the magazine turn.
- **Test fixture.** `tests/test_orders.c` repeats the line fixture of `tests/test_production.c`.

## Viva questions

1. **Why does EDD give better due-date performance than FIFO, and when does SPT win?**
   EDD sorts by due date, which minimises maximum lateness on a single machine (Jackson's rule).
   FIFO ignores due dates. SPT minimises mean flow time, so it gives short mean lead times. However,
   long orders with early due dates can wait, so tardiness can stay high. Here SPT had the shortest
   lead without batching. EDD with batching had the best on-time rate.

2. **How does the simulation know an order is complete when parts can be rejected?**
   Each released part carries a tag `{order, variant}` indexed by its product slot. At the pallet,
   `orders_on_part_good` increments `good`. At the reject bin, `orders_on_part_rejected` increments
   `rejected`. The spawner releases while `q - released + rejected > 0`, so a reject creates exactly
   one replacement. Since `good + rejected + wip = released <= q + rejected`, the order is complete
   when `good = q`, and then its WIP is zero.

3. **How is the tool change animated, and where do its positions come from?**
   It is a hierarchical transform. The spindle head node gets a translation offset from a keyframe
   table eased with smoothstep. The magazine node gets a rotation about its vertical axis, turning
   the short way between pocket angles. The pocket position is not hard-coded. It is the marker
   `Spot_CNC_ToolPocket` minus the spindle's rest position, both read from the exported model. The
   Blender side places the magazine from `blender/layout.py`.

4. **Why does batching reduce lead time even though it breaks the FIFO or EDD order?**
   Every variant change costs a 9 s tool change and a 6 s purge on the bottleneck CNC cell. Grouping
   same-variant orders removes changeovers, which frees capacity and shortens the queue, and so cuts
   the waiting time for all orders. A cap of 4 orders in a row stops other variants from starving.
