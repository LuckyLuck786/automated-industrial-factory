# Feature 01: AGV fleet

Three under-ride automated guided vehicles (1.30 x 0.90 x 0.35 m, lift deck +0.10 m) carry full pallets
from the palletiser to finished goods and raw-material totes from the AS/RS pick-up/drop (P&D) lane to
the C1 load point. They plan on a guide-path roadmap, share it through reservations, follow smoothed
paths with a speed profile, stop and slow for people and other AGVs with a safety scanner, and charge
themselves at three docks.

## Files

| File | Role |
|---|---|
| `include/agv.h`, `src/agv.c` | fleet core (`factory_core`, no GL): roadmap, checks, A*, fillets, reservations, kinematics, scanner, battery, missions |
| `include/agv_scene.h`, `src/agv_scene.c` | markers to roadmap, vehicle/deck/light/load poses, carried cartons, debug overlay |
| `include/ui_agv.h`, `src/ui_agv.c` | AGV fleet panel |
| `blender/agv_generator.py` | AGVs, docks, load stands, pallet and tote pools, guide-path paint, roadmap markers |
| `blender/layout.py` (AGV section) | roadmap nodes, segments, docks, buffer slots, heights |
| `tests/test_agv.c` | 95 checks |

Shared hooks: `simulation.h` (`AgvRoadmap agv_map` in `FactoryLayout`, `AgvFleet agv` in `Simulation`),
`simulation.c` (`sim_reset`, `update_spawner`, `update_palletizer` exchange, `sim_step`),
`factory_scene.h/.c` (`AgvSceneNodes agv`, `scene_load`, `scene_build_layout`, `scene_apply`,
`scene_submit_products`), `application.c` (`zone_info_panel`, `draw_debug`, selftest line),
`factory_generator.py` (`build_agv` call, palletiser fence openings, `Spot_Pallet` height, forklift moved),
`materials.py` (three materials), `CMakeLists.txt`.

## Plant changes and handoff spots (Blender x, y)

| Spot | Position | Note |
|---|---|---|
| Docks | (7.0, -15.6), (9.0, -15.6), (11.0, -15.6) | floor contact plates, charger cabinet 0.85 m south |
| Pallet pick | (18.85, -7.35) | pallet now on a stand, deck top 0.55 m (`Spot_Pallet` z raised from 0.15) |
| Finished-goods drop | (23.1, -11.0) | stand in the corridor; two outbound buffer slots at (25.05, -9.98), (25.05, -11.25) |
| Raw pick | (-14.5, 9.6) | end-on under the AS/RS outbound P&D lane (lane end y 10.25 minus half the AGV); moved 1.1 m from (-14.5, 10.7) because the lane frame now occupies that point |
| Raw drop (C1 load point) | (-17.4, 7.4) | moved 0.5 m east of (-17.9, 7.4): the raw staging pallet blocks the original point |

- The palletiser fence got openings on the south AND north sides at x = 18.85 (half width 0.75 m).
  Reason: the production line, palletiser fence and finished-goods racks split the floor into a south
  region (docks) and a north-east region (finished-goods corridor, AS/RS). The only connection is through
  the palletiser cell, under the pallet stand (an empty AGV, 0.35 m, passes under rails at 0.40 m).
- `Finished_Forklift` moved to (25.1, -3.1), 90 deg: at (23.2, -5.6) it closed the only entry (north end)
  of the finished-goods corridor.
- Markers: `Spot_AGV_<node>` for the 22 nodes (Dock1-3, JD1-3, WSE1-2, PalletSouth, PalletPick, PalletNorth,
  FGNorth, FinishedDrop, NE, N1, N2, N3, Park1, NW1, RawJ, RawPick, RawDrop), `AGVLane_<a>_<b>` for the
  42 directed lanes, `Spot_AGV_FGBuffer1/2`. Required dynamic nodes: `AGV0n_Body/Deck/Light/Battery`,
  `AGV_Pallet_0..5`, `AGV_Bin_0..3`.

## Algorithms

**Roadmap check at load.** Each lane segment a + t(b - a), t in [0, 1], is clipped against every obstacle
AABB inflated by the AGV half width w (slab / Liang-Barsky test in x-z):
t0 = max over axes of min(t_lo, t_hi), t1 = min over axes of max(t_lo, t_hi), hit if t0 <= t1.
Corner fillets are sampled against the same boxes. Obstacles above 1.3 m are ignored; a machine the AGV
serves at a handoff spot (contains it, or the AGV docks end-on within half length + 5 cm) is exempt.
Lanes must be >= 1.75 m, and lanes or nodes that share no node must be >= 2 r apart (r = circumscribed
radius with the largest load, 0.89 m). Any failure stops start-up and names the lane and obstacle.

**A\*.** f(n) = g(n) + h(n), g = lane length sum, h = Euclidean distance to the goal (admissible and
consistent because every lane is a straight segment, so A* returns the shortest route). A loaded AGV may
not use the pallet-pick node as an intermediate node (it cannot pass under a pallet).

**Corner smoothing.** At an interior node C with unit directions d_in, d_out and cut-back c:
P0 = C - c d_in, P3 = C + c d_out, P1 = P0 + 2/3 c d_in, P2 = P3 - 2/3 c d_out (the quadratic Bezier with
control point C, degree-elevated to cubic). The fillet is tangent to both lanes (G1). c = min(1.0 m,
0.45 shorter lane, node limit); the node limit is shrunk by 0.8 per step at load until the fillet clears the
obstacles. Each fillet gets the arc-length table of `src/bezier.c`, so position is evaluated at distance s
and speed is constant along the curve.

**Kinematics.** Differential drive: heading psi follows the path tangent (plus pi when reversing),
yaw rate omega = d psi / dt = v kappa, wheel speeds v_r,l = v +- omega b / 2. Sharp turns (>= 100 deg)
and corners met while reversing are not filleted: the AGV stops and pivots in place (0.9 rad/s).
Trapezoidal speed profile: v <- v + clamp(v* - v, -a_d dt, a_a dt) with a_a = 0.5, a_d = 0.6 m/s^2 and
v* = min(v_cruise, sqrt(2 a_d (S - s)), min over curves ahead sqrt(v_k^2 + 2 a_d (s_k - s))),
curve limit v_k = sqrt(a_lat / kappa_max), a_lat = 0.3 m/s^2, kappa = |B' x B''| / |B'|^3.
Cruise 1.2 m/s empty, 0.9 m/s loaded, 0.6 m/s reversing.

**Traffic control (deadlock-free).** Resources are roadmap nodes and physical lane segments (a->b and
b->a share one). A mission reserves ALL nodes and segments of its route atomically before it moves and
releases each node and segment once the vehicle centre reaches the next node (unless the route comes
back to it). An AGV that waits holds only the node it stands on, and waiting only happens at route starts,
which are always docks, park spots or spur-end handoff spots that no other route crosses (destinations are
claimed by one mission). This removes hold-and-wait for shared resources, so no circular wait (Coffman)
can form. Adjacent nodes are >= 1.75 m apart and separated lanes >= 1.78 m, so two AGVs on different
reserved resources never touch; `test_long_run_no_overlap` checks OBB (separating axis) overlap of all
pairs every step for 3 simulated hours.

**Safety scanner.** In the frame of the motion direction m with the front bumper F, a floor body (centre p,
radius rho) at u = (p - F).m, w = (p - F).m_perp hits a field of length L and half width W = half width
of AGV or load + 0.1 m if the distance from (u, w) to the rectangle [0, L] x [-W, W] is <= rho.
Protective field L = 0.6 m: stop. Warning field L = 1.5 m: speed limited to 30 %. Inputs: the other AGVs
(circumscribed circles) and external bodies (workers, via `workers_floor_bodies`).

**Battery.** Drain 0.12 % per metre, 0.3 % per lift, 0.008 %/s idle; below 25 % an idle AGV goes to a free
dock (own dock first) and charges at 0.45 %/s to 90 %. Low-battery AGVs take no transport tasks.

## Tasks

- **Full pallet.** When the palletiser fills a pallet (`PAL_RETURN` -> `PAL_EXCHANGE`) it calls
  `agv_pallet_full`. The nearest available AGV (A* cost) drives in from the south, lifts (cartons move to
  the AGV load), exits north, drives to the finished-goods drop, lowers and reverses out. The palletiser
  counts `pallets_shipped` when the pallet is lifted and restarts only when the spot is clear and the
  magazine (4 s) has placed an empty pallet. After 15 s the delivered pallet moves to the outbound buffer;
  with both slots full the oldest leaves (at most 3 delivered pallets visible).
- **Raw runs.** One request per raw release (`agv_request_raw_run`, queue capped at 3, merged requests are
  counted). With the AS/RS present the pick waits until `asrs_bin_ready`, and every bin an AGV lifts is
  removed with `asrs_take_bin`. One raw mission at a time (one C1 drop stand).
- **Charge / park.** Idle AGVs return to their dock, else Park1, else any free dock.

## Controls

- Production screen: zone **AGV Fleet** shows the fleet panel (task, state, battery bar, speed per AGV;
  totals). Overview: click the AGV Fleet label. Status lights: green moving or handling, amber waiting or
  slow, red blinking protective stop, blue idle, cyan charging; battery bar on the rear green/amber/red.
- G (debug overlay): lanes and nodes (blue free, AGV colour reserved), current smoothed run, footprint
  OBB, warning (amber) and protective (red) fields on the floor.

## Verify and measured results

```
ctest --test-dir build --output-on-failure    # agv: 95 checks
./build/factory --selftest 900
```

- Selftest 900 s (merged with main): released 41, completed 25, rejected 6, pallets 1, PASS, identical to
  main without AGVs. AGV line: pallets delivered 1, raw bins 20 (AS/RS taken 20, expired 19), 513 m driven.
- 3600 s before the merge: completed 126 with and without AGVs; pallets shipped 6 vs 7, because a pallet now
  counts when the AGV lifts it (pickup wait 60-110 s instead of the fixed 6 s exchange). The C4 queue absorbs
  the wait, so line throughput does not change.
- Unit test, 3 h: 35-37 pallets full and all delivered, longest pallet wait 113 s, 0 overlaps, 0
  reservation errors, low-battery AGVs went to a dock and charged.

## Limitations

- One raw mission at a time: about one bin per 35-40 s, so with a release every 20 s about half of the
  AS/RS bins expire and raw requests are merged. A second drop stand would double it.
- The tote is placed on the raised deck at the P&D (lane top 0.75 m to deck 0.45 m is not animated).
- Lane spacing and footprints use circles and inflated AABBs, not the exact obstacle shapes; static props
  that are not flagged `obstacle` (staging pallets) are only avoided by the hand-placed roadmap.
- Full-route reservation is conservative: an AGV crossing the plant blocks opposite traffic on its route.

## Viva questions

1. *Why is A* with the Euclidean heuristic optimal here?* Every lane is a straight segment, so its length
   is at least the straight-line distance between its ends; h never overestimates and satisfies
   h(n) <= c(n, n') + h(n'), so the first time the goal is popped its g is minimal. The unit test compares
   A* against exhaustive search for all 462 node pairs.
2. *How do you guarantee no deadlock?* Deadlock needs mutual exclusion, hold-and-wait, no preemption and
   circular wait. Missions take all their nodes and segments at once, and a waiting AGV holds only its
   parking or spur node, which no other route uses; so hold-and-wait on shared resources is impossible and
   no cycle can form.
3. *Why a cubic Bezier for corners and why arc length?* The cubic with P1, P2 on the lanes at 2/3 of the
   cut-back is tangent to both lanes (G1), so heading is continuous. Bezier parameter t is not proportional
   to distance; the arc-length table maps distance to t so the AGV moves at the planned speed and the
   curvature limit v = sqrt(a_lat / kappa) is meaningful.
4. *How does the scanner decide stop or slow?* It transforms each body into the AGV's motion frame and
   computes its distance to the protective (0.6 m) and warning (1.5 m) rectangles ahead of the bumper;
   inside protective it stops, inside warning it caps speed at 30 %. It looks backwards when reversing.
