# Factory Layout

All positions are defined once in `blender/layout.py` (Blender coordinates: metres, +X east, +Y north, +Z up). The OpenGL program reads the exported markers, where a Blender point (x, y, z) becomes (x, z, -y).

## Floor plan

Schematic, not to scale:

```
 y = +17  north wall (electrical cabinets, process pipes)
 +------------------------------------------------------------------------------------------+
 | RAW MATERIAL     | AS/RS HIGH-BAY STORE |                                                 |
 | STORAGE          | crane aisle y = 13   |        Park1                                    |
 | racks, pallets,  | P&D lanes            |  AGV north lane y = 10.2 ......................... NE
 | forklift         |   RawPick       [CNC 01]                [ASSEMBLY]                      :
 | dock   RawDrop   |                   |                      | feeder                      :
 | (west door)   C1 ==> R01 ==> C2 ==============> R02 ==> C3 ==[INSPECT]==[SORT]==.         :
 |                   fence cell 01             fence cell 02          reject bin  || CV       :
 |                   gate + light curtain      gate + light curtain               ||          :
 |   main aisle (walkway y = 1.1) ----- [ANDON BOARD above] -------------------- C4 ||        :
 |                                                                         [PACKAGING]       :
 |           +-- WELDING CELL --+   overhead power-and-free loop, 4.05 m         |       PalletNorth
 |           | Robot03,         |   stand =========================> +-FINISHING-+  [PALLETISER]  FINISHED
 |           | turntable        |   (LOAD)                           |   BOOTH   |  AGV openings  GOODS
 |           +------------------+                                    +-----------+  FinishedDrop
 | CONTROL ROOM                        MAINTENANCE          AGV docks 1 2 3 (chargers)  (east door)
 | (glazed, video wall)                (benches, tool cabinets)
 +------------------------------------------------------------------------------------------+
 y = -17  south wall                                                    x = -26 ... +26
```

## Building

| Element | Value |
|---|---|
| Hall | x -26 to 26, y -17 to 17 (52 m x 34 m), 10 m eaves |
| Columns | x = -18, -10, -2, 6, 14, 22 on the walls and an interior row at y = 0 |
| Roof | trusses on the column lines, purlins every 3 m, skylight strips at y = +-6 (markers `Skylight_00`, `Skylight_01` for the light shafts) |
| Lighting | 24 high-bay lamps on a 6 x 4 grid at 8.4 m |
| Dock doors | west wall y 7 to 11 (raw material), east wall y -13 to -9 (finished goods) |

## Production line (Blender coordinates)

| Item | Position | Notes |
|---|---|---|
| Conveyor C1 (infeed) | (-17.5, 6.0) to (-9.15, 6.0) | belt, transport surface 0.90 m |
| Robot 01 | base (-8.0, 6.0), yaw 90 deg | picking cell, fenced 4.8 m x 5.9 m |
| CNC 01 fixture | (-8.0, 7.45), table 0.90 m | door opening x -8.85 to -7.15, z 0.78 to 2.14 |
| CNC tool magazine | fixture + (-0.70, 0.10), disc top 1.31 m | 8 pockets; pickup pocket marker `Spot_CNC_ToolPocket` |
| Conveyor C2 | (-6.95, 6.0) to (2.85, 6.0) | belt |
| Robot 02 | base (4.0, 6.0), yaw 90 deg | assembly cell |
| Assembly fixture | (4.0, 7.45) | cap feeder at (5.15, 7.15) |
| Conveyor C3 | (5.15, 6.0) to (15.0, 6.0) | belt |
| Inspection gate | x = 9.0 on C3 | camera, ring light, scan light |
| Sorter gate | x = 12.5 on C3 | pusher pushes north; reject bin (12.5, 7.55) |
| Roller curve CV | centre (15.0, 4.4), radius 1.6, 90 deg | cubic Bezier with k = 0.5523 R |
| Conveyor C4 | (16.6, 4.4) to (16.6, -7.6) | powered rollers, 105 mm pitch |
| Packaging gate | y = -1.0 on C4 | carton erecting and sealing |
| Pallet | (18.85, -7.35), deck top 0.55 m | on an AGV stand; 3 x 3 x 2 cartons per pallet |

## Advanced feature areas (Blender coordinates)

| Item | Position | Notes |
|---|---|---|
| AS/RS high-bay store | x -18.0 to -11.0, y 11.0 to 15.0 | crane aisle y = 13.0; rack rows y 11.15 to 12.35 and 13.65 to 14.85; 7 bays x 6 levels per row; rack top 5.90 m |
| AS/RS outbound P&D lane | x = -14.5, bin waits at (-14.5, 10.7), top 0.75 m | lane frame ends at y 10.25; inbound lane at x = -15.35 |
| Welding cell | fence x -14.0 to -7.5, y -9.5 to -3.0 | light-curtain load opening in the east fence (y -7.05 to -5.35), personnel gate at x = -11.0 |
| Robot03 | base (-11.75, -6.2), yaw 0 | MIG torch |
| Welding turntable | axis (-9.6, -6.2), deck top 0.70 m, radius 1.38 m | fixtures 0.90 m east and west of the axis |
| Welding hand-off stand | (-7.0, -6.2), top 0.90 m | holds two frames; load point of the overhead conveyor |
| Overhead conveyor loop | west straight x = -7.0, east straight x = 11.75, north y = -3.9, south y = -9.6 | running line 4.05 m, turn radius 0.8 m, hook height 1.2 m at the drop sections |
| Finishing booth | x 9.0 to 12.5, y -10.0 to -5.0, height 4.9 m | coat stop at y -5.55 on x = 11.75; unload rack x 9.3 to 10.0 |
| AGV docks | (7.0, -15.6), (9.0, -15.6), (11.0, -15.6) | charger cabinets 0.85 m south |
| Andon board | centre (-2.0, 2.6, 4.0), 2.4 x 0.9 m faces | hangs under the truss at x = -2, faces north and south |
| Video wall | control room west wall, x = -25.405 | six tiles of 1.16 x 0.66 m |

## Zones

| Zone | Extent (x0, x1, y0, y1) |
|---|---|
| Raw material storage | -25.5, -18.5, 2.5, 16.5 |
| Finished goods | 20.0, 25.5, -16.5, -4.5 |
| Control room | -25.5, -17.0, -16.5, -9.0 |
| Maintenance | -6.0, 4.0, -16.5, -12.0 |
| AS/RS high-bay store | -18.0, -11.0, 11.0, 15.0 |
| Welding cell | -14.0, -7.5, -9.5, -3.0 |
| Finishing booth | 9.0, 12.5, -10.0, -5.0 |

The Production screen lists 16 zones: nine station zones from raw material storage to palletising, finished goods, control room, maintenance, and the AGV Fleet, AS/RS High-Bay Store, Robotic Welding Cell and Finishing Line (`SCENE_MAX_ZONES` = 24).

## AGV roadmap

22 nodes (`Spot_AGV_<name>`) and 21 segments, each exported as two directed lanes (`AGVLane_<a>_<b>`), 42 in all. Every lane is checked against the obstacles at load.

| Role | Nodes (Blender x, y) |
|---|---|
| Docks (chargers) | Dock1 (7.0, -15.6), Dock2 (9.0, -15.6), Dock3 (11.0, -15.6) |
| South corridor | JD1 (7.0, -11.3), JD2 (9.0, -11.3), JD3 (11.0, -11.3), WSE1 (14.2, -11.3), WSE2 (14.2, -9.5) |
| Palletiser | PalletSouth (18.85, -9.5), PalletPick (18.85, -7.35), PalletNorth (18.85, -4.8) |
| Finished goods | FGNorth (23.1, -4.8), FinishedDrop (23.1, -11.0); outbound buffer slots (25.05, -9.98), (25.05, -11.25) |
| East and north lanes | NE (18.85, 10.2), N1 (6.0, 10.2), N2 (-6.0, 10.2), N3 (-11.8, 10.2), Park1 (6.0, 12.2) |
| Raw material | NW1 (-11.8, 7.8), RawJ (-14.5, 7.8), RawPick (-14.5, 9.6), RawDrop (-17.4, 7.4) |

The production line, the palletiser fence and the finished-goods racks split the floor into a south region (docks) and a north-east region (finished-goods corridor, AS/RS). The only link is through the palletiser cell: its fence has AGV openings on the south and north sides at x = 18.85 (half width 0.75 m), and an empty AGV (0.35 m) passes under the pallet stand rails (0.40 m). The finished-goods forklift was moved to (25.1, -3.1) to keep the corridor entry free.

## Walkways

The workers walk on a 22-node graph (`Spot_Worker_<name>`, positions in `WORKER_WAYPOINTS`): the main aisle's north lane at y = 1.1 (the interior columns stand at y = 0), a north-south walkway at x -17 to -15 beside the control room, spurs to the infeed check point, inspection, sorting, packaging, the palletiser and the maintenance bench. Each robot cell is entered only through its south gate: the worker waits at the gate hold point ((-8.0, 2.9) and (4.0, 2.9)) until the robot is stopped. Light curtains cross the gate openings at y = 3.7 (x -8.36 to -7.64 and 3.64 to 4.36). Every walkway edge is checked against the obstacle footprints at load.

## Safety

- Welded-mesh fences (1.9 m, yellow posts) enclose both line robot cells and the palletiser, with openings only where conveyors and AGVs pass and gated personnel entries on the south sides. The welding cell has its own fence with a light-curtain load opening, a personnel gate and orange strip curtains.
- Hazard-striped bands mark the cell boundaries; columns carry hazard wraps; yellow walkway lines and a zebra crossing separate pedestrians from the line.
- The overhead conveyor's drop sections have yellow lift frames, hazard floor plates and 1.1 m guard rails.
- Every fence panel, machine wall, conveyor frame and table is flagged as an obstacle (64 in the current models). Robot01 and Robot02 check five link boxes against all of them every step, and the robot lab can block manual motion into them. Robot03 checks its links against 11 static cell obstacles and 11 boxes that turn with the turntable.
- Robots slow to 30 % when a person is within 3.0 m of the base and stop within 1.5 m, when a person is inside the fence, when a light curtain is interrupted or when access is requested.

## Material flow

| Step | Owner | Stage |
|---|---|---|
| An open customer order selects the variant to release | orders | |
| The crane retrieves a bin (FIFO) to the outbound P&D lane; an AGV carries it from RawPick to RawDrop | AS/RS, AGV | |
| Released onto C1 from raw storage | spawner | RAW_MATERIAL |
| Robot 01 picks from C1, loads CNC | Robot 01 | PICKING |
| Tool change if the variant changed, door closes, spindle machines the part, door opens | CNC 01 | MACHINING |
| Robot 01 unloads to C2 | Robot 01 | MACHINING |
| Robot 02 loads the fixture, fits a cap in the variant's colour, unloads to C3 | Robot 02 | ASSEMBLY |
| Camera scan at the inspection gate | Inspection | INSPECTION |
| Pass continues; fail is pushed into the reject bin | Sorter | SORTING then PACKAGING or REJECTED |
| Carton erected, part loaded, lid sealed | Packaging | PACKAGING |
| Gantry places the carton on the pallet | Palletiser | COMPLETED |
| A full pallet is lifted by an AGV (in from the south, out to the north) and set down at FinishedDrop; after 15 s it moves to an outbound buffer slot | AGV | |

Steel frames follow a second flow:

| Step | Owner |
|---|---|
| A raw frame is loaded on the operator-side fixture and clamped | welding cell |
| The turntable turns 180 degrees; Robot03 welds six seams | Robot03 |
| The turntable turns back; the shuttle stacks the frame on the hand-off stand | welding cell |
| A carrier at the LOAD drop section takes the frame in 4 s | overhead conveyor |
| The frame stops at the spray guns in the booth until its coat reaches 100 % (10 s of exposure, at least 3 s stopped) | finishing booth |
| UNLOAD sets it on the unload stand in 4 s; after 6 s it moves to the 6-slot rack; a full rack is swapped after 20 s and its frames count as shipped | overhead conveyor |
