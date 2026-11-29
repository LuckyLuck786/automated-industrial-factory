# Factory Layout

All positions are defined once in `blender/layout.py` (Blender coordinates: metres, +X east, +Y north, +Z up). The OpenGL program reads the exported markers, where a Blender point (x, y, z) becomes (x, z, -y).

## Floor plan

```
 y = +17  north wall (electrical cabinets, process pipes)
 +-------------------------------------------------------------------------------+
 | RAW MATERIAL     |                                                            |
 | STORAGE          |        [CNC 01]                [ASSEMBLY]                  |
 | racks, pallets,  |          |                      | feeder                   |
 | forklift   dock  |  C1 ==> R01 ==> C2 ============> R02 ==> C3 ==[INSPECT]==[SORT]==.
 | (west door)      |   fence cell 01         fence cell 02          reject bin     || CV curve
 |                  |                                                              ||
 |   main aisle ------------------------------------------------------------------ C4
 |                                                                          [PACKAGING]
 | CONTROL ROOM                     MAINTENANCE                        [PALLETISER]  FINISHED
 | (glazed, video wall)             (benches, tool cabinets)                         GOODS (east door)
 +-------------------------------------------------------------------------------+
 y = -17  south wall                                         x = -26 ... +26
```

## Building

| Element | Value |
|---|---|
| Hall | x -26 to 26, y -17 to 17 (52 m x 34 m), 10 m eaves |
| Columns | x = -18, -10, -2, 6, 14, 22 on the walls and an interior row at y = 0 |
| Roof | trusses on the column lines, purlins every 3 m, skylight strips at y = +-6 |
| Lighting | 24 high-bay lamps on a 6 x 4 grid at 8.4 m |
| Dock doors | west wall y 7 to 11 (raw material), east wall y -13 to -9 (finished goods) |

## Production line (Blender coordinates)

| Item | Position | Notes |
|---|---|---|
| Conveyor C1 (infeed) | (-17.5, 6.0) to (-9.15, 6.0) | belt, transport surface 0.90 m |
| Robot 01 | base (-8.0, 6.0), yaw 90 deg | picking cell, fenced 4.8 m x 5.9 m |
| CNC 01 fixture | (-8.0, 7.45), table 0.90 m | door opening x -8.85 to -7.15, z 0.78 to 2.14 |
| Conveyor C2 | (-6.95, 6.0) to (2.85, 6.0) | belt |
| Robot 02 | base (4.0, 6.0), yaw 90 deg | assembly cell |
| Assembly fixture | (4.0, 7.45) | cap feeder at (5.15, 7.15) |
| Conveyor C3 | (5.15, 6.0) to (15.0, 6.0) | belt |
| Inspection gate | x = 9.0 on C3 | camera, ring light, scan light |
| Sorter gate | x = 12.5 on C3 | pusher pushes north; reject bin (12.5, 7.55) |
| Roller curve CV | centre (15.0, 4.4), radius 1.6, 90 deg | cubic Bezier with k = 0.5523 R |
| Conveyor C4 | (16.6, 4.4) to (16.6, -7.6) | powered rollers, 105 mm pitch |
| Packaging gate | y = -1.0 on C4 | carton erecting and sealing |
| Pallet | (18.85, -7.35), deck 0.15 m | 3 x 3 x 2 cartons per pallet |

## Zones

| Zone | Extent (x0, x1, y0, y1) |
|---|---|
| Raw material storage | -25.5, -18.5, 2.5, 16.5 |
| Finished goods | 20.0, 25.5, -16.5, -4.5 |
| Control room | -25.5, -17.0, -16.5, -9.0 |
| Maintenance | -6.0, 4.0, -16.5, -12.0 |

## Safety

- Welded-mesh fences (1.9 m, yellow posts) enclose both robot cells and the palletiser, with openings only where conveyors pass and gated personnel entries on the south sides.
- Hazard-striped bands mark the cell boundaries; columns carry hazard wraps; yellow walkway lines and a zebra crossing separate pedestrians from the line.
- Every fence panel, machine wall, conveyor frame and table is flagged as an obstacle. The robots check five link boxes against all 40 obstacles every step and the robot lab can block manual motion into them.

## Product flow

| Step | Owner | Stage |
|---|---|---|
| Released onto C1 from raw storage | spawner | RAW_MATERIAL |
| Robot 01 picks from C1, loads CNC | Robot 01 | PICKING |
| Door closes, spindle machines the part, door opens | CNC 01 | MACHINING |
| Robot 01 unloads to C2 | Robot 01 | MACHINING |
| Robot 02 loads the fixture, fits a cap, unloads to C3 | Robot 02 | ASSEMBLY |
| Camera scan at the inspection gate | Inspection | INSPECTION |
| Pass continues; fail is pushed into the reject bin | Sorter | SORTING then PACKAGING or REJECTED |
| Carton erected, part loaded, lid sealed | Packaging | PACKAGING |
| Gantry places the carton on the pallet | Palletiser | COMPLETED |
