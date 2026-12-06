# Automated Industrial Factory

**Design and development of an automated industrial factory using 3D computer graphics, OpenGL and matrix transformation algorithms.**
An interactive robotic manufacturing, inspection, sorting and packaging simulation.

A standalone C11 / OpenGL 3.3 application that simulates a complete production line: raw material storage, a six-axis robot tending a CNC machine, a second robot assembling parts, camera inspection, sorting with a reject chute, carton packaging and a palletising gantry. Around the line, an AGV fleet, a high-bay store (AS/RS), a robotic welding cell feeding an overhead power-and-free conveyor and finishing booth, four workers and a digital-twin layer (OEE, predictive maintenance, energy, customer orders) extend the plant. The factory is modelled procedurally in Blender with Python and exported as glTF (GLB). Every graphics and robotics algorithm the project relies on (matrices, transformations, hierarchical modelling, Bezier curves, forward and inverse kinematics, collision detection, clipping, projection, path planning, shading and post-processing) is implemented by hand in C and GLSL.

![Factory overview](screenshots/01_factory_overview.png)

| Robot laboratory | Control dashboard |
|---|---|
| ![Robot laboratory](screenshots/02_robot_laboratory.png) | ![Dashboard](screenshots/05_dashboard.png) |

A 63-second production-cycle video rendered by the program itself is in [docs/media/production_cycle_demo.mp4](docs/media/production_cycle_demo.mp4).

## What is in the simulation

- **Factory**: a 52 m x 34 m hall with walls, roof trusses, skylights, 24 high-bay lamps, steel columns, pallet racking, forklifts, a glazed control room, a maintenance area, pipes, cable trays, electrical cabinets, floor markings, safety fencing and signage.
- **Three six-axis robots** (J1 base, J2 shoulder, J3 elbow, J4/J5/J6 wrist). Robot01 and Robot02 carry a **two-jaw parallel box gripper**: aluminium housing, guide rails, two sliding jaws with rubber pads. Jaws stop when their oriented bounding boxes touch the part. Robot03 carries a MIG welding torch.
- **Production line**: belt conveyors C1 to C3, a 90-degree roller curve (a cubic Bezier), the powered roller conveyor C4, a CNC machining centre with a lift door, a plunging spindle and an 8-pocket tool magazine, an assembly fixture with a cap feeder, an inspection tunnel with a moving scan light, a pneumatic sorter and reject bin, a packaging machine that erects and seals cartons, and a cartesian palletising gantry.
- **Simulation engine**: deterministic fixed time step (120 Hz), product state machine (RAW_MATERIAL, PICKING, MACHINING, ASSEMBLY, INSPECTION, SORTING, PACKAGING, COMPLETED, REJECTED), seeded defects, conveyor queueing with gates, alarms, event log, throughput statistics, start, pause, resume, reset and a latched emergency stop. Machine states include MAINTENANCE and SETUP.
- **Six screens**: factory overview, robot laboratory (live joint angles, matrices, manual jog with IK), production stations, SCADA dashboard (pages LINE OVERVIEW, OEE AND MAINTENANCE, ENERGY, ORDERS), cinematic tour and an algorithm demonstration mode.

Advanced subsystems (each has a detailed note in [docs/features/](docs/features/)):

- **AGV fleet**: three under-ride AGVs on a 22-node, 42-lane guide-path roadmap. A* routing, Bezier corner fillets with arc-length speed control, reservation-based traffic control that cannot deadlock, a safety scanner that slows and stops for people and vehicles, batteries and three charging docks. They carry full pallets from the palletiser to finished goods and raw totes from the AS/RS to C1. ([01](docs/features/01_agv.md))
- **Workers with speed and separation monitoring**: four articulated people (operator, technician, quality inspector, supervisor) posed every frame by forward kinematics with a procedural gait, walking scheduled routes on a 22-node walkway graph. Robots slow to 30 % when a person is within 3.0 m and stop within 1.5 m, when a person is inside the fence, when a light curtain is interrupted or when access is requested. ([02](docs/features/02_workers.md))
- **AS/RS**: an 84-slot high-bay tote store (2 rows x 7 bays x 6 levels) with one stacker crane, trapezoidal axis profiles, FIFO retrieval, closest-open-slot storage, dual-command cycles and (s, S) replenishment. ([03](docs/features/03_asrs.md))
- **Welding cell with Robot03**: a fenced MIG cell with a two-station turntable, six seams per steel frame welded with a weave, glowing beads that cool, up to 1024 spark particles drawn in HDR, and a shuttle that stacks finished frames on a hand-off stand. ([04](docs/features/04_welding.md))
- **Overhead power-and-free conveyor and finishing booth**: 23 carriers on a 47.5 m loop take the welded frames to a powder-coat booth and back; carriers stop and accumulate at LOAD, COAT and UNLOAD while the chain keeps moving. ([05](docs/features/05_overhead.md))
- **OEE and predictive maintenance**: OEE = A x P x Q per station and for the line, a downtime breakdown, MTBF and MTTR; seven wearing assets with simulated vibration and bearing temperature, a least-squares trend, remaining useful life, work orders, a MAINTENANCE state and a technician call. ([06](docs/features/06_oee_maintenance.md))
- **Energy monitoring and heat map**: per-asset power models, energy, rolling 15-minute demand and its peak, kWh per good part, CO2, cost and an energy-saving standby mode; a floor heat map of traffic with exponential decay. ([07](docs/features/07_energy_heatmap.md))
- **Orders, variants and changeovers**: four product variants (SKUs), generated customer orders, FIFO / EDD / SPT dispatch with optional batching, a 9 s CNC tool change and a 6 s cap-feeder purge (SETUP state), a Gantt timeline and delivery KPIs. ([08](docs/features/08_orders.md))

Rendering: Blinn-Phong with shadow maps and point lights, plus screen-space ambient occlusion ([09](docs/features/09_ssao.md)); tangent-space normal mapping, an HDR scene target with ACES tone mapping in the final composite, HDR bloom and floor reflections ([10](docs/features/10_normal_bloom_reflections.md)); cascaded shadow maps, volumetric light shafts through the skylights and a day/night cycle driven by a solar model ([11](docs/features/11_shafts_csm_daynight.md)); a live control-room video wall and an andon board rendered to textures ([12](docs/features/12_video_wall.md)). Continuous integration builds and tests on Linux, Windows and macOS ([13](docs/features/13_ci.md)).

## Requirements

| Tool | Version | Needed for |
|---|---|---|
| C compiler | C11 (Clang, GCC or MSVC) | building |
| CMake | 3.20 or newer | building |
| Git and internet access | first configure only | CMake downloads GLFW 3.4 if it is not installed |
| OpenGL | 3.3 core or newer | running |
| Blender | 4.2 or newer (tested with 5.2.2) | only to regenerate the 3D assets |
| ffmpeg | any recent build with libx264 | only for `--record` |

Everything else is vendored in `third_party/` at pinned versions: GLAD 2 (generated for GL 3.3 core), cgltf 1.15, stb_image, stb_image_write and stb_truetype. The DejaVu fonts are in `assets/fonts/`.

On Linux install the OpenGL and X11 development packages first, for example on Ubuntu:

```bash
sudo apt install build-essential cmake git libgl1-mesa-dev xorg-dev
```

## Build

```bash
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
```

```bash
cmake --build build -j8
```

On Windows with Visual Studio use `cmake --build build --config Release`.

**macOS troubleshooting.** If linking fails with `tapi error: malformed file ... unknown architecture`, the default SDK is newer than the installed linker. Point CMake at the SDK that matches the Command Line Tools and configure again:

```bash
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release -DCMAKE_OSX_SYSROOT=/Library/Developer/CommandLineTools/SDKs/MacOSX.sdk
```

## Run

```bash
./build/factory
```

The program finds its `shaders/`, `assets/fonts/` and `blender/exports/` folders next to the executable, in the current directory or in the source tree it was built from. Use `--root DIR` to point elsewhere.

| Option | Effect |
|---|---|
| `--screen N` | start on screen N (1 to 6) |
| `--size 1600x940` | window size in points |
| `--root DIR` | asset root (default search: executable folder, current folder, source tree) |
| `--screenshots` | visit every screen and feature view, save 19 PNGs to `screenshots/`, then exit |
| `--record FILE.mp4` | render the cinematic tour to a video (`--record-seconds N`, default 63) |
| `--selftest SECONDS` | run the line headless with the real exported layout and report |
| `--bench` | render five fixed views with vsync off and print frame rate and GPU time per pass |
| `--frames N` | exit after N frames (smoke test) |

### Controls

| Input | Action |
|---|---|
| Left drag | rotate the camera (orbit) |
| Shift + left drag, right drag | pan |
| Scroll | zoom |
| W A S D | move the camera target |
| 1 to 6 | Overview, Robot Lab, Production, Dashboard, Cinematic, Algorithms |
| Space | start / pause production |
| R | reset the line |
| E | emergency stop (press again to release) |
| T | top-down view |
| O | toggle orthographic / perspective projection |
| G | debug overlay (obstacles, robot link boxes, trajectories, AGV roadmap, reservations and scanner fields) |
| L, F | station labels, flow arrows |
| Click a station | select it and show its state (ray-AABB picking) |
| F12 | save a screenshot |
| Esc | leave the cinematic, or exit |

Every on-screen button does what it says: production controls, sliders for conveyor speed, robot speed, release interval, defect rate and machining time, joint sliders, IK targets, gripper open/close and rendering toggles. The advanced features add no keys; their controls are on screen:

| Where | Controls |
|---|---|
| 1 Overview, summary panel | toggles Station labels, Flow arrows, Roof, Debug boxes, Heat map; the PEOPLE ON THE FLOOR panel below it; click the AGV Fleet label for the fleet panel |
| 2 Robot Lab | safety block (FULL SPEED, SAFE SPEED 30 percent, PROTECTIVE STOP), nearest person, light curtain state; 1.5 m and 3.0 m rings on the floor |
| 3 Production, station list | AGV Fleet, AS/RS High-Bay Store, Robotic Welding Cell and Finishing Line open their own panels |
| 4 Dashboard, tabs | OEE AND MAINTENANCE (SINCE RESET / LAST 10 MIN), ENERGY (Energy-saving mode, Heat map), ORDERS (FIFO / EDD / SPT, batch orders of the variant on the line) |
| 6 Algorithms, Depth/Light page | debug views Shaded, Normals, Depth, Albedo, AO only; toggles for SSAO, normal maps, bloom, floor reflections and light shafts; Time of day and Day length sliders, Play/Pause, Cascades debug view |

## Test

```bash
ctest --test-dir build --output-on-failure
```

Seventeen suites, no window or GPU needed:

| Suite | Covers |
|---|---|
| matrix, bezier, collision, kinematics | matrices and transformations, Bezier curves, collision and Cohen-Sutherland clipping, forward and inverse kinematics |
| production | state transitions, the 12-step gripping sequence, a full 900-second production run, determinism, emergency stop and reset |
| agv, workers, asrs, welding, overhead | roadmap A*, fillets, reservations and a 3-hour no-overlap run; gait, walkway paths and robot speed scaling; crane profiles and cycle times; seam IK, sparks and the cell cycle; power-and-free spacing and conservation |
| oee, energy, orders | OEE arithmetic, trend fit, RUL and thermal model; energy integration, demand and heat map; dispatch rules, order accounting and the tool change |
| ssao, tangents, daylight, videowall | SSAO kernel and noise; tangent frames; solar position, light keys and cascade fitting; video-wall schedule, andon states and mimic map |

At the last run they made 1,456,178 checks, all passing. 1,453,990 of them are in the welding suite, which checks every live spark and every simulation step of its long runs.

The self-test runs the whole plant (line, AS/RS, AGVs, workers, welding cell, overhead conveyor, maintenance and orders) against the layout read from the exported models. It fails on any robot collision or IK failure, a broken weld cycle, or a part or frame that is not accounted for:

```bash
./build/factory --selftest 900
```

## Continuous integration

`.github/workflows/ci.yml` runs four jobs on every push and pull request to `main`; a newer push cancels the running workflow.

| Job | Runner | What it does |
|---|---|---|
| Linux | ubuntu-24.04, GCC | build, ctest, then under Xvfb with Mesa llvmpipe (`LIBGL_ALWAYS_SOFTWARE=1`): `glxinfo -B`, `factory --selftest 300`, `factory --frames 120` |
| Windows | windows-latest, MSVC x64 | build Release, `ctest -C Release`; the GL application is built but not run |
| macOS | macos-latest, AppleClang | build, ctest |
| Core only | ubuntu-24.04, GCC | `-DFACTORY_BUILD_APP=OFF`: `factory_core` and the tests, no GLFW |

The development machine is a Mac, so Linux and Windows results come only from CI. Portability rules for new code are in [docs/features/13_ci.md](docs/features/13_ci.md).

## Regenerate the 3D assets (optional)

The exported models are committed, so Blender is not needed to build or run. To rebuild them:

```bash
blender -b --factory-startup --python blender/factory_generator.py
```

This writes `blender/factory_scene.blend`, the four GLB files and `manifest.json` in `blender/exports/`, the textures in `assets/textures/` and `assets/materials/materials.json`. All station positions come from `blender/layout.py`; the C program reads them back from marker empties, so the two never disagree.

## Deploy

```bash
cmake --install build --prefix dist
```

`dist/` then contains the `factory` executable with its shaders, fonts and models and can be copied to another machine with the same operating system.

## Project structure

```
Automated_Industrial_Factory/
  CMakeLists.txt         build: core library, tests, application, install rules
  .github/workflows/ci.yml  CI: Linux (GCC, Mesa llvmpipe), Windows (MSVC), macOS, core only
  blender/               procedural modelling (Blender Python)
    factory_generator.py   entry point: building, storage, safety, markers, export
    robot_generator.py     six-axis robot, box gripper and welding torch
    machine_generator.py   CNC with tool magazine, assembly, inspection, sorter, packaging, palletiser
    conveyor_generator.py  belt, roller and curved conveyors
    agv_generator.py, worker_generator.py, asrs_generator.py, welding_generator.py,
    overhead_generator.py, andon_generator.py, daylight_generator.py
                           models and markers of the advanced features
    layout.py              floor plan (single source of truth for positions)
    materials.py, common.py
    factory_scene.blend    generated Blender project
    exports/               factory.glb, machines.glb, robot.glb, products.glb, manifest.json
  include/, src/         C sources (see docs/architecture.md)
  shaders/               GLSL 330 core shaders
  assets/                fonts, generated textures, material list
  tests/                 unit and integration tests (17 suites)
  docs/                  report, algorithms, architecture, layout, viva questions, demo video
    features/            detailed notes per feature: 01_agv.md to 13_ci.md
  screenshots/           captured by --screenshots
  third_party/           GLAD, cgltf, stb (with licences)
```

## Notes on the specification

- The assignment's suggested `lighting.vert/frag` shaders are not separate files: lighting lives in `factory.vert/frag` (Blinn-Phong, cascaded shadows, point lights, normal mapping, ambient occlusion). Extra shaders cover the shadow pass, the SSAO passes, the post-processing chain (bloom, floor reflections, tone-mapping composite), light shafts, welding sparks, the heat map, overlay lines, sky, the inspection light sheet and the interface.
- GLB models live in `blender/exports/` only (not duplicated in `assets/models/`).
- Normal mapping is implemented with tangent-space maps (see [docs/features/10_normal_bloom_reflections.md](docs/features/10_normal_bloom_reflections.md)).

## Licences

Project code: written for this academic project. Third-party code keeps its own licence: GLFW (zlib), GLAD-generated loader (public domain / MIT for the generator output), cgltf (MIT), stb libraries (MIT or public domain), DejaVu fonts (Bitstream Vera licence, see `assets/fonts/LICENSE-DejaVu.txt`).
