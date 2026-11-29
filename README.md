# Automated Industrial Factory

**Design and development of an automated industrial factory using 3D computer graphics, OpenGL and matrix transformation algorithms.**
An interactive robotic manufacturing, inspection, sorting and packaging simulation.

A standalone C11 / OpenGL 3.3 application that simulates a complete production line: raw material storage, a six-axis robot tending a CNC machine, a second robot assembling parts, camera inspection, sorting with a reject chute, carton packaging and a palletising gantry. The factory is modelled procedurally in Blender with Python and exported as glTF (GLB). Every graphics and robotics algorithm the project relies on (matrices, transformations, hierarchical modelling, Bezier curves, forward and inverse kinematics, collision detection, clipping, projection) is implemented by hand in C.

![Factory overview](screenshots/01_factory_overview.png)

| Robot laboratory | Control dashboard |
|---|---|
| ![Robot laboratory](screenshots/02_robot_laboratory.png) | ![Dashboard](screenshots/05_dashboard.png) |

A 63-second production-cycle video rendered by the program itself is in [docs/media/production_cycle_demo.mp4](docs/media/production_cycle_demo.mp4).

## What is in the simulation

- **Factory**: a 52 m x 34 m hall with walls, roof trusses, skylights, 24 high-bay lamps, steel columns, pallet racking, forklifts, a glazed control room, a maintenance area, pipes, cable trays, electrical cabinets, floor markings, safety fencing and signage.
- **Two six-axis robots** (J1 base, J2 shoulder, J3 elbow, J4/J5/J6 wrist) with a **two-jaw parallel box gripper**: aluminium housing, guide rails, two sliding jaws with rubber pads. Jaws stop when their oriented bounding boxes touch the part.
- **Production line**: belt conveyors C1 to C3, a 90-degree roller curve (a cubic Bezier), the powered roller conveyor C4, a CNC machining centre with a lift door and plunging spindle, an assembly fixture with a cap feeder, an inspection tunnel with a moving scan light, a pneumatic sorter and reject bin, a packaging machine that erects and seals cartons, and a cartesian palletising gantry.
- **Simulation engine**: deterministic fixed time step (120 Hz), product state machine (RAW_MATERIAL, PICKING, MACHINING, ASSEMBLY, INSPECTION, SORTING, PACKAGING, COMPLETED, REJECTED), three product categories, seeded defects, conveyor queueing with gates, alarms, event log, throughput statistics, start, pause, resume, reset and a latched emergency stop.
- **Six screens**: factory overview, robot laboratory (live joint angles, matrices, manual jog with IK), production stations, SCADA dashboard, cinematic tour and an algorithm demonstration mode.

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
| `--screenshots` | visit every screen, save PNGs to `screenshots/`, then exit |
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
| G | debug overlay (obstacles, robot link boxes, trajectories) |
| L, F | station labels, flow arrows |
| Click a station | select it and show its state (ray-AABB picking) |
| F12 | save a screenshot |
| Esc | leave the cinematic, or exit |

Every on-screen button does what it says: production controls, sliders for conveyor speed, robot speed, release interval, defect rate and machining time, joint sliders, IK targets, gripper open/close and rendering toggles.

## Test

```bash
ctest --test-dir build --output-on-failure
```

Five suites (no window or GPU needed): matrices and transformations, Bezier curves, collision and Cohen-Sutherland clipping, forward and inverse kinematics, and production (state transitions, the 12-step gripping sequence, a full 900-second production run, determinism, emergency stop and reset).

The self-test runs the simulation against the layout read from the exported models and fails on any robot collision or IK failure:

```bash
./build/factory --selftest 900
```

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
  blender/               procedural modelling (Blender Python)
    factory_generator.py   entry point: building, storage, safety, markers, export
    robot_generator.py     six-axis robot and box gripper
    machine_generator.py   CNC, assembly, inspection, sorter, packaging, palletiser
    conveyor_generator.py  belt, roller and curved conveyors
    layout.py              floor plan (single source of truth for positions)
    materials.py, common.py
    factory_scene.blend    generated Blender project
    exports/               factory.glb, machines.glb, robot.glb, products.glb, manifest.json
  include/, src/         C sources (see docs/architecture.md)
  shaders/               GLSL 330 core shaders
  assets/                fonts, generated textures, material list
  tests/                 unit and integration tests
  docs/                  report, algorithms, architecture, layout, viva questions, demo video
  screenshots/           captured by --screenshots
  third_party/           GLAD, cgltf, stb (with licences)
```

## Notes on the specification

- The assignment's suggested `lighting.vert/frag` shaders are not separate files: lighting lives in `factory.vert/frag` (Blinn-Phong, shadows, point lights). Extra shaders cover the shadow pass, overlay lines, sky, the inspection light sheet and the interface.
- GLB models live in `blender/exports/` only (not duplicated in `assets/models/`).
- Normal mapping is not implemented; see the limitations section of the report.

## Licences

Project code: written for this academic project. Third-party code keeps its own licence: GLFW (zlib), GLAD-generated loader (public domain / MIT for the generator output), cgltf (MIT), stb libraries (MIT or public domain), DejaVu fonts (Bitstream Vera licence, see `assets/fonts/LICENSE-DejaVu.txt`).
