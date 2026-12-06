# CLAUDE.md

Project notes for Claude Code. Read `README.md` for the user-facing guide and `docs/architecture.md` for the module map.

## Build

This Mac (Apple M2, macOS SDK 27.0 newer than the linker): always pass the Command Line Tools SDK, or linking fails with `tapi error: malformed file ... unknown architecture`.

```bash
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release -DCMAKE_OSX_SYSROOT=/Library/Developer/CommandLineTools/SDKs/MacOSX.sdk
```

```bash
cmake --build build -j8
```

- First configure downloads GLFW 3.4 (FetchContent, pinned commit) if no system GLFW is found. In a fresh clone, `-DFETCHCONTENT_SOURCE_DIR_GLFW=<main checkout>/build/_deps/glfw-src` reuses the downloaded source.
- `-DFACTORY_BUILD_APP=OFF` builds only `factory_core` and the tests (no GLFW, no GPU).
- Build must stay warning-free (`FACTORY_WARNINGS` in `CMakeLists.txt`).
- CI (`.github/workflows/ci.yml`): Linux GCC with a Mesa llvmpipe `--selftest 300` and `--frames 120`, Windows MSVC, macOS, core only. New tests go in the `foreach(test_name ...)` list so every job runs them. Portability rules: `docs/features/13_ci.md`.

## Test

```bash
ctest --test-dir build --output-on-failure
```

```bash
./build/factory --selftest 900
```

- 17 suites in `tests/`: matrix, bezier, collision (includes clipping), kinematics, production, ssao, workers, tangents, asrs, energy (includes heat map), welding (includes particles), agv, oee (includes maintenance), overhead, videowall, orders, daylight. 1,456,178 checks at last run, 1,453,990 of them in welding (per-spark and per-step checks).
- `test_production.c` uses its own fixture layout in GL coordinates (`test_orders.c` repeats it). `--selftest` runs the whole plant against the layout read from the real GLBs (64 obstacles). Run both after touching `simulation.c`, `robot.c`, `kinematics.c`, any feature core module or anything in `blender/`.
- Last known good `--selftest 900` (exact output, macOS arm64):

```
[selftest] 900 s simulated: released 35, completed 21, rejected 4, in process 10, pallets 1, rate 1.50/min
[selftest] AS/RS: 52 cycles (16 dual), avg 13.6 s, stock 58, requests 35, bins out 34
[selftest] AGV: pallets delivered 1, raw bins 20 (AS/RS taken 20, expired 14), 466 m driven, battery 85/21/79 %
[selftest] Overhead: fed 11, loaded 11, coated 8, unloaded 7, shipped 6, in system 5, carriers loaded 4 of 23
[selftest] Robot01: 61 cycles, collision ticks 0, IK alarm ticks 0
[selftest] Robot02: 85 cycles, collision ticks 0, IK alarm ticks 0
[selftest] Robot03 (welding): 11 frames welded, 11 delivered, 71 seams, arc 608 s, wire 79.0 m, collision ticks 0, seam IK max 0.500 mm, move IK max 0.500 mm
[selftest] OEE line 46.7% (A 99.1% P 56.1% Q 84.0%), work orders 1, services 1, breakdowns 0
[selftest] Orders (FIFO): done 6, open 6 (late 1), on time 67%, lead 551 s, CNC tool changes 10, cap purges 10, setup 10.0%
[selftest] PASS
```

- A change in these numbers means the simulation changed; say so. Rendering-only features must leave them identical. Other compilers can differ slightly (FMA contraction, libm), so tests assert ranges and conservation, not these exact counts.

## Run

```bash
./build/factory
```

| Option | Use |
|---|---|
| `--screen N` | start on screen 1 to 6 |
| `--screenshots` | capture 19 views (all screens plus feature views) to `screenshots/`, then exit (use to check UI changes visually) |
| `--frames N` | exit after N frames (smoke test) |
| `--bench` | frame rate and GPU ms per pass for 5 fixed views, vsync off |
| `--size WxH` | window size in points |
| `--record FILE.mp4 --record-seconds N` | render the cinematic tour via ffmpeg |
| `--root DIR` | asset root; default search: exe dir, `.`, then the source tree |

## Performance

- Measure before optimising: `./build/factory --bench`. Single runs vary 10-20% on this Mac; compare A/B over 3 alternating runs and use medians.
- Last known good, all 13 features (M2, 2880x1552, 4x MSAA): mean frame 25.1 ms (39.8 fps), GPU 26.9 ms, 574-740 draws and about 800k triangles per frame. Before instancing and culling (docs/features/14_render_batching.md): 38.2 ms (26.2 fps), 2,340-2,600 draws. Before the 13 features: 13.4 ms (74 fps), about 900 draws.
- Effect costs measured by switching them off: SSAO about 10 ms before batching; light shafts, bloom and floor reflections together about 5.5 ms. All default on; toggles on the Algorithms Depth/Light page.
- The frame is now GPU-bound by scene shading at 4x MSAA in the HDR target. Apple's tile-based GPU shades the scene when the HDR pass ends, so the bench "blend" column includes most scene fragment work.
- Keep the shadow pass (`renderer_draw_shadows`) before the window clear and nothing switching framebuffers until the UI is drawn; a split render pass costs about 2 ms.
- MSAA 4x costs about 4 ms per frame; it stays on for edge quality.

## Regenerate 3D assets

```bash
blender -b --factory-startup --python blender/factory_generator.py
```

Writes `blender/exports/*.glb`, `manifest.json`, `blender/factory_scene.blend`, `assets/textures/`, `assets/materials/materials.json`. Then rerun `--selftest 900` and `--screenshots`.

## Entry points

- `src/main.c`: command-line options, asset root search.
- `src/application.c`: main loop, fixed-step accumulator, screens, screenshots, recording, self-test.
- `src/simulation.c`: stations, scheduling, alarms, commands (`sim_step`, `sim_command`); cross-feature wiring in `sim_reset` and `sim_step`.
- `src/factory_scene.c`: `scene_load` (required nodes), `scene_build_layout` (markers to `FactoryLayout`), `scene_apply` (simulation state to node matrices).
- `src/renderer.c`: shadow cascades, SSAO prepass, HDR scene (`renderer_draw`), composite (`renderer_composite`); `src/post.c`: resolve, SSR, bloom, tone mapping.
- `blender/factory_generator.py`: Blender entry point; `blender/layout.py` holds every position.
- `docs/features/NN_*.md`: one note per advanced feature (algorithms, contracts, measured results, limitations). Update the note with the code.

## Conventions

- `factory_core` (matrix, transformations, bezier, kinematics, collision, clipping, gripper, robot, conveyor, production, simulation, orders, videowall_layout, energy, heatmap, agv, oee, maintenance, ssao_kernel, workers, tangents, asrs, welding, particles, overhead, daylight) must not include any OpenGL or GLFW header. Tests link only this library. Each feature keeps its GL side in the app (`*_scene.c`, `ui_*.c`, `video_wall.c`, `heatmap_render.c`, `ssao.c`, `post.c`, `shafts.c`).
- Graphics and robotics math is hand-written in C. Do not add a math library. cgltf, stb and GLAD stay in `third_party/` at their pinned versions.
- Matrices are column-major (`m[c*4 + r]`), column vectors, uploaded with `transpose = GL_FALSE`. Node transform is T R S.
- Coordinates: Blender (x, y, z) becomes GL (x, z, -y). GL world is +X east, +Y up, +Z south.
- Positions have one source of truth: `blender/layout.py`. The C side reads marker empties (`Path_*`, `Spot_*`, `Label_*`, `Lamp_*`, `AGVLane_*`, `Skylight_*`). Never hard-code a station position in C.
- Blender-to-C contract: glTF extras flags `dynamic`, `obstacle`, `scroll`, `roller`, `travel`, `roof`, `noshadow`, and the node names listed in `docs/architecture.md`. Renaming a node in Blender breaks `scene_load`, which fails loudly and names the missing node.
- Robot joint nodes must have identity rest rotation; their local translation is the joint offset. Joint axes and limits live in `robot_set_structure` (`src/robot.c`).
- Simulation is deterministic: fixed `SIM_DT = 1/120`, seeded xorshift32, no wall-clock or render state feeding back. Keep `test_determinism` passing.
- Errors fail loudly (message plus non-zero exit); no silent fallbacks.
- UI follows the global UI standards: SCADA palette in `src/ui.c`, borders not shadows, no coloured left stripe, no hover effects, DejaVu fonts only.
- Render order in `frame()` (`src/application.c`): `renderer_draw_shadows` (cascade 1 with its static cache and the roof occluder map, then cascade 0), `renderer_draw_ssao` (prepass, SSAO, blur), `video_wall_update` (render-to-texture), `heatmap_render_update` (texture upload), `renderer_draw` (HDR scene target, then resolve, SSR and bloom), window clear, `renderer_composite`, UI. Nothing may switch framebuffers between the window clear and the end of the UI; new off-screen work goes before the clear.
- Texture units: 0 base colour, 1 emissive (also the video-wall and andon override), 2 shadow cascade 1, 3 heat-map grid, 4 roof occluder map (light shafts), 5 normal map, 6 cascade 0, 7 SSAO result, 8 3D dust-noise texture (light shafts). The SSAO and post passes bind units 0 to 2 for their own programs.
- Screenshot plan (`update_capture` in `src/application.c`): `zone_station` >= 0 selects a station; special codes -1 none, -2 Robot Lab demo move, -3 AS/RS, -4 Energy page with heat map, -5 welding close view, -6 Orders page, -7 sunset at 18:30, -8 video wall or andon camera (`algo` holds the `VwTarget`), -9 OEE page, -10 finishing line. Use -11 for the next one.
- Limits: `SIM_MAX_OBSTACLES` 128 (64 used); overflow stops start-up with a message. `SCENE_MAX_ZONES` 24 (16 used); overflow prints a message and drops the zone.
- A new `MachineState` needs a case in every state switch: `state_color` (`application.c`), `dashboard.c`, `ui_asrs.c`, the lamp colour in `factory_scene.c`, the downtime reason in `oee.c`, `andon_state` in `videowall_layout.c`, and a name in `MACHINE_NAMES` (`simulation.c`).
- External energy loads (AGV chargers, welding cell, overhead conveyor) are fed every step in `feed_external_loads()` in `src/simulation.c`; `sim_reset` wipes them.
- Cross-feature contracts are wired only in `sim_reset` / `sim_step`: welding frames to the overhead conveyor, AS/RS bins to the AGVs, worker footprints to the AGV scanners, AGV positions to the heat map, maintenance orders to the technician. See `docs/architecture.md`.

## Docs to keep in sync

When behaviour or numbers change, update `README.md`, `docs/project_report.md`, `docs/architecture.md`, `docs/factory_layout.md`, `docs/algorithms.md`, `docs/viva_questions.md` and the feature note in `docs/features/` (test counts, selftest lines, draw-call counts, IK parameters, defaults).

## Known gaps

- Developed and run on macOS (Apple M2). Linux and Windows are covered only by CI.
- No separate `lighting.vert/frag` (lighting is in `factory.frag`). GLBs only in `blender/exports/`.
- Per-feature limitations are listed in each `docs/features/` note and in the report.

## Git

Own repository, remote `origin` = github.com/LuckyLuck786/automated-industrial-factory (private), branch `main`. It is nested inside the git repository rooted at the home folder; always run git from this folder. Commits are authored by LuckyLuck786 with no Claude attribution, conventional commit style. Never commit or push unless asked.
