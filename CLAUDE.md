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

- First configure downloads GLFW 3.4 (FetchContent, pinned commit) if no system GLFW is found.
- `-DFACTORY_BUILD_APP=OFF` builds only `factory_core` and the tests (no GLFW, no GPU).
- Build must stay warning-free (`FACTORY_WARNINGS` in `CMakeLists.txt`).

## Test

```bash
ctest --test-dir build --output-on-failure
```

```bash
./build/factory --selftest 900
```

- Five suites in `tests/`: matrix, bezier, collision (includes clipping), kinematics, production. 527 checks at last run.
- `test_production.c` uses its own fixture layout in GL coordinates. `--selftest` runs the same line against the layout read from the real GLBs (40 obstacles). Run both after touching `simulation.c`, `robot.c`, `kinematics.c` or anything in `blender/`.
- Last known good 900 s result: spawned 43, completed 26, rejected 6, 1 pallet, 0 collisions, 0 IK alarms. A change in these numbers means the simulation changed; say so.

## Run

```bash
./build/factory
```

| Option | Use |
|---|---|
| `--screen N` | start on screen 1 to 6 |
| `--screenshots` | capture all screens to `screenshots/`, then exit (use to check UI changes visually) |
| `--frames N` | exit after N frames (smoke test) |
| `--bench` | frame rate and GPU ms per pass for 5 fixed views, vsync off |
| `--size WxH` | window size in points |
| `--record FILE.mp4 --record-seconds N` | render the cinematic tour via ffmpeg |
| `--root DIR` | asset root; default search: exe dir, `.`, then the source tree |

## Performance

- Measure before optimising: `./build/factory --bench`. Single runs vary 10-20% on this Mac; compare A/B over 3 alternating runs and use medians.
- Last known good (M2, 2880x1552, 4x MSAA): mean frame 13.4 ms (74 fps), GPU 8.4 ms, about 900 draws and 334k triangles per frame. Before optimisation: 17.7 ms, GPU 14.7 ms.
- The frame is GPU-bound: the CPU mostly waits in the Metal driver for the GPU.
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
- `src/simulation.c`: stations, scheduling, alarms, commands (`sim_step`, `sim_command`).
- `src/factory_scene.c`: `scene_load` (required nodes), `scene_build_layout` (markers to `FactoryLayout`), `scene_apply` (simulation state to node matrices).
- `blender/factory_generator.py`: Blender entry point; `blender/layout.py` holds every position.

## Conventions

- `factory_core` (matrix, transformations, bezier, kinematics, collision, clipping, gripper, robot, conveyor, production, simulation) must not include any OpenGL or GLFW header. Tests link only this library.
- Graphics and robotics math is hand-written in C. Do not add a math library. cgltf, stb and GLAD stay in `third_party/` at their pinned versions.
- Matrices are column-major (`m[c*4 + r]`), column vectors, uploaded with `transpose = GL_FALSE`. Node transform is T R S.
- Coordinates: Blender (x, y, z) becomes GL (x, z, -y). GL world is +X east, +Y up, +Z south.
- Positions have one source of truth: `blender/layout.py`. The C side reads marker empties (`Path_*`, `Spot_*`, `Label_*`, `Lamp_*`). Never hard-code a station position in C.
- Blender-to-C contract: glTF extras flags `dynamic`, `obstacle`, `scroll`, `roller`, `travel`, `roof`, `noshadow`, and the node names listed in `docs/architecture.md`. Renaming a node in Blender breaks `scene_load`, which fails loudly and names the missing node.
- Robot joint nodes must have identity rest rotation; their local translation is the joint offset. Joint axes and limits live in `robot_set_structure` (`src/robot.c`).
- Simulation is deterministic: fixed `SIM_DT = 1/120`, seeded xorshift32, no wall-clock or render state feeding back. Keep `test_determinism` passing.
- Errors fail loudly (message plus non-zero exit); no silent fallbacks.
- UI follows the global UI standards: SCADA palette in `src/ui.c`, borders not shadows, no coloured left stripe, no hover effects, DejaVu fonts only.

## Docs to keep in sync

When behaviour or numbers change, update `README.md`, `docs/project_report.md`, `docs/algorithms.md`, `docs/viva_questions.md` (test counts, draw-call counts, IK parameters, defaults).

## Known gaps

- Built and tested on macOS (Apple M2) only. Windows and Linux builds are unverified.
- No normal mapping. No separate `lighting.vert/frag` (lighting is in `factory.frag`). GLBs only in `blender/exports/`.

## Git

Own repository, remote `origin` = github.com/LuckyLuck786/automated-industrial-factory (private), branch `main`. It is nested inside the git repository rooted at the home folder; always run git from this folder. Commits are authored by LuckyLuck786 with no Claude attribution, conventional commit style. Never commit or push unless asked.
