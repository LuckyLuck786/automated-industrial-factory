# Feature 12: Live control-room video wall and andon board (render-to-texture)

## What it does

The six tiles on the west wall of the control room and a new double-sided andon board hanging over
the main aisle show live data from the simulation. Both displays are drawn off screen with the
project's own immediate-mode UI into textures, which the renderer then uses as the emissive map of
the screen surfaces. The screens update at 8 Hz, keep mipmaps so they stay clean from far away, and
glow moderately so the HDR bloom pass does not wash the text out.

- **Video wall** (3 x 2 tiles, one sixth of the texture per tile):
  - line mimic diagram (top two tiles): conveyors as lines, stations as boxes coloured by state,
    every product in process as a dot in its category colour, moving along the line;
  - line KPI: rate per minute, completed, rejected, first-pass yield, pallets, OEE over the
    10-minute window (feature 6);
  - throughput chart: parts per 30 s bin over the last 10 minutes, newest bin in yellow;
  - alarms and events: active alarms in red (or "NO ACTIVE ALARMS"), then the latest events;
  - simulation clock: sim time, run state, takt time, mean lead time, and a count of stations per
    andon colour.
- **Andon board**: header with takt time, good parts and clock; one column per station (Robot 01 to
  palletiser) with the state colour (green running, amber waiting, red fault, blue stopped), the
  station's mean cycle time (amber when slower than takt) and its good count.

## Pipeline

1. `video_wall_update` runs in `frame()` after `renderer_draw_shadows` / `renderer_draw_ssao` and
   before `renderer_draw`, so it never splits the window's render pass (rule in CLAUDE.md).
2. A fixed-rate schedule decides whether to refresh (`VIDEO_WALL_UPDATE_HZ = 8`).
3. For each target: `ui_begin` on a second UI context (own vertex buffer and font atlas, baked at
   2 texels per point), draw the layout in points, bind the FBO, clear to near black, `ui_end` with
   the texture size, `glGenerateMipmap`.
4. The colour pass binds the texture on unit 1 for the three screen nodes
   (`ModelNode.emissive_texture_override`); the material's emissive factor (1.2) sets the brightness.

| Target | Texels | Points | Physical size | Texel density |
|---|---|---|---|---|
| Video wall | 1920 x 728 | 960 x 364 | 6 tiles of 1.16 x 0.66 m | 552 texels/m |
| Andon board | 1024 x 384 | 512 x 192 | 2.4 x 0.9 m | 427 texels/m |

## Algorithms

**Render-to-texture orientation.** The window UI uses `P = ortho(0, W, H, 0)` (y down). Image
textures are uploaded top row first (row 0 at t = 0) and glTF UVs have v = 0 at the top. Drawing the
UI into the FBO with `P = ortho(0, W, 0, H)` (`UI.flip_y`) maps UI point y = 0 to NDC y = -1, i.e. to
texel row 0, so the FBO texture follows the same convention as a loaded image and the screen meshes
use ordinary UVs (Blender v = 1 at the top edge, flipped to 0 by the glTF exporter).

**Colour space.** The texture is `GL_SRGB8_ALPHA8`, `GL_FRAMEBUFFER_SRGB` stays off: the UI writes its
display (sRGB) values unchanged, and sampling decodes them to linear `c_lin = ((c + 0.055)/1.055)^2.4`
like every other emissive texture, before tone mapping and bloom.

**Trilinear filtering.** `GL_LINEAR_MIPMAP_LINEAR` with mipmaps rebuilt after every refresh. The GPU
picks the level `lambda = log2(max(|d(u,v)/dx|, |d(u,v)/dy|) * size)` and blends bilinear samples of
levels floor(lambda) and floor(lambda) + 1, so text minified in the overview averages instead of
shimmering.

**Update schedule.** Period `T = 1/8 s`. First call draws and sets `next = now + T`. Later calls draw
when `now >= next`, then `next = next + T`, and if `next <= now` (after a stall) `next = now + T`.
So the cadence is steady, at most one refresh per frame, and no burst after a long frame.

**Mimic map.** Station positions come from the layout markers (`mimic_station_points`: C1 start, robot
bases, CNC and assembly fixtures, inspect, sorter, package and pallet points). An axis-aligned affine
map fits their bounding box into the panel with independent scales:
`x' = ox + (x - x_min) * (w - 2m)/(x_max - x_min)`, `y' = oy + (z - z_min) * (h - 2m)/(z_max - z_min)`
(GL z points south, so north is up). Conveyors and product positions use the same map, so the dots
move exactly along the drawn lines. A degenerate axis is centred.

**Figures.** Andon state: e-stop -> fault, not running -> stopped, otherwise working -> running,
fault -> fault, stopped -> stopped, idle or waiting -> waiting. First-pass yield
`FPY = passed / (passed + failed)`. Station cycle time `busy_time / cycles` (mean working time per
cycle). Takt time = part release interval. Throughput series: ring buffer read from `head + 1`
(oldest) to `head` (newest, still filling).

## Scene (Blender, metres)

| Node | Where |
|---|---|
| `ControlRoom_VideoWallScreen` | plane x = -25.405 facing east, six tiles centred y -14.8 / -13.55 / -12.3, z 1.55 / 2.29, each 1.16 x 0.66; in `build_control_room` (replaces the six static SCADA quads, bezels unchanged) |
| `Andon_ScreenSouth` | 2.4 x 0.9 m face at y = 2.518 facing -Y (aisle side), centre (-2.0, 2.6, 4.0) |
| `Andon_ScreenNorth` | same at y = 2.682 facing +Y (line side), mirrored UVs |
| `Andon_Board` | housing 2.56 x 0.16 x 1.06 m, spreader strut under the truss at x = -2 (z 8.5), two chains |

The screens are flagged `dynamic` (drawn per node, so the texture can be bound) and `noshadow`.
New materials at the end of `materials.py`: `M_VideoScreen` (base 0.015, roughness 0.25, white
emission x 1.2), `M_AndonHousing`. Positions: `ANDON_CENTER`, `ANDON_SCREEN`, `ANDON_TRUSS_Z` at the
end of `layout.py`.

## Files

| File | Role |
|---|---|
| `include/videowall_layout.h`, `src/videowall_layout.c` | pure logic in `factory_core`: schedule, andon state, mimic map, FPY, cycle time, throughput series |
| `include/video_wall.h`, `src/video_wall.c` | FBOs, second UI context, wall and andon layouts, node binding, screenshot cameras |
| `blender/andon_generator.py` | video-wall screen object with 0..1 UVs, andon board |
| `tests/test_videowall.c` | 6 tests, 50 checks |
| Hooks | `ui.h/ui.c` (`flip_y` field, projection), `model_loader.h` (`emissive_texture_override`), `renderer.c` (`bind_emissive_override` in the node loop of `color_pass`), `factory_scene.h/c` (three required nodes), `application.h/c` (init, update before `renderer_draw`, shutdown, screenshots 16 and 17), `factory_generator.py` (screen call in `build_control_room`, `build_andon` in `main`), `CMakeLists.txt` |

## Controls

None needed: the screens are passive. Orbit or WASD to the control room (west end, south side) or to
the aisle between the two robot cells. `--screenshots` frames both screens with fixed close cameras
(`video_wall_camera`, capture code -8).

## How to verify

```
blender -b --factory-startup --python blender/factory_generator.py
cmake --build build -j4 && ctest --test-dir build --output-on-failure
./build/factory --selftest 900
./build/factory --screenshots   # 16_control_room_video_wall.png, 17_andon_board.png
```

Start-up fails loudly if a screen node is missing (`[scene] required node 'Andon_ScreenSouth' not
found in the exported models`) or an FBO is incomplete (`[video_wall] framebuffer ... incomplete`).

## Measured results

- `test_videowall`: 50 checks, 0 failures; all 15 suites pass.
- `--selftest 900` (after merging main 39524e1): released 40, completed 26, rejected 5, pallets 1,
  PASS. The feature does not touch the simulation.
- Screenshots 16 and 17 (2880 x 1552): every text on the wall and the board is readable from 4.3 m
  and about 5 m; in the overview the screens show as small coloured panels.
- Cost by construction (not benchmarked: the GPU is shared, `--bench` is reserved for the lead):
  3 extra draw calls per frame; 8 times per second two UI draws into textures plus two mipmap
  builds. Memory: wall 1920 x 728 x 4 B x 4/3 = 7.5 MB, andon 2.1 MB, second font atlas 4 MB.

## Limitations

- No anisotropic filtering (not in GL 3.3 core), so the wall blurs at grazing angles.
- The UI lines are not antialiased inside the texture (text is, through the atlas).
- 8 Hz refresh: product dots on the mimic move in small steps.
- The mimic is schematic (independent x and z scales), not a scale drawing.
- Station cycle time is the mean working time per cycle, not the last cycle; takt time is the release
  interval.
- The screenshot capture resumes the simulation if the robot-lab capture left it paused, so the
  screens show a running line.

## Viva questions

1. **Why render the screens into a texture instead of drawing the UI in 3D directly?**
   The UI is a 2D immediate-mode system. Drawing it once into an FBO turns it into an ordinary
   emissive texture that the existing shader, depth test, fog, bloom and mipmapping handle like any
   material; the 3D view never re-runs the layout code, and the update rate (8 Hz) is independent of
   the frame rate.
2. **Why must the render-to-texture happen before the window is cleared?**
   On tile-based GPUs a framebuffer switch between the window clear and the end of the UI splits the
   window render pass: the multisampled colour and depth buffers are stored and reloaded (about 2 ms
   here). Running it next to the shadow and SSAO passes keeps a single window pass.
3. **Why does the texture need mipmaps and why rebuild them on every update?**
   Seen from the overview, one screen pixel covers many texels; sampling only level 0 aliases (text
   sparkles). Trilinear filtering reads the level whose texel size matches the pixel footprint. The
   levels are averages of level 0, so they are stale after every redraw and are regenerated with
   `glGenerateMipmap`.
4. **How is the texture made to appear the right way up on the screen?**
   The UI projection is flipped (`ortho(0, W, 0, H)`) when drawing into the FBO, so UI point y = 0 lands
   in texel row 0. That is the same convention as images uploaded top row first and glTF UVs with
   v = 0 at the top, so the screen meshes keep normal UVs; the andon's north face uses mirrored u so
   it reads left to right from behind.
