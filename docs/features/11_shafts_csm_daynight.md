# Feature 11: cascaded shadow maps, light shafts and a day/night cycle

## What it does

- **Cascaded shadow maps (2 cascades).** Cascade 0 is a 2048 x 2048 map fitted to the
  camera's near frustum slice (view depth 0.1 to 8 m), re-rendered every frame, snapped
  to whole texels so it does not shimmer, with only the casters that can reach that slice.
  Cascade 1 is the existing whole-hall 4096 x 4096 map with its static-caster cache.
  `factory.frag` picks the cascade by view depth, blends the two over a 1.5 m band and
  filters both with 3x3 PCF. A debug view colours the cascades.
- **Day/night cycle.** A visual clock (not the simulation clock) drives a simple solar
  model. Sun direction, sun colour and intensity, sky and ground ambient light, fog, the
  sky gradient, the skylight glass glow and the high-bay lamp intensity all follow the
  sun elevation. Sunset gives a warm low sun and an orange horizon; at night the sun and
  its shadow passes switch off, the lamps run at full power and a faint star field shows.
  Default 10:00, cycle paused.
- **Volumetric light shafts** through the two roof skylight strips: one sheared box per
  strip, extruded along the sun direction to the floor, ray-marched in the fragment
  shader against the sun shadow map, so machines, the overhead conveyor, trusses and
  purlins cut the beams. Henyey-Greenstein phase, drifting 3D value-noise dust, fade near
  the floor and with the sun. Drawn into the HDR scene target after the transparent pass
  (additive, depth test on, depth write off). Subtle by design.

## Algorithms

### Solar position (`daylight_sun_angles`, `src/daylight.c`)

Declination for day of year N (fixed: N = 105, 15 April):
`d = -23.44 deg * cos(360/365 * (N + 10))` (about 9.4 deg).
Hour angle from local solar time t: `h = 15 deg * (t - 12)`. Latitude `p = 45 deg N`.
The sun vector in local east/north/up is the equatorial direction rotated by p and h:

```
east  = -cos d sin h
north =  sin d cos p - cos d sin p cos h
up    =  sin d sin p + cos d cos p cos h   (= sin elevation)
elevation = asin(up), azimuth = atan2(east, north)  (from north, clockwise)
```

GL direction towards the sun: `(cos e sin a, sin e, -cos e cos a)` (+X east, +Z south).
The light travels along the negative of that. Results: noon 54.3 deg due south, 10:00
46 deg at azimuth 135 deg, sunset about 18:38 (18:30 is 1.4 deg).
Cos is even in h, so elevation is symmetric about noon and azimuth mirrors to 360 - a.

### Light by elevation (`daylight_evaluate`)

Every output (sun colour, ambient, fog, sky zenith and horizon, skylight glow, lamp
intensity, night factor) is a piecewise-linear function of elevation through 6 keys at
-12, -4, 0, 6, 15 and 35 deg, held outside the table, so it is continuous over the day.
The 35 deg key equals the original fixed lighting. Sun colour is zero at and below the
horizon, warm at 6 deg (0.95, 0.62, 0.36), near white from 35 deg. Lamps: 1.0 at night,
0.75 in full daylight. The sun direction comes from angles quantised to 0.5 deg; the
static shadow cache is redrawn only when the light camera changes (existing `memcmp`
test), about every 2 minutes of solar time or every 0.3 s of real time with the cycle
playing. Sun below the horizon: no sun light, no shadow passes at all.

### Cascade fitting (`daylight_slice_sphere`, `daylight_cascade_matrix`)

The slice between view depths n and f of a symmetric frustum has its corners at axial
depth z and radial distance z k, with `k^2 = tan^2(fov_x/2) + tan^2(fov_y/2)`. A centre
on the view axis at depth d is equidistant from near and far corners when
`(d - n)^2 + n^2 k^2 = (f - d)^2 + f^2 k^2`, so `d = (n + f)(1 + k^2) / 2` (clamped to f).
The sphere does not change when the camera turns, so the map size is constant.
The light view is anchored at the world origin (`look_at(-sun, 0, up)`), so its x/y grid
only moves with the sun; the sphere centre is snapped to whole texels,
`c' = floor(c / texel) * texel` with `texel = 2 r / 2048`, and the radius gets a 2-texel
margin. Depth spans the whole hall so every caster between the sun and the slice is kept.

Caster culling: a node is drawn into cascade 0 only if its light-space box meets the
sphere's disc in x/y and part of it is nearer the sun than the far side of the sphere.

Why 8 m and not 25 m: texel size is `2 r / 2048` with `r` about 0.96 of the split for the
45 deg lens on the 2.1:1 viewport. Cascade 1 covers the hall at about 11.9 mm per texel.
A 25 m split would give 23.4 mm (coarser than cascade 1), 16 m gives 15 mm (no gain), 8 m
gives 7.5 mm, 1.6 times sharper than cascade 1. The split is the named constant
`CSM_SPLIT_DISTANCE` in `src/renderer.c`.

### Cascade selection (`factory.frag`)

`w0 = clamp((split - view_depth) / band, 0, 1)` (0 outside cascade 0's map);
`shadow = mix(pcf(cascade1), pcf(cascade0), w0)`, only the needed maps are sampled.

### Light shafts (`shaders/shafts.frag`, `src/shafts.c`)

Box: affine map M of the unit cube, columns strip length, strip width, extrusion
`e3 = sun * (h / -sun.y)` to the floor, origin at the strip corner. Per pixel:

1. Ray from the eye; entry and exit by the slab method in unit-cube space (`M^-1` keeps
   the ray parameter in metres) and against the hall box.
2. 14 samples spaced quadratically, `t = t0 + (t1 - t0) u^2`, weight `2 u du (t1 - t0)`,
   jittered per pixel (interleaved gradient noise); near samples are dense, so truss and
   purlin shadows are resolved where they are large on screen.
3. Each sample: sun visibility = cascade-1 shadow map times the roof occluder map (both
   hardware-compared), times dust `0.45 + 1.1 * valueNoise(0.55 p + drift t)`, a soft edge
   across the strip width and a fade over the last 2.5 m above the floor.
4. In-scattering with the Henyey-Greenstein phase (g = 0.35), scaled by 4 pi:
   `p(cos q) = (1 - g^2) / (1 + g^2 - 2 g cos q)^1.5`, `cos q = sun . (-view ray)`.
5. `S = sigma * p * sum` with `sigma = 0.010 / m` times the sun fade (beams fade in from 6
   to 14 deg elevation); output `sun * 0.08 * (1 - exp(-S / 0.08))`, linear for thin beams,
   capped for views along a 52 m strip.

The roof is flagged `noshadow` (the sun stands for the light from all skylights), so its
trusses and purlins go into a separate 2048 map with cascade 1's light camera, redrawn
only with the static cache. Only the shafts sample it: the beams are cut without striping
the whole floor with roof shadows.

## Files

| File | Role |
|---|---|
| `include/daylight.h`, `src/daylight.c` (factory_core) | solar model, light keys, clock, cascade fitting |
| `tests/test_daylight.c` | 9 tests, 75 checks |
| `include/shafts.h`, `src/shafts.c` (app) | daylight to lights, sky and materials; shaft volumes; Depth/Light controls |
| `shaders/shafts.vert`, `shaders/shafts.frag` | shaft ray march |
| `blender/daylight_generator.py` | `Skylight_NN` markers read back from the roof deck's skylight faces |
| shared hooks | see below |

Shared-file hooks (all commented "feature 11"):
`renderer.h` (settings `light_shafts`, `RENDER_DEBUG_CASCADES`, cascade 0 and roof map
fields, `Shafts shafts`), `renderer.c` (`renderer_init`, `renderer_begin` cascade fit,
`cascade0_pass`, `roof_occluder_pass`, `renderer_draw_shadows` sun gate,
`use_factory_program` cascade uniforms, sky uniforms and `shafts_draw` in `renderer_draw`,
PostFrame tone mapping for the cascade view), `factory.vert/frag` (cascade 0 position,
view depth, selection, debug tint), `sky.frag` (rewritten: day, sunset, night, stars),
`application.h` (`DaylightClock daylight`), `application.c` (bind at start-up, clock and
`shafts_apply_daylight` before `renderer_begin`, capture code -7), `screens.c` (one call
on the Depth/Light page), `CMakeLists.txt`, `factory_generator.py` (one build call).

New required node: `Skylight_00`, `Skylight_01` (factory.glb, children of `Markers`),
centred on each strip at roof height (GL y 10, z -6 and +6, x -26..26), scaled to the
strip half-size. Missing nodes or the materials `M_LampEmissive` / `M_SkylightGlass` stop
start-up with a message. Texture units: cascade 0 on 6, roof occluder map on 4.

## Controls (Algorithms, Depth/Light page)

Time-of-day slider (0 to 24 h, solar time), Play/Pause, Day length slider (30 to 900 s,
default 240 s = one day per 4 minutes), "Light shafts" toggle, "Cascades" debug button
(cascade 0 red, blend band yellow, cascade 1 blue). The header line shows the time and
the sun's elevation and azimuth.

## How to verify

```
ctest --test-dir build --output-on-failure      # test_daylight: 75 checks
./build/factory --selftest 900                  # unchanged simulation
./build/factory --screenshots                   # 18_cinematic_sunset.png is 18:30
```

Then on the Depth/Light page: drag the time to 18:30 and 23:00, press Play, toggle
Light shafts, press Cascades.

## Measured results (M2, 2880 x 1552, other agents sharing the GPU)

- `--selftest 900` PASS (released 40, completed 26, rejected 5, 1 pallet, 0 collisions,
  0 IK alarms after merging main at 39524e1); the feature does not touch the simulation.
- Cascade 0 draw calls per frame: 0 on the overview camera (slice above the roof, culled
  by depth), 228 in the Robot Lab, 437 in the low cinematic robot shot.
- Texels: cascade 1 about 11.9 mm, cascade 0 7.5 mm (1.6 times sharper). Side-by-side crops
  of the cinematic robot shot show visibly crisper pole and conveyor-leg shadows.
- Static cache redraws: once per 0.5 deg of sun movement; none while the clock is paused.
- No frame-time numbers: the GPU was shared during development (`--bench` not run).

## Limitations

- Cascade 0 draws per node (the static batches span the hall and cannot be culled); a
  close camera among many conveyor rollers costs several hundred extra draw calls.
- The shaft march has no scene depth: it is depth-tested at the box entry, so part of a
  beam behind a machine inside the beam can glow through it.
- The sun stays the hall's key light (the roof deck does not cast sun shadows); only the
  shafts see the roof structure.
- At low sun the hall walls shade the whole interior, so sunset is shown by the sky,
  ambient light, skylight glow and lamps rather than by sun patches inside.
- Solar time only (no equation of time or longitude correction); fixed date.

## Viva questions

1. **Why does cascade 0 use a bounding sphere instead of a tight box around the frustum
   slice?** The sphere has the same size for every camera orientation, so the texel size
   never changes; snapping its centre to whole texels in a light frame anchored at the
   origin then makes the map move in texel steps only, which removes shimmering.
2. **Why is the split 8 m and not 25 m?** Texel size is 2r / 2048 with r close to the
   split. The hall-wide 4096 map already has 11.9 mm texels; a 25 m slice would be 23 mm,
   worse than cascade 1. 8 m gives 7.5 mm.
3. **How does the shader find where the view ray is inside a sheared box?** It maps the
   ray into the box's unit-cube space with the inverse affine matrix (the parameter t
   stays in metres) and intersects the three slabs: t_enter is the largest of the near
   plane hits, t_exit the smallest of the far ones; empty if t_exit <= t_enter.
4. **What does the Henyey-Greenstein phase function model, and why g = 0.35?** The angular
   distribution of light scattered by dust: g > 0 favours forward scattering, so beams
   are brightest when looking towards the sun. A smaller g keeps them visible from the
   side and from above without a white-out when looking into the sun.
