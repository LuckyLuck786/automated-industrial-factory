# Feature 09: Screen-space ambient occlusion (SSAO)

## What it does

Darkens the ambient light in creases and contact areas: where machines meet the floor, under
conveyors and racks, around the robot bases. The occlusion is computed per frame from the depth and
normals of the visible scene, at half the resolution of the 3D viewport. Default on.

## Passes

All three passes run after the shadow pass and before the window framebuffer is cleared, so the
window's multisampled render pass is not split.

1. **Prepass** (half resolution, own FBO): view-space normal (RGB10_A2, `n * 0.5 + 0.5`) and linear
   depth `d = -z_view` in metres (R32F, cleared to `SSAO_SKY_DEPTH = 1e5`), with a 24-bit depth
   buffer. It is the renderer's ordinary colour pass run with two extra shader variants
   (`FACTORY_SSAO_PREPASS`, `FACTORY_SSAO_PREPASS_ALPHA_TEST`) that use the same uniform names as
   `factory.vert/frag`. So it covers exactly what the main pass draws as opaque or alpha-tested:
   static batches, animated nodes, product instances, the roof cut-away. Fences discard like the
   main alpha-test shader. Blended glass is excluded.
2. **SSAO** (full-screen triangle, R8 output). For pixel p with normal n:
   - view position from linear depth: `x = (ndc_x w - P30) / P00`, `y = (ndc_y w - P31) / P11`,
     `z = -d`, with `w = d` (perspective) or `w = 1` (orthographic);
   - tangent from the 4x4 noise vector r by Gram-Schmidt: `t = normalize(r - n (r.n))`,
     `b = n x t`, `TBN = [t b n]`;
   - for each of the 16 kernel offsets k_i: `s = p + TBN k_i R` (R = 0.5 m), project
     `uv_s = (P s).xy / (P s).w * 0.5 + 0.5`, read the scene depth `d_s` there;
   - occluded if `d_s <= -s.z - bias` (bias 0.03 m); range check
     `w_i = smoothstep(0, 1, R / |d - d_s|)` fades occluders far behind or in front;
   - `ao = (1 - sum(occluded_i w_i) / 16)^1.4`. Samples off screen count as unoccluded.
3. **Blur**: 4x4 box over offsets -2..1 (exactly one noise tile, so the rotation pattern cancels),
   each neighbour weighted `max(0, 1 - |d_q - d_c| / (0.05 |d_c|))`, so AO does not bleed across
   silhouettes.

Main pass (`factory.frag`): `ao = texture(u_ao_tex, (gl_FragCoord.xy - vp_xy) / vp_wh)`, linear
filtering upsamples the half-resolution result. Applied to the hemisphere ambient and the ambient
environment specular (`* ao`) and to point-lamp diffuse (`* mix(1, ao, 0.5)`,
`AO_POINT_DIFFUSE_FRACTION`). Sun diffuse and all direct specular are not darkened. The blended
pass sets `u_ssao = 0` (the AO texture holds the surface behind the glass).

## Kernel and noise (pure C, `factory_core`)

`ssao_kernel_generate`: directions by rejection sampling in `[-1,1]^2 x [0,1]` kept inside the unit
ball (uniform over the hemisphere) and at least `SSAO_KERNEL_MIN_COS = 0.15` above the tangent plane,
normalised, multiplied by a random length in [0,1) and by
`s(i) = lerp(0.1, 1, (i / 16)^2)`, so most samples lie near the shaded point.
`ssao_noise_generate`: 16 unit vectors `(cos a, sin a, 0)` in the tangent plane. Both use a local
xorshift32 with fixed seeds (`SSAO_KERNEL_SEED`, `SSAO_NOISE_SEED`) and fail loudly on bad input.

## Files

- `include/ssao_kernel.h`, `src/ssao_kernel.c`: kernel and noise (no OpenGL).
- `include/ssao.h`, `src/ssao.c`: targets (resized when the viewport size changes), SSAO and blur.
- `shaders/ssao_prepass.vert/.frag`, `shaders/ssao_fullscreen.vert`, `shaders/ssao.frag`,
  `shaders/ssao_blur.frag`.
- `tests/test_ssao.c`.
- Hooks: `renderer.h` (`RenderSettings.ssao`, `Renderer.ssao`, two `FactoryVariant`s,
  `RENDER_PASS_SSAO`, `RENDER_AO_TEXTURE_UNIT 7`, three uniform locations, `renderer_draw_ssao`),
  `renderer.c` (`renderer_init`, `renderer_shutdown`, `cache_uniforms`, `use_factory_program`,
  `renderer_draw_ssao`, one line in `renderer_draw`), `factory.frag`, `application.c` (call after
  `renderer_draw_shadows`, bench pass name), `screens.c` (toggle, debug view), `CMakeLists.txt`.

## Controls

Algorithms screen, Depth/Light page: toggle "Ambient occlusion (SSAO, 16 samples, half res)" below
the Ambient toggle, and the debug view button "AO only" (debug view 4; white when SSAO is off).

## How to verify

```
ctest --test-dir build --output-on-failure      # test_ssao: 126 checks
./build/factory --screenshots                   # AO is on by default
```
Then Algorithms > Depth/Light > "AO only" and toggle AO off/on.

## Measured results

- Tests: 6 suites pass; `test_ssao` 126 checks, 0 failures. Build warning-free.
- `--selftest 900`: released 43, completed 26, rejected 6, pallets 1, 0 collisions, 0 IK alarms
  (unchanged: rendering only).
- Robot lab view (2880x1552 framebuffer): draws 907 to 1395, triangles 343k to 659k (the prepass
  redraws the opaque scene at half resolution). GPU time not measured here (shared GPU); the
  `--bench` table now has an `ssao` column.
- Visual: AO-only view shows soft contact darkening under conveyors, at machine bases, robot
  pedestals and fence posts, no halos at silhouettes, no visible self-occlusion on the floor.
  In the shaded view the effect is subtle because ambient is a small share of the lighting.

## Limitations

- The prepass costs a second geometry pass (about +490 draws). A shared depth/normal G-buffer would
  avoid it but would split the window render pass.
- Half-resolution AO is upsampled bilinearly, so a one-pixel AO fringe can appear on thin edges.
- Screen-space only: occluders outside the view or hidden behind other surfaces are missed.

## Viva questions

1. **Why orient the kernel along the normal instead of using a full sphere?**
   A sphere kernel puts half its samples inside the surface, so flat walls read 50% occluded and
   need renormalising. A hemisphere around n only tests the space the surface actually sees.
2. **Why scale samples toward the centre?** Nearby geometry occludes more (it covers a larger solid
   angle), so more samples near p give contact shadows with 16 samples instead of many.
3. **What do the noise texture and the 4x4 blur do together?** The noise rotates the kernel per
   pixel in a 4x4 pattern, turning banding into high-frequency noise; a 4x4 blur averages exactly one
   tile, so every pixel sees all 16 rotations. The depth weight keeps the blur inside one surface.
4. **What is the range check for?** Without it a foreground object far in front of a background
   pixel darkens the background around its silhouette (a halo). `smoothstep(0,1,R/|d - d_s|)` fades
   occluders further than about R in depth.
