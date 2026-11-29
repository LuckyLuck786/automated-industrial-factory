# Feature 10: Normal mapping, HDR bloom and floor reflections

## What it does

- **Normal mapping.** Six procedural tangent-space normal maps add surface detail without geometry: concrete floor (grain, hairline cracks, saw-cut joints), epoxy orange peel, brushed steel and aluminium, diamond tread plate (on `M_GalvanisedSteel`: chute floor, cable tray, shelf decks), rubber nub pads (`M_RubberBlack`: gripper pads, wheels, hoses) and corrugated cardboard.
- **HDR rendering.** The 3D view renders off-screen into a 4x multisampled `R11F_G11F_B10F` colour + 24-bit depth target the size of the viewport. `factory.frag` and `sky.frag` write linear HDR. ACES tone mapping and gamma moved into the final composite. Fog stays in the scene shader.
- **Bloom.** Emissive lamps, beacons, SCADA screens, the scan bar and ring light get a soft glow.
- **Floor reflections.** Screen-space reflections on the floor plane only (y = 0), at half resolution, with a small Fresnel-weighted blend. The result reads as polished epoxy, not a mirror.

## Frame order

```
renderer_draw_shadows      shadow map (off-screen)
renderer_draw              post_begin_scene: bind MSAA HDR target, clear
                           sky, opaque, transparent, inspection beam, depth-tested lines
                           post_end_scene: blit-resolve colour (+ depth if reflections on),
                           SSR (1/2 res), bloom prefilter (1/2) + 4 downsamples + 4 upsamples
glClear(window)
renderer_composite         full-screen triangle into the viewport: scene + SSR + bloom,
                           ACES, gamma; then the always-on-top lines
ui_end                     interface
```

All off-screen work happens before the window clear. Nothing switches framebuffers between the clear and the end of the UI. The window is single-sampled (`GLFW_SAMPLES 0`). Scene edges keep 4x MSAA because the scene target is multisampled.

## Algorithms

**Tangent frames** (`src/tangents.c`, factory_core). For each triangle with edges e1 = p1 - p0, e2 = p2 - p0 and UV deltas (du1, dv1), (du2, dv2):

    det = du1 dv2 - du2 dv1
    T = (e1 dv2 - e2 dv1) / det        (dP/du)
    B = (e2 du1 - e1 du2) / det        (dP/dv)

T and B are summed into the triangle's vertices. Larger triangles weigh more. Per vertex, Gram-Schmidt gives t = normalize(T - n (n.T)). The handedness is w = sign((n x t).B). The shader rebuilds b = w (n x t). glTF v runs down the image, but the maps store +Y = up (OpenGL convention), so the loader computes tangents in (u, -v). Static batching transforms tangents by the 3x3 model matrix and flips w when det < 0. The vertex shader does the same for animated nodes.

**Normal map shading** (`factory.frag`): t is re-orthogonalised per pixel, then m = 2 tex - 1, m.xy *= strength (glTF `normalTexture.scale`), and n' = normalize(t m.x + b m.y + n m.z). Normal maps are uploaded linear (`GL_RGBA8`), not sRGB. The loader fails if an image is used as both a normal map and a colour texture.

**Height to normal** (`blender/common.py: normal_map`): central differences with wrap-around, n = normalize(-k dh/du, -k dh/dv, 1), with a named gain k per map. The material uses a Normal Map node with a named strength, which the glTF exporter writes as `normalTexture` + `scale`.

**Soft-knee bright pass:** b = max(r, g, b), s = clamp(b - T + K, 0, 2K)^2 / 4K, c' = c max(s, b - T) / b, with T = 1.4 and K = 0.7. The first downsample also applies a Karis average (each 2x2 group weighted by 1 / (1 + luma)) against fireflies.

**13-tap downsample:** five overlapping 2x2 boxes (inner 0.5, four corners 0.125). **Tent upsample:** a 3x3 (1 2 1) filter, added with `GL_ONE, GL_ONE` onto the next larger level. Five levels: 1/2 to 1/32. Composite: hdr += bloom x 0.045.

**SSR** (`post_ssr.frag`):

1. Reconstruct the view position from depth with P^-1. Keep the pixel when |y_world| < 3 cm and the reconstructed face normal (cross of screen derivatives) is vertical.
2. Compute r = reflect(v, n_floor). Clip the ray end in front of the near plane.
3. Project both ends. March 28 steps linearly in screen space with per-pixel jitter. z stays perspective-correct by interpolating z/w and 1/w, which also works for the orthographic camera.
4. A hit is the first sample behind the depth buffer by less than 0.6 m. Refine it with 5 binary-search steps.
5. Weight = min(0.55 F, 0.30) x edge fade x (1 - t^2), with Schlick F = F0 + (1 - F0)(1 - cos theta)^5 and F0 = 0.04. The sky is not reflected.

The composite blurs the half-resolution result with 5 taps, radius = floor roughness (0.35) x 4 texels.

**Sky colour.** The gradient is authored as display colour. `sky.frag` outputs inverse_ACES(c^2.2), the closed-form root of y (c x^2 + d x + e) = a x^2 + b x, so the sky looks as before.

## Files

New: `include/post.h`, `src/post.c`, `include/tangents.h`, `src/tangents.c`, `tests/test_tangents.c`, `shaders/post_fullscreen.vert`, `post_bloom_down.frag`, `post_bloom_up.frag`, `post_ssr.frag`, `post_composite.frag`.

Hooks: `renderer.h/.c` (PostFX in Renderer, three RenderSettings toggles, normal-map uniforms on texture unit 5, renderer_draw into the HDR target, new `renderer_composite`), `model_loader.h/.c` (tangent attribute 3, `Material.normal_texture/normal_scale`, linear upload), `factory.vert/.frag`, `sky.frag`, `inspection.frag` (pow of a negative base produced NaN in the float target), `application.c` (call order, `GLFW_SAMPLES 0`), `screens.c` (three toggles), `CMakeLists.txt`, `blender/common.py`, `blender/materials.py`.

## Controls

Algorithms > Depth/Light: "Normal maps (tangent space, TBN)", "Bloom (HDR, 5-level chain)", "Floor reflections (SSR, half res)". All default on. The Normals / Depth / Albedo debug views bypass tone mapping, bloom and SSR.

## How to verify

```
ctest --test-dir build --output-on-failure     # test_tangents: 40 checks
./build/factory --selftest 900                 # unchanged: 43 / 26 / 6, 1 pallet, PASS
./build/factory --screenshots
```

Toggle the three effects on the Depth/Light page and compare. The Normals debug view shows the perturbed normals (cracks in the concrete, tread plate, brushed metal).

## Measured results

- Tests: 6 suites, all pass (tangents 40 checks). Selftest 900 s: released 43, completed 26, rejected 6, 1 pallet, 0 collisions, 0 IK alarms.
- On/off screenshots at the same simulation time: no NaN pixels. Edges stay antialiased. UI text, lines and charts are unchanged. Overall tone matches the pre-feature build.
- GPU cost was not benchmarked (shared GPU; the lead measures). Design cost: one blit resolve, one half-res SSR pass (floor pixels only march), five bloom levels at 1/2 to 1/32 resolution, and one full-screen composite. There is no extra full-resolution scene pass. The `--bench` "blend" column now includes resolve, SSR and bloom. The composite is not separately timed.

## Limitations

- Linear-space MSAA resolve: very bright emissive edges resolve before tone mapping, so they look slightly harder than a tone-mapped resolve would.
- SSR uses one constant floor roughness (no G-buffer), and only objects on screen are reflected.
- The tread plate uses the existing galvanised material, so beams and racks in that material also get the pattern. Dedicated walkway geometry would need a generator change.
- `R11F_G11F_B10F` has 5 to 6 mantissa bits; no visible banding was seen in the sky.
- The window still has a depth buffer that nothing uses. `GLFW_DEPTH_BITS 0` would save one store per frame once no other feature depends on it.

## Viva questions

1. **Why store the handedness w in the tangent?** UVs can be mirrored, so dP/dv may point along -(n x t). With w = sign((n x t).B), the shader rebuilds b = w (n x t) without storing a third vector.
2. **Why are normal maps uploaded as linear textures?** They store vector components, not colours. An sRGB decode would bend the vectors and tilt every normal.
3. **Why tone map after bloom rather than in the scene shader?** Bloom needs the real HDR energy above 1.0 to find bright sources. After tone mapping everything is clamped to [0, 1], and lamps could not be told apart from white paint.
4. **How does the SSR march stay correct in perspective?** View-space z is not linear in screen space, but z/w and 1/w are. So both are interpolated linearly along the screen-space segment, and z = (z/w) / (1/w).
