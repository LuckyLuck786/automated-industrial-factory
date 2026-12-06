# Feature 14: render batching (instancing, frustum culling, state skipping)

## What it does

The renderer sends far fewer draw calls per frame for the same image:

- **Instanced drawing.** Animated nodes and product instances that share geometry,
  material and every per-draw override (tint, emissive colour, uv offset, emissive
  map) are drawn with one `glDrawElementsInstanced` call per group, up to 64 copies
  per call. Each copy reads its own model and normal matrix from a uniform array
  indexed by `gl_InstanceID`. All passes use this one path: opaque, alpha-tested,
  blended, the SSAO prepass, the whole-hall shadow map (cascade 1, its static cache
  and the roof occluder map) and cascade 0. A static batch or a unique part is simply
  a group of one.
- **Shared geometry.** The Blender exports contain many copies of one part as separate
  meshes with byte-identical data (113 + 23 conveyor rollers, 89 AS/RS totes, the
  limbs of four workers, three AGVs, three robots). The loader detects identical
  vertex and index data and lets those primitives share one vertex array, so they can
  be instanced.
- **View-frustum culling** for the camera passes (opaque, alpha-tested, blended, SSAO
  prepass): an animated node or product instance whose world AABB lies outside the
  camera frustum is not drawn. The cascade-1 shadow pass culls against the light's
  orthographic box; cascade 0 keeps its own tighter test (slice sphere, feature 11).
- **Redundant-state skipping.** Within a pass the renderer remembers the material
  uniforms, texture bindings, face culling, vertex array and uploaded matrices, and
  does not send a value that is already set.

The rendered image is unchanged (verified pixel by pixel, see "How to verify").

## Why

On main a13eafc (Apple M2, 2880 x 1552) the frame issued about 2,340 to 2,600 draw
calls: every animated node was drawn once per primitive in each of the opaque,
alpha-tested and blended passes, again by the SSAO prepass, again into the shadow map
and again (with every static node) into cascade 0. A CPU sample showed the frame
dominated by the GL driver inside `glDrawElements`. Most of those draws repeat the
same few meshes (rollers, totes, carriers, robot links).

## Algorithms

### Identical primitives share a vertex array (`src/model_loader.c`)

While loading, each primitive's CPU vertex array and index array are compared with
the earlier primitives of the same file (first the counts, then `memcmp`). A match
reuses the earlier vertex array object instead of uploading a copy (`Primitive.shared`,
freed once by its owner). Identical bytes draw identical pixels, and equal vertex
arrays become equal draw keys.

### Draw lists (`src/draw_list.c`, GL-free, unit-tested)

For each pass the renderer builds a list from the scene state at that moment:

1. Visit every animated node (cascade 0: every node) that is visible, has a mesh, and
   passes the pass's filters (shadow casters only in depth passes, roof cut-away in
   colour passes) and its culling test.
2. For every primitive, form the key: `(vertex array, index count, model, material,
   tint, emissive, uv offset, emissive map)`; depth passes use only the geometry part.
   The class (opaque, alpha-tested, blended) follows from the material's alpha mode and
   the tint alpha.
3. Find the group of the key in a hash table (FNV-1a over the key bytes, open
   addressing, at most half full) or create it. A blended entry joins only the group of
   the blended entry just before it, so transparent surfaces keep exactly the old
   compositing order. Opaque and alpha-tested groups are drawn in order of their first
   entry; the depth test makes their result independent of order.
4. A counting sort by group puts each group's matrices next to each other, in entry
   order, ready for one uniform upload. Normal matrices `N = (M^-1)^T` (upper 3 x 3)
   are computed once per node per list instead of once per primitive per pass.

### Instanced drawing with a uniform array (`draw_copies`, `src/renderer.c`)

macOS OpenGL 4.1 has no base-instance draw, so per-copy data cannot come from an
offset into an instance buffer without re-binding vertex attributes. Instead the
vertex shaders declare

```glsl
uniform mat4 u_model[INSTANCE_BATCH];
uniform mat3 u_normal_matrix[INSTANCE_BATCH];
mat4 model = u_model[gl_InstanceID];
```

and the renderer uploads the group's matrices with `glUniformMatrix4fv(loc, n, ...)`
and `glUniformMatrix3fv`, then calls `glDrawElementsInstanced(..., n)`, for chunks of
`n <= RENDER_INSTANCE_BATCH = 64`. The batch size is defined once in C and injected
into every vertex shader as `#define INSTANCE_BATCH 64`. One copy needs 16 + 12 uniform
components (a `mat3` occupies three vec4 slots), so the batch needs
`64 * 28 + 128 = 1920` vertex uniform components; `renderer_init` checks
`GL_MAX_VERTEX_UNIFORM_COMPONENTS` and fails loudly if the driver offers fewer
(Apple M2: 4096; OpenGL 3.3 guarantees only 1024, Mesa llvmpipe offers more).
The matrix values are the same floats the old per-draw uniforms held and the shader
arithmetic is unchanged, so every vertex lands on the same position.

### Frustum planes (`frustum_from_matrix`, `src/culling.c`)

For the view-projection matrix `M` with rows `r0..r3`, a point `p` is inside when its
clip coordinates `(x, y, z, w) = M (p, 1)` satisfy `-w <= x, y, z <= w`. Each
inequality is a plane through world space (Gribb and Hartmann):

```
left   (r3 + r0) . (p, 1) >= 0        right (r3 - r0) . (p, 1) >= 0
bottom (r3 + r1) . (p, 1) >= 0        top   (r3 - r1) . (p, 1) >= 0
near   (r3 + r2) . (p, 1) >= 0        far   (r3 - r2) . (p, 1) >= 0
```

Each plane `(a, b, c, d)` is divided by `|(a, b, c)|`, so `n . p + d` is a signed
distance in metres. The same code serves the perspective camera and the orthographic
light box.

### Frustum/AABB test (`frustum_intersects_aabb`)

The world AABB of a node is the mesh-space AABB transformed by its world matrix
(Arvo: centre `c' = M c`, half extents `h'_i = sum_j |M_ij| h_j`). For a plane with unit
normal `n` the box corner furthest along `n` has the distance

```
s = n . c + d + |n_x| h_x + |n_y| h_y + |n_z| h_z
```

If `s < -margin` (margin 1 cm) for any plane, the whole box is behind that plane and the
node is skipped. The test is conservative: a box outside the frustum near one of its
edges, but not behind a single plane, is still drawn; nothing visible is ever culled.

### Redundant-state skipping

Draws with equal looks (material plus overrides) skip all material uniforms, texture
binds and the cull-face switch; otherwise each texture unit and the cull state are
compared with the recorded value. The vertex array and the uploaded matrix range are
recorded too (all static batches share one identity upload per pass). The record is
cleared at the start of every pass, because other code changes GL state in between and
each program keeps its own uniform values.

## Files

- `include/culling.h`, `src/culling.c`: frustum planes and the box test (factory_core).
- `include/draw_list.h`, `src/draw_list.c`: draw lists, keys, grouping (factory_core).
- `tests/test_culling.c`: unit tests (plane distances, perspective and orthographic
  boxes, margin, the conservative corner case, 4000 random boxes against a brute-force
  reference; draw-list grouping, order and culling).
- `src/renderer.c`: `draw_copies`, `bind_look`, `begin_pass_state`, `build_color_list`;
  every pass draws through them. `include/renderer.h`: lists and the state record.
- `src/model_loader.c`: identical primitives share buffers.
- `shaders/factory.vert`, `shaders/shadow.vert`, `shaders/ssao_prepass.vert`: matrix
  arrays indexed by `gl_InstanceID`.

## How to verify

```bash
ctest --test-dir build --output-on-failure
./build/factory --selftest 900
./build/factory --bench
```

Image identity: `--screenshots` advances the simulation by wall-clock time, so two runs
differ wherever something moves. For the comparison both the old and the new build were
run with a temporary one-line change (fixed `dt = 1/30 s` in screenshot mode, as the video
recorder does; not committed) and the 19 screenshots compared pixel by pixel.

## Measured results

MEASUREMENTS

## Limitations

- Static batches (whole-hall merged geometry) are not culled; their boxes span the hall.
- The box test is conservative near frustum edges (see above); no occlusion culling.
- A group with different per-draw overrides splits (for example overhead frames at
  different coating progress), and parts with different materials cannot share a draw.
- Uniform arrays limit a call to 64 copies; larger groups take several calls.

## Viva questions

1. **Why a uniform array indexed by `gl_InstanceID` and not an instanced vertex
   attribute?** With `glVertexAttribDivisor` the matrices would come from a buffer, and
   each group would need its own offset into it. Without `glDrawElementsInstancedBaseInstance`
   (not in macOS OpenGL 4.1) that offset means re-pointing four attribute slots per group,
   which costs about as much as the draw we save. A uniform array needs one
   `glUniformMatrix4fv` per call and works in OpenGL 3.3 core and Mesa llvmpipe; its size
   is bounded by `GL_MAX_VERTEX_UNIFORM_COMPONENTS`, checked at start-up.
2. **Why may opaque groups be reordered but blended ones not?** With depth test `LESS`
   the nearest fragment wins whatever the order (only exactly equal depths could
   differ). Blending computes `c = a c_src + (1 - a) c_dst`, which depends on what is
   already in the buffer, so the order of transparent surfaces changes the result; the
   list therefore only merges a blended draw with the one directly before it.
3. **How are the frustum planes obtained, and why is the AABB test conservative?** Each
   clip inequality such as `x <= w` is `(r3 - r0) . (p, 1) >= 0`, a plane with
   coefficients from the rows of the view-projection matrix. The box is rejected only if
   its corner furthest along one plane normal is behind that plane; a box can be outside
   the frustum yet straddle every individual plane near a frustum edge, so it is kept.
