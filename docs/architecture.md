# System Architecture

## Overview

The project has two halves joined by a file format:

```
 Blender (Python)                          C / OpenGL application
 ----------------                          ----------------------
 layout.py  --------------------------.
 common.py, materials.py              |    factory_scene.c   reads markers, joint offsets,
 conveyor_generator.py                |         |            jaw boxes, obstacles, roadmap,
 robot_generator.py                   v         v            walkways, slots, seams, loop
 machine_generator.py  ---> blender/exports/*.glb ---> model_loader.c (cgltf + our TRS matrices,
 agv_, worker_, asrs_,      (glTF 2.0 binary)          tangents, GPU upload, static batching)
 welding_, overhead_,                                   |
 andon_, daylight_generator.py      FactoryLayout <-----'
 factory_generator.py                    |
                                         v
                                   simulation.c  (fixed 120 Hz step, no OpenGL)
                                    |   robot.c, gripper.c, kinematics.c, conveyor.c,
                                    |   production.c, collision.c, orders.c, agv.c,
                                    |   workers.c, asrs.c, welding.c, particles.c,
                                    |   overhead.c, oee.c, maintenance.c, energy.c, heatmap.c
                                    v
                            scene_apply()  writes joint angles, machine offsets, belt UVs,
                                    |      roller angles, AGV, worker, crane, carrier poses
                                    v      into node matrices
                             renderer.c  shadow cascades, SSAO, HDR scene, post, composite
                                    |
                                    v
                             ui.c + application.c, screens.c, dashboard.c, ui_*.c
```

The simulation core (`factory_core` library) does not include any OpenGL header. The unit tests link only this library, so every algorithm and the full plant can be tested without a window or GPU. Each feature follows the same split: its logic is a `factory_core` module, its node binding, drawing and panel live in the application.

## Modules

| Area | Files | Library | Responsibility |
|---|---|---|---|
| Linear algebra | `matrix.c/h` | core | `Vec3`, `Mat4` (column-major), multiply, inverse, normal matrix, look-at, perspective, orthographic |
| Transformations | `transformations.c/h` | core | translation, rotation about X / Y / Z / any axis, scaling, quaternion to matrix, TRS, composites, rotation about a pivot |
| Curves | `bezier.c/h` | core | Bernstein and de Casteljau evaluation, tangent, arc-length table, easing |
| Kinematics | `kinematics.c/h` | core | joint matrices A_i, forward kinematics, geometric Jacobian, damped least squares IK, Gaussian elimination |
| Collision | `collision.c/h` | core | AABB, OBB (separating axis theorem), Arvo AABB transform, ray-AABB slab test |
| Clipping | `clipping.c/h` | core | Cohen-Sutherland line clipping |
| Gripper | `gripper.c/h` | core | jaw positions, open / close motion, OBB contact detection |
| Robot | `robot.c/h` | core | 12-step pick-and-place sequencer, cylindrical swing trajectories, IK tracking, link collision checks |
| Conveyors | `conveyor.c/h` | core | straight and Bezier paths, arc-length placement, gates |
| Production | `production.c/h` | core | product record, stage names, legal transition table |
| Simulation | `simulation.c/h` | core | stations, scheduling, queueing, alarms, events, counters, commands, cross-feature wiring |
| Orders | `orders.c/h` | core | variants, order generator, FIFO / EDD / SPT dispatch, batching, tool change and cap purge, Gantt log, KPIs |
| AGV fleet | `agv.c/h`, `floor_body.h` | core | roadmap checks, A*, Bezier fillets, reservations, differential-drive motion, safety scanner, battery, missions |
| Workers | `workers.c/h` | core | joint table, gait, walkway graph, Dijkstra routes, schedules, speed and separation monitoring, light curtains |
| AS/RS | `asrs.c/h` | core | trapezoidal axis profiles, crane sequencer, slot table, P&D lanes, replenishment |
| Welding | `welding.c/h`, `particles.c/h` | core | cell state machine, Robot03 weave and torch pose, beads, shuttle, stand; spark integrator |
| Overhead conveyor | `overhead.c/h` | core | Bezier loop, drop-section height profile, power-and-free accumulation, stations, rack |
| OEE and maintenance | `oee.c/h`, `maintenance.c/h` | core | OEE bookkeeping and downtime reasons; asset wear, sensors, trend fit, RUL, work orders |
| Energy and heat map | `energy.c/h`, `heatmap.c/h` | core | power models, integration, demand, standby; floor presence grid with decay |
| Rendering maths | `ssao_kernel.c/h`, `tangents.c/h`, `daylight.c/h`, `videowall_layout.c/h` | core | SSAO kernel and noise; tangent frames; solar model, light keys, clock, cascade fitting; video-wall schedule, andon states, mimic map |
| Model loading | `model_loader.c/h` | app | cgltf parsing, stb_image textures, node hierarchy, extras flags, tangents, static batching |
| Scene binding | `factory_scene.c/h`, `agv_scene.c/h`, `workers_scene.c/h` | app | layout from markers, node animation from simulation state, product instances, zones |
| Rendering | `renderer.c/h`, `lighting.c/h` | app | shaders, shadow cascades, roof occluder map, draw passes, overlay lines, light selection |
| Post-processing | `ssao.c/h`, `post.c/h`, `shafts.c/h`, `heatmap_render.c/h`, `video_wall.c/h` | app | SSAO targets and passes; HDR target, resolve, SSR, bloom, composite; daylight to lights and light shafts; heat-map overlay; render-to-texture screens |
| Camera | `camera.c/h` | app | orbit and free cameras, Bezier camera flights, picking rays, projection of labels |
| Input | `input.c/h` | app | GLFW callbacks, edge-triggered keys and buttons |
| Interface | `ui.c/h` | app | immediate-mode widgets, stb_truetype font atlas, SCADA palette, flipped projection for textures |
| Feature panels | `ui_agv.c`, `ui_workers.c`, `ui_asrs.c`, `ui_welding.c`, `ui_overhead.c`, `ui_oee.c`, `ui_energy.c`, `ui_orders.c` | app | node binding and posing for AS/RS, welding and overhead; panels and dashboard pages |
| Screens | `application.c`, `screens.c`, `dashboard.c` | app | main loop, overview, robot lab, production, dashboard, cinematic, algorithms |

## The frame

`application.c: frame()` runs once per displayed frame:

1. **Keys**: screen switching, start / pause, reset, emergency stop, camera keys.
2. **Fixed-step simulation**: wall time multiplied by the speed setting (1x, 2x, 4x) is added to an accumulator; `sim_step(SIM_DT)` runs while at least `SIM_DT = 1/120 s` is available (capped at 64 steps per frame). The simulation is therefore identical whatever the frame rate.
3. **Scene binding**: `scene_apply()` copies joint angles, machine positions and feature poses into node local matrices and recomputes all world matrices parent-first.
4. **Interface build**: the active screen creates its panels. Widgets register their rectangles, so a click on a panel never reaches the camera. The dashboard sets the 3D viewport to its live-view panel.
5. **Camera**: mouse orbit, pan and zoom when the pointer is not over a panel; camera flights advance.
6. **Per-frame visuals**: welding sparks and the arc light (`ui_welding_frame`), the daylight clock and `shafts_apply_daylight` (sun, sky, lamps), `renderer_begin` (point-light selection, cascade 0 fit), then products, beads, beams and overlay lines are submitted.
7. **Off-screen passes**, all before the window is cleared:
   - `renderer_draw_shadows`: cascade 1 (whole hall, static cache plus moving casters; the roof occluder map is redrawn with the cache), then cascade 0. Skipped when the sun is below the horizon.
   - `renderer_draw_ssao`: half-resolution normal and depth prepass, SSAO, blur.
   - `video_wall_update`: the video wall and andon textures, at most 8 times per second.
   - `heatmap_render_update`: heat-map grid upload, at most 4 times per second.
   - `renderer_draw`: sky, opaque, transparent, light shafts, beams, sparks, heat map and depth-tested lines into the multisampled HDR target, then the post passes (MSAA resolve, floor reflections, bloom).
8. **Window**: bind framebuffer 0, clear, `renderer_composite` (tone-mapped scene plus SSR and bloom into the 3D viewport, then the always-on-top lines), then the interface.

Nothing may switch framebuffers between the window clear and the end of the interface: that would split the window's render pass and make the GPU store and reload its buffers. New off-screen work goes before the clear.

## Render passes

| Pass | Shader | State |
|---|---|---|
| Shadow cascade 1 | `shadow.vert/frag` | 4096 x 4096 16-bit depth texture, orthographic light camera fitted to the hall, polygon offset, culling off; static casters drawn once into a cache that is copied in each frame, then the moving casters |
| Roof occluder map | `shadow.vert/frag` | 2048 x 2048, roof trusses and purlins only, cascade 1's light camera, redrawn with the static cache; sampled only by the light shafts |
| Shadow cascade 0 | `shadow.vert/frag` | 2048 x 2048, sphere around the view-frustum slice 0.1 to 8 m, snapped to whole texels, casters culled per node; perspective camera only |
| SSAO | `ssao_prepass.vert/frag`, `ssao_fullscreen.vert`, `ssao.frag`, `ssao_blur.frag` | half resolution: view normal (RGB10_A2) and linear depth (R32F), 16-sample occlusion (R8), 4 x 4 depth-aware blur |
| Screens | `ui.vert/frag` | second UI context into sRGB textures (1920 x 728 wall, 1024 x 384 andon), mipmaps rebuilt after each refresh |
| Sky | `sky.vert/frag` | full-screen triangle, depth test off; day, sunset and night gradients, stars |
| Opaque | `factory.vert/frag` | depth test `GL_LESS`, depth write on, back-face culling for single-sided materials; opaque materials use a variant with no `discard`, alpha-tested ones the `ALPHA_TEST` variant |
| Transparent | `factory.vert/frag` (`ALPHA_TEST` variant) | blending, depth write off, ambient occlusion off: glass, skylights, inspection covers, strip curtains |
| Light shafts | `shafts.vert/frag` | additive, depth test on, depth write off; 14-step ray march through two sheared boxes |
| Effects | `inspection.vert/frag`, `particles.vert/frag` | additive blending: the inspection light sheet, welding sparks as velocity-aligned streaks |
| Heat map | `heatmap.vert/frag` | one alpha-blended, depth-tested quad 3 cm above the floor, R32F grid sampled bilinearly |
| Lines | `lines.vert/frag` | depth-tested lines in the HDR target; always-on-top lines (joint frames, OBBs, paths) after the composite |
| Post | `post_fullscreen.vert`, `post_ssr.frag`, `post_bloom_down.frag`, `post_bloom_up.frag` | blit resolve of the 4x MSAA `R11F_G11F_B10F` target; SSR at half resolution; bloom prefilter and four downsamples, four additive upsamples (levels 1/2 to 1/32) |
| Composite | `post_composite.frag` | scene + SSR + bloom, ACES tone mapping and gamma, into the window viewport |
| Interface | `ui.vert/frag` | orthographic projection in framebuffer pixels, alpha blending |

**Static batching.** At load time every mesh node that never moves is transformed into world space on the CPU and merged with others that share a material, shadow flag and roof flag. In the current models 488 of the 927 nodes of `factory.glb` merge into 68 draws (load log of `--selftest`). Nodes flagged `dynamic` in Blender, and all their descendants, are drawn individually with their live matrices. Cascade 0 cannot use the batches (they span the hall), so it draws its casters per node.

**Cutaway.** Walls and the roof are single-sided quads that face into the building. From outside they are back-facing and culled, so the overview camera sees inside. Roof structure (trusses, lamps, deck) is skipped when the eye is above 9 m.

## Texture units

| Unit | Program | Texture |
|---|---|---|
| 0 | factory | base colour |
| 1 | factory | emissive map, or the live video-wall / andon texture (`emissive_texture_override`) |
| 2 | factory, shafts | shadow cascade 1 (hardware depth compare) |
| 3 | heat map | R32F presence grid |
| 4 | shafts | roof occluder map |
| 5 | factory | tangent-space normal map (linear, not sRGB) |
| 6 | factory | cascade 0 |
| 8 | shafts | 3D dust-noise texture of the light shafts |
| 7 | factory | blurred SSAO result |

The SSAO, blur and post programs bind units 0 to 2 for their own inputs.

## Blender to C contract

The Blender scripts communicate with the C program only through the GLB files:

| Convention | Meaning |
|---|---|
| `Path_C1_Start`, `Path_C1_End`, ... `Path_CV_P0..P3` | conveyor paths (empties) |
| `Spot_CNC_Fixture`, `Spot_ASM_Fixture`, `Spot_Cap_Feeder`, `Spot_Inspect`, `Spot_Sorter`, `Spot_Reject_Chute`, `Spot_Reject_Bin`, `Spot_Package`, `Spot_Pallet` | work positions |
| `Label_*` | station label anchors |
| `Lamp_00..23` | point light positions |
| `RobotNN_J1_Turret` ... `RobotNN_J6_Flange` | joint nodes; local translation = joint offset; rest rotation must be identity (Robot01 to Robot03) |
| `RobotNN_GripperLeft/Right`, `RobotNN_TCP`, `Robot03_Torch` | jaw nodes, tool centre point, welding torch |
| `CNC01_Door`, `CNC01_SpindleHead`, `CNC01_Spindle`, `CNC01_ToolMagazine`, `Inspection01_ScanLight`, `Sorter01_Pusher`, `Packaging01_Sealer`, `Palletizer01_Bridge/Carriage/Head/TCP` | animated machine parts |
| `*_StatusLamp` | beacons coloured by machine state |
| `Product_Raw`, `Product_Machined`, `Product_Cap`, `Product_Box`, `Product_DefectMark`, `Weld_Frame`, `Weld_Bead` | product templates |
| `Spot_AGV_<node>` (22), `AGVLane_<a>_<b>` (42), `Spot_AGV_FGBuffer1/2`; `AGVnn_Body/Deck/Light/Battery`, `AGV_Pallet_0..5`, `AGV_Bin_0..3` | AGV roadmap nodes, directed lanes, buffer slots; vehicles and carried loads |
| `Spot_Worker_*`, `Spot_Worker_Curtain<k>_A/B`; `WorkerNN_<Part>` (20 parts each), `LightCurtainNN_Beams` | walkway nodes and light-curtain ends; worker joints and curtain beams |
| `Spot_ASRS_*` (slot seats, home, P&D, inbound lane); `ASRS_Crane_Mast` > `_Carriage` > `_ForkMid` > `_ForkTop` > `_Load`, `ASRS_Bin_<S/N><bay>_L<level>` (84), `ASRS_Pool_0..3` | AS/RS markers; crane hierarchy and bins |
| `Spot_Weld_Turntable`, `Spot_Weld_Fixture0/1`, `Spot_Weld_Stand`; `Weld_Turntable`, `Weld_Clamp_00..03`, `Weld_Clamp_10..13`, `Weld_Shuttle`, `Weld_ShuttleFork`, `Weld_Screen`, `Weld_Fixture0/1` | welding cell markers and moving parts; seam ends `Weld_Frame_Seam<j>_A/B` in the frame template |
| `Path_OH_S<k>_P<j>` (8 segments), `Spot_OH_*` (drop sections, booth, coat stop); `Overhead_Carrier_NN`, `Overhead_Carrier_NN_Frame` (23), `Overhead_LoadFrame`, `Overhead_UnloadFrame`, `Overhead_RackFrame_0..5`, `Overhead_BoothFan_0..1` | overhead loop and stations; carriers, frames, rack, fans |
| `Spot_CNC_ToolPocket` | tool-change pocket of the CNC magazine |
| `Skylight_00`, `Skylight_01`; materials `M_LampEmissive`, `M_SkylightGlass` | skylight strips for the light shafts; materials driven by the daylight model |
| `ControlRoom_VideoWallScreen`, `Andon_ScreenSouth`, `Andon_ScreenNorth` | render-to-texture screens |
| glTF `normalTexture` + `scale` | tangent-space normal map and strength |
| extras `dynamic` | node moves at run time (not batched) |
| extras `obstacle` | node's AABB is a robot collision obstacle (64 in the current models, at most `SIM_MAX_OBSTACLES` = 128) |
| extras `scroll` | belt; value = UV tile length for scrolling |
| extras `roller` | roller; value = radius for spin rate |
| extras `travel` | stroke length (CNC door lift) |
| extras `roof`, `noshadow` | cutaway layer, excluded from the shadow pass |

The robot's joint axes and limits are a design decision of the C robot model (`robot_set_structure`); the offsets, gripper geometry, link collision boxes and product sizes are measured from the model. The loader fails with a message that names the missing node if the contract is broken. Feature layouts are also checked at load: AGV lanes against obstacles, walkway edges against obstacle footprints, the AS/RS slot count and the overhead carrier count; a failure stops start-up and names the lane, edge or count.

## Cross-feature contracts

All wiring between features happens in `sim_reset` and `sim_step` (`src/simulation.c`):

| From | To | Contract |
|---|---|---|
| Spawner | AS/RS | each raw release calls `asrs_request_retrieval` |
| AS/RS | AGV | `agv_set_raw_source(..., asrs_bin_ready())`; every bin an AGV lifts is removed with `asrs_take_bin` |
| Palletiser | AGV | a full pallet calls `agv_pallet_full`; the pallet counts as shipped when the AGV lifts it |
| Workers | AGV | `workers_floor_bodies` feeds the AGV safety scanners (`agv_set_external_bodies`) |
| Workers | Robots | `update_robots` multiplies each robot's time step by `workers_speed_scale` |
| Welding | Overhead conveyor | `sim_reset` sets `welding_set_external_pickup(true)` and `overhead.auto_feed = false`; when `welding_frame_ready` and `overhead_load_station_free`, `welding_take_frame` then `overhead_load_frame` |
| Maintenance | Technician | every new work order calls `workers_dispatch_technician` for the asset's station; orders still start and complete automatically (`auto_dispatch`) |
| Orders | CNC, cap feeder, OEE | variant sets machining time and defect rate; tool change and purge put the stations in `MACHINE_SETUP`, booked as downtime "Setup" |
| AGV, welding, overhead | Energy | `feed_external_loads` sets AGV chargers (1500 W each while charging), the welding cell and the overhead conveyor every step |
| AGV | Heat map | AGV positions are added with `heatmap_add_presence`; products, robot tool points and workers come from `heatmap_sample_simulation` |

## Coordinate systems

- Blender: right-handed, +Z up, metres. The exporter converts to glTF's +Y up: (x, y, z) becomes (x, z, -y).
- OpenGL world: +X east, +Y up, +Z south.
- Matrices: column-major, column vectors, `p' = M p`; composites read right to left.
- Robot joint frames: at q = 0 the arm points along the base's local +X; the gripper approach axis is the tool's +X and the jaws slide along the tool's +Z.

## Determinism

The simulation uses only the fixed step and seeded xorshift32 generators: the shared simulation stream (defects, sensor noise), a second stream for customer orders (seed XOR 0x9E3779B9, so every dispatch rule sees the same orders) and local streams for sparks and the SSAO kernel. Two runs with the same seed produce identical products, positions and joint angles (`test_determinism` and the per-feature determinism tests). Rendering and the daylight clock never feed back into the simulation.

Feature details: [docs/features/](features/).
