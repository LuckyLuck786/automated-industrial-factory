# System Architecture

## Overview

The project has two halves joined by a file format:

```
 Blender (Python)                          C / OpenGL application
 ----------------                          ----------------------
 layout.py  --------------------------.
 common.py, materials.py              |    factory_scene.c   reads markers, joint offsets,
 conveyor_generator.py                |         |            jaw boxes, obstacles
 robot_generator.py                   v         v
 machine_generator.py  ---> blender/exports/*.glb ---> model_loader.c (cgltf + our TRS matrices,
 factory_generator.py       (glTF 2.0 binary)          GPU upload, static batching)
                                                        |
                                    FactoryLayout <-----'
                                         |
                                         v
                                   simulation.c  (fixed 120 Hz step, no OpenGL)
                                    |   robot.c, gripper.c, kinematics.c,
                                    |   conveyor.c, production.c, collision.c
                                    v
                            scene_apply()  writes joint angles, door / spindle /
                                    |      pusher / gantry offsets, belt UVs,
                                    v      roller angles into node matrices
                             renderer.c  shadow pass, sky, opaque, glass, effects, lines
                                    |
                                    v
                             ui.c + application.c, screens.c, dashboard.c
```

The simulation core (`factory_core` library) does not include any OpenGL header. The unit tests link only this library, so every algorithm and the full production line can be tested without a window or GPU.

## Modules

| Area | Files | Responsibility |
|---|---|---|
| Linear algebra | `matrix.c/h` | `Vec3`, `Mat4` (column-major), multiply, inverse, normal matrix, look-at, perspective, orthographic |
| Transformations | `transformations.c/h` | translation, rotation about X / Y / Z / any axis, scaling, quaternion to matrix, TRS, composites, rotation about a pivot |
| Curves | `bezier.c/h` | Bernstein and de Casteljau evaluation, tangent, arc-length table, easing |
| Kinematics | `kinematics.c/h` | joint matrices A_i, forward kinematics, geometric Jacobian, damped least squares IK, Gaussian elimination |
| Collision | `collision.c/h` | AABB, OBB (separating axis theorem), Arvo AABB transform, ray-AABB slab test |
| Clipping | `clipping.c/h` | Cohen-Sutherland line clipping |
| Gripper | `gripper.c/h` | jaw positions, open / close motion, OBB contact detection |
| Robot | `robot.c/h` | 12-step pick-and-place sequencer, cylindrical swing trajectories, IK tracking, link collision checks |
| Conveyors | `conveyor.c/h` | straight and Bezier paths, arc-length placement, gates |
| Production | `production.c/h` | product record, stage names, legal transition table |
| Simulation | `simulation.c/h` | stations, scheduling, queueing, alarms, events, counters, commands |
| Model loading | `model_loader.c/h` | cgltf parsing, stb_image textures, node hierarchy, extras flags, static batching |
| Scene binding | `factory_scene.c/h` | layout from markers, node animation from simulation state, product instances, zones |
| Rendering | `renderer.c/h`, `lighting.c/h` | shaders, shadow map, draw passes, overlay lines, light selection |
| Camera | `camera.c/h` | orbit and free cameras, Bezier camera flights, picking rays, projection of labels |
| Input | `input.c/h` | GLFW callbacks, edge-triggered keys and buttons |
| Interface | `ui.c/h` | immediate-mode widgets, stb_truetype font atlas, SCADA palette |
| Screens | `application.c`, `screens.c`, `dashboard.c` | main loop, overview, robot lab, production, dashboard, cinematic, algorithms |

## The frame

`application.c: frame()` runs once per displayed frame:

1. **Keys**: screen switching, start / pause, reset, emergency stop, camera keys.
2. **Fixed-step simulation**: wall time multiplied by the speed setting (1x, 2x, 4x) is added to an accumulator; `sim_step(SIM_DT)` runs while at least `SIM_DT = 1/120 s` is available (capped at 64 steps per frame). The simulation is therefore identical whatever the frame rate.
3. **Scene binding**: `scene_apply()` copies joint angles and machine positions into node local matrices and recomputes all world matrices parent-first.
4. **Interface build**: the active screen creates its panels. Widgets register their rectangles, so a click on a panel never reaches the camera. The dashboard sets the 3D viewport to its live-view panel.
5. **Camera**: mouse orbit, pan and zoom when the pointer is not over a panel; camera flights advance.
6. **3D rendering**: the shadow map first, then the window is cleared and the factory is drawn into the viewport (see below), then the interface on top. Nothing may switch framebuffers between the clear and the interface: that would split the window's render pass and make the GPU store and reload its multisampled buffers.

## Render passes

| Pass | Shader | State |
|---|---|---|
| Shadow | `shadow.vert/frag` | 4096 x 4096 16-bit depth texture, orthographic light camera fitted to the hall, polygon offset, culling off; static casters drawn once into a cache that is copied in each frame, then the moving casters |
| Sky | `sky.vert/frag` | full-screen triangle, depth test off |
| Opaque | `factory.vert/frag` | depth test `GL_LESS`, depth write on, back-face culling for single-sided materials; opaque materials use a variant with no `discard`, alpha-tested ones the `ALPHA_TEST` variant |
| Transparent | `factory.vert/frag` (`ALPHA_TEST` variant) | blending, depth write off: glass, skylights, inspection covers |
| Effects | `inspection.vert/frag` | additive blending: the inspection light sheet |
| Lines | `lines.vert/frag` | depth-tested lines, then always-on-top lines (joint frames, OBBs, paths) |
| Interface | `ui.vert/frag` | orthographic projection in framebuffer pixels, alpha blending |

**Static batching.** At load time every mesh node that never moves is transformed into world space on the CPU and merged with others that share a material, shadow flag and roof flag. The 640-node factory draws in 52 calls. Nodes flagged `dynamic` in Blender, and all their descendants, are drawn individually with their live matrices.

**Cutaway.** Walls and the roof are single-sided quads that face into the building. From outside they are back-facing and culled, so the overview camera sees inside. Roof structure (trusses, lamps, deck) is skipped when the eye is above 9 m.

## Blender to C contract

The Blender scripts communicate with the C program only through the GLB files:

| Convention | Meaning |
|---|---|
| `Path_C1_Start`, `Path_C1_End`, ... `Path_CV_P0..P3` | conveyor paths (empties) |
| `Spot_CNC_Fixture`, `Spot_ASM_Fixture`, `Spot_Cap_Feeder`, `Spot_Inspect`, `Spot_Sorter`, `Spot_Reject_Chute`, `Spot_Reject_Bin`, `Spot_Package`, `Spot_Pallet` | work positions |
| `Label_*` | station label anchors |
| `Lamp_00..23` | point light positions |
| `RobotNN_J1_Turret` ... `RobotNN_J6_Flange` | joint nodes; local translation = joint offset; rest rotation must be identity |
| `RobotNN_GripperLeft/Right`, `RobotNN_TCP` | jaw nodes and tool centre point |
| `CNC01_Door`, `CNC01_SpindleHead`, `CNC01_Spindle`, `Inspection01_ScanLight`, `Sorter01_Pusher`, `Packaging01_Sealer`, `Palletizer01_Bridge/Carriage/Head/TCP` | animated machine parts |
| `*_StatusLamp` | beacons coloured by machine state |
| `Product_Raw`, `Product_Machined`, `Product_Cap`, `Product_Box`, `Product_DefectMark` | product templates |
| extras `dynamic` | node moves at run time (not batched) |
| extras `obstacle` | node's AABB is a robot collision obstacle |
| extras `scroll` | belt; value = UV tile length for scrolling |
| extras `roller` | roller; value = radius for spin rate |
| extras `travel` | stroke length (CNC door lift) |
| extras `roof`, `noshadow` | cutaway layer, excluded from the shadow pass |

The robot's joint axes and limits are a design decision of the C robot model (`robot_set_structure`); the offsets, gripper geometry, link collision boxes and product sizes are measured from the model. The loader fails with a message that names the missing node if the contract is broken.

## Coordinate systems

- Blender: right-handed, +Z up, metres. The exporter converts to glTF's +Y up: (x, y, z) becomes (x, z, -y).
- OpenGL world: +X east, +Y up, +Z south.
- Matrices: column-major, column vectors, `p' = M p`; composites read right to left.
- Robot joint frames: at q = 0 the arm points along the base's local +X; the gripper approach axis is the tool's +X and the jaws slide along the tool's +Z.

## Determinism

The simulation uses only the fixed step and a seeded xorshift32 generator. Two runs with the same seed produce identical products, positions and joint angles (`test_determinism`). Rendering never feeds back into the simulation.
