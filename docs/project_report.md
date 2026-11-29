# Design and Development of an Automated Industrial Factory using 3D Computer Graphics, OpenGL and Matrix Transformation Algorithms

### An Interactive Robotic Manufacturing, Inspection, Sorting and Packaging Simulation

Fundamentals of Computer Graphics (FCG) mini-project

---

## 1. Abstract

This project designs and implements a complete 3D simulation of an automated manufacturing plant. A 52 m x 34 m factory, modelled procedurally in Blender with Python, is exported as glTF and rendered by a standalone C11 program using OpenGL 3.3. Raw castings travel on conveyors to a six-axis robot that loads and unloads a CNC machine; a second robot assembles each part with a coloured cap; a camera station inspects the parts; a pneumatic sorter rejects defective ones; a packaging machine erects and seals cartons; and a cartesian gantry palletises the finished goods. All core computer-graphics algorithms are implemented from first principles in C: homogeneous transformation matrices, composite and hierarchical transformations, cubic Bezier curves with arc-length parameterisation, forward kinematics, damped-least-squares inverse kinematics, AABB and OBB collision detection, Cohen-Sutherland clipping, look-at and projection matrices. Rendering uses Blinn-Phong shading with shadow mapping, Z-buffer hidden-surface removal and multiple light sources. A deterministic fixed-step simulation drives the plant, and an industrial-style interface offers six screens, including a SCADA dashboard and an algorithm demonstration mode. 527 automated checks verify the algorithms and the full production cycle.

## 2. Introduction

Automated factories combine robots, conveyors and machines under a supervisory control system. Visualising them requires the same techniques taught in computer graphics: modelling objects in their own coordinate systems, placing them with matrices, animating articulated mechanisms, projecting 3D scenes onto the screen and shading them. A factory simulation is therefore a natural vehicle for demonstrating these algorithms in a realistic setting, where the transformations visibly matter: a wrong matrix order puts a robot's forearm in the wrong place, and a wrong normal matrix makes a carton look flat.

## 3. Problem statement

Build a visually convincing, technically correct 3D simulation of an automated production line in C and OpenGL, in which:

- the factory is a single, connected, detailed environment rather than isolated primitives;
- a six-axis robotic arm with a mechanical box gripper picks, carries and places real products;
- products pass through machining, assembly, inspection, sorting and packaging;
- the user can observe and control the simulation and inspect its internal state;
- the transformation, kinematics, curve, collision, clipping and projection algorithms are implemented and explained in C.

## 4. Objectives

1. Model the factory, robots and machines procedurally in Blender with Python and export them as glTF.
2. Load the models in a standalone C/OpenGL application and render them with lighting, materials, textures and shadows.
3. Implement 3D translation, rotation, scaling, composite and hierarchical transformations in C.
4. Implement forward and inverse kinematics for a six-axis robot and a 12-step gripping sequence.
5. Implement cubic Bezier curves for trajectories, the curved conveyor and camera paths.
6. Implement AABB / OBB collision detection and Cohen-Sutherland clipping.
7. Build a deterministic production simulation with a product state machine, alarms and statistics.
8. Provide interactive screens: overview, robot laboratory, production stations, dashboard, cinematic tour and algorithm demonstrations.
9. Verify the implementation with automated tests.

## 5. Existing system

Typical student graphics projects show a single rotating object or a two-link arm drawn with fixed-function OpenGL calls (`glRotatef`, `glTranslatef`) and GLUT primitives. They rarely connect the arm to a task, use library matrix stacks instead of implementing the mathematics, and do not separate simulation from rendering. Commercial digital-twin tools (for example robot offline-programming suites) are realistic but closed, and they hide the algorithms the course is about.

## 6. Proposed system

The proposed system combines the realism of a digital twin with transparent, hand-written algorithms:

- **Asset pipeline**: Blender Python scripts generate every object from code (no manual modelling), name the parts, tag them with properties and export four GLB files.
- **Core library** (`factory_core`): matrices, transformations, Bezier curves, kinematics, collision, clipping, robot control and the production simulation, with no OpenGL dependency.
- **Application**: OpenGL 3.3 core renderer, glTF loader, camera, interface and six screens.
- **Verification**: unit and integration tests plus a self-test that runs the real exported layout.

## 7. Software and hardware requirements

| Category | Requirement |
|---|---|
| Language | C11 |
| Graphics API | OpenGL 3.3 core profile, GLSL 330 |
| Libraries | GLFW 3.4, GLAD 2, cgltf 1.15, stb_image, stb_image_write, stb_truetype |
| Build | CMake 3.20+, Clang / GCC / MSVC |
| Modelling | Blender 4.2+ (tested 5.2.2) with its bundled Python and numpy |
| Optional | ffmpeg (demo video) |
| Tested hardware | Apple M2, macOS, OpenGL 4.1 (Metal back end), 2880 x 1552 framebuffer |
| Minimum | any GPU with OpenGL 3.3, 4 GB RAM |

## 8. System architecture

```
 Blender Python generators --> GLB files --> model loader --> layout + scene nodes
                                                                   |
                         simulation (fixed 120 Hz step, no OpenGL) <-'
                                   |
                         scene binding (simulation -> node matrices)
                                   |
                         renderer (shadow, sky, opaque, glass, effects, lines) --> interface
```

The core library contains matrix.c, transformations.c, bezier.c, kinematics.c, collision.c, clipping.c, gripper.c, robot.c, conveyor.c, production.c and simulation.c. The application adds model_loader.c, factory_scene.c, renderer.c, lighting.c, camera.c, input.c, ui.c, application.c, screens.c and dashboard.c. The main loop advances the simulation in fixed steps from an accumulator, writes the new state into node matrices, builds the interface, updates the camera and renders. Details are in `docs/architecture.md`.

## 9. Factory floor layout

The hall contains raw material storage with pallet racks and a forklift (north-west), the production line along y = 6 m (north), the roller curve and packaging line running south on the east side, the palletiser and finished goods store (south-east), a glazed control room (south-west) and a maintenance area (south). Both robot cells and the palletiser are fenced, with openings only where conveyors pass. Positions come from one file, `blender/layout.py`, and reach the C program as named marker objects. See `docs/factory_layout.md`.

![Factory overview](../screenshots/01_factory_overview.png)

## 10. Robotic arm design

The robot has six revolute joints: J1 base yaw, J2 shoulder, J3 elbow, J4 wrist roll, J5 wrist pitch and J6 tool roll, with a maximum reach of about 2.4 m from the base axis (working radius 1.3 to 1.6 m). Each link is a separate Blender object whose origin lies on its joint axis and whose rest rotation is identity, so its exported local transform is exactly the joint offset. Detail includes motor housings, a counterbalance cylinder, cable hoses, bolted base plate, joint caps and a status beacon.

The **box gripper** is a rectangular brushed-aluminium housing on the J6 flange with two guide rails, a central actuator and two independently modelled jaws. Each jaw is a slider block, a finger plate and a rubber contact pad, and slides along the tool's Z axis between 360 mm and fully closed. The jaws close at 0.3 m/s until their oriented bounding boxes touch the part; the grasp is then confirmed and the part becomes a child of the tool centre point.

![Robot laboratory](../screenshots/10_robot_lab_manual_ik.png)

## 11. Mathematical foundations

Points are homogeneous column vectors $(x, y, z, 1)^T$ and directions $(x, y, z, 0)^T$. Transformations are 4 x 4 matrices stored column-major. A sequence of transformations is a product $M = M_1 M_2 \cdots M_n$ applied right to left. Rotations are orthonormal ($R^T R = I$), so their inverse is their transpose; general inverses use cofactor expansion. Normals use the inverse-transpose. Orientation errors are measured as $\tfrac12 \sum_k c_k \times d_k$ over the frame axes. Linear systems are solved by Gaussian elimination with partial pivoting.

## 12. Matrix transformation algorithms

$$
T=\begin{bmatrix}1&0&0&t_x\\0&1&0&t_y\\0&0&1&t_z\\0&0&0&1\end{bmatrix},\;
R_y=\begin{bmatrix}c&0&s&0\\0&1&0&0\\-s&0&c&0\\0&0&0&1\end{bmatrix},\;
S=\operatorname{diag}(s_x,s_y,s_z,1)
$$

| Transformation | Where it appears in the factory |
|---|---|
| Translation | products on belts, CNC door lift, spindle plunge, pusher stroke, gantry axes, jaw travel |
| Rotation X / Y / Z / axis | robot joints, spindle, rollers, product heading |
| Scaling | carton erecting in the packaging machine |
| Composite T R S | every node and product pose |
| Rotation about a pivot | joint rotations about their axes; tested separately |
| Hierarchy | robot chain, gantry bridge-carriage-head, CNC head-spindle, conveyor frame-rollers |

The Algorithms screen shows these matrices live for a product on the line, the spindle and a roller.

## 13. Forward and inverse kinematics

Forward kinematics chains the joint matrices:

$$
A_i(q_i) = T(o_i)\,R(a_i, q_i), \qquad T_0^6 = \text{Base}\,A_1 A_2 A_3 A_4 A_5 A_6\,T(o_{tcp})
$$

Inverse kinematics uses the geometric Jacobian $J_i = [\,z_i \times (p_{tcp}-p_i);\; z_i\,]$ and damped least squares:

$$
\Delta q = J^T (J J^T + \lambda^2 I)^{-1} e, \qquad \lambda = 0.04
$$

with the step limited to 0.15 rad and joint limits enforced. Trajectories are generated in Cartesian space: vertical moves with a smootherstep profile, and carrying moves as swings about the base axis (retract to a 1 m safe radius, rotate, extend) with a Bezier height profile. The swing direction respects the J1 limits. IK tracks the trajectory every simulation step, warm-started, usually converging in one or two iterations with sub-millimetre error.

## 14. OpenGL rendering pipeline

1. **Loading**: cgltf parses each GLB; positions, normals and texture coordinates are read; textures are decoded by stb_image and uploaded as sRGB with mipmaps; node matrices are rebuilt with our own T R S code.
2. **Batching**: static nodes are transformed to world space and merged per material (factory: 640 nodes into 52 draws).
3. **Shadow pass**: depth from an orthographic light camera fitted to the hall into a 4096 x 4096 16-bit depth texture. The light and the static batches never move, so their depth is drawn once into a cache; each frame copies the cache and adds only the moving casters. The pass runs before the window is cleared so the window's render pass is never split.
4. **Sky**: gradient from the reconstructed view ray.
5. **Opaque pass**: vertex shader computes $P V M p$, world position, normal (inverse-transpose) and shadow coordinates; fragment shader evaluates Blinn-Phong for the key light and eight point lights (lamps out of range or behind the surface are skipped), hemispherical ambient, emissive terms, fog, ACES tone mapping and gamma. Depth testing with GL_LESS removes hidden surfaces; back-face culling removes the outer faces of walls for the cutaway. Opaque materials use a shader variant without `discard`; alpha-tested materials (mesh fences) use a second variant compiled with `ALPHA_TEST`.
6. **Transparent pass**: glass and covers, blended, depth writes off.
7. **Effects**: additive inspection light sheet.
8. **Overlays**: joint frames, OBBs, Bezier paths and flow arrows as lines.
9. **Interface**: textured quads with a font atlas baked by stb_truetype.

## 15. Blender asset generation

`blender/factory_generator.py` resets Blender, generates 13 procedural textures with numpy (concrete, hazard stripes, belt rubber, brushed metal, cardboard, wall cladding, roof deck, roller shutter, pallet wood, wire mesh, asphalt, two monitor screens), creates 53 materials and builds every object with bmesh primitives (bevelled boxes, cylinders, oriented boxes, quads and text). Repeated objects share meshes. Objects carry custom properties that become glTF extras: `dynamic`, `obstacle`, `scroll`, `roller`, `travel`, `roof`, `noshadow`. Four collections are exported to GLB (factory 640 nodes, machines 57, robots 28, products 5), and the editable `factory_scene.blend` is saved. Generation takes about four seconds.

## 16. Simulation workflow

The simulation is a set of state machines advanced every 1/120 s:

| Station | Behaviour |
|---|---|
| Raw storage | releases a part onto C1 every 20 s unless the infeed holds 4 parts |
| Conveyors | move parts by arc length; keep a 0.51 m pitch; stop at gates; hand parts to the next conveyor |
| Robot 01 | unloads a finished part to C2, otherwise loads a waiting part into the CNC |
| CNC 01 | waits for the robot to clear, closes the door, machines (spindle 8000 rpm), rolls a seeded defect, opens the door |
| Robot 02 | unloads assembled parts to C3, fits a cap from the feeder, or loads a part from C2 |
| Inspection | scans for 2.2 s, records PASS or FAIL |
| Sorter | passes good parts on; pushes failed parts down the chute into the reject bin (12 parts, then exchanged) |
| Packaging | erects a carton by scaling, seals it, releases it |
| Palletiser | gantry moves cartons onto a 3 x 3 x 2 pallet; full pallets are shipped |

Each product carries its stage, look (raw, machined, assembled, boxed), category, defect and inspection flags and a history of stages. Commands: start, pause, resume, reset, emergency stop and release. Alarms are raised for collisions, unreachable IK targets, a full reject bin, infeed backlog and pallet exchange; an event log records every significant step. Randomness comes from a seeded xorshift32 generator, so runs are reproducible.

## 17. User interface

A dark SCADA-style interface (charcoal background, steel panels, safety-yellow highlights, green / amber / red / blue state colours, DejaVu Sans) provides:

| Screen | Content |
|---|---|
| 1 Overview | orbit / isometric view, station tags with state lamps, production summary, controls, click-to-inspect |
| 2 Robot Lab | joint table and sliders, end-effector pose, gripper and collision state, IK target, jog buttons, Bezier + IK moves, matrices A1 to A6 and T0-6 |
| 3 Production | station list with camera flights, station details, product tracking and follow camera |
| 4 Dashboard | eight KPIs, machine status table, controls and live settings, live 3D view, throughput chart, alarms and events, clipped floor map |
| 5 Cinematic | nine-shot camera tour along Bezier paths with captions |
| 6 Algorithms | live pages for transforms, hierarchy, Bezier, kinematics (Jacobian, manipulability), projection, collision, clipping, depth and lighting toggles |

![Dashboard](../screenshots/05_dashboard.png)

## 18. Testing and results

| Suite | Checks | Covers |
|---|---|---|
| test_matrix | 62 | translation, rotations, scaling, multiplication order, composites, inverse, quaternion, look-at, perspective and orthographic projection, normal matrix |
| test_bezier | 138 | end points, Bernstein vs de Casteljau, tangent vs finite difference, straight-line length, arc-length spacing, easing |
| test_collision | 32 | AABB overlap and transform, OBB SAT (rotated, scaled), ray picking, Cohen-Sutherland accept / reject / clip |
| test_kinematics | 56 | FK at four hand-computed poses, base transform, Jacobian vs finite differences, IK recovery, pick pose from home, unreachable target, linear solver |
| test_production | 239 | transition table, 12-step gripping order and jaw contact width (0.24 m), 900 s production run, determinism, emergency stop, reset, pause, 100 % defect rate |
| **Total** | **527** | all passing |

Results of a 900-second run (both the unit test fixture and `--selftest` with the real exported layout):

| Metric | Value |
|---|---|
| Parts released | 43 |
| Completed | 26 |
| Rejected | 6 (all with defects, all diverted by the sorter) |
| In process at the end | 11 |
| Pallets shipped | 1 |
| Throughput | 2.0 parts per minute |
| Robot collisions with 40 obstacles | 0 |
| IK failures | 0 |
| Conservation (released = completed + rejected + in process) | holds |

Rendering on an Apple M2 at 2880 x 1552 pixels with 4x MSAA, measured with `factory --bench` (five fixed views, vsync off, median of three runs):

| Version | Frame time | Frame rate | GPU time | Triangles per frame |
|---|---|---|---|---|
| Before optimisation | 17.65 ms | 57 fps | 14.7 ms | 613,000 |
| After optimisation | 13.43 ms | 74 fps | 8.4 ms | 334,000 |

The five changes, each measured on its own: cached static shadow casters (triangles per frame almost halved), the lamp loop skipping lamps that cannot contribute, a 16-bit shadow map, a `discard`-free shader for opaque materials (tile-based GPUs can then skip hidden fragments), and drawing the shadow map before the window is cleared (switching render targets mid-frame made the GPU store and reload the 4x multisampled colour and depth buffers). Output is unchanged. Turning MSAA off would give about 104 fps (9.6 ms) at the cost of jagged edges.

## 19. Limitations

- Normal mapping is not implemented; surface detail comes from geometry and colour textures.
- Shadows come from one directional key light; the point lights do not cast shadows.
- Robot obstacle avoidance uses planned safe paths plus collision checking, not a full motion planner.
- The robots do not check collisions against each other (their cells do not overlap).
- Products are rigid; the carton forming is a scaling animation, not a folding simulation.
- The interface is designed for windows of at least about 1400 x 760 points.

## 20. Future enhancements

- Cascaded shadow maps and point-light shadows; normal and roughness maps from Blender.
- Instanced rendering for rollers and rack loads to cut draw calls further.
- RRT or potential-field path planning for arbitrary pick and place targets.
- Robot-to-robot collision checks and shared work zones.
- Saving and replaying production runs; exporting statistics to CSV.
- Connecting the dashboard to real PLC data (OPC UA) to turn the simulation into a live digital twin.

## 21. Conclusion

The project delivers a complete, connected industrial factory simulation in which every computer-graphics concept of the course does visible work: matrices place and animate hundreds of parts, hierarchical transforms drive two six-axis robots and their grippers, Bezier curves shape conveyors, trajectories and camera paths, kinematics turns target poses into joint angles, collision tests decide grasps and keep robots clear of structures, clipping draws the floor map, and the projection, Z-buffer and Blinn-Phong pipeline render the result. The simulation is deterministic and verified by 527 automated checks, and it runs as a standalone C/OpenGL executable independent of Blender.

## 22. References

1. D. Hearn, M. P. Baker, W. Carithers, *Computer Graphics with OpenGL*, 4th ed., Pearson.
2. J. F. Hughes et al., *Computer Graphics: Principles and Practice*, 3rd ed., Addison-Wesley.
3. J. Kessenich, G. Sellers, D. Shreiner, *OpenGL Programming Guide*, 9th ed., Addison-Wesley.
4. B. Siciliano, L. Sciavicco, L. Villani, G. Oriolo, *Robotics: Modelling, Planning and Control*, Springer.
5. S. R. Buss, "Introduction to Inverse Kinematics with Jacobian Transpose, Pseudoinverse and Damped Least Squares methods", University of California, San Diego, 2004.
6. C. Ericson, *Real-Time Collision Detection*, Morgan Kaufmann (separating axis test, slab test).
7. J. Arvo, "Transforming Axis-Aligned Bounding Boxes", *Graphics Gems*, 1990.
8. Khronos Group, *glTF 2.0 Specification*.
9. Khronos Group, *OpenGL 3.3 Core Profile Specification* and *GLSL 3.30 Specification*.
10. J. F. Blinn, "Models of Light Reflection for Computer Synthesized Pictures", SIGGRAPH 1977.
11. L. Williams, "Casting Curved Shadows on Curved Surfaces", SIGGRAPH 1978 (shadow mapping).
12. Blender Foundation, *Blender Python API Documentation*.
