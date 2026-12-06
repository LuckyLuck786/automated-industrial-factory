# Design and Development of an Automated Industrial Factory using 3D Computer Graphics, OpenGL and Matrix Transformation Algorithms

### An Interactive Robotic Manufacturing, Inspection, Sorting and Packaging Simulation

Fundamentals of Computer Graphics (FCG) mini-project

---

## 1. Abstract

This project designs and implements a complete 3D simulation of an automated manufacturing plant. A 52 m x 34 m factory, modelled procedurally in Blender with Python, is exported as glTF and rendered by a standalone C11 program using OpenGL 3.3. Raw castings travel on conveyors to a six-axis robot that loads and unloads a CNC machine; a second robot assembles each part with a coloured cap; a camera station inspects the parts; a pneumatic sorter rejects defective ones; a packaging machine erects and seals cartons; and a cartesian gantry palletises the finished goods. Around this line the plant has an AGV fleet, a high-bay store (AS/RS), a robotic welding cell that feeds an overhead power-and-free conveyor and a finishing booth, four walking workers that the robots slow down and stop for, and a digital-twin layer with OEE, predictive maintenance, energy monitoring and customer orders. All core computer-graphics algorithms are implemented from first principles in C: homogeneous transformation matrices, composite and hierarchical transformations, cubic Bezier curves with arc-length parameterisation, forward kinematics, damped-least-squares inverse kinematics, AABB and OBB collision detection, Cohen-Sutherland clipping, look-at and projection matrices, A* path planning and motion profiles. Rendering uses Blinn-Phong shading with cascaded shadow maps, Z-buffer hidden-surface removal and multiple light sources, plus screen-space ambient occlusion, normal mapping, HDR bloom, floor reflections, volumetric light shafts, a day/night cycle and live render-to-texture screens. A deterministic fixed-step simulation drives the plant, and an industrial-style interface offers six screens, including a SCADA dashboard and an algorithm demonstration mode. 1,456,178 automated checks in 17 test suites and a 900-second self-test of the whole plant verify the algorithms and the production cycle.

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
10. Extend the plant with intralogistics (AGVs, AS/RS, overhead conveyor), a welding cell, human workers with collaborative-robot safety, and digital-twin analytics (OEE, maintenance, energy, orders).
11. Add advanced real-time rendering: ambient occlusion, normal mapping, HDR bloom, reflections, cascaded shadows, light shafts, day/night lighting and render-to-texture screens.
12. Build and test the project automatically on Linux, Windows and macOS.

## 5. Existing system

Typical student graphics projects show a single rotating object or a two-link arm drawn with fixed-function OpenGL calls (`glRotatef`, `glTranslatef`) and GLUT primitives. They rarely connect the arm to a task, use library matrix stacks instead of implementing the mathematics, and do not separate simulation from rendering. Commercial digital-twin tools (for example robot offline-programming suites) are realistic but closed, and they hide the algorithms the course is about.

## 6. Proposed system

The proposed system combines the realism of a digital twin with transparent, hand-written algorithms:

- **Asset pipeline**: Blender Python scripts generate every object from code (no manual modelling), name the parts, tag them with properties and export four GLB files.
- **Core library** (`factory_core`): matrices, transformations, Bezier curves, kinematics, collision, clipping, robot control, the production simulation and the logic of every advanced feature (AGVs, workers, AS/RS, welding, overhead conveyor, OEE, maintenance, energy, orders, daylight), with no OpenGL dependency.
- **Application**: OpenGL 3.3 core renderer with an HDR post-processing chain, glTF loader, camera, interface and six screens.
- **Verification**: unit and integration tests, a self-test that runs the real exported layout, and continuous integration on three operating systems.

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
| Continuous integration | GitHub Actions: Ubuntu 24.04 with GCC and Mesa llvmpipe, Windows with MSVC, macOS with AppleClang |
| Minimum | any GPU with OpenGL 3.3, 4 GB RAM |

## 8. System architecture

```
 Blender Python generators --> GLB files --> model loader --> layout + scene nodes
                                                                   |
                         simulation (fixed 120 Hz step, no OpenGL) <-'
                         line, AGVs, workers, AS/RS, welding, overhead conveyor,
                         OEE, maintenance, energy, heat map, orders
                                   |
                         scene binding (simulation -> node matrices)
                                   |
                         renderer (shadow cascades, SSAO, HDR scene, post) --> composite --> interface
```

The core library contains matrix.c, transformations.c, bezier.c, kinematics.c, collision.c, clipping.c, gripper.c, robot.c, conveyor.c, production.c and simulation.c, and the feature modules orders.c, agv.c, workers.c, asrs.c, welding.c, particles.c, overhead.c, oee.c, maintenance.c, energy.c, heatmap.c, ssao_kernel.c, tangents.c, daylight.c and videowall_layout.c. The application adds model_loader.c, factory_scene.c, renderer.c, lighting.c, ssao.c, post.c, shafts.c, heatmap_render.c, video_wall.c, camera.c, input.c, ui.c, application.c, screens.c, dashboard.c and the feature scene and panel files (agv_scene.c, workers_scene.c, ui_*.c). The main loop advances the simulation in fixed steps from an accumulator, writes the new state into node matrices, builds the interface, updates the camera and renders. Details are in `docs/architecture.md`.

## 9. Factory floor layout

The hall contains raw material storage with pallet racks and a forklift (north-west), the production line along y = 6 m (north), the roller curve and packaging line running south on the east side, the palletiser and finished goods store (south-east), a glazed control room (south-west) and a maintenance area (south). Both robot cells and the palletiser are fenced, with openings only where conveyors pass. Positions come from one file, `blender/layout.py`, and reach the C program as named marker objects. See `docs/factory_layout.md`.

The advanced features add an AS/RS high-bay store east of the raw material storage and north of conveyor C1 (x -18 to -11, y 11 to 15), a fenced welding cell in the south-west part of the hall (x -14 to -7.5, y -9.5 to -3), an overhead conveyor loop at 4.05 m from the welding hand-off stand to a finishing booth (x 9 to 12.5, y -10 to -5), three AGV charging docks near the south wall (x 7, 9 and 11) with a guide-path roadmap linking the docks, the palletiser, finished goods and the AS/RS, a walkway graph for the workers, a live video wall in the control room and an andon board over the main aisle.

![Factory overview](../screenshots/01_factory_overview.png)

## 10. Robotic arm design

The robot has six revolute joints: J1 base yaw, J2 shoulder, J3 elbow, J4 wrist roll, J5 wrist pitch and J6 tool roll, with a maximum reach of about 2.4 m from the base axis (working radius 1.3 to 1.6 m). Each link is a separate Blender object whose origin lies on its joint axis and whose rest rotation is identity, so its exported local transform is exactly the joint offset. Detail includes motor housings, a counterbalance cylinder, cable hoses, bolted base plate, joint caps and a status beacon.

The **box gripper** is a rectangular brushed-aluminium housing on the J6 flange with two guide rails, a central actuator and two independently modelled jaws. Each jaw is a slider block, a finger plate and a rubber contact pad, and slides along the tool's Z axis between 360 mm and fully closed. The jaws close at 0.3 m/s until their oriented bounding boxes touch the part; the grasp is then confirmed and the part becomes a child of the tool centre point.

Robot03 in the welding cell uses the same six-axis design with a straight MIG torch on the J6 flange (TCP 0.345 m from the flange, 15 mm wire stick-out) and a wire feeder and hose package on the forearm.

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
| Translation | products on belts, CNC door lift, spindle plunge, pusher stroke, gantry axes, jaw travel, crane axes, AGV lift deck |
| Rotation X / Y / Z / axis | robot joints, spindle, rollers, product heading, AGV heading, worker joints, tool magazine |
| Scaling | carton erecting in the packaging machine |
| Composite T R S | every node and product pose |
| Rotation about a pivot | joint rotations about their axes; the welding turntable's obstacle boxes, $T(c)\,R_y(\theta)\,T(-c)$ |
| Hierarchy | robot chain, gantry bridge-carriage-head, CNC head-spindle, conveyor frame-rollers, worker skeleton, crane mast-carriage-forks |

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

The welding cell reuses the same solver for Robot03 with the torch TCP read from the model: Cartesian line moves warm-start every step (40 iterations), point-to-point moves solve once (250 iterations) and then interpolate the joints with smootherstep.

## 14. OpenGL rendering pipeline

1. **Loading**: cgltf parses each GLB; positions, normals and texture coordinates are read and per-vertex tangents are computed; colour textures are decoded by stb_image and uploaded as sRGB with mipmaps, normal maps as linear textures; node matrices are rebuilt with our own T R S code.
2. **Batching**: static nodes are transformed to world space and merged per material (factory: 488 of 927 nodes into 68 draws).
3. **Shadow passes**: cascade 1 renders depth from an orthographic sun camera fitted to the hall into a 4096 x 4096 16-bit depth texture. The static casters are drawn once into a cache that is redrawn only when the sun moves; each frame copies the cache and adds only the moving casters. Cascade 0 (2048 x 2048) covers the first 8 m in front of the camera. Both run before the window is cleared so the window's render pass is never split; at night they are skipped.
4. **Ambient occlusion**: a half-resolution normal and depth prepass, a 16-sample occlusion pass and a depth-aware blur.
5. **Screens**: the control-room video wall and the andon board are drawn into textures at 8 Hz.
6. **HDR scene**: sky, opaque, transparent, light shafts, effects (inspection light sheet, welding sparks), heat map and depth-tested lines are drawn into a 4x multisampled `R11F_G11F_B10F` target. The vertex shader computes $P V M p$, world position, normal (inverse-transpose), tangent and shadow coordinates; the fragment shader evaluates Blinn-Phong for the sun and eight point lights (lamps out of range or behind the surface are skipped), hemispherical ambient darkened by the occlusion, normal maps, emissive terms, cascade selection and fog, and writes linear HDR colour. Depth testing with GL_LESS removes hidden surfaces; back-face culling removes the outer faces of walls for the cutaway. Opaque materials use a shader variant without `discard`; alpha-tested materials (mesh fences) use a second variant compiled with `ALPHA_TEST`.
7. **Post**: the multisampled target is resolved, floor reflections are traced at half resolution and the bloom chain runs at 1/2 to 1/32 resolution.
8. **Composite**: after the window clear, one full-screen pass adds reflections and bloom and applies ACES tone mapping and gamma; then the always-on-top overlays (joint frames, OBBs, Bezier paths, flow arrows) are drawn.
9. **Interface**: textured quads with a font atlas baked by stb_truetype.

## 15. Blender asset generation

`blender/factory_generator.py` resets Blender, generates 13 procedural colour textures with numpy (concrete, hazard stripes, belt rubber, brushed metal, cardboard, wall cladding, roof deck, roller shutter, pallet wood, wire mesh, asphalt, two monitor screens) and six tangent-space normal maps derived from height fields (concrete floor, epoxy orange peel, brushed metal, diamond tread plate, rubber pads, corrugated cardboard), creates 90 materials and builds every object with bmesh primitives (bevelled boxes, cylinders, oriented boxes, quads and text). The feature generators (`agv_generator.py`, `worker_generator.py`, `asrs_generator.py`, `welding_generator.py`, `overhead_generator.py`, `andon_generator.py`, `daylight_generator.py`) add their models and markers. Repeated objects share meshes. Objects carry custom properties that become glTF extras: `dynamic`, `obstacle`, `scroll`, `roller`, `travel`, `roof`, `noshadow`. Four collections are exported to GLB (factory 927 nodes, machines 331, robots 41, products 20), and the editable `factory_scene.blend` is saved.

## 16. Simulation workflow

The simulation is a set of state machines advanced every 1/120 s:

| Station | Behaviour |
|---|---|
| Raw storage | while an open customer order needs a part, releases that order's variant onto C1 every 20 s unless the infeed holds 4 parts; each release requests an AS/RS retrieval and an AGV raw run |
| Conveyors | move parts by arc length; keep a 0.51 m pitch; stop at gates; hand parts to the next conveyor |
| Robot 01 | unloads a finished part to C2, otherwise loads a waiting part into the CNC; its time step is scaled by the speed and separation monitor |
| CNC 01 | waits for the robot to clear, changes the tool if the variant changed (9 s), closes the door, machines for the variant's program time (spindle 8000 rpm), rolls a seeded defect, opens the door |
| Robot 02 | unloads assembled parts to C3, fits a cap from the feeder (purged to the new colour on a variant change, 6 s), or loads a part from C2 |
| Inspection | scans for 2.2 s, records PASS or FAIL |
| Sorter | passes good parts on; pushes failed parts down the chute into the reject bin (12 parts, then exchanged) |
| Packaging | erects a carton by scaling, seals it, releases it |
| Palletiser | gantry moves cartons onto a 3 x 3 x 2 pallet; a full pallet is collected by an AGV |

Each product carries its stage, look (raw, machined, assembled, boxed), category, defect and inspection flags, a history of stages and an order tag. Commands: start, pause, resume, reset, emergency stop and release. Alarms are raised for collisions, unreachable IK targets, a full reject bin, infeed backlog and pallet exchange; an event log records every significant step. Randomness comes from seeded xorshift32 generators, so runs are reproducible. In the same step the simulation advances the orders, the AS/RS, the welding cell, the overhead conveyor, maintenance, the workers, the AGVs, the heat map, the energy meter and the OEE tracker (chapter 18).

## 17. User interface

A dark SCADA-style interface (charcoal background, steel panels, safety-yellow highlights, green / amber / red / blue state colours, DejaVu Sans) provides:

| Screen | Content |
|---|---|
| 1 Overview | orbit / isometric view, station tags with state lamps, production summary, controls, click-to-inspect, heat-map toggle, people on the floor |
| 2 Robot Lab | joint table and sliders, end-effector pose, gripper and collision state, IK target, jog buttons, Bezier + IK moves, matrices A1 to A6 and T0-6, safety state with the 1.5 m and 3.0 m rings |
| 3 Production | station list with camera flights, station details, product tracking and follow camera; panels for the AGV fleet, AS/RS, welding cell and finishing line |
| 4 Dashboard | LINE OVERVIEW (eight KPIs, machine status table, controls and live settings, live 3D view, throughput chart, alarms and events, clipped floor map), OEE AND MAINTENANCE, ENERGY and ORDERS pages |
| 5 Cinematic | nine-shot camera tour along Bezier paths with captions |
| 6 Algorithms | live pages for transforms, hierarchy, Bezier, kinematics (Jacobian, manipulability), projection, collision, clipping, depth and lighting toggles (SSAO, normal maps, bloom, reflections, light shafts, time of day, cascades) |

![Dashboard](../screenshots/05_dashboard.png)

## 18. Advanced factory subsystems

Eight subsystems extend the plant. Each is a `factory_core` module with its own tests, a scene binding and a panel; the detailed notes are in `docs/features/`. The cross-feature contracts are listed in `docs/architecture.md`.

### 18.1 AGV fleet

**Purpose.** Three under-ride AGVs (1.30 x 0.90 m, lift deck +0.10 m) carry full pallets from the palletiser to finished goods and raw totes from the AS/RS pick-up lane to the C1 load point, and charge themselves at three docks.

**Algorithm.** The roadmap (22 nodes, 42 directed lanes) is checked at load: each lane $a + t(b - a)$ is clipped against every obstacle AABB inflated by the AGV half width with the slab test. Routes come from A* with $f(n) = g(n) + h(n)$ and the Euclidean heuristic, which is admissible and consistent because every lane is straight, so the route is the shortest. Corners are filleted with the cubic $P_0 = C - c\,d_{in}$, $P_1 = P_0 + \tfrac23 c\,d_{in}$, $P_2 = P_3 - \tfrac23 c\,d_{out}$, $P_3 = C + c\,d_{out}$ (tangent to both lanes) and followed by arc length. The speed target is

$$
v^* = \min\left(v_{cruise},\ \sqrt{2 a_d (S - s)},\ \min_k \sqrt{v_k^2 + 2 a_d (s_k - s)}\right), \qquad v_k = \sqrt{a_{lat} / \kappa_{max}}, \quad \kappa = \frac{|B' \times B''|}{|B'|^3}
$$

with differential-drive yaw rate $\omega = v\kappa$. Traffic control reserves all nodes and segments of a route atomically before the AGV moves and releases them behind it; an AGV waits only at a route start that no other route crosses, so hold-and-wait on shared resources, and therefore deadlock, cannot occur. A safety scanner stops the AGV for a body in the 0.6 m protective field and limits speed to 30 % in the 1.5 m warning field. Below 25 % battery an idle AGV charges to 90 %.

**Integration.** The palletiser calls `agv_pallet_full`; raw runs wait for `asrs_bin_ready` and remove each bin with `asrs_take_bin`; worker footprints feed the scanners; chargers are external energy loads; AGV positions feed the heat map.

**Result.** Self-test (900 s): 1 pallet delivered, 20 raw bins, 466 m driven, 0 robot collisions. The unit test compares A* with exhaustive search for all 462 node pairs and runs the fleet for 3 simulated hours with 0 OBB overlaps. Details: [01_agv.md](features/01_agv.md).

### 18.2 Workers and speed and separation monitoring

**Purpose.** Four people (line operator, technician, quality inspector, supervisor) walk scheduled routes, work at machines and enter the robot cells only through the south gates; the robots slow down or stop around them (a simplified ISO/TS 15066 speed and separation monitoring).

**Algorithm.** Each worker is a 20-node hierarchy with 24 degrees of freedom: $L_{part} = T(o)\,\prod_j R(a_j, q_j)$, root $= T(x, h_{pelvis}, z)\,R_y(\psi)\,T(0, 0, sway)\,R_{pelvis}$, $W_i = W_{parent(i)} L_i$. The gait is procedural: $hip(\varphi) = 10^\circ + 20^\circ \cos 2\pi\varphi$, knee and ankle from raised-cosine bumps, and the pelvis height from forward kinematics of the stance leg, $h = hip\_drop + \max_{legs}(L_1 \cos h + L_2 \cos(h - k) + ankle)$. Routes are Dijkstra paths on a 22-node walkway graph with Bezier corner cuts ($k = 0.5523$), followed by arc length. For each robot, with $d$ the nearest worker's floor distance to the base:

$$
target = \begin{cases} 0 & \text{person inside the fence, curtain interrupted, access request, or } d < 1.5\text{ m} \\ 0.30 & d < 3.0\text{ m} \\ 1 & \text{otherwise} \end{cases}
$$

rate-limited (falls at most 2.0 per second, rises at most 0.5 per second). The robot advances with `robot_update(rb, dt * scale)`, so its path, IK and collision checks are unchanged and only slowed.

**Integration.** Worker footprints feed the AGV scanners and the heat map; maintenance orders dispatch the technician (`workers_dispatch_technician`).

**Result.** The self-test keeps 0 collision ticks and 0 IK alarms for both robots. When the feature merged, the line went from 43 to 41 released parts because of the technician's cell visits and the reduced-speed approaches. Details: [02_workers.md](features/02_workers.md).

### 18.3 Automated storage and retrieval system

**Purpose.** An 84-slot tote store (2 rack rows x 7 bays x 6 levels) with one stacker crane feeds raw-material bins to the AGVs: one retrieval per raw part released.

**Algorithm.** Each axis follows a trapezoidal velocity profile: for a move $D$ with limits $v$ and $a$, $T = D/v + v/a$ if $D > v^2/a$, otherwise the triangle $T = 2\sqrt{D/a}$ with peak $\sqrt{Da}$. Limits: travel 3.0 m/s and 2.0 m/s², lift 2.2 m/s and 2.0 m/s², forks 1.4 m/s and 3.0 m/s². Travel and lift run together and the forks wait for both, so each stop takes $t_{stop} = \max(t_x, t_z) + 2\,t_{fork}(|y|) + t_z(2c)$ with $c = 0.04$ m. Storage goes to the closest open slot by $\max(t_x, t_z)$, retrieval is FIFO, a pending storage and retrieval combine into a dual-command cycle, and replenishment follows an (s, S) policy with s = 48 and S = 66.

**Integration.** `sim_step` calls `asrs_request_retrieval` on each release; the AGVs take bins at the P&D point.

**Result.** Self-test: 52 cycles (16 dual), average 13.6 s, stock 58, 35 requests, 34 bins out. `test_single_cycle_time` checks the simulated cycle against the formula. Details: [03_asrs.md](features/03_asrs.md).

### 18.4 Welding cell with Robot03

**Purpose.** A fenced MIG cell welds steel base frames (six seams each) on a two-station turntable and stacks them on a hand-off stand.

**Algorithm.** For a seam from $a$ with tangent $t$, normal $n$ and lateral $l = t \times n$, the torch target is $p(s, \tau) = a + s\,t + A \sin(2\pi f \tau)\,l$ with $A = 3$ mm, $f = 1.5$ Hz and travel speed 10 mm/s. The torch axis keeps a 12 degree push angle, $x = \operatorname{normalize}(-\cos\varphi\,n + \sin\varphi\,t)$, and the roll follows the radial direction from the base, so every seam gets the same tool orientation. The turntable turns by $\theta(t) = \theta_0 + \pi\,s(t/T)$ with smootherstep $s$ and $T = 4$ s; its obstacle boxes are moved by $T(c)\,R_y(\theta)\,T(-c)$ and re-boxed with Arvo's method before the link OBB test. Beads cool as $h = e^{-3\,age/T_{cool}}$ ($T_{cool} = 14$ s) with emissive colour $(4h, 2.6h^2, 1.2h^4)$. Sparks use semi-implicit Euler, $v \mathrel{+}= (g - k v)\,dt$, $x \mathrel{+}= v\,dt$ with $k = 1.6$ s⁻¹, and bounce with restitution 0.35 and friction 0.45.

**Integration.** Finished frames go to the overhead conveyor; sparks are drawn additively in the HDR pass so they bloom; the arc is a flickering point light in the last lamp slot; the cell is an external energy load.

**Result.** Self-test: 11 frames welded and delivered, 71 seams, 608 s of arc, 79.0 m of wire, 0 collision ticks, worst seam IK error 0.500 mm (the IK tolerance; the requirement is 1 mm). The unit test checks 216 seam IK points with a worst error of 0.305 mm. Details: [04_welding.md](features/04_welding.md).

### 18.5 Overhead power-and-free conveyor and finishing booth

**Purpose.** 23 carriers take the welded frames from the hand-off stand through a powder-coat booth to an unload stand and a rack. The chain never stops; carriers stop at LOAD, COAT and UNLOAD and queue behind each other.

**Algorithm.** The loop is 8 cubic Bezier segments (4 straights, 4 quarter turns of radius 0.8 m with $k = 0.5523$), 47.53 m long, with arc-length tables so the chain speed of 0.20 m/s is constant. At the two drop sections the height follows $h = H - (H - h_b)\,\text{smoothstep}(u)$ down and back up, $\text{smoothstep}(u) = u^2(3 - 2u)$, so $h$ is $C^1$ ($H = 4.05$ m, $h_b = 1.42$ m). The chain carries 92 dogs at 0.517 m pitch. An engaged carrier rides its dog; a stopped carrier is free. Accumulation limits each advance to

$$
a_i = \min\left(w_i,\ a_{ahead} + gap_i - d_{min}\right), \qquad d_{min} = 1.30\text{ m}
$$

so every new gap $gap_i + a_{ahead} - a_i \ge d_{min}$: carriers never overlap or pass. In the booth the coat grows by $dt / 10$ s and the frame colour blends from steel to blue.

**Integration.** `sim_reset` switches the welding cell to external pickup and the conveyor to external feed; `sim_step` moves a ready frame from the stand to the load station. The drive and booth are an external energy load.

**Result.** Self-test: 11 frames fed, 8 coated, 7 unloaded, 6 shipped, 5 in the system, and frame conservation holds (part of the PASS condition). A 1-hour unit run keeps a minimum gap of 1.300 m. Details: [05_overhead.md](features/05_overhead.md).

### 18.6 OEE and predictive maintenance

**Purpose.** A digital-twin layer measures Overall Equipment Effectiveness for every cycle-based station and the line, and predicts failures of seven wearing assets (CNC spindle, Robot 01 and Robot 02 drives, three conveyor drives, the sorter pusher).

**Algorithm.** With planned time = time running or in emergency stop:

$$
A = \frac{run}{planned}, \quad P = \min\left(1, \frac{ideal\ cycle \times count}{run}\right), \quad Q = \frac{good}{count}, \quad OEE = A \times P \times Q
$$

Every planned second is booked as run time or one downtime reason (starved, blocked, fault, maintenance, setup, emergency stop); a rolling window of 60 buckets of 10 s gives the last 10 minutes. Each asset has wear $= load / life$, vibration $v_{rms} = v_{base} + (v_{CD} - v_{base})\,wear^2 + \sigma n$ and a bearing temperature from $C\,dT/dt = P(1 + 0.6\,wear) - h(T - T_{amb})$, integrated exactly as $T = T_{ss} + (T - T_{ss})\,e^{-h\,dt/C}$ ($C$ = 1800 J/K, $h$ = 15 W/K, $\tau$ = 120 s). Ordinary least squares over the last 90 one-second samples gives $v = a + bt$, and the remaining useful life is $RUL = (v_{CD} - (a + b\,t_{now}))/b$ against the ISO 10816 zone C/D limit. A work order opens when $RUL < 240$ s; the asset is serviced (MAINTENANCE state, 8 s) when idle, and an asset that reaches wear 1 breaks down (FAULT, 45 s repair).

**Integration.** New machine state MAINTENANCE (blinking blue lamp); each order dispatches the technician; the orders feature books changeovers as "Setup"; the video wall shows the 10-minute OEE.

**Result.** Self-test: line OEE 46.7 % (A 99.1 %, P 56.1 %, Q 84.0 %), 1 work order, 1 service, 0 breakdowns. Details: [06_oee_maintenance.md](features/06_oee_maintenance.md).

### 18.7 Energy monitoring and floor heat map

**Purpose.** Estimate the electrical power of every asset from the simulation state, integrate energy, track the 15-minute demand and its peak, and show where traffic concentrates on the floor.

**Algorithm.** Power models: conveyors $P = P_{rated}(k_{empty} + k_{part}\,n)$; robots $P = P_{idle} + \sum_i |\tau_i \omega_i| / \eta$ with $\tau_i = I_i \alpha_i + \tau_{g,i}$ from joint-angle differences; the CNC adds the spindle start-up term $\max(0, J\omega\alpha)/\eta_s$; the sorter uses compressed-air energy per metre of pusher travel; external loads (AGV chargers, welding cell, overhead conveyor) are set every step by `feed_external_loads`. Energy integrates as $E \mathrel{+}= P\,dt$ with steps split at one-second boundaries; demand is $D$ = (energy of the last 900 one-second buckets) / 900 s and the peak is $\max D$. CO2 uses 0.25 kg/kWh and cost 0.20 EUR/kWh. In energy-saving mode an asset idle for more than 30 s drops to standby power, while a baseline without saving is integrated alongside. The heat map is a 0.5 m grid with $H \leftarrow H\,2^{-dt/T}$ ($T = 120$ s) and bilinear splats of $w\,dt$; constant presence converges to $wT/\ln 2$ = 173 s.

**Integration.** Presence comes from products, robot tool points, workers and AGVs; the overlay is drawn in the HDR pass from an R32F texture uploaded at most 4 times per second.

**Result.** `test_energy`: on a 300 s fixture run 1.411 kWh, and 1.367 kWh with saving mode, with identical production. Details: [07_energy_heatmap.md](features/07_energy_heatmap.md).

### 18.8 Customer orders, variants and changeovers

**Purpose.** The line makes what customers order: four variants (SKUs HSG-A-BL, HSG-B-OR, HSG-C-GN, HSG-A-RD) with their own CNC program time, tolerance, cap colour and tool pocket.

**Algorithm.** A variant gets $T_{cnc} = T_{set}\,p_v / 5.0$ s and $P_{defect} = \min(1, d_{set} \times 0.05\text{ mm} / tol_v)$. A second xorshift32 stream (seed XOR 0x9E3779B9) books orders: arrivals every $U(100, 190)$ s, quantity 2 to 5, due $= a + (420 + 45q + 240u)\,s_p$ seconds. The release rule keeps the current order on the line while parts are missing ($need = q - released + rejected$), then replaces rejects, then starts the queued order with the smallest key: FIFO arrival, EDD due date or SPT $q\,p_v$; with batching only orders of the variant on the line qualify, at most 4 in a row. Lead time is $L = f - a$ and tardiness $T = \max(0, f - due)$. A variant change triggers a 9 s CNC tool change (spindle head keyframes eased with $3u^2 - 2u^3$, magazine turning the short way by $\operatorname{remainder}(\theta_{new} - \theta_{old}, 2\pi)$) and a 6 s cap-feeder purge, both shown as the SETUP state.

**Integration.** The spawner releases only ordered parts; OEE books "Setup" downtime; the andon board shows SETUP as waiting.

**Result.** Self-test (FIFO): 6 orders done, 6 open (1 late), 67 % on time, mean lead 551 s, 10 tool changes, 10 cap purges, setup 10.0 % of run time. Dispatch comparison on the unit-test line (3600 s, same order stream):

| Policy | Good parts | On time | Mean lead | CNC changes |
|---|---|---|---|---|
| FIFO | 104 | 36 % | 811 s | 45 |
| FIFO + batching | 108 | 57 % | 656 s | 34 |
| EDD | 107 | 41 % | 753 s | 35 |
| EDD + batching | 111 | 71 % | 565 s | 29 |
| SPT | 105 | 59 % | 677 s | 39 |
| SPT + batching | 110 | 63 % | 660 s | 32 |

Details: [08_orders.md](features/08_orders.md).

## 19. Advanced rendering techniques

### 19.1 Screen-space ambient occlusion

A half-resolution prepass stores view-space normals and linear depth. For each pixel, 16 kernel samples in a hemisphere around the normal, scaled by $s(i) = \operatorname{lerp}(0.1, 1, (i/16)^2)$ and rotated per pixel by a 4 x 4 noise tile (tangent by Gram-Schmidt, $TBN = [t\ b\ n]$), are projected into the depth buffer. A sample at $p + TBN\,k_i R$ ($R$ = 0.5 m) is occluded if the stored depth is nearer by more than 0.03 m, weighted by the range check $\text{smoothstep}(0, 1, R / |d - d_s|)$; $ao = (1 - \sum / 16)^{1.4}$. A 4 x 4 depth-aware blur removes the noise pattern. AO darkens the ambient light fully and the lamp diffuse light by half the occlusion; sunlight and direct specular are not darkened. The prepass raises the Robot Lab view from 907 to 1395 draws. Details: [09_ssao.md](features/09_ssao.md).

### 19.2 Normal mapping

Per triangle, $T = (e_1 dv_2 - e_2 dv_1)/\det$ and $B = (e_2 du_1 - e_1 du_2)/\det$ with $\det = du_1 dv_2 - du_2 dv_1$ are summed per vertex, made orthogonal to the normal by Gram-Schmidt and stored with the handedness $w = \operatorname{sign}((n \times t) \cdot B)$ (`src/tangents.c`). The fragment shader rebuilds $b = w\,(n \times t)$ and perturbs the normal, $n' = \operatorname{normalize}(t\,m_x + b\,m_y + n\,m_z)$. The six maps are generated in Blender from height fields by central differences, $n = \operatorname{normalize}(-k\,\partial h/\partial u, -k\,\partial h/\partial v, 1)$. Details: [10_normal_bloom_reflections.md](features/10_normal_bloom_reflections.md).

### 19.3 HDR rendering and bloom

The scene renders into a 4x multisampled `R11F_G11F_B10F` target in linear HDR; ACES tone mapping and gamma moved to the final composite. Bloom applies a soft-knee bright pass ($T = 1.4$, $K = 0.7$) with a Karis average against fireflies, a 13-tap downsample and a 3 x 3 tent upsample over five levels (1/2 to 1/32), and the composite adds $0.045 \times bloom$. Tone mapping after bloom keeps the energy above 1.0 that tells a lamp from white paint.

### 19.4 Floor reflections

Screen-space reflections are traced for floor pixels only, at half resolution: the reflected ray is marched in 28 jittered screen-space steps, interpolating $z/w$ and $1/w$ so depth stays perspective-correct, refined by 5 binary-search steps, and weighted by $\min(0.55F, 0.30)$ with Schlick's $F = F_0 + (1 - F_0)(1 - \cos\theta)^5$, $F_0 = 0.04$, and edge fades. The result reads as polished epoxy, not a mirror.

### 19.5 Cascaded shadow maps

Cascade 0 (2048 x 2048) covers view depths 0.1 to 8 m inside a bounding sphere: with $k^2 = \tan^2(fov_x/2) + \tan^2(fov_y/2)$, the centre lies at $d = (n + f)(1 + k^2)/2$, so the map size does not change when the camera turns. The light view is anchored at the origin and the centre is snapped to whole texels, $c' = \lfloor c/texel \rfloor\,texel$ with $texel = 2r/2048$, which removes shimmering. Its texels are 7.5 mm against 11.9 mm for the whole-hall cascade 1. The shader blends the cascades over 1.5 m, $w_0 = \operatorname{clamp}((split - depth)/band, 0, 1)$. Cascade 0 costs 0 draws in the overview, 228 in the Robot Lab and 437 in the low cinematic robot shot. Details: [11_shafts_csm_daynight.md](features/11_shafts_csm_daynight.md).

### 19.6 Volumetric light shafts

Each skylight strip has a sheared box extruded along the sun direction to the floor. The fragment shader intersects the view ray with the box in unit-cube space (slab method with $M^{-1}$), takes 14 quadratically spaced, jittered samples $t = t_0 + (t_1 - t_0)u^2$, and at each sample multiplies the cascade 1 shadow, a roof occluder map (trusses and purlins) and drifting value-noise dust sampled from a tileable 3D texture. In-scattering uses the Henyey-Greenstein phase function with $g = 0.35$:

$$
p(\cos\theta) = \frac{1 - g^2}{(1 + g^2 - 2g\cos\theta)^{3/2}}
$$

and the output $sun \times 0.08\,(1 - e^{-S/0.08})$ stays linear for thin beams and capped for long views along a strip.

### 19.7 Day/night cycle

A visual clock drives a solar model at latitude 45 degrees N on 15 April ($N = 105$): declination $\delta = -23.44^\circ \cos(\tfrac{360}{365}(N + 10))$, hour angle $h = 15^\circ(t - 12)$ and $\sin e = \sin\delta \sin\phi + \cos\delta \cos\phi \cos h$. Noon gives 54.3 degrees due south and sunset is at about 18:38. Sun colour, ambient light, fog, sky, skylight glow and lamp intensity are piecewise-linear functions of elevation through keys at -12, -4, 0, 6, 15 and 35 degrees. The sun direction is quantised to 0.5 degrees so the static shadow cache is redrawn only when it changes; below the horizon the sun and its shadow passes switch off and the lamps run at full power.

### 19.8 Video wall and andon board (render-to-texture)

The six control-room tiles (line mimic, KPIs, throughput, alarms, clock) and a double-sided andon board are drawn with a second instance of the project's immediate-mode UI into `GL_SRGB8_ALPHA8` textures (1920 x 728 and 1024 x 384) with a flipped projection, $P = ortho(0, W, 0, H)$, so UI row 0 lands in texel row 0 like a loaded image. Mipmaps are rebuilt after each refresh for trilinear filtering, and a steady 8 Hz schedule draws at most once per frame. The renderer binds the texture as the emissive map of the screen nodes. Cost: 3 draw calls per frame. Details: [12_video_wall.md](features/12_video_wall.md).

## 20. Testing and results

### 20.1 Unit tests

| Suite | Checks | Covers |
|---|---|---|
| test_matrix | 62 | translation, rotations, scaling, multiplication order, composites, inverse, quaternion, look-at, perspective and orthographic projection, normal matrix |
| test_bezier | 138 | end points, Bernstein vs de Casteljau, tangent vs finite difference, straight-line length, arc-length spacing, easing |
| test_collision | 32 | AABB overlap and transform, OBB SAT (rotated, scaled), ray picking, Cohen-Sutherland accept / reject / clip |
| test_kinematics | 56 | FK at four hand-computed poses, base transform, Jacobian vs finite differences, IK recovery, pick pose from home, unreachable target, linear solver |
| test_production | 207 | transition table, 12-step gripping order and jaw contact width (0.24 m), 900 s production run, determinism, emergency stop, reset, pause, 100 % defect rate |
| test_agv | 95 | roadmap validation, A* vs exhaustive search, fillets, scanner, 3-hour no-overlap run, battery, determinism |
| test_workers | 67 | gait limits, pelvis height, safety thresholds and ramp, walkway layout, paths, constant speed, cell access, technician dispatch |
| test_asrs | 790 | trapezoidal and triangular profiles, cycle time vs formula, slot assignment, inventory conservation, determinism |
| test_welding | 1,453,990 | torch pose, weave, turntable profile, seam reachability, cell cycle, hand-off contract, bead cooling, spark bounds (every live spark is checked at every step) |
| test_overhead | 76 | loop length and continuity, spacing, height profile, accumulation and conservation, starved and blocked runs, determinism |
| test_oee | 83 | OEE arithmetic, least squares and RUL, thermal step response, vibration zones, wear reset, OEE in the simulation |
| test_energy | 85 | constant-power integration, rolling peak, standby switching, heat-map decay and splat, external loads |
| test_orders | 206 | variant table, dispatch rules, batching, completion with rejects, generator, tool-change motion, line accounting |
| test_ssao | 126 | kernel in the hemisphere, kernel scale and distribution, noise in the tangent plane |
| test_tangents | 40 | flat quad, mirrored UV handedness, orthogonality, degenerate UVs, bad indices |
| test_daylight | 75 | solar symmetry, night and sunset, sun direction, quantisation, colour continuity, clock, slice sphere, texel snapping |
| test_videowall | 50 | update schedule, andon states, mimic map, station points, line figures |
| **Total** | **1,456,178** | all passing |

### 20.2 Self-test of the whole plant

`factory --selftest 900` runs 900 simulated seconds against the layout read from the exported models (64 obstacles). It passes only with zero robot collisions and IK failures, a clean weld cycle, and conservation of parts and overhead frames.

| Metric | Value |
|---|---|
| Parts released | 35 |
| Completed | 21 |
| Rejected | 4 (diverted by the sorter) |
| In process at the end | 10 |
| Pallets shipped | 1 |
| Production rate at the end (last 120 s) | 1.50 parts per minute |
| Robot01 / Robot02 cycles | 61 / 85 |
| Robot collisions with 64 obstacles | 0 |
| IK failures | 0 |
| Conservation (released = completed + rejected + in process) | 35 = 21 + 4 + 10, holds |

| Subsystem | Result |
|---|---|
| AS/RS | 52 cycles (16 dual), average 13.6 s, stock 58, 35 requests, 34 bins out |
| AGV fleet | 1 pallet delivered, 20 raw bins (14 AS/RS bins expired), 466 m driven, battery 85 / 21 / 79 % |
| Robot03 welding | 11 frames welded and delivered, 71 seams, arc 608 s, wire 79.0 m, 0 collision ticks, seam IK max 0.500 mm |
| Overhead conveyor | 11 fed and loaded, 8 coated, 7 unloaded, 6 shipped, 5 in the system, 4 of 23 carriers loaded |
| OEE (line) | 46.7 % (A 99.1 %, P 56.1 %, Q 84.0 %); 1 work order, 1 service, 0 breakdowns |
| Orders (FIFO) | 6 done, 6 open (1 late), 67 % on time, mean lead 551 s, 10 tool changes, 10 cap purges, setup 10.0 % |

Before the advanced features the same run released 43 parts and completed 26. The line now releases only what open orders need, loses setup time on changeovers, runs two variants with longer CNC programs, and its robots slow down for people.

### 20.3 Continuous integration

GitHub Actions runs four jobs on every push and pull request to `main`: Linux (GCC; build, tests, then `--selftest 300` and a 120-frame smoke run under Xvfb with Mesa llvmpipe), Windows (MSVC x64; build and tests, the GL application is built but not run), macOS (AppleClang; build and tests) and a core-only build without GLFW (`-DFACTORY_BUILD_APP=OFF`). Tests assert ranges, conservation and same-platform determinism rather than exact counts, because results can differ in the last bits across compilers (FMA contraction, libm). Details: [13_ci.md](features/13_ci.md).

### 20.4 Rendering performance

Rendering on an Apple M2 at 2880 x 1552 pixels with 4x MSAA, measured with `factory --bench` (five fixed views, vsync off, median of three runs). The first table was measured before the advanced features were merged; the second with all 13 features.

| Version | Frame time | Frame rate | GPU time | Triangles per frame |
|---|---|---|---|---|
| Before optimisation | 17.65 ms | 57 fps | 14.7 ms | 613,000 |
| After optimisation | 13.43 ms | 74 fps | 8.4 ms | 334,000 |

The five changes, each measured on its own: cached static shadow casters (triangles per frame almost halved), the lamp loop skipping lamps that cannot contribute, a 16-bit shadow map, a `discard`-free shader for opaque materials (tile-based GPUs can then skip hidden fragments), and drawing the shadow map before the window is cleared (switching render targets mid-frame made the GPU store and reload the 4x multisampled colour and depth buffers). Output is unchanged. Turning MSAA off would give about 104 fps (9.6 ms) at the cost of jagged edges.

With all 13 features (cascade 0, SSAO prepass, light shafts, HDR post chain, about 2.6 times the moving parts), the frame first fell to 38.2 ms (26.2 fps) with 2,340-2,600 draw calls. Instanced drawing of identical moving parts and view-frustum culling (docs/features/14_render_batching.md) brought it to:

| View | Frame rate | Draw calls |
|---|---|---|
| Overview | 33.6 fps | 734 |
| Production (CNC) | 30.8 fps | 652 |
| Robot lab | 37.4 fps | 639 |
| Dashboard | 91.0 fps | 740 |
| Cinematic | 39.0 fps | 574 |
| Mean | 39.8 fps (25.1 ms) | |

Light shafts, bloom and floor reflections together cost about 5.5 ms and can be switched off on the Algorithms page.

## 21. Limitations

- Shadows come from one directional key light; the point lights do not cast shadows.
- Robot obstacle avoidance uses planned safe paths plus collision checking, not a full motion planner.
- The robots do not check collisions against each other (their cells do not overlap).
- Products are rigid; the carton forming is a scaling animation, not a folding simulation.
- The interface is designed for windows of at least about 1400 x 760 points.
- Many feature parts are animated nodes drawn one by one (worker body parts, AS/RS bins, overhead carriers and frames), so the draw count has grown.

| Feature | Main limitations |
|---|---|
| AGV fleet | one raw mission at a time, so about half of the AS/RS bins expire and raw requests merge; full-route reservation blocks opposite traffic; spacing uses circles and inflated boxes |
| Workers | no avoidance between workers or of AGVs (AGVs do stop for workers); feet can slide (no leg IK); the operator stands outside the control-room glass, which has no door |
| AS/RS | one bin per slot, no SKUs; inbound bins appear at the lane entry; stock stays near the reorder point |
| Welding | the operator is not modelled; the workpiece is not an obstacle for Robot03; sparks bounce on three horizontal planes only |
| Overhead conveyor | steep drop ramps (peak slope 3.3); the chain drives the dipped free track directly; the unload-to-rack transfer is a timer |
| OEE and maintenance | wear grows linearly with load; nameplate cycle times are constants; MTBF and MTTR are since reset only |
| Energy and heat map | power constants are plausible orders of magnitude, not measured data; no regenerative braking; belts partly hide the floor heat map |
| Orders | no look-ahead setup and fixed setup times; the batching guard is a fixed count of 4; the product tracking table shows the housing, not the SKU |
| SSAO | the prepass is a second geometry pass; half-resolution fringes on thin edges; screen-space only |
| Bloom and reflections | linear-space MSAA resolve; one constant floor roughness; only on-screen objects are reflected; the tread-plate map applies to all galvanised steel |
| Cascades, shafts, day/night | cascade 0 draws per node; the shaft march has no scene depth, so a beam can glow through a machine inside it; solar time only, fixed date |
| Video wall | no anisotropic filtering in GL 3.3 core; UI lines are not antialiased in the texture; product dots move in 8 Hz steps |
| CI | no `-Werror` yet; Windows runs no GL code; llvmpipe checks shader compilation and GL errors, not performance |

## 22. Future enhancements

- Point-light shadows; roughness maps from Blender.
- Instanced rendering for rollers, rack loads and the animated feature parts to cut draw calls further.
- RRT or potential-field path planning for arbitrary pick and place targets.
- Robot-to-robot collision checks and shared work zones.
- A second AGV drop stand at C1 so every AS/RS bin is collected; workers that avoid each other and AGVs, with leg IK.
- Look-ahead and sequence-dependent setups for the order dispatcher; SKU-aware storage in the AS/RS.
- Saving and replaying production runs; exporting statistics to CSV.
- Connecting the dashboard to real PLC data (OPC UA) to turn the simulation into a live digital twin.

## 23. Conclusion

The project delivers a complete, connected industrial factory simulation in which every computer-graphics concept of the course does visible work: matrices place and animate hundreds of parts, hierarchical transforms drive three six-axis robots, their tools and four walking workers, Bezier curves shape conveyors, AGV paths, trajectories and camera paths, kinematics turns target poses into joint angles, collision tests decide grasps and keep robots clear of structures, clipping draws the floor map, and the projection, Z-buffer and Blinn-Phong pipeline, extended with cascaded shadows, ambient occlusion, normal maps, HDR bloom, reflections and light shafts, renders the result. The plant around the line adds intralogistics, collaborative-robot safety and digital-twin analytics on the same deterministic core. The simulation is verified by 1,456,178 automated checks in 17 suites and a 900-second self-test, and it runs as a standalone C/OpenGL executable independent of Blender.

## 24. References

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
13. P. E. Hart, N. J. Nilsson, B. Raphael, "A Formal Basis for the Heuristic Determination of Minimum Cost Paths", *IEEE Transactions on Systems Science and Cybernetics*, 1968 (A*).
14. E. G. Coffman, M. J. Elphick, A. Shoshani, "System Deadlocks", *ACM Computing Surveys*, 1971.
15. ISO/TS 15066:2016, *Robots and robotic devices: Collaborative robots*.
16. ISO 10816-1, *Mechanical vibration: Evaluation of machine vibration by measurements on non-rotating parts*.
17. S. Nakajima, *Introduction to TPM: Total Productive Maintenance*, Productivity Press, 1988 (OEE).
18. J. R. Jackson, "Scheduling a Production Line to Minimize Maximum Tardiness", Research Report 43, UCLA, 1955 (EDD).
19. M. Mittring, "Finding Next Gen: CryEngine 2", SIGGRAPH 2007 course notes (screen-space ambient occlusion).
20. E. Lengyel, "Computing Tangent Space Basis Vectors for an Arbitrary Mesh", 2001.
21. J. Jimenez, "Next Generation Post Processing in Call of Duty: Advanced Warfare", SIGGRAPH 2014 (bloom downsample and Karis average).
22. C. Schlick, "An Inexpensive BRDF Model for Physically-based Rendering", *Computer Graphics Forum*, 1994.
23. R. Dimitrov, "Cascaded Shadow Maps", NVIDIA, 2007.
24. L. G. Henyey, J. L. Greenstein, "Diffuse Radiation in the Galaxy", *Astrophysical Journal* 93, 1941.
25. J. A. Duffie, W. A. Beckman, *Solar Engineering of Thermal Processes*, Wiley (solar declination and hour angle).
