# Viva Preparation: Questions and Answers

Answers refer to the code so you can open the file and show it.

## Project and architecture

**1. What does the project do?**
It simulates an automated factory in C with OpenGL 3.3: a line with two six-axis robots, a CNC machine, assembly, inspection, sorting, packaging and palletising, plus AGVs, an AS/RS, a welding cell with a third robot, an overhead conveyor, walking workers and digital-twin analytics (OEE, maintenance, energy, orders). The factory is modelled in Blender with Python, exported as GLB and loaded by the C program. The graphics and robotics algorithms are written by hand in C.

**2. Why is Blender used if the assessment is C/OpenGL?**
Blender only produces the geometry, materials and layout markers. The running program does not need Blender: it loads `blender/exports/*.glb`, builds its own matrices, does its own kinematics and simulation and renders with OpenGL.

**3. How do the Blender scripts and the C program agree on positions?**
All positions live in `blender/layout.py`. The generator exports empties such as `Path_C1_Start` or `Spot_CNC_Fixture`; `scene_build_layout()` in `factory_scene.c` reads them back. Robot joint offsets are read from the joint nodes' local translations. There is one source of truth.

**4. Which libraries are used, and for what?**
GLFW (window and input), GLAD (loads OpenGL function pointers), cgltf (parses the glTF file only), stb_image (decodes PNG textures), stb_image_write (screenshots), stb_truetype (font rasterisation). Matrices, transformations, curves, kinematics, collision and clipping are our own code.

**5. Why is the simulation separate from rendering?**
`factory_core` has no OpenGL dependency. That makes it testable without a GPU, keeps the simulation deterministic and lets the renderer change without touching the logic.

**6. What is a fixed time step and why use it?**
The simulation always advances by `SIM_DT = 1/120 s`. Elapsed wall time is accumulated and consumed in whole steps. Results do not depend on the frame rate, and the same seed gives the same run (`test_determinism`).

## Transformations

**7. Why 4 x 4 matrices for 3D?**
Homogeneous coordinates let translation be a matrix product, so translation, rotation, scaling and projection compose into one matrix.

**8. What does w = 0 mean?**
A direction. Translation does not affect it: `mat4_transform_direction()`.

**9. Write the rotation matrix about Y.**
`[[c, 0, s], [0, 1, 0], [-s, 0, c]]` in the upper 3 x 3. See `transform_rotation_y()`.

**10. Is matrix multiplication commutative? Show it in the project.**
No. `test_multiplication_order` shows that T(5,0,0) R_z(90) maps (1,0,0) to (5,1,0), but R_z(90) T(5,0,0) maps it to (0,6,0).

**11. In what order is a node's transform built?**
M = T R S: scale first, then rotate, then translate (`transform_trs()`).

**12. Where is scaling used?**
The packaging machine erects a carton by scaling the carton model in Y from 0 to 1 (`scene_submit_products()`).

**13. How do you rotate about a point that is not the origin?**
T(p) R T(-p): move the pivot to the origin, rotate, move back (`transform_rotate_about_point()`).

**14. Why transform normals with the inverse-transpose?**
Under non-uniform scaling the model matrix would tilt normals off the surface. (M^-1)^T keeps them perpendicular (`mat4_normal_matrix()`, `test_normal_matrix`).

**15. Row-major or column-major?**
Column-major, like OpenGL: element (row r, column c) is at `m[c*4 + r]`, so matrices upload with `transpose = GL_FALSE`.

## Hierarchical modelling and kinematics

**16. What is hierarchical modelling?**
Each part has a local transform relative to its parent; world = parent world x local. Moving the shoulder moves everything after it. See `model_update_world()`.

**17. How is a robot joint animated?**
The joint node's local matrix becomes rest x R(axis, q). The rest matrix is the joint offset (`scene_apply()`).

**18. State forward kinematics.**
T0-6 = Base A1(q1) ... A6(q6) T_tcp with A_i = T(offset_i) R(axis_i, q_i) (`kin_forward()`).

**19. What is the Jacobian?**
It maps joint velocities to TCP linear and angular velocity. For a revolute joint, column i is [z_i x (p_tcp - p_i); z_i] (`kin_jacobian()`).

**20. Why damped least squares and not the plain inverse?**
J may be singular or nearly so. dq = J^T (J J^T + lambda^2 I)^-1 e stays bounded near singularities; lambda trades accuracy for stability.

**21. How are joint limits handled?**
Each IK iteration clamps the angles (`kin_clamp_to_limits()`). The swing planner also picks the rotation direction that keeps J1 inside its range.

**22. How accurate is the IK?**
Tolerances are 0.5 mm and 0.002 rad. In operation it usually converges in 1 or 2 iterations because it starts from the previous step's solution. Shown live on the Robot Lab screen.

**23. Describe the pick-and-place sequence.**
Approach above the part, descend, open, close until contact, attach, lift, transport, lower, open, release, retreat, return home (`robot.c`).

**24. How does a held part follow the gripper?**
At grasp: G = T_tcp^-1 P. Each step: P = T_tcp G. That is a child transform of the TCP.

## Curves

**25. Write the cubic Bezier formula.**
B(t) = (1-t)^3 P0 + 3(1-t)^2 t P1 + 3(1-t) t^2 P2 + t^3 P3.

**26. What properties make Bezier curves useful?**
They pass through P0 and P3; the tangents there point to P1 and P2; the curve stays inside the convex hull of the control points; evaluation is cheap and stable (de Casteljau).

**27. How do products move at constant speed along a curve?**
t is not proportional to distance. A 64-sample arc-length table is inverted by binary search (`bezier_path_param_at_distance()`).

**28. How is a quarter circle made with a Bezier?**
P1 and P2 sit k R along the end tangents, k = 0.5523. The CV conveyor is built this way; the length error is about 0.014 %.

## Viewing, projection and depth

**29. What does the look-at matrix do?**
It builds the camera basis (side, up, -forward) and expresses world points in it, eye at the origin (`mat4_look_at()`).

**30. Explain the perspective matrix parameters.**
Field of view, aspect ratio, near and far planes. It maps the view frustum to the cube [-1,1]^3 after division by w.

**31. Perspective versus orthographic?**
Perspective shrinks distant objects (division by w = -z); orthographic keeps parallel lines parallel. Press O to compare.

**32. How does picking a station with the mouse work?**
The cursor's NDC is unprojected through (P V)^-1 at depths -1 and 1 to make a ray, then tested against each station's AABB with the slab method (`camera_ray()`, `ray_aabb()`).

**33. How does the Z-buffer remove hidden surfaces?**
Each pixel stores the nearest depth so far. A new fragment is kept only if its depth is less (GL_LESS). Order of drawing does not matter for opaque objects.

**34. Why draw transparent objects last with depth writes off?**
Glass must blend with what is behind it; writing its depth would hide objects drawn later.

**35. How is the outside view into the building achieved?**
Walls and roof are single-sided and face inwards. From outside their front faces point away, so back-face culling removes them.

## Collision and clipping

**36. AABB versus OBB?**
An AABB is aligned to the world axes (cheap, loose for rotated objects). An OBB has its own axes and fits rotated parts such as robot links and gripper jaws.

**37. Explain the separating axis theorem for boxes.**
Two convex shapes are disjoint if and only if their projections on some axis do not overlap. For boxes, testing 15 axes is sufficient: 3 + 3 face normals and 9 edge cross products (`obb_overlap()`).

**38. How does the gripper know it has gripped the part?**
While closing, each step tests the jaw OBBs against the part's OBB. On first overlap the jaws stop and the grasp is confirmed; no contact raises a grasp-failed alarm.

**39. Where are obstacles defined?**
In Blender, objects carry an `obstacle` custom property. It is exported as glTF extras; the C loader collects their world AABBs (64 in the factory, at most `SIM_MAX_OBSTACLES` = 128; more stops start-up with a message).

**40. Explain Cohen-Sutherland.**
Region codes (left, right, bottom, top) per end point. Both zero: accept. Common bit: reject. Otherwise clip one outside end point to a boundary and repeat. Used for the dashboard floor map.

## Lighting and rendering

**41. What are the terms of Blinn-Phong?**
Ambient, diffuse k_d (N.L) and specular k_s (N.H)^n with the half vector H = normalise(L + V).

**42. How do shadows work?**
Depth is rendered from the light into a shadow map. A fragment is in shadow when its light-space depth is greater than the stored depth. A small bias prevents self-shadowing acne and 3 x 3 PCF softens edges. There are two cascades: a sharp map for the first 8 m in front of the camera and the whole-hall map (question 81).

**43. What is static batching?**
Geometry that never moves is pre-transformed to world space and merged per material at load time. 488 of the 927 nodes of `factory.glb` merge into 68 draws.

**44. How are conveyor belts animated without moving geometry?**
The belt's texture coordinates are offset by the belt travel (`u_uv_offset`), and rollers rotate by travel / radius.

## Simulation

**45. List the product states.**
RAW_MATERIAL, PICKING, MACHINING, ASSEMBLY, INSPECTION, SORTING, PACKAGING, COMPLETED, REJECTED. Illegal transitions are refused (`product_transition()`).

**46. How do conveyors avoid collisions between products?**
Products on a belt are processed front first; each may only advance to the previous product's position minus a pitch, to the belt end, or to a closed gate.

**47. What does the emergency stop do?**
Everything freezes in place, all stations report STOPPED, and Resume is refused until the stop is released (`test_emergency_stop_and_reset`).

**48. How is correctness tested?**
17 test programs with 1,456,178 checks: matrices, Bezier, collision and clipping, kinematics, production (including a 900-second run that must complete parts with zero collisions and zero IK failures) and one suite per advanced feature. `--selftest` runs the whole plant with the real exported layout and also requires part and frame conservation. CI repeats the tests on Linux, Windows and macOS.

**49. How did you make the program faster, and how do you know it worked?**
Measure first: `factory --bench` renders five fixed views with fixed content and prints the frame rate and the GPU time of each pass (timer queries). A CPU sample showed the CPU mostly waiting for the GPU, so the work went into GPU cost: the static part of the shadow map is drawn once and copied each frame, lamps that cannot reach a fragment are skipped, the shadow map uses 16-bit depth, opaque materials use a shader without `discard` so the tile-based GPU can skip hidden fragments, and the shadow map is drawn before the window is cleared so the window's multisampled buffers are not stored and reloaded mid-frame. Each change was compared A/B over three runs; together frame time fell from 17.7 ms to 13.4 ms (57 to 74 fps) with identical output. These numbers were measured before the advanced features were merged; the frame is to be re-measured after the batching work.

## Advanced features

Details for each feature are in `docs/features/`.

**50. Why is A* with the Euclidean heuristic optimal on the AGV roadmap?**
Every lane is straight, so its length is at least the distance between its ends. The heuristic never overestimates and is consistent, so the first time the goal is taken from the open set its cost is minimal. `agv_astar()`; `test_astar` compares it with exhaustive search for all 462 node pairs.

**51. How do you guarantee that the AGVs never deadlock?**
Deadlock needs mutual exclusion, hold-and-wait, no preemption and circular wait. A mission reserves all nodes and segments of its route at once (`try_reserve()` in `agv.c`), and a waiting AGV holds only a start node that no other route uses. Hold-and-wait on shared resources is impossible, so no cycle can form.

**52. Why a cubic Bezier for AGV corners, and why arc length?**
With P1 and P2 on the lanes at 2/3 of the cut-back, the curve is tangent to both lanes, so the heading is continuous. The parameter t is not proportional to distance; the arc-length table gives the planned speed and makes the curvature limit v = sqrt(a_lat / kappa) meaningful (`agv_corner_fillet()`).

**53. How does the AGV safety scanner decide to stop or slow down?**
It transforms each body into the AGV's motion frame and measures its distance to the 0.6 m protective and 1.5 m warning rectangles ahead of the bumper: inside protective it stops, inside warning it caps the speed at 30 % (`agv_scan_body()`).

**54. Why does rotating a worker's thigh move the shin and foot?**
world(child) = world(parent) x local(child). The shin and foot are expressed in the thigh's frame, and each child's rest translation is its joint offset with identity rest rotation, so they turn about the hip (`worker_root_transform()`, `workers_scene.c`).

**55. How is the worker's pelvis height found without IK?**
Planar FK of both legs gives L1 cos(hip) + L2 cos(hip - knee) + ankle height; the longer leg is the stance leg, so the pelvis sits that high. This gives the natural bob of walking (`worker_pelvis_height()`).

**56. Why scale the robot's time step for safety instead of changing its trajectory?**
Path, IK targets and collision checks are the same functions of robot time, so safety cannot create collisions or unreachable poses. At scale 0 robot time stops and the exact pose is held; the ramp limits deceleration to 2 per second (`workers_speed_scale()`, `update_robots()`).

**57. When does the AS/RS crane use a triangular velocity profile?**
When D < v^2/a the axis must start braking before it reaches v. The peak is sqrt(D a) and T = 2 sqrt(D/a) (`asrs_profile_time()`).

**58. Why is the crane's time to a slot max(t_x, t_z) and not the sum?**
Travel and lift are independent drives that start together; the crane is in position when the slower one finishes. The forks wait for both, so their times add (`asrs_predicted_cycle_time()`).

**59. What does a dual-command cycle save?**
One empty trip: a store and a retrieval share one round trip from the P&D lanes instead of two single cycles.

**60. Why does the welding torch keep a constant angle while the joints change a lot between seams?**
The target is a full 6D pose built from the seam frame: the axis is -cos(phi) n + sin(phi) t with a 12 degree push angle, and the roll follows the radial direction from the base. DLS IK reproduces that tool orientation on every seam (`welding_torch_pose()`).

**61. Why joint-space moves between seams but Cartesian lines on the seam?**
On the seam the path matters (straight line plus weave at constant speed), so IK tracks it every step. Between seams only the end pose matters; interpolating joints from one converged IK solution is smooth and avoids singular Cartesian paths.

**62. Why semi-implicit Euler for the sparks, and why is it stable?**
The new velocity moves the position. Drag -k v only removes energy and bounces scale the normal speed by e < 1, so speeds never grow; the test checks that no spark exceeds its emission speed or falls through a surface (`particles_update()`).

**63. Why parameterise the overhead loop by arc length?**
On the quarter turns equal steps in t are not equal distances. Carriers advance s by v dt and look up t in the arc-length table, so the chain speed and the carrier spacing are constant in metres (`overhead_point()`).

**64. How do you prove that accumulating carriers never overlap?**
Each advance is a_i = min(w_i, a_ahead + gap_i - d_min), so the new gap gap_i + a_ahead - a_i is at least d_min. One backward pass from the carrier with the smallest wanted move settles all advances; the 1-hour test measures a minimum gap of 1.300 m (`overhead_step()`).

**65. What makes the conveyor power-and-free rather than a plain chain?**
The chain always moves, but a carrier couples to it only through a dog. Stopping knocks it off its dog while the chain and the other carriers keep going; it restarts when the next dog reaches it.

**66. Why is OEE the product A x P x Q?**
Each factor removes one class of loss from the planned time: stops, slow cycles and bad parts. The product equals good parts x ideal cycle time / planned time, the share of planned time spent making good parts at full speed (`oee_compute()`).

**67. How is the remaining useful life computed, and why is it biased?**
Least squares fits v = a + b t to the last 90 vibration samples; RUL = (v_limit - v(now)) / b. Vibration grows with wear squared, so the straight-line extrapolation overestimates life by (1 + w) / 2w, and the 240 s warning horizon compensates (`maint_fit_line()`, `maint_rul()`).

**68. Why integrate the bearing temperature exactly instead of with Euler?**
T = T_ss + (T - T_ss) e^(-dt/tau) is stable and exact for any step size; explicit Euler is unstable for dt > 2 tau (`maint_thermal_step()`).

**69. Why split energy integration steps at one-second boundaries?**
Each one-second bucket then receives exactly the energy of its own second, so trend samples and demand are exact for constant power whatever the step size (`energy_integrate()`).

**70. How is the 15-minute peak demand computed?**
A ring of 900 one-second energy buckets; demand is their sum divided by 900 s, updated each second, and the peak is the running maximum (`energy_step()`).

**71. Why does the heat map converge to w T / ln 2?**
It is the steady state of dH/dt = w - (ln 2 / T) H; the decay rate of a half-life T is ln 2 / T (`heatmap_decay()`, `heatmap_add_presence()`).

**72. Why does EDD beat FIFO on due dates, and when does SPT win?**
EDD minimises the maximum lateness on a single machine (Jackson's rule); FIFO ignores due dates. SPT minimises mean flow time, so it gives short lead times, but long orders with early due dates can wait. In the 3600 s comparison EDD with batching had the best on-time rate (71 %) and SPT the shortest lead without batching (`orders_next_release()`).

**73. How does the simulation know an order is complete when parts can be rejected?**
Each released part carries its order and variant. The pallet counts it good, the reject bin counts it rejected, and the spawner releases while q - released + rejected > 0, so a reject creates exactly one replacement. The order completes when good = q, and its WIP is then zero.

**74. Why does batching shorten lead times although it breaks the FIFO or EDD order?**
Every variant change costs a 9 s tool change and a 6 s purge on the bottleneck CNC cell. Fewer changeovers free capacity and shorten the queue for all orders; the cap of 4 orders in a row stops other variants from starving.

**75. Why does the SSAO kernel use a hemisphere, with samples scaled towards the centre?**
A sphere would put half the samples inside the surface. Nearby geometry covers a larger solid angle and occludes more, so concentrating samples near the point gives contact shadows with only 16 samples (`ssao_kernel_generate()`).

**76. What do the SSAO noise texture and the 4 x 4 blur do together?**
The 4 x 4 noise rotates the kernel per pixel, turning banding into high-frequency noise. A 4 x 4 blur averages exactly one tile, so every pixel sees all 16 rotations; the depth weight keeps the blur inside one surface (`ssao_blur.frag`).

**77. Why store the handedness w with the tangent?**
UVs can be mirrored, so dP/dv may point along -(n x t). With w = sign((n x t) . B) the shader rebuilds b = w (n x t) without storing a third vector (`tangents_compute()`).

**78. Why are normal maps uploaded as linear textures?**
They store vector components, not colours. An sRGB decode would bend every normal.

**79. Why tone map after bloom instead of in the scene shader?**
Bloom needs the real HDR energy above 1.0 to find bright sources. After tone mapping everything is in [0, 1], and a lamp could not be told apart from white paint (`post_composite.frag`).

**80. How does the screen-space reflection march stay correct in perspective?**
View-space z is not linear in screen space, but z/w and 1/w are. Both are interpolated linearly along the screen segment and z = (z/w) / (1/w) (`post_ssr.frag`).

**81. Why does shadow cascade 0 use a bounding sphere instead of a tight box?**
The sphere has the same size for every camera orientation, so the texel size never changes. Snapping its centre to whole texels in a light frame anchored at the origin moves the map in texel steps only, which removes shimmering (`daylight_slice_sphere()`, `daylight_snap()`).

**82. Why is the cascade split 8 m and not 25 m?**
Texel size is 2r / 2048 with r close to the split. The whole-hall map already has 11.9 mm texels; a 25 m slice would give 23 mm, worse than the hall map, while 8 m gives 7.5 mm (`CSM_SPLIT_DISTANCE` in `renderer.c`).

**83. What does the Henyey-Greenstein phase function model, and why g = 0.35?**
The angular distribution of light scattered by dust. g > 0 favours forward scattering, so beams are brightest looking towards the sun; a small g keeps them visible from the side without a white-out (`shafts.frag`).

**84. How is the sun's position computed?**
Declination from the day of year, hour angle h = 15 degrees x (t - 12), then sin(elevation) = sin(delta) sin(phi) + cos(delta) cos(phi) cos(h) at latitude 45 degrees N. Noon gives 54.3 degrees (`daylight_sun_angles()`).

**85. Why render the video wall into a texture instead of drawing the UI in 3D?**
Drawing the 2D immediate-mode UI once into a framebuffer object makes it an ordinary emissive texture that depth test, fog, bloom and mipmapping handle like any material, and the layout runs at 8 Hz, independent of the frame rate (`video_wall.c`).

**86. Why must the render-to-texture pass run before the window is cleared?**
A framebuffer switch between the window clear and the end of the UI splits the window render pass on tile-based GPUs: the buffers are stored and reloaded (about 2 ms here). It runs next to the shadow and SSAO passes (`frame()` in `application.c`).

**87. Why do the screen textures need mipmaps, rebuilt on every update?**
From far away one pixel covers many texels and sampling only level 0 makes text sparkle. Trilinear filtering reads the level that matches the pixel footprint; the levels are averages of level 0, so they are stale after each redraw and rebuilt with `glGenerateMipmap`.

**88. Why does CI run the application under Xvfb with LIBGL_ALWAYS_SOFTWARE=1?**
CI runners have no GPU or display. Xvfb provides an X server in memory and Mesa's llvmpipe implements OpenGL on the CPU, so the 3.3 core context, shader compilation and the self-test really run (`.github/workflows/ci.yml`).

**89. Why can results differ between macOS and Linux with the same seed?**
AppleClang on arm64 fuses multiply-add into FMA (one rounding instead of two), GCC in ISO mode does not, and libm functions may differ by one ulp. The simulation is deterministic per build, so tests assert ranges, conservation and same-machine determinism.

**90. Why is `float a[n]` with `const int n` a portability problem?**
In C a `const int` is not a constant expression, so the array is a variable-length array. VLAs are optional in C11 and MSVC does not implement them.
