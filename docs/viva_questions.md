# Viva Preparation: Questions and Answers

Answers refer to the code so you can open the file and show it.

## Project and architecture

**1. What does the project do?**
It simulates an automated factory in C with OpenGL 3.3: two six-axis robots, a CNC machine, assembly, inspection, sorting, packaging and palletising. The factory is modelled in Blender with Python, exported as GLB and loaded by the C program. The graphics and robotics algorithms are written by hand in C.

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
In Blender, objects carry an `obstacle` custom property. It is exported as glTF extras; the C loader collects their world AABBs (40 in the factory).

**40. Explain Cohen-Sutherland.**
Region codes (left, right, bottom, top) per end point. Both zero: accept. Common bit: reject. Otherwise clip one outside end point to a boundary and repeat. Used for the dashboard floor map.

## Lighting and rendering

**41. What are the terms of Blinn-Phong?**
Ambient, diffuse k_d (N.L) and specular k_s (N.H)^n with the half vector H = normalise(L + V).

**42. How do shadows work?**
Depth is rendered from the light into a shadow map. A fragment is in shadow when its light-space depth is greater than the stored depth. A small bias prevents self-shadowing acne and 3 x 3 PCF softens edges.

**43. What is static batching?**
Geometry that never moves is pre-transformed to world space and merged per material at load time. 640 factory nodes draw in 52 calls.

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
Five test programs with 527 checks: matrices, Bezier, collision and clipping, kinematics, production (including a 900-second run that must complete parts with zero collisions and zero IK failures). `--selftest` repeats the run with the real exported layout.

**49. How did you make the program faster, and how do you know it worked?**
Measure first: `factory --bench` renders five fixed views with fixed content and prints the frame rate and the GPU time of each pass (timer queries). A CPU sample showed the CPU mostly waiting for the GPU, so the work went into GPU cost: the static part of the shadow map is drawn once and copied each frame, lamps that cannot reach a fragment are skipped, the shadow map uses 16-bit depth, opaque materials use a shader without `discard` so the tile-based GPU can skip hidden fragments, and the shadow map is drawn before the window is cleared so the window's multisampled buffers are not stored and reloaded mid-frame. Each change was compared A/B over three runs; together frame time fell from 17.7 ms to 13.4 ms (57 to 74 fps) with identical output.
