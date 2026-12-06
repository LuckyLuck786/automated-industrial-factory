# Computer Graphics Algorithms

Every algorithm below is implemented by hand in C. Each section gives the mathematics, the function that implements it and where the factory uses it. Matrices are 4 x 4 homogeneous, column-major (OpenGL convention), acting on column vectors: $p' = M\,p$.

## 1. 3D translation

$$
T(t_x,t_y,t_z)=\begin{bmatrix}1&0&0&t_x\\0&1&0&t_y\\0&0&1&t_z\\0&0&0&1\end{bmatrix}
$$

A point $(x,y,z,1)$ moves by $t$; a direction $(x,y,z,0)$ is unchanged because its $w = 0$.

- Code: `transform_translation()` in `src/transformations.c`.
- Used for: products on conveyors, the CNC door lift and spindle-head plunge, the sorter pusher stroke, the palletiser gantry axes, robot joint offsets, gripper jaw travel.

## 2. 3D rotation

About X, Y and Z by angle $\theta$ ($c = \cos\theta$, $s = \sin\theta$):

$$
R_x=\begin{bmatrix}1&0&0&0\\0&c&-s&0\\0&s&c&0\\0&0&0&1\end{bmatrix}\quad
R_y=\begin{bmatrix}c&0&s&0\\0&1&0&0\\-s&0&c&0\\0&0&0&1\end{bmatrix}\quad
R_z=\begin{bmatrix}c&-s&0&0\\s&c&0&0\\0&0&1&0\\0&0&0&1\end{bmatrix}
$$

About an arbitrary unit axis $k$ (Rodrigues):

$$
R = c\,I + s\,[k]_\times + (1-c)\,k k^T
$$

- Code: `transform_rotation_x/y/z()`, `transform_rotation_axis()`, `transform_from_quaternion()`.
- Used for: robot joints (axes Y, -Z, -Z, X, -Z, X), the CNC spindle (Y), conveyor rollers (local -Z), product headings (Y).
- Tested: 90-degree rotations map axes correctly, $R^T R = I$, 120 degrees about (1,1,1) cycles the axes.

## 3. 3D scaling

$$
S(s_x,s_y,s_z)=\operatorname{diag}(s_x,s_y,s_z,1)
$$

- Code: `transform_scaling()`.
- Used for: the packaging machine erects each carton by scaling the carton model with $S(1, s, 1)$, $s$ growing from 0 to 1. Normals then need the inverse-transpose (section 13).

## 4. Composite transformations

$M = M_1 M_2 \cdots M_n$; the right-most matrix acts first. Order matters:

$$
T(5,0,0)\,R_z(90^\circ)\,(1,0,0)^T = (5,1,0), \qquad R_z(90^\circ)\,T(5,0,0)\,(1,0,0)^T = (0,6,0)
$$

A node pose is $M = T\,R\,S$ (scale, then rotate, then translate). Rotation about a pivot $p$ is $T(p)\,R\,T(-p)$.

- Code: `mat4_multiply()` (triple loop), `transform_composite()`, `transform_trs()`, `transform_rotate_about_point()`.

## 5. Hierarchical modelling

Each node stores a local matrix; its world matrix is its parent's world matrix times its local matrix:

$$
W_i = W_{\text{parent}(i)}\,L_i
$$

The loader stores nodes parent-first, so one forward pass updates the whole tree (`model_update_world()`). Animation only writes local matrices: $L_i = L_i^{\text{rest}}\,\Delta_i$.

| Hierarchy | Chain |
|---|---|
| Robot | Base, J1 turret, J2 upper arm, J3 elbow, J4 forearm, J5 wrist, J6 flange, then housing, jaws and TCP |
| Gantry | Bridge (x), carriage (z), head (y), suction TCP |
| CNC | Spindle head (x, y), spindle (rotation) |
| Conveyor | Frame, belt (UV scroll), rollers (spin) |

A part held by a robot is attached by a fixed offset: at grasp time $G = T_{tcp}^{-1}\,P$, then every step $P = T_{tcp}\,G$.

## 6. Cubic Bezier curves

$$
B(t) = (1-t)^3 P_0 + 3(1-t)^2 t\,P_1 + 3(1-t)t^2 P_2 + t^3 P_3, \quad t\in[0,1]
$$

$$
B'(t) = 3(1-t)^2 (P_1-P_0) + 6(1-t)t\,(P_2-P_1) + 3t^2 (P_3-P_2)
$$

De Casteljau evaluation (three rounds of linear interpolation) gives the same point and is used as a cross-check.

**Arc-length parameterisation.** Moving at constant speed needs $t(s)$. The curve is sampled at 65 points to build a table of cumulative length; `bezier_path_param_at_distance()` inverts it by binary search and linear interpolation.

- Code: `src/bezier.c`.
- Used for: the 90-degree roller curve CV (quarter circle, $P_1 = P_0 + kR\,\hat{x}$, $P_2 = P_3 + kR\,\hat{y}$, $k = 0.5523$: length error 0.014 %, radial error 0.028 %), the robot's vertical lift profile (1D Bezier), robot lab moves, the gantry transfer arc, camera flights and the cinematic dolly paths.

## 7. Forward kinematics

Joint $i$ has an offset $o_i$ (read from the Blender model) and an axis $a_i$:

$$
A_i(q_i) = T(o_i)\,R(a_i, q_i)
$$

$$
T_0^6 = \text{Base}\;A_1(q_1)\,A_2(q_2)\,A_3(q_3)\,A_4(q_4)\,A_5(q_5)\,A_6(q_6)\;T(o_{tcp})
$$

| Joint | Offset (m) | Axis | Limits (deg) |
|---|---|---|---|
| J1 base | (0, 0.37, 0) | +Y | -185 to 185 |
| J2 shoulder | (0.20, 0.45, 0) | -Z | -75 to 115 |
| J3 elbow | (0, 0.90, 0) | -Z | -120 to 150 |
| J4 wrist roll | (0.30, 0.12, 0) | +X | -185 to 185 |
| J5 wrist pitch | (0.62, 0, 0) | -Z | -125 to 125 |
| J6 tool roll | (0.14, 0, 0) | +X | -350 to 350 |
| TCP | (0.26, 0, 0) | | |

- Code: `kin_joint_local()`, `kin_forward()` in `src/kinematics.c`.
- Tested against hand-computed poses: q = 0 gives TCP (1.52, 1.84, 0); J1 = 90 deg gives (0, 1.84, -1.52); J2 = 90 deg gives (1.22, -0.50, 0); J5 = 90 deg points the tool straight down.

## 8. Inverse kinematics (damped least squares)

Pose error between the current TCP frame $C$ and the target $D$: position $e_p = p_D - p_C$, orientation $e_o = \tfrac12 \sum_{k=1}^{3} c_k \times d_k$ (columns of the rotation parts).

Geometric Jacobian, one column per joint, with joint axis $z_i$ and joint origin $p_i$ in world space:

$$
J_i = \begin{bmatrix} z_i \times (p_{tcp} - p_i) \\ z_i \end{bmatrix}
$$

Damped least squares update, with $w$ weighting rotation against position and $\lambda = 0.04$:

$$
\Delta q = J^T \left(J J^T + \lambda^2 I\right)^{-1} e, \qquad e = \begin{bmatrix} e_p \\ w\,e_o \end{bmatrix}
$$

The 6 x 6 system is solved by Gaussian elimination with partial pivoting. Each step is limited to 0.15 rad and joints are clamped to their limits. Damping keeps the solution bounded near singularities, where the plain pseudo-inverse would produce huge joint velocities.

- Code: `kin_jacobian()`, `kin_inverse()`, `kin_solve_linear()`.
- Use: every simulation step the robot's Cartesian trajectory point is solved, warm-started from the previous angles (typically one or two iterations, error under 0.1 mm).
- Tested: Jacobian against finite differences, recovery of four random poses, a pick pose from home, an unreachable target that respects limits.

## 9. Robot trajectory generation

Moves that carry a part swing about the robot base in cylindrical coordinates $(r, \varphi, y)$: retract to a safe radius of 1.0 m, rotate, extend. The radius and angle blend with overlapping smoothstep curves and the height follows a 1D cubic Bezier that lifts 12 cm mid-move. The swing direction is chosen so that J1 stays inside its limits. A rigid swing by $\Delta\varphi$ turns the part by $-\Delta\varphi$ about +Y; the wrist adds the remaining correction so the part arrives with the target heading. Vertical moves use smootherstep $6t^5 - 15t^4 + 10t^3$ (zero velocity and acceleration at both ends).

Pick-and-place sequence (`robot.c`): position above, descend, open gripper, close jaws, attach, lift, transport, lower, open, release, retreat, return home.

## 10. Collision detection

**AABB overlap**: intervals overlap on all three axes.

**AABB of a transformed box (Arvo)**: new centre $M c$; new half-extent $e'_i = \sum_j |M_{ij}|\,e_j$.

**OBB overlap (separating axis theorem)**: two convex boxes are disjoint if and only if some axis separates their projections. For boxes it is enough to test 15 axes: 3 face normals of A, 3 of B, and 9 cross products of edge directions. On axis $L$ the projected radii are $r_A = \sum_i e^A_i |a_i \cdot L|$, $r_B$ likewise, and the boxes are separated if $|t \cdot L| > r_A + r_B$.

**Ray-AABB (slab method)**: intersect the ray with the three slab pairs, keep the largest entry and smallest exit distance; a hit requires entry no later than exit.

| Use | Test |
|---|---|
| Gripper jaws closing on a part | jaw OBBs vs part OBB, jaws stop on contact |
| Robot links vs fences, machine walls, conveyors, tables | 5 link OBBs vs 64 obstacle AABBs per step |
| Robot03 vs the welding cell | link OBBs vs 11 static boxes and 11 turntable boxes re-boxed each step with Arvo's method |
| Robot lab collision guard | rejects a joint change that collides |
| Station picking with the mouse | ray vs zone AABB |
| Conveyor queueing | minimum gap along the path |

- Code: `src/collision.c`, `robot_check_collisions()`, `gripper_update()`.

## 11. Clipping (Cohen-Sutherland)

Each end point gets a 4-bit region code: left 0001, right 0010, bottom 0100, top 1000.

1. Both codes 0: accept the segment as it is.
2. `code0 & code1 != 0`: both ends lie on the same outside side, reject.
3. Otherwise intersect with the boundary of one outside end point, for example the top: $x = x_0 + (x_1-x_0)\frac{y_{max}-y_0}{y_1-y_0}$, replace that end point, recompute its code and repeat (at most four times).

- Code: `cs_outcode()`, `cs_clip_line()` in `src/clipping.c`.
- Used for: the dashboard floor map and the clipping demonstration page, which clip walls, conveyors, zone outlines and robot reach lines to the visible window and count accepted, clipped and rejected segments.

## 12. Viewing and projection

**Look-at** with forward $f = \frac{target - eye}{\lVert target - eye \rVert}$, side $s = \frac{f \times up}{\lVert f \times up \rVert}$, true up $u = s \times f$:

$$
V = \begin{bmatrix} s_x & s_y & s_z & -s\cdot eye \\ u_x & u_y & u_z & -u\cdot eye \\ -f_x & -f_y & -f_z & f\cdot eye \\ 0&0&0&1 \end{bmatrix}
$$

**Perspective** with $F = \cot(\text{fov}_y/2)$, aspect $a$, near $n$, far $f$:

$$
P = \begin{bmatrix} F/a&0&0&0\\0&F&0&0\\0&0&\frac{f+n}{n-f}&\frac{2fn}{n-f}\\0&0&-1&0 \end{bmatrix}
$$

**Orthographic** maps the box $[l,r]\times[b,t]\times[-n,-f]$ to the unit cube. Key O switches between the two.

Clip coordinates are $P\,V\,M\,p$; dividing by $w$ gives normalised device coordinates in $[-1,1]^3$. The orbit camera places the eye at $target + d\,(\cos\phi\sin\theta, \sin\phi, \cos\phi\cos\theta)$; the overview uses the isometric elevation $\phi = 35.264^\circ$.

- Code: `mat4_look_at()`, `mat4_perspective()`, `mat4_orthographic()` in `src/matrix.c`; `camera.c`.
- Also used inversely: the picking ray is $P^{-1}V^{-1}$ applied to the cursor's NDC at depths -1 and 1, and station labels are projected forward to screen pixels.

## 13. Normals under transformation

Normals transform with the inverse-transpose $N = (M^{-1})^T$ so they stay perpendicular to surfaces under non-uniform scaling (the erecting carton). `mat4_inverse()` uses cofactor expansion; `mat4_normal_matrix()` returns the inverse-transpose.

## 14. Hidden-surface removal (Z-buffer)

The depth buffer stores, per pixel, the depth of the nearest surface drawn so far. Each new fragment's depth is compared with the stored value (`glDepthFunc(GL_LESS)`): if nearer, it replaces both colour and depth; otherwise it is discarded. This resolves visibility per pixel in any drawing order, including intersecting objects. Transparent surfaces are drawn after all opaque geometry with depth testing on and depth writes off, so glass never hides what is behind it. The Depth/Light page shows the linearised depth buffer:

$$
z_{lin} = \frac{2nf}{f+n-z_{ndc}(f-n)}
$$

Back-face culling removes triangles facing away from the camera before rasterisation; the building's single-sided walls use it to create the cutaway view.

## 15. Lighting and shading (Blinn-Phong)

Per fragment in `shaders/factory.frag`:

$$
I = k_a I_a + \sum_{\text{lights}} \text{att} \cdot I_l \left[ k_d\,\max(N\cdot L, 0) + k_s\,\frac{n+8}{8\pi}\,\max(N\cdot H, 0)^n \right], \quad H = \frac{L+V}{\lVert L+V\rVert}
$$

- Ambient: hemisphere blend of a sky and a ground colour by $N_y$, darkened by ambient occlusion (section 30).
- Key light: directional sun through the skylights, shadowed; its direction, colour and intensity follow the day/night model (section 36).
- Point lights: the 8 lamps nearest the camera target, windowed falloff $\left(1 - (d/R)^2\right)^2$; the welding arc takes the last slot while it burns.
- Materials: base colour and texture, metallic (moves colour from diffuse to specular), roughness (mapped to the exponent $n = 2/r^4 - 2$), emissive (lamps, screens, beacons), tangent-space normal maps (section 31).
- Shadow mapping: depth from an orthographic light camera into a 4096 x 4096 16-bit texture (static casters cached, moving casters added each frame), plus a 2048 x 2048 near cascade (section 34); a fragment is lit when its light-space depth (minus a slope-scaled bias) is not greater than the stored depth; 3 x 3 percentage-closer filtering softens the edges.
- Output: linear HDR colour. Textures are sampled as sRGB, so lighting happens in linear space; ACES tone mapping and gamma 2.2 are applied in the composite after bloom (section 32).

Each term can be switched off on the Depth/Light page to show its contribution.

---

The sections below cover the advanced features. Each feature note in `docs/features/` has the full detail.

## 16. A* path search on the AGV roadmap

The roadmap is a directed graph: 22 nodes and 42 lanes, each lane a straight segment. A* expands the open node with the smallest

$$
f(n) = g(n) + h(n), \qquad g = \text{sum of lane lengths so far}, \quad h(n) = \lVert p_n - p_{goal} \rVert
$$

Because every lane is at least as long as the straight line between its ends, $h$ never overestimates (admissible) and satisfies $h(n) \le c(n, n') + h(n')$ (consistent), so the first time the goal is taken from the open set its $g$ is minimal. A loaded AGV may not pass through the pallet-pick node (it cannot drive under a pallet).

At load every lane is checked against the obstacle AABBs inflated by the AGV half width with the slab (Liang-Barsky) test in x-z: $t_0 = \max(\min(t_{lo}, t_{hi}))$, $t_1 = \min(\max(t_{lo}, t_{hi}))$ over the axes, hit if $t_0 \le t_1$.

- Code: `agv_astar()`, `agv_roadmap_validate()`, `agv_segment_hits_box()` in `src/agv.c`.
- Tested: A* against exhaustive search for all 462 node pairs (`test_astar`).

## 17. Bezier corner fillets and arc-length following

**AGV fillets.** At an interior node $C$ with unit directions $d_{in}$, $d_{out}$ and cut-back $c$:

$$
P_0 = C - c\,d_{in}, \quad P_1 = P_0 + \tfrac23 c\,d_{in}, \quad P_2 = P_3 - \tfrac23 c\,d_{out}, \quad P_3 = C + c\,d_{out}
$$

This is the quadratic Bezier with control point $C$, degree-elevated to a cubic, so it is tangent to both lanes (G1). $c = \min(1.0\text{ m}, 0.45 \times \text{shorter lane}, \text{node limit})$, and the node limit shrinks by 0.8 per step at load until the fillet clears the obstacles. Turns of 100 degrees or more are not filleted: the AGV stops and pivots.

**Worker corners** use the circle-like cubic $(enter,\ enter + k(C - enter),\ leave + k(C - leave),\ leave)$ with $k = 0.5523$ and cut distance $r = \min(0.7, 0.45 \times \text{shorter segment})$.

**Speed along the path.** Both follow the path by arc length $s$ with the table of section 6. The AGV speed target is

$$
v^* = \min\left(v_{cruise},\ \sqrt{2 a_d (S - s)},\ \min_k \sqrt{v_k^2 + 2 a_d (s_k - s)}\right), \qquad v_k = \sqrt{a_{lat}/\kappa_{max}}, \quad \kappa = \frac{|B' \times B''|}{|B'|^3}
$$

with $v \leftarrow v + \operatorname{clamp}(v^* - v, -a_d\,dt, a_a\,dt)$, $a_a = 0.5$, $a_d = 0.6$ m/s², $a_{lat} = 0.3$ m/s², cruise 1.2 m/s empty and 0.9 m/s loaded. Differential drive turns at $\omega = v\kappa$, wheel speeds $v \pm \omega b/2$.

- Code: `agv_corner_fillet()`, `agv_bezier_max_curvature()`, `target_speed()` in `src/agv.c`; `build_pieces()` in `src/workers.c`.

## 18. Reservation-based traffic control

Resources are roadmap nodes and physical lane segments (a->b and b->a share one). A mission reserves all nodes and segments of its route atomically before it moves and releases each once the vehicle centre has passed the next node. A waiting AGV holds only the node it stands on, and waiting happens only at route starts (docks, park spots, spur-end handoff spots) that no other route crosses.

Deadlock needs four conditions at once (Coffman): mutual exclusion, hold-and-wait, no preemption and circular wait. All-at-once reservation removes hold-and-wait on shared resources, so no circular wait can form. Adjacent nodes are at least 1.75 m apart and separated lanes at least 1.78 m, so AGVs on different reserved resources never touch.

**Safety scanner.** In the frame of the motion direction $m$ with the bumper $F$, a body (centre $p$, radius $\rho$) at $u = (p - F)\cdot m$, $w = (p - F)\cdot m_\perp$ is in a field of length $L$ and half width $W$ if the distance from $(u, w)$ to the rectangle $[0, L] \times [-W, W]$ is at most $\rho$. Protective field 0.6 m: stop. Warning field 1.5 m: speed limited to 30 %.

- Code: `try_reserve()`, `release_behind()`, `agv_scan_body()` in `src/agv.c`.
- Tested: `test_long_run_no_overlap` checks the OBB overlap of all AGV pairs every step for 3 simulated hours.

## 19. Forward-kinematics gait

Each worker is a 20-node hierarchy (pelvis root, spine, chest, neck, head, arms, legs) with 24 degrees of freedom; every child has identity rest rotation and its joint offset as rest translation:

$$
L_{part} = T(o_{part}) \prod_j R(a_j, q_j), \qquad root = T(x, h_{pelvis}, z)\,R_y(\psi)\,T(0, 0, sway)\,R_{pelvis}, \qquad W_i = W_{parent(i)}\,L_i
$$

The gait phase $\varphi \in [0, 1)$ advances at $d\varphi/dt = v / stride$ with $stride = 0.55 + 0.62v$ m. With the raised-cosine bump $b(\varphi; c, w) = \tfrac12(1 + \cos(\pi d / w))$ for periodic distance $d < w$:

$$
hip = 10^\circ + 20^\circ\cos 2\pi\varphi, \qquad knee = 3^\circ + 14^\circ\,b(\varphi; 0.12, 0.14) + 60^\circ\,b(\varphi; 0.70, 0.22)
$$

The right leg uses $\varphi + 0.5$ and the arms swing opposite the legs. The pelvis height comes from planar FK of both legs, the longer (stance) leg touching the floor:

$$
h_{pelvis} = hip\_drop + \max_{legs}\left(L_{thigh}\cos(hip) + L_{shin}\cos(hip - knee) + ankle\_height\right)
$$

- Code: `worker_gait_pose()`, `worker_pelvis_height()`, `worker_root_transform()` in `src/workers.c`.

## 20. Speed and separation monitoring

For each robot, $d$ is the minimum floor distance from any worker to the robot base, and the protective condition $P$ is a person inside the fence, an interrupted light curtain or a pending access request:

$$
target = \begin{cases} 0 & P \text{ or } d < 1.5\text{ m} \\ 0.30 & d < 3.0\text{ m} \\ 1 & \text{otherwise} \end{cases}
$$

The scale falls at most 2.0 per second (full speed to stop in 0.5 s) and rises at most 0.5 per second. The robot integrates its own time as `robot_update(rb, dt * scale)`: path, IK targets and collision checks are the same functions of robot time, so the safety function cannot create new collisions, and at scale 0 the pose is held exactly. A light curtain is interrupted when a worker's footprint disc (r = 0.28 m) overlaps the gate segment.

- Code: `workers_target_scale()`, `workers_ramp()`, `workers_speed_scale()` in `src/workers.c`; `update_robots()` in `src/simulation.c`.

## 21. Trapezoidal motion profiles and AS/RS cycle time

For a move of distance $D$ with velocity limit $v$ and acceleration $a$:

$$
T = \begin{cases} D/v + v/a & D > v^2/a \text{ (trapezoid)} \\ 2\sqrt{D/a} & \text{otherwise (triangle, peak } v_p = \sqrt{Da}) \end{cases}
$$

$$
s(t) = \begin{cases} \tfrac12 a t^2 & t < t_a \\ s(t_a) + v_p (t - t_a) & \text{cruise} \\ D - \tfrac12 a (T - t)^2 & \text{braking} \end{cases}, \qquad t_a = v_p / a
$$

Crane axes: travel 3.0 m/s and 2.0 m/s², lift 2.2 m/s and 2.0 m/s², forks 1.4 m/s and 3.0 m/s². Travel and lift start together and the forks wait for both, so each pick or deposit costs

$$
t_{stop} = \max(t_x, t_z) + 2\,t_{fork}(|y|) + t_z(2c), \qquad c = 0.04\text{ m}
$$

A single command has two stops and a dual command four. Storage picks the open slot with the smallest $\max(t_x, t_z)$; retrieval is FIFO.

- Code: `asrs_profile_time()`, `asrs_profile_distance()`, `asrs_predicted_cycle_time()`, `asrs_storage_slot()`, `asrs_retrieval_slot()` in `src/asrs.c`.
- Tested: the simulated cycle matches the formula within step quantisation (`test_single_cycle_time`).

## 22. Weave path and torch orientation

For a seam from $a$ to $b$ with surface normal $n$: $t = (b - a)/\lVert b - a \rVert$, $l = \operatorname{normalize}(t \times n)$. While the arc burns, with travelled distance $s$ ($\dot s = v$) and time since ignition $\tau$:

$$
p(s, \tau) = a + s\,t + A \sin(2\pi f \tau)\,l, \qquad A = 3\text{ mm}, \ f = 1.5\text{ Hz}, \ v = 10\text{ mm/s}
$$

The torch axis leans back by the push angle $\varphi = 12^\circ$: $x = \operatorname{normalize}(-\cos\varphi\,n + \sin\varphi\,t)$; $y = \operatorname{normalize}(r - (r \cdot x)\,x)$ with $r$ the radial direction from the robot base; $z = x \times y$. The 6D pose goes to the damped-least-squares IK of section 8 (line moves 40 iterations per step, point-to-point moves 250 iterations once). The turntable follows $\theta(t) = \theta_0 + \pi\,s(t/T)$ with smootherstep $s(u) = 6u^5 - 15u^4 + 10u^3$.

Sparks use semi-implicit Euler, $v \mathrel{+}= (g - k v)\,dt$, then $x \mathrel{+}= v\,dt$ ($k = 1.6$ s⁻¹); a bounce sets $v_n' = -e\,v_n$ ($e = 0.35$) and $v_t' = (1 - \mu)\,v_t$ ($\mu = 0.45$).

- Code: `welding_weave_point()`, `welding_torch_pose()`, `welding_turntable_angle()` in `src/welding.c`; `particles_update()` in `src/particles.c`.

## 23. Power-and-free accumulation

The overhead loop is 8 cubic Bezier segments followed by arc length. At the drop sections the running height is

$$
h(s) = H - (H - h_b)\,\text{smoothstep}\!\left(\frac{s - s_{in}}{s_a - s_{in}}\right) \ \text{(descent)}, \qquad \text{smoothstep}(u) = u^2(3 - 2u)
$$

flat at $h_b$ and mirrored on the ascent, so $h$ is $C^1$ ($H$ = 4.05 m, $h_b$ = 1.42 m). The chain position $c$ advances by $v\,dt$ and carries dogs at pitch $p = L/D$. An engaged carrier rides dog $k$: $s = (c + kp) \bmod L$. A free carrier waits; the next dog is $\phi = (s - c) \bmod p$ behind it and catches it during this step if $\phi \le v\,dt$.

Each carrier wants $w_i$ ($v\,dt$ engaged, 0 at a station, cut to the distance to a stop). Accumulation gives the actual advance

$$
a_i = \min\left(w_i,\ a_{ahead} + gap_i - d_{min}\right), \qquad d_{min} = 1.30\text{ m}
$$

The carrier with the smallest $w$ is never limited, so one backward pass from it settles every advance. The new gap is $gap_i + a_{ahead} - a_i \ge d_{min}$, so carriers never overlap or pass. An engaged carrier with $a_i < v\,dt$ is knocked off its dog and becomes free.

- Code: `overhead_height()`, `overhead_step()`, `overhead_gap()` in `src/overhead.c`.
- Tested: minimum gap 1.300 m over a 1-hour run, with conservation every step.

## 24. Overall equipment effectiveness

With planned time = time running or in emergency stop:

$$
A = \frac{run}{planned}, \qquad P = \min\left(1, \frac{ideal\ cycle \times total}{run}\right), \qquad Q = \frac{good}{total}, \qquad OEE = A\,P\,Q
$$

When $P < 1$, $OEE = good \times ideal\ cycle / planned$: the share of planned time spent making good parts at full speed. Each step books every station's state as run time or one downtime reason (idle = starved, waiting = blocked, fault, maintenance, setup, emergency stop). The line is down during an emergency stop or while any station is in fault or maintenance (a serial line stops with one machine); its count is completed + rejected, its good count is completed, and its ideal cycle is the larger of the release interval and the slowest station's ideal cycle. A ring of 60 buckets of 10 s gives the rolling 10-minute figures. $MTBF = run / failures$ and $MTTR = fault\ time / failures$, a failure being an entry into FAULT.

- Code: `oee_compute()`, `oee_step()`, `oee_station()`, `oee_line()`, `oee_mtbf()`, `oee_mttr()` in `src/oee.c`.

## 25. Least-squares trend and remaining useful life

Each wearing asset has $wear = load / life$ (spindle seconds at rated speed, robot joint travel $\sum|\Delta q|$, belt run seconds, pusher strokes) and a vibration sensor

$$
v_{rms} = v_{base} + (v_{CD} - v_{base})\,wear^2 + \sigma n, \qquad n \sim N(0, 1) \text{ (sum of 3 uniforms)}
$$

sampled at 1 Hz. Ordinary least squares over the last 90 samples:

$$
b = \frac{\sum (t - \bar t)(v - \bar v)}{\sum (t - \bar t)^2}, \qquad a = \bar v - b\,\bar t, \qquad RUL = \frac{v_{CD} - (a + b\,t_{now})}{b}
$$

$RUL$ is infinite when $b \le 0$ and 0 when the fit is already past the ISO 10816 zone C/D limit (4.5 mm/s for class I, 7.1 mm/s for the class II spindle). Because the true curve grows with $wear^2$, the straight-line extrapolation overestimates life by a factor $(1 + w)/2w$, so the work-order horizon (240 s) is generous.

- Code: `maint_vibration_model()`, `maint_fit_line()`, `maint_rul()` in `src/maintenance.c`.

## 26. First-order thermal model

The bearing temperature obeys $C\,\dfrac{dT}{dt} = P_{load}(1 + 0.6\,wear) - h\,(T - T_{amb})$. For constant input over a step the exact solution is

$$
T_{k+1} = T_{ss} + (T_k - T_{ss})\,e^{-h\,dt / C}, \qquad T_{ss} = T_{amb} + \frac{P_{load}(1 + 0.6\,wear)}{h}, \qquad \tau = C/h = 120\text{ s}
$$

with $C$ = 1800 J/K and $h$ = 15 W/K. Unlike explicit Euler, which is unstable for $dt > 2\tau$, the exact step is stable and correct for any step size, so the same function serves the 1/120 s simulation step and large test steps.

- Code: `maint_thermal_step()` in `src/maintenance.c`.

## 27. Energy integration and rolling peak demand

Each asset's power comes from its state, for example a robot $P = P_{idle} + \sum_i |\tau_i \omega_i| / \eta$ with $\tau_i = I_i \alpha_i + \tau_{g,i}$, and is integrated as $E \mathrel{+}= P\,dt$ in double precision. A step that crosses a one-second boundary is split there, so each one-second bucket receives exactly the energy of its own second and constant power integrates exactly. The demand is

$$
D = \frac{\sum_{\text{last 900 buckets}} E_j}{900\text{ s}}, \qquad D_{peak} = \max D
$$

(load before the meter started counts as zero, like a utility demand meter). CO2 = 0.25 kg/kWh and cost = 0.20 EUR/kWh. External loads are added by `energy_add_external_load` every step.

- Code: `energy_step()`, `energy_integrate()` in `src/energy.c`; `feed_external_loads()` in `src/simulation.c`.

## 28. Heat-map exponential decay

Every step each cell of the 0.5 m grid decays and the presence at a position is splatted bilinearly into the four surrounding cells (the amount is conserved):

$$
H \leftarrow H\,2^{-dt/T}, \qquad H_{cells} \mathrel{+}= w\,dt \text{ (bilinear weights)}, \qquad T = 120\text{ s}
$$

This integrates $dH/dt = w - (\ln 2 / T)\,H$, so constant presence converges to $w\,T/\ln 2$ = 173 s. The overlay maps $t = \sqrt{v/N}$ with $N = \max(5\text{ s}, \text{grid maximum})$ through a dark blue, teal, yellow, red ramp; the raw values are uploaded as an R32F texture and filtered bilinearly before the colour mapping.

- Code: `heatmap_decay()`, `heatmap_add_presence()`, `heatmap_sample_simulation()` in `src/heatmap.c`; `src/heatmap_render.c`, `shaders/heatmap.frag`.

## 29. Dispatch rules FIFO, EDD and SPT

Each order has arrival $a$, due date $due$, quantity $q$ and variant program time $p_v$. When the line needs a new order, the queued order with the smallest key starts:

| Rule | Key | Property |
|---|---|---|
| FIFO | $a$ | ignores due dates |
| EDD | $due$ | minimises the maximum lateness on a single machine (Jackson's rule) |
| SPT | $q\,p_v$ | minimises mean flow time |

Ties go to the earlier arrival, then the lower id. The current order keeps the line while $need = q - released + rejected > 0$, and started orders get replacements for rejects first. With batching, only orders of the variant on the line qualify, at most 4 in a row. Lead time $L = f - a$, tardiness $T = \max(0, f - due)$. The order book is sorted with the same comparator, so the table order is the dispatch order.

- Code: `orders_next_release()`, `orders_queue()`, `orders_kpis()` in `src/orders.c`.

## 30. SSAO hemisphere kernel

The kernel has 16 directions drawn by rejection sampling inside the unit hemisphere around +Z (cosine to the normal at least 0.15), each scaled by a random length and by $s(i) = \operatorname{lerp}(0.1, 1, (i/16)^2)$ so most samples lie near the shaded point. A 4 x 4 tile of random tangent-plane vectors $r$ rotates the kernel per pixel:

$$
t = \operatorname{normalize}(r - n\,(r \cdot n)), \quad b = n \times t, \quad s_i = p + [t\ b\ n]\,k_i R \quad (R = 0.5\text{ m})
$$

Each $s_i$ is projected, $uv = (P s_i).xy / (P s_i).w \cdot 0.5 + 0.5$, and counts as occluded if the scene depth there is in front of it by more than the bias (0.03 m), weighted by $\text{smoothstep}(0, 1, R / |d - d_s|)$ to ignore far occluders. $ao = (1 - \sum_i occ_i w_i / 16)^{1.4}$, followed by a 4 x 4 depth-weighted blur over exactly one noise tile.

- Code: `ssao_kernel_generate()`, `ssao_noise_generate()` in `src/ssao_kernel.c`; `shaders/ssao.frag`, `shaders/ssao_blur.frag`.

## 31. Tangent space for normal mapping

For a triangle with edges $e_1 = p_1 - p_0$, $e_2 = p_2 - p_0$ and UV deltas $(du_1, dv_1)$, $(du_2, dv_2)$:

$$
\det = du_1 dv_2 - du_2 dv_1, \qquad T = \frac{e_1 dv_2 - e_2 dv_1}{\det}, \qquad B = \frac{e_2 du_1 - e_1 du_2}{\det}
$$

$T$ and $B$ are summed into the vertices (area-weighted), then $t = \operatorname{normalize}(T - n\,(n \cdot T))$ and the handedness $w = \operatorname{sign}((n \times t) \cdot B)$ is stored with $t$. The shader rebuilds $b = w\,(n \times t)$ and applies the map: $m = 2\,tex - 1$, $m_{xy} \mathrel{*}= strength$, $n' = \operatorname{normalize}(t\,m_x + b\,m_y + n\,m_z)$. Normal maps are uploaded as linear textures: they store vectors, not colours.

- Code: `tangents_compute()`, `tangent_orthonormalize()` in `src/tangents.c`; `shaders/factory.frag`; `normal_map()` in `blender/common.py` builds the maps from height fields.

## 32. Bloom filter chain and tone mapping

1. Soft-knee prefilter at half resolution: $b = \max(r, g, b)$, $s = \operatorname{clamp}(b - T + K, 0, 2K)^2 / 4K$, $c' = c\,\max(s, b - T)/b$ with $T = 1.4$ and $K = 0.7$; this first downsample weights each 2 x 2 group by $1/(1 + luma)$ (Karis average) to suppress fireflies.
2. Four 13-tap downsamples (five overlapping 2 x 2 boxes, inner 0.5, corners 0.125) give the levels down to 1/32, five levels in all.
3. Upsample with a 3 x 3 tent (1 2 1) filter, added with `GL_ONE, GL_ONE` onto the next larger level.
4. Composite: $hdr \mathrel{+}= 0.045 \times bloom$, then ACES tone mapping and gamma 2.2.

Tone mapping happens after bloom because bloom needs the real energy above 1.0 to tell bright sources from white surfaces.

- Code: `src/post.c`, `shaders/post_bloom_down.frag`, `post_bloom_up.frag`, `post_composite.frag`.

## 33. Screen-space reflections

For floor pixels ($|y_{world}| < 3$ cm, vertical face normal), at half resolution: reconstruct the view position with $P^{-1}$, reflect the view ray about the floor normal, project both ray ends and march 28 jittered steps linearly in screen space. View depth is not linear in screen space, but $z/w$ and $1/w$ are, so both are interpolated and $z = (z/w)/(1/w)$. The first sample behind the depth buffer by less than 0.6 m is a hit, refined by 5 binary-search steps. The reflection weight is

$$
\min(0.55\,F, 0.30) \times \text{edge fade} \times (1 - t^2), \qquad F = F_0 + (1 - F_0)(1 - \cos\theta)^5, \ F_0 = 0.04
$$

and the composite blurs the result by the floor roughness (0.35 x 4 texels).

- Code: `shaders/post_ssr.frag`, `src/post.c`.

## 34. Cascaded shadow fitting and texel snapping

The view-frustum slice between depths $n$ and $f$ has corners at axial depth $z$ and radial distance $zk$ with $k^2 = \tan^2(fov_x/2) + \tan^2(fov_y/2)$. A centre on the view axis at depth $d$ is equidistant from the near and far corners when $(d - n)^2 + n^2k^2 = (f - d)^2 + f^2k^2$:

$$
d = \frac{(n + f)(1 + k^2)}{2} \quad (\text{clamped to } f)
$$

The bounding sphere keeps its size when the camera turns. The light view is anchored at the world origin, and the sphere centre is snapped to whole texels, $c' = \lfloor c/texel \rfloor \cdot texel$ with $texel = 2r/2048$, so the map moves in texel steps and does not shimmer. With the 8 m split, cascade 0 texels are 7.5 mm against 11.9 mm for the whole-hall map. The shader blends $shadow = \operatorname{mix}(pcf_1, pcf_0, w_0)$ with $w_0 = \operatorname{clamp}((split - depth)/1.5\text{ m}, 0, 1)$. Casters are drawn into cascade 0 only if their light-space box meets the sphere's disc and lies partly nearer the sun than its far side.

- Code: `daylight_slice_sphere()`, `daylight_snap()`, `daylight_cascade_matrix()` in `src/daylight.c`; `cascade0_pass()` in `src/renderer.c`; `shaders/factory.frag`.

## 35. Light shafts: ray marching and the Henyey-Greenstein phase

Each skylight strip is a sheared box, the affine image $M$ of the unit cube with the sun extrusion $e_3 = sun \cdot h / (-sun_y)$. The view ray is mapped into unit-cube space with $M^{-1}$ (the ray parameter stays in metres) and intersected with the three slabs: $t_{enter}$ is the largest near-plane hit, $t_{exit}$ the smallest far-plane hit. 14 samples are spaced quadratically, $t = t_0 + (t_1 - t_0)\,u^2$ with weight $2u\,du\,(t_1 - t_0)$, and jittered per pixel. Each sample multiplies the cascade 1 shadow, the roof occluder map and drifting dust (value noise from a tileable 3D texture). In-scattering uses the Henyey-Greenstein phase function, scaled by $4\pi$:

$$
p(\cos\theta) = \frac{1 - g^2}{(1 + g^2 - 2g\cos\theta)^{3/2}}, \qquad g = 0.35, \quad \cos\theta = sun \cdot (-view)
$$

$S = \sigma\,p \sum$ with $\sigma = 0.010$ per metre times the sun fade, and the output $sun \times 0.08\,(1 - e^{-S/0.08})$ is linear for thin beams and capped for long views.

- Code: `src/shafts.c`, `shaders/shafts.frag`.

## 36. Solar position

For day of year $N = 105$ (15 April), latitude $\phi = 45^\circ$ N and local solar time $t$:

$$
\delta = -23.44^\circ \cos\left(\tfrac{360}{365}(N + 10)\right), \qquad h = 15^\circ(t - 12)
$$

$$
east = -\cos\delta \sin h, \quad north = \sin\delta \cos\phi - \cos\delta \sin\phi \cos h, \quad up = \sin\delta \sin\phi + \cos\delta \cos\phi \cos h
$$

$elevation = \arcsin(up)$, $azimuth = \operatorname{atan2}(east, north)$. In GL coordinates the direction to the sun is $(\cos e \sin a, \sin e, -\cos e \cos a)$. Noon gives 54.3 degrees due south and sunset is at about 18:38. Lighting outputs are piecewise-linear in elevation through keys at -12, -4, 0, 6, 15 and 35 degrees; the sun angles are quantised to 0.5 degrees so the static shadow cache is redrawn only when they change.

- Code: `daylight_sun_angles()`, `daylight_sun_vector()`, `daylight_quantize()`, `daylight_evaluate()` in `src/daylight.c`.

## 37. Render-to-texture

The video wall and andon board are drawn by a second UI context into framebuffer objects with `GL_SRGB8_ALPHA8` colour textures (1920 x 728 and 1024 x 384). The window UI uses $P = ortho(0, W, H, 0)$ with y down; the texture pass uses $P = ortho(0, W, 0, H)$, which maps UI row 0 to texel row 0, the same convention as an image uploaded top row first and glTF UVs with $v = 0$ at the top. After each refresh `glGenerateMipmap` rebuilds the levels, and `GL_LINEAR_MIPMAP_LINEAR` blends the two levels around $\lambda = \log_2(\max(|\partial(u,v)/\partial x|, |\partial(u,v)/\partial y|) \cdot size)$ so minified text does not shimmer. Refreshes follow a steady 8 Hz schedule: draw when $now \ge next$, then $next \mathrel{+}= T$, and restart from $now$ after a stall. The mimic diagram maps station positions with an axis-aligned affine fit, $x' = o_x + (x - x_{min})(w - 2m)/(x_{max} - x_{min})$.

- Code: `src/video_wall.c`; `vw_schedule_due()`, `mimic_fit()`, `andon_state()` in `src/videowall_layout.c`.

