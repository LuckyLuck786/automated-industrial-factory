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
| Robot links vs fences, machine walls, conveyors, tables | 5 link OBBs vs 40 obstacle AABBs per step |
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

- Ambient: hemisphere blend of a sky and a ground colour by $N_y$.
- Key light: directional, through the skylights, shadowed.
- Point lights: the 8 lamps nearest the camera target, windowed falloff $\left(1 - (d/R)^2\right)^2$.
- Materials: base colour and texture, metallic (moves colour from diffuse to specular), roughness (mapped to the exponent $n = 2/r^4 - 2$), emissive (lamps, screens, beacons).
- Shadow mapping: depth from an orthographic light camera into a 4096 x 4096 16-bit texture (static casters cached, moving casters added each frame); a fragment is lit when its light-space depth (minus a slope-scaled bias) is not greater than the stored depth; 3 x 3 percentage-closer filtering softens the edges.
- Output: ACES tone mapping and gamma 2.2. Textures are sampled as sRGB, so lighting happens in linear space.

Each term can be switched off on the Depth/Light page to show its contribution.
