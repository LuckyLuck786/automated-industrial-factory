# Feature 04: Robotic arc-welding cell with sparks

## What it does

A fenced MIG welding cell (Blender x -14.0..-7.5, y -9.5..-3.0) welds steel base frames:

- **Robot03**: the same six-axis design as Robot01/02 with a straight MIG torch on the J6 flange (TCP 0.345 m from the flange, 15 mm wire stick-out), a wire feeder and hose package on the forearm.
- **Two-station rotary positioner**: turntable (radius 1.38 m) with a 2.2 m dividing screen. One station faces the operator (east, behind a light curtain), the other faces the robot. Each station has a fixture with four toggle clamps.
- **Workpiece**: frame of 80 mm square tube, 1.20 x 0.66 m: two rails, three cross members, four feet. Six T-joint seams of 80 mm on the top face.
- **Weld process**: transfer (PTP), approach line, gas pre-flow, arc on, travel with weave, crater fill, arc off, departure line, next seam; then home.
- **Bead**: each seam has 12 segments, laid as the torch passes. A new segment glows white-yellow, then orange and dull red, and cools to steel grey over `WELD_COOL_TIME` = 14 s.
- **Shuttle**: a floor shuttle with lifting forks takes the welded frame off the operator-side fixture and stacks it on the hand-off stand at (-7.0, -6.2), table top 0.9 m. The stand holds two frames: the upper one rests on the feet of the lower one. Standalone, the top frame is removed after 40 s.
- **Sparks**: a CPU particle system (up to 1024 sparks) emits at the TCP while the arc burns. Sparks are drawn as additive velocity-aligned streaks in the HDR blend pass, so bright sparks bloom. A flickering bluish-white point light sits at the arc.
- **Fume extraction** (column, arm, hood), **power source** with wire drum, orange **strip curtains** (blended material), floor cable cover.

## Cell sequence (deterministic, `src/welding.c`)

Three units run side by side every `SIM_DT`:

1. **Operator side**: if the fixture is empty, load a frame (5 s, lowered 0.35 m onto the supports), then close the clamps (0.8 s). If it holds a welded frame, open the clamps.
2. **Robot side**: start when the robot is home and a clamped raw frame is on the robot side. Weld all seams, then return home.
3. **Turntable**: rotate 180 degrees in 4 s when all of these hold: the robot is home, the operator side holds a clamped raw frame, the robot side is empty or welded, and the shuttle is clear.

The shuttle runs INSERT, LIFT, TRAVEL, LOWER, RELEASE, RETURN when a welded, unclamped frame waits on the operator side and the stand has room. Cycle time: about 76 s per frame (51 s arc time).

## Algorithms

**Turntable profile.** `theta(t) = theta0 + pi * s(t / T)` with smootherstep `s(u) = 6u^5 - 15u^4 + 10u^3`, so velocity and acceleration are zero at both ends.

**Seam frame.** For a seam from `a` to `b` with surface normal `n`: tangent `t = (b - a) / |b - a|`, lateral `l = normalize(t x n)`.

**Weave.** TCP target while the arc burns, with `s` the travelled distance and `tau` the time since ignition:

    p(s, tau) = a + s t + A sin(2 pi f tau) l,   s' = v

Here `A = WELD_WEAVE_AMPLITUDE = 3 mm`, `f = WELD_WEAVE_FREQUENCY = 1.5 Hz` and `v = WELD_TRAVEL_SPEED = 10 mm/s`.

**Constant torch angle.** The torch axis (tool x) leans back by the push angle `phi = 12 deg` in the (t, n) plane: `x = normalize(-cos(phi) n + sin(phi) t)`. Tool y is the radial direction from the robot base, projected perpendicular to x: `y = normalize(r - (r.x) x)`. Then `z = x cross y`. The torch therefore keeps the same angle to every seam. The roll stays near the natural wrist pose, so the wrist does not flip between seams. The orientation is fixed per seam and does not follow the weave.

**Inverse kinematics.** The cell reuses `kin_inverse` (damped least squares, `dq = J^T (J J^T + lambda^2 I)^-1 e`) with the torch TCP offset read from `Robot03_TCP`:

- Line moves warm-start every tick (40 iterations).
- PTP targets solve once (250 iterations), then interpolate joints with smootherstep.

**Seam order.** The serpentine order welds the near rail along the rail axis, then the far rail back. Each seam remembers its direction, so the bead grows from where the arc started.

**Collision check.** Every step, `robot_check_collisions` (OBB SAT, link boxes from the model, torch merged into the J6 box) runs against two sets:

- 11 static cell obstacles: fence runs, power source, fume column and hood, stand, turntable base.
- 11 turntable-mounted boxes (screen, fixtures, clamps), moved with `T(c) Ry(theta) T(-c)` and re-boxed with Arvo's AABB transform.

**Bead cooling.** `h = exp(-3 age / T_cool)`. The emissive colour is `(4h, 2.6h^2, 1.2h^4)`: white-yellow, then orange, then red. Glow is zero once `age >= T_cool`. The bead is drawn as one stretched instance for the cooled part plus one instance per glowing segment.

**Sparks** (`src/particles.c`, semi-implicit Euler):

    v += (g - k v) dt,  x += v dt,  g = 9.81 m/s^2,  k = 1.6 1/s

- **Bounce**: on the floor, the turntable deck and the frame top, `v_n' = -e v_n` (e = 0.35) and `v_t' = (1 - mu) v_t` (mu = 0.45).
- **Emission**: directions are uniform over a cone cap of 75 degrees around `normalize(-torch + 0.6 up)`, speed 1.2 to 4.2 m/s, 900 sparks/s, life 0.35 to 1.1 s.
- **Colour ramp**: white, yellow, orange, dark red over the normalised age, fading out.

## Files

| File | Role |
|---|---|
| `include/welding.h`, `src/welding.c` | cell state machine, Robot03 motion, beads, shuttle, stand (factory_core) |
| `include/particles.h`, `src/particles.c` | spark integrator (factory_core, no GL, own xorshift) |
| `include/ui_welding.h`, `src/ui_welding.c` | node binding, layout from markers, posing, frame/bead instances, spark GL draw, arc light, panel |
| `shaders/particles.vert/.frag` | additive streaks, linear HDR |
| `blender/welding_generator.py` | all cell modelling, Weld_Frame and Weld_Bead templates |
| `tests/test_welding.c` | unit tests |

**Shared hooks:**

- `simulation.h/.c`: `FactoryLayout.welding`, `Simulation.welding`, `welding_reset` in `sim_reset`, `welding_step` in `sim_step`.
- `factory_scene.h/.c`: `WeldingNodes weld`, zone, bind, layout and apply calls.
- `renderer.h/.c`: `effect_fn`/`effect_ctx` called after the beams in the HDR blend pass.
- `lighting.h/.c`: `lighting_set_extra_light`. The arc takes the last point-light slot.
- `application.h/.c`: `WeldingView`, init/frame/submit/shutdown calls, Production panel, selftest line, screenshot `12_production_welding`.
- `robot_generator.py`: `tool="torch"`.
- `factory_generator.py`: one `build_welding` call.
- `layout.py`: section at the end. `materials.py`: 6 materials at the end.

## Blender to C contract

| Category | Names |
|---|---|
| Required nodes | `Robot03_Base`, `Robot03_J1_Turret` .. `Robot03_J6_Flange`, `Robot03_TCP`, `Robot03_Torch`, `Robot03_StatusLamp`, `Weld_Turntable`, `Weld_Clamp_00..03`, `Weld_Clamp_10..13`, `Weld_Shuttle`, `Weld_ShuttleFork`, `Weld_Screen`, `Weld_Fixture0/1` |
| Templates (products.glb) | `Weld_Frame` with `Weld_Frame_Seam<j>_A/B` and `Weld_Frame_RailBottom`, `Weld_Bead` |
| Markers (Blender coordinates) | `Spot_Weld_Turntable` (-9.6, -6.2, 0.70), `Spot_Weld_Fixture0` (-8.7, -6.2, 0.82) (operator side at angle 0), `Spot_Weld_Fixture1` (-10.5, -6.2, 0.82), `Spot_Weld_Stand` (-7.0, -6.2, 0.90), `Label_Welding` |

## Hand-off contract (overhead conveyor)

- `bool welding_frame_ready(const WeldingCell *)`: a frame is on the stand and the shuttle is not placing one.
- `bool welding_take_frame(WeldingCell *)`: removes the top frame and counts it in `frames_taken`.
- `Vec3 welding_stand_pick_point(const WeldingCell *)`: top centre of the stack (GL coordinates).
- `void welding_set_external_pickup(WeldingCell *, bool)`: call with `true` after `sim_init` / `sim_reset`. This disables the standalone timeout clear.

The conveyor can draw a carried frame with the `Weld_Frame` template of products.glb. Its origin is the centre of the feet bottoms.

## Controls

Production screen: pick **Robotic Welding Cell** in the station list. The panel shows:

- state, arc on/off, seam n/m;
- arc time, wire used, frames completed;
- stand fill, shuttle state, positioner angle;
- worst seam IK error, light curtain, collision ticks;
- Robot03 joint angles.

No new keys.

## How to verify

```bash
ctest --test-dir build --output-on-failure         # test_welding
./build/factory --selftest 900                     # Robot03 line, 0 collisions
./build/factory --screenshots                      # screenshots/12_production_welding.png
```

## Measured results

- `test_welding`: 10 tests, 1,453,990 checks, 0 failures. The checks cover 216 seam IK points (both turntable orientations, both travel directions); the worst error is 0.305 mm.
- Selftest 900 s: Robot03 welded 11 frames (71 seams, 608 s arc, 79 m wire) with 0 collision ticks. Worst seam IK error is 0.50 mm (the IK tolerance), below the 1 mm requirement.
- The line numbers are unchanged by this feature: released 41, completed 25, rejected 6, 1 pallet. These are the main-branch values after the workers and AS/RS merge.

## Limitations

- The operator is not modelled as a person. Loading is a timed placement behind the light curtain. The curtain is muted while the shuttle passes (not modelled).
- The hose from the power source to the robot runs in a static floor cable cover. Only the forearm hose package moves with the robot.
- The workpiece is not a collision obstacle for Robot03, because the torch must touch it.
- Sparks bounce on three horizontal planes only (floor, deck, robot-side frame top).
- `sim_reset` clears `external_pickup`. The integrator must set it again after a reset.
- The welding cell adds 11 obstacle-flagged nodes to the global layout (55 of `SIM_MAX_OBSTACLES` = 64 now used). `scene_build_layout` silently stops at 64.

## Viva questions

1. **Why does the torch keep a constant angle while the robot's joints change a lot between seams?**
   The target is a full 6D pose built from the seam frame (t, n, l). The torch axis is `-cos(phi) n + sin(phi) t`, and the roll is fixed by the radial direction. DLS IK finds joint angles for this pose, so the tool orientation relative to the seam is identical on every seam. Only the joints differ.
2. **Why use joint-space (PTP) moves between seams but Cartesian lines on the seam?**
   On the seam the path itself matters: straight line plus weave at constant speed, so IK tracks it every tick. Between seams only the end pose matters. Joint interpolation from a well-converged IK solution is smooth, avoids singular Cartesian paths and needs only one IK solve.
3. **How is the turntable obstacle set checked when it rotates?**
   The screen, fixture and clamp boxes are stored at angle 0. Each step they are transformed by `T(c) Ry(theta) T(-c)` and re-boxed (Arvo's method). The robot's link OBBs are then tested with the separating axis theorem. The robot is home during rotation, so the boxes grow without false alarms.
4. **Why semi-implicit Euler with linear drag for sparks, and why is it stable?**
   Velocity is updated first and the new velocity moves the position, which keeps energy bounded for this damped system. Drag `-k v` only removes energy, and bounces scale the normal speed by `e < 1`. The test checks that no spark ever exceeds its emission speed or passes below a surface.
