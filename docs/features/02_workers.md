# Feature 2: Human workers and collaborative-robot safety

## What it does

Four people work on the floor: a line operator, a technician, a quality inspector and a supervisor. Each is an articulated, low-poly figure (work clothes, hi-vis vest with reflective bands, hard hat, safety glasses, boots) whose joints are posed every frame by forward kinematics. They walk scheduled routes over a walkway graph, stop to work (reach into a machine, or check a tablet) and enter the robot cells only through the south gates.

Robots slow down or stop around people (simplified ISO/TS 15066 speed and separation monitoring). Light curtains across the cell gates show red beams that blink bright when a person passes, and each interruption is logged.

## Algorithms

**Hierarchical model.** Each worker has 20 nodes: Pelvis (root) > Spine > Chest > Neck > Head; Chest > ShoulderL/R > UpperArm > Forearm > Hand (> Tablet on the left hand); Pelvis > Thigh > Shin > Foot. Child nodes have identity rest rotation, and their rest translation is the joint offset. Each frame:

- local(part) = T(offset) R(part), where R(part) is the product of R(axis_j, q_j) over that part's degrees of freedom;
- root = T(x, h_pelvis, z) R_y(heading) T(0, 0, sway) R(pelvis);
- world(i) = world(parent(i)) local(i).

There are 24 degrees of freedom, each with a named axis and limits in `src/workers.c` (`JOINTS`). Every final angle is clamped to its limits.

**Walk cycle.** Gait phase phi is in [0, 1), with the left heel strike at 0 and the right leg at phi + 0.5. A raised-cosine bump b(phi; c, w) = 0.5 (1 + cos(pi d / w)) for d < w, where d is the periodic distance |phi - c|.

- hip(phi) = 10 deg + 20 deg cos(2 pi phi)
- knee(phi) = 3 deg + 14 deg b(phi; 0.12, 0.14) + 60 deg b(phi; 0.70, 0.22) (stance hump and swing hump)
- ankle(phi) = b(phi; 0.25, 0.35) (knee - hip) - 14 deg b(phi; 0.58, 0.10) + 8 deg b(phi; 0.82, 0.14) (keeps the sole flat in stance, then push-off and toe clearance)
- shoulder = -18 deg cos(2 pi phi_same side): arms swing opposite to the leg on the same side. The elbow also flexes slightly.
- The pelvis rolls by 3 deg and twists by 5 deg, and the chest counter-rotates.

The pelvis bob comes from FK rather than from keyframes:

h_pelvis = hip_drop + max over both legs of (L_thigh cos(hip) + L_shin cos(hip - knee) + ankle_height)

The stance leg (the longer one) touches the floor. The leg lengths are read from the model's rest offsets.

Stride length is 0.55 + 0.62 v m per cycle (clamped). The phase advances at dphi/dt = v / stride. The pose blends idle, work and gait by w = v / v_walk, and blends the work pose in and out at 2 per second.

**Work poses.** Reach: periodic shoulder flexion of 50 to 85 deg, elbow, a forward lean, and a slight crouch with flat feet (ankle = knee - hip). Tablet: the left arm holds the tablet, the right arm taps, and the head looks down. Idle: breathing and a slow head turn.

**Routes.** The walkway graph has 22 nodes (`Spot_Worker_*` markers, defined in `blender/layout.py`) and 22 edges (`src/workers.c`). Each schedule is a cyclic list of stops: node, dwell time, activity and facing. Walks between stops use Dijkstra shortest paths. Each corner is cut at distance r = min(0.7, 0.45 x shorter segment) and replaced by the cubic Bezier (enter, enter + k (C - enter), leave + k (C - leave), leave) with k = 0.5523. Straight runs are degenerate Beziers. Every piece gets the arc-length lookup table from `src/bezier.c`, so the worker moves at constant speed by arc length s += v dt. It accelerates and brakes at 1.6 m/s^2 (v <= sqrt(2 a remaining)). The heading follows the tangent with a turn-rate limit of 3.5 rad/s.

**Cell access.** If a walk would enter a robot cell (a node outside the fence followed by a node inside it), the walk ends at the gate hold point. The worker requests access there and waits until that robot's speed scale is exactly 0, then walks in.

**Speed and separation monitoring.** For each robot, d = the minimum floor distance from any worker to the robot base. The protective stop condition P = (a person is inside the fence) or (the light curtain is interrupted) or (an access request is pending).

target = 0 if P or d < 1.5 m; 0.30 if d < 3.0 m; 1 otherwise.

The scale is rate limited: it falls by at most 2.0 per second (full speed to stop in 0.5 s) and rises by at most 0.5 per second. The simulation multiplies each robot's time step by the scale: `robot_update(rb, dt * scale)`. At scale 0 the robot update is skipped, so the pose is held exactly. Trajectories and IK are unchanged and only slowed, so collisions stay at 0. The light curtain is the gate segment. It is interrupted when a worker's footprint disc (r = 0.28 m) overlaps it, and each rising edge logs "Light curtain Cell NN interrupted". Safety state changes are logged too.

**Walkway validation.** When the layout is built, every graph edge is sampled every 0.1 m against the obstacle footprints (obstacles below 1.9 m). A blocked walkway fails start-up and names the edge and the obstacle.

## Files

- `include/workers.h`, `src/workers.c` (factory_core): poses, gait, graph, paths, schedules, safety, interfaces.
- `include/workers_scene.h`, `src/workers_scene.c` (app): node binding, layout from markers, posing, curtain glow.
- `include/ui_workers.h`, `src/ui_workers.c` (app): Robot Lab safety block and rings, Overview people panel.
- `blender/worker_generator.py`: worker models, light curtains, `Spot_Worker_*` markers. `blender/layout.py` (appended section): waypoints, curtains, start spots.
- `tests/test_workers.c`.
- Shared hooks:
  - `simulation.h`: `FactoryLayout.workers`, `Simulation.workers`.
  - `simulation.c`: `sim_reset` calls `workers_reset`; `sim_step` calls `workers_step`; `update_robots` applies the speed scale.
  - `factory_scene.h/.c`: `FactoryScene.worker_rig`; `scene_load` binds; `scene_build_layout` builds the worker layout; `scene_apply` poses.
  - `screens.c`: Robot Lab safety block and overlay.
  - `application.c`: Overview panel.
  - `factory_generator.py`: one `build_workers` call.
  - `CMakeLists.txt`.

## Interfaces

- `int workers_floor_bodies(const Workers*, FloorBody *out, int max)`: worker footprints for AGV scanners.
- `bool workers_dispatch_technician(Workers*, int station_id)`: sends the technician to the station's maintenance spot for 20 s of hands-on work. If the technician is standing, it goes at once; if it is walking, it goes after its current walk ends. Returns false and prints a message for a station without a spot.
- `float workers_speed_scale(const Workers*, int robot)`, `SafetyState workers_safety_state(const Workers*, int robot)`, `Workers.separation[]`, `curtain_blocked[]`.

## Controls

There are no new keys. Robot Lab shows "FULL SPEED", "SAFE SPEED 30 percent, person at 2.1 m" or "PROTECTIVE STOP", plus the speed-scale bar, the nearest person, the curtain state and the trip count. It also draws 1.5 m and 3.0 m rings on the floor, with lines to people nearby. The Overview shows a PEOPLE ON THE FLOOR panel with role, task, location and both robots' safety state.

## Verify

```
ctest --test-dir build --output-on-failure      # test_workers: 10 cases, 67 checks
./build/factory --selftest 900
./build/factory --screenshots                   # 01 people panel, 02 safety block, 04 inspector with tablet
```

## Measured results

- Selftest 900 s: released 41, completed 25, rejected 6, pallets 1, 0 collision ticks, 0 IK alarm ticks, PASS. The baseline was 43/26/6/1; the technician's two cell visits per cycle and the reduced-speed approaches slow the line slightly.
- Worker geometry adds about 200 draw calls, taking the frame from about 920 to about 1120 draws. Each body part is a separate animated node. Merging parts per material would reduce this.

## Limitations

- The control-room glazing has no door opening, so the operator's stop is just outside the glass by the e-stop panel, facing in. The lead can add a gap in `build_control_room` (east side, y -11.9 to -10.6) and move `Op_Door` inside.
- Workers do not avoid each other or AGVs; walkways are shared. Feet can slide slightly, because the gait is procedural and does not use leg IK.
- Workers pause while the simulation is paused.
- The light curtains were checked in code and tests, but no screenshot shows a curtain close up.

## Viva questions

1. **Why does rotating the thigh move the shin and foot?** Each node's world matrix is world(parent) local(child). The shin and foot inherit the thigh's rotation about the hip pivot, because their local frames are expressed relative to the thigh. The pivots sit at the joints because each child's rest translation is the joint offset and its rest rotation is identity.
2. **How is the pelvis height found without IK?** Planar FK of both legs gives the vertical reach L1 cos(h) + L2 cos(h - k) + ankle height. The longer leg is the stance leg, so the pelvis sits that high above the floor. This produces the natural bob: lowest in double support, highest at mid-stance.
3. **How do you keep a constant walking speed on Bezier corners?** The parameter t is not proportional to distance, so each piece stores an arc-length table (s_i, t_i). The worker advances s by v dt and inverts s to t by interpolating in the table.
4. **Why scale the robot's time step instead of changing its trajectory?** The path, the IK targets and the collision checks are the same functions of robot time, so safety cannot create new collisions or unreachable poses. At scale 0 robot time stops, which is a protective stop that holds the exact pose. The ramp limits deceleration to 2 per second, so the stop is smooth.
