# Feature 6: OEE and predictive maintenance (digital twin)

## What it does

- Tracks Overall Equipment Effectiveness for every cycle-based station and for the whole line, since reset and over a rolling 10 minute window.
- Books every planned second of every station to run time or to one downtime reason: starved, blocked, fault, maintenance, emergency stop. Counts failures, MTBF and MTTR.
- Simulates condition monitoring on seven wearing assets: CNC spindle, Robot 01 and Robot 02 drives, the C1, C2 and C3/C4 conveyor drives and the sorter pusher. Each has a wear state, a vibration sensor and a bearing temperature.
- Fits a least-squares trend to the vibration samples, extrapolates it to the ISO 10816 zone C/D limit (remaining useful life, RUL) and raises a work order when the RUL falls below 4 minutes.
- Services the asset when it is idle: the station shows the new `MAINTENANCE` state (blue, blinking blue status lamp in 3D) for 8 s, then wear resets. An asset that reaches wear 1 breaks down: `FAULT` for a 45 s repair.
- Calls the technician (feature 2) to the asset when an order is raised.
- Dashboard page "OEE AND MAINTENANCE" shows all of it with live numbers.

## Algorithms

OEE (planned time = time RUNNING or in EMERGENCY STOP; paused and ready are not planned):

    A = run time / planned time
    P = min(1, ideal cycle x total count / run time)
    Q = good count / total count
    OEE = A x P x Q  (= good x ideal cycle / planned time when P < 1)

- Station state each step: WORKING = run; IDLE = starved; WAITING = blocked; FAULT = fault; MAINTENANCE = maintenance; STOPPED or e-stop = emergency stop.
- Station count = completed cycles (`StationStatus.cycles`). Quality losses are booked where the defect is made: the CNC cycle that produced a defective part is not good.
- Ideal (nameplate) cycle times per station are named constants in `src/oee.c`, measured on the unconstrained station at default settings. Raw storage and the conveyor network are not cycle based and have no OEE.
- Line: down when e-stop, any station FAULT, or any station MAINTENANCE (a serial line stops with one machine). Line count = completed + rejected, good = completed. Line ideal cycle = max(raw release interval, slowest station ideal cycle).
- Rolling window: 60 buckets of 10 s planned time in a ring; the window is the sum of all buckets.
- MTBF = run time / failures, MTTR = time in FAULT / failures (failures = entries into FAULT). Without a failure the page shows the lower bound "> run time".

Wear and sensors (per asset, see the table in `src/maintenance.c`):

    wear = load since service / life                   (load: spindle seconds at rated rpm,
                                                        robot joint radians sum |dq|,
                                                        belt run seconds, pusher strokes)
    v_rms = v_base + (v_CD - v_base) wear^2 + sigma n  (mm/s; n ~ N(0,1) from 3 summed uniforms
                                                        of the simulation's xorshift rng)
    C dT/dt = P_load (1 + 0.6 wear) - h (T - T_amb)    (exact step: T = T_ss + (T - T_ss) e^(-h dt / C),
                                                        C = 1800 J/K, h = 15 W/K, tau = 120 s)

- Zones (ISO 10816-1): class I small machines A/B 0.71, B/C 1.8, C/D 4.5 mm/s; class II (CNC spindle) 1.12, 2.8, 7.1 mm/s. Wear 1 reaches the C/D boundary.
- Trend: sensors sample at 1 Hz; ordinary least squares over the last 90 samples, `b = sum (t - tm)(v - vm) / sum (t - tm)^2`, `a = vm - b tm`.
- RUL = (v_CD - (a + b t_now)) / b; infinite when b <= 0; 0 when the fit is already past the limit. Linear extrapolation of the convex wear^2 curve overestimates the RUL by (1 + w) / 2w, so the 4 minute horizon is generous.
- Orders: OPEN when RUL < 240 s; started when the asset is idle (CNC empty, robot idle at home without a task, sorter idle, belts empty) or when RUL < 45 s anyway; DONE after 8 s.
- While halted: robots and the CNC freeze, the robot schedulers assign no new task, the sorter does not take a part, conveyor drives stop their belts.

## Files

- `include/oee.h`, `src/oee.c`: OEE bookkeeping, `DigitalTwin` (the single field `Simulation.twin`).
- `include/maintenance.h`, `src/maintenance.c`: assets, wear, sensors, fit, RUL, work orders.
- `src/ui_oee.c`: dashboard page. `tests/test_oee.c`: unit tests.
- Shared hooks: `simulation.h` (include, `MACHINE_MAINTENANCE`, `twin` field, `sim_random`); `simulation.c` (`sim_reset`: `oee_reset`, `maint_reset`; `sim_step`: `maint_step`, CNC and sorter gating, `oee_step`; `schedule_robots` and `update_robots`: halted checks; `update_status`: `maint_apply_status`; state name); colour cases for `MACHINE_MAINTENANCE` in `application.c`, `dashboard.c`, `ui_asrs.c`, `factory_scene.c`; selftest OEE line and screenshot `12_dashboard_oee` in `application.c`; `CMakeLists.txt`.

## Interfaces for other features

- `int maint_next_order(const Simulation *)`: oldest OPEN order id or -1.
- `bool maint_start_order(Simulation *, int id)`: false while the asset is busy.
- `bool maint_complete_order(Simulation *, int id)`: wear resets, station resumes.
- `const WorkOrder *maint_order(const Simulation *, int id)`, `Vec3 maint_asset_position(const Simulation *, AssetId)`.
- Set `sim.twin.maint.auto_dispatch = false` to let the technician run orders (start on arrival, complete after the job). Breakdown repairs still complete on their own.
- On every new order the simulation calls `workers_dispatch_technician(&s->workers, station)`.

## Controls

Dashboard (key 4), tab "OEE AND MAINTENANCE". Buttons "SINCE RESET" and "LAST 10 MIN" switch the window. No new keys.

## Verify

    ctest --test-dir build --output-on-failure      # test_oee: 83 checks
    ./build/factory --selftest 900
    ./build/factory --screenshots                   # screenshots/12_dashboard_oee.png

## Measured results (900 s selftest, seed 20261129)

- `released 40, completed 26, rejected 5, in process 9, pallets 1`, 0 collisions, 0 IK alarms, PASS (main before this feature: 41/25/6/1). The line changes because sensor noise draws from the shared rng (defect sequence shifts) and the CNC stops 8 s for service.
- `OEE line 57.8% (A 99.1% P 69.5% Q 83.9%), work orders 1, services 1, breakdowns 0`: the CNC spindle order is raised at about 12 min and serviced at once.
- Station OEE after 19 min: robots and CNC 55 to 67 %, downstream stations 1 to 19 % (starved: the release interval of 20 s paces the line). Starved dominates the downtime Pareto.

## Limitations

- Wear grows linearly with load; real bearings have an incubation period and a steep end of life.
- Nameplate cycle times are constants; changing robot speed or machining time shows up as a performance change, and running faster than nameplate is capped at 100 %.
- A frozen sorter also pauses the reject bin exchange during a pusher service.
- MTBF and MTTR are since reset only; the 10 minute window covers OEE and downtime.
- No separate 3D sensor pucks or beacon: the existing station lamps turn blinking blue during maintenance.

## Viva questions

1. Why is OEE the product A x P x Q? Each factor removes one class of loss from the planned time: stops (availability), slow cycles (performance) and bad parts (quality). Multiplying them gives good parts x ideal cycle time / planned time, the share of planned time spent making good parts at full speed.
2. Why can a station have low OEE while the line is fine? Station availability counts starved and blocked time; a station much faster than the release rate waits most of the time. Line OEE is measured on the line output against the line's own ideal cycle.
3. How is the remaining useful life computed and why is it biased? Least squares fits v = a + b t over the last 90 samples; RUL = (v_limit - v(now)) / b. Vibration grows with wear squared, so the true curve bends upward and the straight-line extrapolation overestimates life by (1 + w) / 2w; a longer warning horizon compensates.
4. Why integrate the thermal model exactly instead of with Euler? The exact solution T = T_ss + (T - T_ss) e^(-dt/tau) is stable and correct for any step size, so the same function serves the 1/120 s simulation step and large test steps; explicit Euler is unstable for dt > 2 tau.
