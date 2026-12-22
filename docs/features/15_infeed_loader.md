# Infeed loader: shelf to conveyor without gaps

Before: castings appeared on C1, totes jumped from the AS/RS lane to the AGV, and the old tote vanished under the new one. Now every step is a visible motion:

1. Stacker crane takes a tote from the rack (S-curve motion) and sets it on the outbound lane.
2. The tote speeds up, rolls and brakes to the lane end, then rolls onto the AGV deck (2.6 s).
3. The AGV waits at the lane until the C1 drop stand is clear, then delivers the tote.
4. A gantry with a magnetic tool lifts one casting per release and sets it on the moving belt.
5. The empty tote is lifted onto a nested stack. Three empties are collected after 25 s.

## Algorithms

- **S-curve (`asrs_scurve_distance`)**: the trapezoidal move averaged over T_j = 0.30 s, `s(t) = (D(t) - D(t - T_j)) / T_j` with D the integral of the trapezoid distance. Acceleration is continuous; a move takes T_j longer.
- **Overlapped pick and place (`loader_path`)**: lift, traverse and lower each follow a smootherstep on overlapping time windows, so the tool rounds the corners without stopping and clears the tote walls first.
- **Belt tracking**: over the last T = 0.7 s the tool adds `x(t) = v T (w^2 - 1) / 2`, w = 0..1. Its speed ramps from 0 to belt speed v, so the casting is released with no relative velocity.

## Files

`include/loader.h`, `src/loader.c` (motion), `update_loader` in `src/simulation.c` (products, totes, orders), `blender/loader_generator.py`, `apply_loader` in `src/factory_scene.c`, hand-off functions in `src/agv.c`, tests in `tests/test_loader.c`.

A tote holds 8 castings; the next one is ordered when 6 are left. One tote per casting is no longer requested, so the crane runs less often: 35 cycles per hour, 196 before. Parts released per hour: 134, 133 before.

View: screen 3 Production, Infeed Loader.

## Limitations

- The stack of three empties disappears when it is collected; no vehicle fetches it.
- The transfer tray under a tote appears when the tote leaves the AS/RS lane.
- Without AS/RS or AGVs (unit-test fixtures) parts still start directly on C1.

## Viva questions

1. **Why an S-curve?** A trapezoid switches acceleration instantly, which looks and feels like a jolt. Averaging it over 0.3 s limits the jerk.
2. **How does a casting land on a moving belt without slipping?** The tool accelerates to belt speed before release.
