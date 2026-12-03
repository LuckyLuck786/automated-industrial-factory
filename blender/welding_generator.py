"""Robotic arc-welding cell (feature 04).

Static (Factory collection): fence with a light-curtain opening on the east
(loading) side and a personnel gate on the south, turntable pedestal, welding
power source and wire drum, fume extraction column, arm and hood, orange
welding strip curtains, shuttle rail, hand-off stand, markers.

Moving (Machines collection, flag `dynamic`): Weld_Turntable (deck, dividing
screen, two fixtures, eight toggle clamps Weld_Clamp_<fixture><k>),
Weld_Shuttle (carriage) with Weld_ShuttleFork (lifting forks).

Robot03 (Robots collection) is the six-axis robot of robot_generator.py with
the MIG torch tool.

Templates (Products collection): Weld_Frame (the workpiece: two rails, three
cross members, four feet, square tube 80 mm) with seam markers
Weld_Frame_Seam<j>_A/B and Weld_Frame_RailBottom, and Weld_Bead (one bead
segment, scaled along x at run time).

Contract with the C program (src/welding_scene.c): the node names above,
markers Spot_Weld_Turntable, Spot_Weld_Fixture0/1, Spot_Weld_Stand and
Label_Welding. Positions come from layout.py.
"""

import math

from common import MeshBuilder, make_empty, make_object, rotate_mesh_x90, text_mesh
from layout import (WELD_CELL, WELD_DECK_RADIUS, WELD_DECK_TOP, WELD_FIXTURE_OFFSET, WELD_FUME_COLUMN,
                    WELD_GATE_X, WELD_HOOD, WELD_LABEL, WELD_LOAD_OPENING, WELD_POWER_SOURCE, WELD_ROBOT,
                    WELD_SCREEN_TOP, WELD_SHUTTLE_PARK_X, WELD_STAND, WELD_STAND_TOP, WELD_SUPPORT_TOP,
                    WELD_TURNTABLE)

# Workpiece design (frame-local, origin at the centre of the feet bottoms).
TUBE = 0.08
RAIL_X = 0.29                 # rail centre lines at x = +-RAIL_X
FRAME_LENGTH = 1.20           # along the rails (Blender y)
CROSS_Y = (-0.56, 0.0, 0.56)  # cross member centre lines
FOOT_Y = 0.56
FOOT_H = 0.08
FRAME_H = FOOT_H + TUBE
# Clamps press the rails between the seams; the shuttle forks pass under the
# rails between the feet and the middle cross member.
CLAMP_Y = 0.40
CLAMP_X = 0.43
FORK_Y = 0.28
FORK_DROP = 0.015             # fork top below the rail bottom while sliding in
FORK_BACK = 0.55              # carriage face east of the frame centre
FORK_TIP = -0.45


def _seams():
    """Top seams of the six T-joints: the cross member end meets the inner rail face."""
    seams = []
    for sx in (-1.0, 1.0):
        x = sx * (RAIL_X - TUBE / 2)
        for yc in CROSS_Y:
            seams.append(((x, yc - TUBE / 2, FRAME_H), (x, yc + TUBE / 2, FRAME_H)))
    return seams


def _build_frame_template(products, M):
    b = MeshBuilder()
    st = M["weld_steel"]
    for sx in (-1.0, 1.0):
        b.box((sx * RAIL_X, 0.0, FOOT_H + TUBE / 2), (TUBE, FRAME_LENGTH, TUBE), st, 0.004)
        for sy in (-1.0, 1.0):
            b.box((sx * RAIL_X, sy * FOOT_Y, FOOT_H / 2), (TUBE, TUBE, FOOT_H), st, 0.003)
            b.box((sx * RAIL_X, sy * FOOT_Y, 0.003), (TUBE + 0.02, TUBE + 0.02, 0.006), M["steel_dark"])
    inner = 2 * (RAIL_X - TUBE / 2)
    for yc in CROSS_Y:
        b.box((0.0, yc, FOOT_H + TUBE / 2), (inner, TUBE, TUBE), st, 0.004)
    frame = make_object("Weld_Frame", b.to_mesh("WeldFrameMesh"), products)
    for j, (a, c) in enumerate(_seams()):
        make_empty(f"Weld_Frame_Seam{j}_A", products, location=a, parent=frame)
        make_empty(f"Weld_Frame_Seam{j}_B", products, location=c, parent=frame)
    make_empty("Weld_Frame_RailBottom", products, location=(0.0, 0.0, FOOT_H), parent=frame)

    b = MeshBuilder()
    b.box((0.0, 0.0, 0.002), (0.010, 0.009, 0.004), M["weld_bead"], 0.0015)
    make_object("Weld_Bead", b.to_mesh("WeldBeadMesh"), products)


def _fence(factory, M, fence_run):
    x0, x1, y0, y1 = WELD_CELL
    o0, o1 = WELD_LOAD_OPENING
    gate_half = 0.45
    runs = [((x1, o1), (x1, y1)), ((x1, y1), (x0, y1)), ((x0, y1), (x0, y0)),
            ((x0, y0), (WELD_GATE_X - gate_half, y0)), ((WELD_GATE_X + gate_half, y0), (x1, y0)),
            ((x1, y0), (x1, o0))]
    for k, (a, c) in enumerate(runs):
        fence_run(f"Weld_Fence_{k:02d}", factory, M, a, c)
    b = MeshBuilder()
    for sx in (-gate_half, gate_half):
        b.box((WELD_GATE_X + sx, y0, 1.0), (0.08, 0.08, 2.0), M["safety_yellow"], 0.004)
    b.box((WELD_GATE_X, y0, 2.0), (2 * gate_half + 0.08, 0.08, 0.08), M["safety_yellow"], 0.004)
    # Light curtain: emitter and receiver columns on both sides of the loading opening.
    for y in (o0 - 0.05, o1 + 0.05):
        b.box((x1, y, 0.95), (0.07, 0.07, 1.9), M["steel_dark"], 0.004)
        b.box((x1, y + (0.037 if y < o0 else -0.037), 0.95), (0.03, 0.004, 1.6), M["weld_led_green"])
    make_object("Weld_LightCurtain", b.to_mesh("WeldLightCurtainMesh"), factory)

    # Floor: epoxy cell floor and hazard band along the loading side.
    b = MeshBuilder()
    b.box_minmax((x0, y0, 0.0), (x1, y1, 0.003), M["epoxy"])
    b.box_minmax((x1, o0, 0.0), (x1 + 0.2, o1, 0.006), M["hazard"])
    make_object("Weld_FloorMarkings", b.to_mesh("WeldFloorMarkingsMesh"), factory, props={"noshadow": 1})


def _curtains(factory, M):
    """Orange PVC strip curtains inside the fence around the robot side."""
    x0, x1, y0, y1 = WELD_CELL
    b = MeshBuilder()
    strip, gap, top = 0.20, 0.012, 2.05
    for (ax, ay), (bx, by) in (((x0 + 0.15, y1 - 0.15), (-9.9, y1 - 0.15)),
                               ((x0 + 0.15, y0 + 0.15), (-9.9, y0 + 0.15))):
        length = math.hypot(bx - ax, by - ay)
        n = int(length / (strip + gap))
        b.cylinder_between((ax, ay, top + 0.03), (bx, by, top + 0.03), 0.02, M["galvanised"], segments=8)
        for i in range(n):
            cx = ax + (bx - ax) * (i + 0.5) / n
            b.box((cx, ay, (top + 0.15) / 2), (strip, 0.003, top - 0.15), M["weld_curtain"])
    for sx in (x0 + 0.15, -9.9):
        for sy in (y0 + 0.15, y1 - 0.15):
            b.box((sx, sy, top / 2 + 0.02), (0.05, 0.05, top + 0.04), M["galvanised"])
    make_object("Weld_Curtains", b.to_mesh("WeldCurtainsMesh"), factory, props={"noshadow": 1})


def _equipment(factory, M):
    px, py = WELD_POWER_SOURCE
    b = MeshBuilder()
    b.box((px, py, 0.55), (0.60, 0.60, 1.10), M["weld_blue"], 0.02)
    b.box((px + 0.302, py, 0.85), (0.004, 0.44, 0.30), M["sign_board"])
    b.box((px + 0.305, py + 0.1, 0.85), (0.002, 0.12, 0.08), M["screen_a"])
    for dz in (0.55, 0.45):
        b.cylinder((px + 0.31, py - 0.12, dz), 0.025, 0.02, M["steel_dark"], axis="X", segments=12)
    b.cylinder((px, py, 1.32), 0.25, 0.40, M["steel_dark"], segments=24)       # wire drum
    b.cylinder((px, py, 1.53), 0.08, 0.04, M["chrome"], segments=16)
    make_object("Weld_PowerSource", b.to_mesh("WeldPowerSourceMesh"), factory, props={"obstacle": 1})

    rx, ry = WELD_ROBOT[0]
    b = MeshBuilder()
    b.box_minmax((px + 0.30, py - 0.08, 0.0), (rx - 0.45, py + 0.08, 0.05), M["safety_yellow"])  # cable cover
    b.box_minmax((rx - 0.53, py - 0.08, 0.0), (rx - 0.45, ry - 0.35, 0.05), M["safety_yellow"])
    make_object("Weld_CableCover", b.to_mesh("WeldCableCoverMesh"), factory)

    # Fume extraction: column, articulated duct arm, hood over the robot-side fixture.
    fx, fy = WELD_FUME_COLUMN
    hx, hy, hz = WELD_HOOD
    b = MeshBuilder()
    b.cylinder((fx, fy, 1.6), 0.09, 3.2, M["steel_grey"], segments=16)
    b.box((fx, fy, 0.02), (0.5, 0.5, 0.04), M["steel_dark"])
    make_object("Weld_FumeColumn", b.to_mesh("WeldFumeColumnMesh"), factory, props={"obstacle": 1})
    b = MeshBuilder()
    knee = (fx + 1.2, fy - 0.6, 3.25)
    b.cylinder_between((fx, fy, 3.2), knee, 0.10, M["galvanised"], segments=14)
    b.cylinder((knee[0], knee[1], knee[2]), 0.13, 0.14, M["steel_dark"], segments=14)
    b.cylinder_between(knee, (hx, hy, hz + 0.45), 0.10, M["galvanised"], segments=14)
    make_object("Weld_FumeArm", b.to_mesh("WeldFumeArmMesh"), factory)
    b = MeshBuilder()
    b.cylinder((hx, hy, hz + 0.25), 0.40, 0.10, M["steel_grey"], segments=24, radius2=0.12)
    b.cylinder((hx, hy, hz + 0.12), 0.40, 0.24, M["galvanised"], segments=24)
    make_object("Weld_FumeHood", b.to_mesh("WeldFumeHoodMesh"), factory, props={"obstacle": 1})

    # Turntable pedestal (static part of the positioner).
    tx, ty = WELD_TURNTABLE
    b = MeshBuilder()
    b.cylinder((tx, ty, (WELD_DECK_TOP - 0.08) / 2), WELD_DECK_RADIUS - 0.08, WELD_DECK_TOP - 0.08,
               M["machine_grey"], segments=40)
    b.cylinder((tx, ty, 0.03), WELD_DECK_RADIUS, 0.06, M["steel_dark"], segments=40)
    make_object("Weld_TurntableBase", b.to_mesh("WeldTurntableBaseMesh"), factory, props={"obstacle": 1})

    # Shuttle rail from the deck edge to beyond the stand.
    sx0 = tx + WELD_DECK_RADIUS + 0.02
    sx1 = WELD_STAND[0] + FORK_BACK + 0.45
    b = MeshBuilder()
    for dy in (-0.25, 0.25):
        b.box_minmax((sx0, ty + dy - 0.03, 0.0), (sx1, ty + dy + 0.03, 0.08), M["steel_dark"])
    b.box_minmax((sx0, ty - 0.3, 0.0), (sx1, ty + 0.3, 0.01), M["steel_grey"])
    make_object("Weld_ShuttleRail", b.to_mesh("WeldShuttleRailMesh"), factory)

    # Hand-off stand: table top at WELD_STAND_TOP (contract with the overhead conveyor).
    sx, sy = WELD_STAND
    b = MeshBuilder()
    b.box((sx, sy, WELD_STAND_TOP - 0.015), (0.78, 1.30, 0.03), M["steel_grey"], 0.004)
    for dx in (-0.34, 0.34):
        for dy in (-0.58, 0.58):
            b.box((sx + dx, sy + dy, (WELD_STAND_TOP - 0.03) / 2), (0.06, 0.06, WELD_STAND_TOP - 0.03),
                  M["safety_yellow"], 0.003)
    make_object("Weld_Stand", b.to_mesh("WeldStandMesh"), factory, props={"obstacle": 1})
    me = text_mesh("Weld_StandSignMesh", "HAND-OFF", 0.07, M["sign_text"], extrude=0.002)
    rotate_mesh_x90(me)
    make_object("Weld_StandSign", me, factory, location=(sx, sy - 0.66, WELD_STAND_TOP - 0.06))


def _clamp_mesh(M):
    """Toggle clamp in its local frame: hinge at the origin, arm along +x, closed."""
    b = MeshBuilder()
    b.box_minmax((-0.03, -0.03, WELD_DECK_TOP + 0.03 - (WELD_SUPPORT_TOP + FRAME_H + 0.01)),
                 (0.03, 0.03, -0.01), M["steel_dark"], 0.003)
    b.box_minmax((-0.02, -0.018, -0.012), (0.13, 0.018, 0.018), M["weld_blue"], 0.003)
    b.cylinder((0.12, 0.0, -0.01), 0.012, 0.02, M["rubber"], segments=10)
    b.box_minmax((-0.07, -0.01, 0.0), (-0.02, 0.01, 0.05), M["red_tool"], 0.002)       # handle
    return b.to_mesh("WeldClampMesh")


def _positioner(machines, M):
    tx, ty = WELD_TURNTABLE
    table = make_object("Weld_Turntable", None, machines, location=(tx, ty, WELD_DECK_TOP), props={"dynamic": 1})
    b = MeshBuilder((tx, ty, WELD_DECK_TOP))
    b.cylinder((tx, ty, WELD_DECK_TOP - 0.04), WELD_DECK_RADIUS, 0.08, M["steel_grey"], segments=48)
    b.cylinder((tx, ty, WELD_DECK_TOP - 0.002), 0.25, 0.006, M["hazard"], segments=24)
    make_object("Weld_TurntableDeck", b.to_mesh("WeldTurntableDeckMesh"), machines, parent=table)

    b = MeshBuilder((tx, ty, WELD_DECK_TOP))
    b.box_minmax((tx - 0.02, ty - 1.4, WELD_DECK_TOP), (tx + 0.02, ty + 1.4, WELD_SCREEN_TOP), M["steel_grey"])
    b.box_minmax((tx - 0.03, ty - 1.4, WELD_SCREEN_TOP - 0.05), (tx + 0.03, ty + 1.4, WELD_SCREEN_TOP),
                 M["safety_yellow"])
    make_object("Weld_Screen", b.to_mesh("WeldScreenMesh"), machines, parent=table)

    clamp = _clamp_mesh(M)
    hinge_z = WELD_SUPPORT_TOP + FRAME_H + 0.01
    for f, side in ((0, 1.0), (1, -1.0)):
        cx = tx + side * WELD_FIXTURE_OFFSET
        b = MeshBuilder((tx, ty, WELD_DECK_TOP))
        b.box_minmax((cx - 0.40, ty - 0.66, WELD_DECK_TOP), (cx + 0.40, ty + 0.66, WELD_DECK_TOP + 0.03),
                     M["steel_dark"], 0.004)
        for sx in (-1.0, 1.0):
            for sy in (-1.0, 1.0):
                b.box_minmax((cx + sx * RAIL_X - 0.05, ty + sy * FOOT_Y - 0.05, WELD_DECK_TOP + 0.03),
                             (cx + sx * RAIL_X + 0.05, ty + sy * FOOT_Y + 0.05, WELD_SUPPORT_TOP),
                             M["machine_grey"], 0.003)
                b.cylinder((cx + sx * RAIL_X, ty + sy * FOOT_Y, WELD_SUPPORT_TOP + 0.006), 0.012, 0.012,
                           M["chrome"], segments=8)
        make_object(f"Weld_Fixture{f}", b.to_mesh(f"WeldFixture{f}Mesh"), machines, parent=table)
        k = 0
        for sx in (-1.0, 1.0):
            for sy in (-1.0, 1.0):
                hx, hy = cx + sx * CLAMP_X, ty + sy * CLAMP_Y
                make_object(f"Weld_Clamp_{f}{k}", clamp, machines,
                            location=(hx - tx, hy - ty, hinge_z - WELD_DECK_TOP),
                            rotation_z=(math.pi if sx > 0 else 0.0), parent=table, props={"dynamic": 1})
                k += 1


def _shuttle(machines, M):
    tx, ty = WELD_TURNTABLE
    fork_top = WELD_SUPPORT_TOP + FOOT_H - FORK_DROP
    origin = (WELD_SHUTTLE_PARK_X, ty, fork_top)
    shuttle = make_object("Weld_Shuttle", None, machines, location=origin, props={"dynamic": 1})
    px = WELD_SHUTTLE_PARK_X
    b = MeshBuilder(origin)
    b.box_minmax((px + FORK_BACK + 0.02, ty - 0.32, 0.05), (px + FORK_BACK + 0.26, ty + 0.32, 0.40),
                 M["robot_orange"], 0.01)
    for dy in (-0.25, 0.25):
        b.box_minmax((px + FORK_BACK + 0.06, ty + dy - 0.03, 0.40), (px + FORK_BACK + 0.12, ty + dy + 0.03, 1.40),
                     M["steel_dark"])
    b.box_minmax((px + FORK_BACK + 0.05, ty - 0.30, 1.40), (px + FORK_BACK + 0.13, ty + 0.30, 1.46),
                 M["safety_yellow"])
    for dx in (0.06, 0.22):
        for dy in (-0.25, 0.25):
            b.cylinder((px + FORK_BACK + dx, ty + dy, 0.09), 0.045, 0.05, M["rubber"], axis="Y", segments=12)
    make_object("Weld_ShuttleCarriage", b.to_mesh("WeldShuttleCarriageMesh"), machines, parent=shuttle)

    b = MeshBuilder(origin)
    for dy in (-FORK_Y, FORK_Y):
        b.box_minmax((px + FORK_TIP, ty + dy - 0.03, fork_top - 0.035), (px + FORK_BACK, ty + dy + 0.03, fork_top),
                     M["steel_dark"], 0.003)
    b.box_minmax((px + FORK_BACK, ty - 0.34, fork_top - 0.06), (px + FORK_BACK + 0.04, ty + 0.34, fork_top + 0.28),
                 M["steel_grey"], 0.004)
    make_object("Weld_ShuttleFork", b.to_mesh("WeldShuttleForkMesh"), machines, parent=shuttle,
                props={"dynamic": 1})


def _markers(factory):
    tx, ty = WELD_TURNTABLE
    make_empty("Spot_Weld_Turntable", factory, location=(tx, ty, WELD_DECK_TOP))
    make_empty("Spot_Weld_Fixture0", factory, location=(tx + WELD_FIXTURE_OFFSET, ty, WELD_SUPPORT_TOP))
    make_empty("Spot_Weld_Fixture1", factory, location=(tx - WELD_FIXTURE_OFFSET, ty, WELD_SUPPORT_TOP))
    make_empty("Spot_Weld_Stand", factory, location=(WELD_STAND[0], WELD_STAND[1], WELD_STAND_TOP))
    make_empty("Label_Welding", factory, location=WELD_LABEL)


def build_welding(factory, machines, robots, products, M, fence_run, build_robot):
    """Entry point called from factory_generator.main()."""
    _fence(factory, M, fence_run)
    _curtains(factory, M)
    _equipment(factory, M)
    _markers(factory)
    _positioner(machines, M)
    _shuttle(machines, M)
    (rx, ry), yaw = WELD_ROBOT
    build_robot("Robot03", (rx, ry), yaw, robots, M, tool="torch")
    _build_frame_template(products, M)
