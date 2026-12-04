"""Production machines: CNC machining centre, robotic assembly station with a
cap feeder, quality inspection tunnel, sorting pusher with reject bin,
packaging machine and a cartesian palletising gantry.

Moving parts are separate objects flagged `dynamic` and named
<Machine>_<Part>; the C application animates them. Enclosure walls are
flagged `obstacle` so the robot collision checker sees them.
"""

import math

from mathutils import Euler

from common import MeshBuilder, make_empty, make_object, text_mesh, rotate_mesh_x90
from layout import (ASM_FIXTURE, BELT_TOP, BELT_WIDTH, C3, C4, CAP_FEEDER, CNC_FIXTURE, INSPECT_X,
                    PACKAGE_Y, PALLET_CENTER, REJECT_BIN, SORTER_X)
from layout import CNC_MAGAZINE_DISC_Z, CNC_MAGAZINE_OFFSET, CNC_MAGAZINE_RADIUS, CNC_TOOL_POCKETS

TABLE_TOP = 0.90
OPEN_TOP = 2.14      # top of the CNC door opening (robot forearm clearance)
DOOR_TRAVEL = 1.42   # lift that clears the opening; read by the C renderer from extras


def _part(name, coll, builder, props=None, parent=None, location=(0, 0, 0)):
    return make_object(name, builder.to_mesh(name + "Mesh"), coll, location=location, parent=parent, props=props)


def _box_part(name, coll, M, mat, lo, hi, props=None, bevel=0.0):
    center = tuple((a + b) / 2 for a, b in zip(lo, hi))
    b = MeshBuilder(center)
    b.box_minmax(lo, hi, M[mat], bevel=bevel)
    return _part(name, coll, b, props, location=center)


def status_lamp(name, coll, M, pos, pole=0.0):
    """Signal beacon. The pole is static; the lamp body is dynamic (colour set by state)."""
    if pole > 0.0:
        b = MeshBuilder()
        b.cylinder((pos[0], pos[1], pos[2] - pole / 2), 0.018, pole, M["steel_dark"], segments=8)
        b.cylinder((pos[0], pos[1], pos[2] - pole + 0.01), 0.07, 0.02, M["steel_dark"], segments=12)
        _part(name + "Pole", coll, b)
    b = MeshBuilder(pos)
    b.cylinder((pos[0], pos[1], pos[2] + 0.06), 0.045, 0.12, M["status_lamp"], segments=16)
    b.cylinder((pos[0], pos[1], pos[2] + 0.125), 0.03, 0.01, M["steel_dark"], segments=12)
    _part(name, coll, b, props={"dynamic": 1}, location=pos)


def hmi_panel(name, coll, M, pos, facing_rot, screen="screen_b"):
    """Operator panel on a pole; the screen faces -Y before rotation."""
    b = MeshBuilder(pos)
    x, y, z = pos
    b.cylinder((x, y, z / 2), 0.03, z, M["steel_dark"], segments=10)
    b.box((x, y, z + 0.18), (0.46, 0.08, 0.36), M["machine_grey"], bevel=0.01)
    b.facing_quad((x - 0.19, y - 0.042, z + 0.06), (x + 0.19, y - 0.042, z + 0.06),
                  (x + 0.19, y - 0.042, z + 0.30), (x - 0.19, y - 0.042, z + 0.30), (0, -1, 0), M[screen])
    b.box((x + 0.17, y - 0.045, z + 0.02), (0.04, 0.01, 0.04), M["safety_red"])
    obj = _part(name, coll, b, location=pos)
    obj.rotation_euler = (0, 0, facing_rot)
    return obj


def label_text(name, coll, M, text, pos, size, rot=0.0, mat="sign_text"):
    me = text_mesh(name + "Mesh", text, size, M[mat], extrude=0.003)
    rotate_mesh_x90(me)
    return make_object(name, me, coll, location=pos, rotation_z=rot)


# --------------------------------------------------------------------------
# CNC machining centre (Robot01 loads and unloads it through the front door)
# --------------------------------------------------------------------------

def build_cnc(coll, M):
    fx, fy = CNC_FIXTURE
    x0, x1, y0, y1, h = fx - 1.3, fx + 1.3, fy - 0.40, fy + 2.10, 2.3
    obs = {"obstacle": 1}
    _box_part("CNC01_Plinth", coll, M, "steel_dark", (x0, y0, 0), (x1, y1, 0.12))
    _box_part("CNC01_WallLeft", coll, M, "machine_white", (x0, y0, 0.12), (x0 + 0.08, y1, h), obs)
    _box_part("CNC01_WallRight", coll, M, "machine_white", (x1 - 0.08, y0, 0.12), (x1, y1, h), obs)
    _box_part("CNC01_WallBack", coll, M, "machine_white", (x0, y1 - 0.08, 0.12), (x1, y1, h), obs)
    _box_part("CNC01_Roof", coll, M, "machine_grey", (x0, y0, h - 0.08), (x1, y1, h), obs)
    _box_part("CNC01_FrontSill", coll, M, "machine_grey", (x0 + 0.08, y0, 0.12), (x1 - 0.08, y0 + 0.08, 0.78), obs)
    _box_part("CNC01_FrontHeader", coll, M, "machine_grey", (x0 + 0.08, y0, OPEN_TOP), (x1 - 0.08, y0 + 0.08, h - 0.08), obs)
    _box_part("CNC01_JambLeft", coll, M, "machine_white", (x0 + 0.08, y0, 0.78), (fx - 0.85, y0 + 0.08, OPEN_TOP), obs)
    _box_part("CNC01_JambRight", coll, M, "machine_white", (fx + 0.85, y0, 0.78), (x1 - 0.08, y0 + 0.08, OPEN_TOP), obs)

    # Machine table with T-slots and a two-jaw vice clamping along X.
    b = MeshBuilder()
    b.box_minmax((fx - 0.55, fy - 0.25, 0.12), (fx + 0.55, fy + 0.95, TABLE_TOP - 0.04), M["machine_grey"], 0.01)
    b.box_minmax((fx - 0.55, fy - 0.25, TABLE_TOP - 0.04), (fx + 0.55, fy + 0.95, TABLE_TOP), M["steel_dark"])
    for i in range(5):
        yy = fy - 0.15 + i * 0.25
        b.box((fx, yy, TABLE_TOP + 0.001), (1.08, 0.02, 0.002), M["rubber"])
    for sx in (-1, 1):
        b.box_minmax((fx + sx * 0.17 - 0.04, fy - 0.12, TABLE_TOP), (fx + sx * 0.17 + 0.04, fy + 0.12, TABLE_TOP + 0.08),
                     M["steel_dark"], 0.004)
        b.box_minmax((fx + sx * 0.25 - 0.04, fy - 0.08, TABLE_TOP), (fx + sx * 0.25 + 0.04, fy + 0.08, TABLE_TOP + 0.05),
                     M["chrome"], 0.003)
    # Column and cross beam carrying the spindle head.
    b.box_minmax((fx - 0.2, fy + 1.05, 0.12), (fx + 0.2, fy + 1.45, 2.2), M["machine_grey"], 0.02)
    b.box_minmax((x0 + 0.1, fy + 0.55, 1.95), (x1 - 0.1, fy + 0.85, 2.14), M["machine_grey"], 0.02)
    b.box_minmax((x0 + 0.1, fy + 0.52, 2.02), (x1 - 0.1, fy + 0.55, 2.06), M["chrome"])
    # Chip tray and coolant tank behind the machine.
    b.box_minmax((fx - 1.2, y1, 0), (fx - 0.5, y1 + 0.6, 0.6), M["machine_blue"], 0.02)
    b.box_minmax((fx + 0.3, y1, 0), (fx + 1.2, y1 + 0.5, 0.9), M["cabinet"], 0.02)
    b.box_minmax((fx + 0.35, y1 + 0.501, 0.55), (fx + 0.6, y1 + 0.505, 0.75), M["screen_a"])
    # Door guide rails above the opening (the door rises along them).
    for sx in (-0.93, 0.93):
        b.box_minmax((fx + sx - 0.03, y0 - 0.12, 0.76), (fx + sx + 0.03, y0 - 0.06, 3.65), M["steel_dark"])
    b.box_minmax((fx - 0.96, y0 - 0.12, 3.62), (fx + 0.96, y0 - 0.06, 3.68), M["steel_dark"])
    _part("CNC01_Machine", coll, b)

    # Vertical lift door with a viewing window (dynamic: moves up to open).
    dc = (fx, y0 - 0.09, 1.46)
    b = MeshBuilder(dc)
    b.box_minmax((fx - 0.9, y0 - 0.11, 0.76), (fx + 0.9, y0 - 0.07, 0.98), M["machine_white"], 0.005)
    b.box_minmax((fx - 0.9, y0 - 0.11, 1.94), (fx + 0.9, y0 - 0.07, OPEN_TOP + 0.02), M["machine_white"], 0.005)
    b.box_minmax((fx - 0.9, y0 - 0.11, 0.98), (fx - 0.7, y0 - 0.07, 1.94), M["machine_white"])
    b.box_minmax((fx + 0.7, y0 - 0.11, 0.98), (fx + 0.9, y0 - 0.07, 1.94), M["machine_white"])
    b.box_minmax((fx - 0.7, y0 - 0.095, 0.98), (fx + 0.7, y0 - 0.085, 1.94), M["glass"])
    b.box_minmax((fx - 0.15, y0 - 0.15, 0.84), (fx + 0.15, y0 - 0.11, 0.88), M["chrome"])
    _part("CNC01_Door", coll, b, props={"dynamic": 1, "travel": DOOR_TRAVEL}, location=dc)

    # Spindle head (moves in X and Z) with the spindle (rotates) as its child.
    hc = (fx, fy, 1.75)
    b = MeshBuilder(hc)
    b.box_minmax((fx - 0.15, fy - 0.12, 1.72), (fx + 0.15, fy + 0.62, 2.0), M["machine_blue"], 0.015)
    b.cylinder((fx, fy, 2.1), 0.11, 0.22, M["steel_dark"], segments=20)
    b.cylinder((fx, fy, 1.69), 0.08, 0.06, M["steel_dark"], segments=20)
    head = _part("CNC01_SpindleHead", coll, b, props={"dynamic": 1}, location=hc)
    sc = (fx, fy, 1.66)
    b = MeshBuilder(sc)
    b.cylinder((fx, fy, 1.60), 0.05, 0.12, M["chrome"], segments=16)
    b.cylinder((fx, fy, 1.50), 0.016, 0.10, M["steel_dark"], segments=8)
    b.box((fx + 0.03, fy, 1.60), (0.012, 0.012, 0.10), M["steel_dark"])
    make_object("CNC01_Spindle", b.to_mesh("CNC01_SpindleMesh"), coll, location=(0, 0, sc[2] - hc[2]),
                parent=head, props={"dynamic": 1})

    status_lamp("CNC01_StatusLamp", coll, M, (x1 - 0.15, y0 + 0.15, h + 0.15), pole=0.15)
    hmi_panel("CNC01_HMI", coll, M, (x1 + 0.35, y0 + 0.05, 1.25), 0.0)
    label_text("CNC01_Label", coll, M, "CNC 01", (fx, y0 - 0.002, 2.20), 0.11, mat="steel_dark")
    build_cnc_tool_magazine(coll, M, x0, x1)


def build_cnc_tool_magazine(coll, M, x0, x1):
    """Feature 08: carousel tool magazine inside the CNC enclosure, on the side
    given by CNC_MAGAZINE_OFFSET. The carousel (dynamic) turns about its vertical
    axis during tool changes. Pocket 0 starts at the pickup point on the rim that
    faces the spindle, marked by Spot_CNC_ToolPocket at the height the spindle
    origin has when the spindle tip is seated on a tool holder."""
    fx, fy = CNC_FIXTURE
    mx, my = fx + CNC_MAGAZINE_OFFSET[0], fy + CNC_MAGAZINE_OFFSET[1]
    side = 1.0 if CNC_MAGAZINE_OFFSET[0] > 0.0 else -1.0  # +1: east of the spindle
    wall_x = x1 - 0.08 if side > 0.0 else x0 + 0.08       # inner face of the side wall
    pick_x = mx - side * CNC_MAGAZINE_RADIUS                # rim point facing the spindle
    a0 = math.pi if side > 0.0 else 0.0
    disc_z, holder_h, tip_to_origin = CNC_MAGAZINE_DISC_Z, 0.10, 0.21
    # Static bracket from the side wall to the carousel hub (below the spindle head).
    b = MeshBuilder()
    b.box_minmax((mx - 0.03, my - 0.03, disc_z + 0.02), (mx + 0.03, my + 0.03, 1.62), M["steel_dark"])
    b.box_minmax((min(mx, wall_x), my - 0.04, 1.56), (max(mx, wall_x), my + 0.04, 1.62), M["steel_dark"])
    _part("CNC01_MagazineBracket", coll, b)
    # Carousel: disc, hub and one holder per pocket; a yellow tab marks pocket 0.
    c = (mx, my, disc_z)
    b = MeshBuilder(c)
    b.cylinder((mx, my, disc_z - 0.015), CNC_MAGAZINE_RADIUS + 0.05, 0.03, M["machine_grey"], segments=32)
    b.cylinder((mx, my, disc_z + 0.01), 0.05, 0.02, M["steel_dark"], segments=16)
    for k in range(CNC_TOOL_POCKETS):
        a = a0 + 2.0 * math.pi * k / CNC_TOOL_POCKETS
        px, py = mx + CNC_MAGAZINE_RADIUS * math.cos(a), my + CNC_MAGAZINE_RADIUS * math.sin(a)
        b.cylinder((px, py, disc_z + holder_h * 0.35), 0.03, holder_h * 0.7, M["steel_dark"], segments=12)
        b.cylinder((px, py, disc_z + holder_h * 0.85), 0.018, holder_h * 0.3, M["chrome"], segments=10)
    b.box((pick_x - side * 0.045, my, disc_z - 0.015), (0.02, 0.04, 0.032), M["safety_yellow"])
    _part("CNC01_ToolMagazine", coll, b, props={"dynamic": 1}, location=c)
    make_empty("Spot_CNC_ToolPocket", coll, location=(pick_x, my, disc_z + holder_h + tip_to_origin))


# --------------------------------------------------------------------------
# Robotic assembly station: fixture table and a cap feeder magazine
# --------------------------------------------------------------------------

def build_assembly(coll, M):
    ax, ay = ASM_FIXTURE
    b = MeshBuilder()
    b.box_minmax((ax - 0.55, ay - 0.35, TABLE_TOP - 0.06), (ax + 0.55, ay + 0.65, TABLE_TOP), M["steel_grey"], 0.008)
    for sx in (-0.5, 0.5):
        for sy in (-0.3, 0.6):
            b.box((ax + sx, ay + sy, (TABLE_TOP - 0.06) / 2), (0.06, 0.06, TABLE_TOP - 0.06), M["machine_grey"])
    b.box((ax, ay + 0.15, 0.25), (1.0, 0.9, 0.04), M["machine_grey"])
    for sx in (-1, 1):
        b.box_minmax((ax + sx * 0.17 - 0.03, ay - 0.10, TABLE_TOP), (ax + sx * 0.17 + 0.03, ay + 0.10, TABLE_TOP + 0.05),
                     M["safety_yellow"], 0.004)
    # Small parts bins on the back of the table.
    for i, mat in enumerate(("machine_blue", "safety_red", "machine_blue")):
        bx = ax - 0.35 + i * 0.35
        b.box_minmax((bx - 0.14, ay + 0.35, TABLE_TOP), (bx + 0.14, ay + 0.6, TABLE_TOP + 0.12), M[mat], 0.006)
    _part("Assembly01_Table", coll, b, props={"obstacle": 1})

    cx, cy = CAP_FEEDER
    b = MeshBuilder()
    b.box_minmax((cx - 0.18, cy - 0.15, 0), (cx + 0.18, cy + 0.45, 0.84), M["machine_blue"], 0.01)
    b.box_minmax((cx - 0.12, cy - 0.10, 0.84), (cx + 0.12, cy + 0.10, TABLE_TOP), M["steel_dark"])
    b.box_minmax((cx - 0.05, cy + 0.12, 0.86), (cx + 0.05, cy + 0.20, 0.92), M["chrome"])
    _part("Assembly01_Feeder", coll, b, props={"obstacle": 1})
    # The magazine is a separate obstacle so its collision box stays tight.
    b = MeshBuilder()
    b.cylinder((cx, cy + 0.27, 1.18), 0.075, 0.62, M["inspection_cover"], segments=20)
    b.cylinder((cx, cy + 0.27, 1.50), 0.085, 0.03, M["steel_dark"], segments=20)
    _part("Assembly01_Magazine", coll, b, props={"obstacle": 1})
    # Static cap stack visible inside the magazine.
    for i in range(10):
        c = MeshBuilder()
        c.cylinder((0, 0, 0.025), 0.06, 0.05, M["cap"], segments=20)
        make_object(f"Assembly01_FeederCap_{i:02d}", c.to_mesh(f"FeederCap{i}"), coll,
                    location=(cx, cy + 0.27, 0.88 + i * 0.055))
    status_lamp("Assembly01_StatusLamp", coll, M, (ax - 0.75, ay + 0.6, 1.9), pole=1.9)
    hmi_panel("Assembly01_HMI", coll, M, (ax - 1.0, ay - 0.1, 1.2), 0.0, "screen_a")


# --------------------------------------------------------------------------
# Quality inspection tunnel over conveyor C3
# --------------------------------------------------------------------------

def build_inspection(coll, M):
    x, y = INSPECT_X, C3[0][1]
    hw = BELT_WIDTH / 2 + 0.17
    b = MeshBuilder()
    for sx in (-0.6, 0.6):
        for sy in (-hw, hw):
            b.box((x + sx, y + sy, 0.95), (0.06, 0.06, 1.9), M["alu"], 0.004)
    for sy in (-hw, hw):
        b.box((x, y + sy, 1.88), (1.26, 0.06, 0.06), M["alu"], 0.004)
    for sx in (-0.6, 0.6):
        b.box((x + sx, y, 1.88), (0.06, 2 * hw + 0.06, 0.06), M["alu"], 0.004)
    b.box((x, y, 1.91), (1.26, 2 * hw + 0.06, 0.02), M["steel_dark"])
    for sy in (-hw, hw):
        b.box((x, y + sy, 1.42), (1.14, 0.008, 0.9), M["inspection_cover"])
    # Camera head, lens and ring light looking down at the belt.
    b.box((x, y, 1.80), (0.18, 0.14, 0.12), M["robot_dark"], 0.01)
    b.cylinder((x, y, 1.71), 0.045, 0.06, M["chrome"], segments=16)
    b.cylinder((x, y, 1.675), 0.035, 0.01, M["glass"], segments=16)
    b.cylinder((x, y, 1.64), 0.12, 0.02, M["ring_light"], segments=24)
    for sy in (-hw + 0.05, hw - 0.05):
        b.box((x, y + sy * 0.5, 1.84), (0.04, abs(sy) * 0.5, 0.03), M["steel_dark"])
    _part("Inspection01_Tunnel", coll, b, props={"obstacle": 1})

    sc = (x, y, 1.30)
    b = MeshBuilder(sc)
    b.box(sc, (0.035, 2 * hw - 0.1, 0.035), M["scan_light"])
    b.box((x, y, 1.33), (0.06, 2 * hw - 0.08, 0.025), M["steel_dark"])
    _part("Inspection01_ScanLight", coll, b, props={"dynamic": 1}, location=sc)

    status_lamp("Inspection01_StatusLamp", coll, M, (x + 0.6, y - hw, 1.92))
    hmi_panel("Inspection01_HMI", coll, M, (x + 1.1, y - 0.95, 1.2), 0.0, "screen_a")


# --------------------------------------------------------------------------
# Sorting: pneumatic pusher diverts FAIL parts down a chute into a reject bin
# --------------------------------------------------------------------------

def build_sorter(coll, M):
    x, y = SORTER_X, C3[0][1]
    edge = y - BELT_WIDTH / 2 - 0.08
    z = BELT_TOP + 0.10
    b = MeshBuilder()
    b.cylinder((x, edge - 0.45, z), 0.055, 0.62, M["alu"], axis="Y", segments=18)
    b.box((x, edge - 0.78, z), (0.14, 0.06, 0.14), M["steel_dark"], 0.005)
    b.box((x, edge - 0.12, z), (0.14, 0.06, 0.14), M["steel_dark"], 0.005)
    b.box((x, edge - 0.45, (z - 0.06) / 2), (0.08, 0.08, z - 0.06), M["steel_grey"])
    b.box((x, edge - 0.45, 0.006), (0.2, 0.2, 0.012), M["steel_dark"])
    _part("Sorter01_Actuator", coll, b)

    pc = (x, edge, z)
    b = MeshBuilder(pc)
    b.box(pc, (0.40, 0.025, 0.14), M["machine_blue"], 0.004)
    b.cylinder((x, edge - 0.32, z), 0.016, 0.62, M["chrome"], axis="Y", segments=10)
    _part("Sorter01_Pusher", coll, b, props={"dynamic": 1}, location=pc)

    # Chute from the far belt edge down into the bin.
    top_y = y + BELT_WIDTH / 2 + 0.06
    bin_y0 = REJECT_BIN[1] - 0.40
    run = bin_y0 + 0.10 - top_y
    drop = BELT_TOP - 0.02 - 0.78
    angle = math.atan2(drop, run)
    length = math.hypot(run, drop)
    mid = (x, (top_y + bin_y0 + 0.10) / 2, (BELT_TOP - 0.02 + 0.78) / 2)
    b = MeshBuilder()
    rot = Euler((-angle, 0, 0))
    b.oriented_box(mid, (0.52, length, 0.02), rot, M["galvanised"])
    for sx in (-0.27, 0.27):
        b.oriented_box((x + sx, mid[1], mid[2] + 0.06), (0.02, length, 0.12), rot, M["galvanised"])
    for sx in (-0.22, 0.22):
        b.box((x + sx, mid[1], (mid[2] - 0.02) / 2), (0.04, 0.04, mid[2] - 0.02), M["steel_grey"])
    _part("Sorter01_Chute", coll, b)

    bx, by = REJECT_BIN
    b = MeshBuilder()
    w, d, h, t = 0.9, 0.8, 0.70, 0.03
    b.box_minmax((bx - w / 2, by - d / 2, 0.03), (bx + w / 2, by + d / 2, 0.06), M["safety_red"])
    b.box_minmax((bx - w / 2, by - d / 2, 0.03), (bx + w / 2, by - d / 2 + t, h), M["safety_red"], 0.004)
    b.box_minmax((bx - w / 2, by + d / 2 - t, 0.03), (bx + w / 2, by + d / 2, h), M["safety_red"], 0.004)
    b.box_minmax((bx - w / 2, by - d / 2, 0.03), (bx - w / 2 + t, by + d / 2, h), M["safety_red"], 0.004)
    b.box_minmax((bx + w / 2 - t, by - d / 2, 0.03), (bx + w / 2, by + d / 2, h), M["safety_red"], 0.004)
    for sx in (-0.35, 0.35):
        for sy in (-0.3, 0.3):
            b.cylinder((bx + sx, by + sy, 0.03), 0.035, 0.05, M["rubber"], axis="X", segments=10)
    _part("Sorter01_RejectBin", coll, b, props={"obstacle": 1})
    label_text("Sorter01_BinLabel", coll, M, "REJECT", (bx, by - d / 2 - 0.002, 0.45), 0.11)
    status_lamp("Sorter01_StatusLamp", coll, M, (x - 0.6, edge - 0.3, 1.7), pole=1.7)


# --------------------------------------------------------------------------
# Packaging machine spanning conveyor C4 (box erecting, loading, sealing)
# --------------------------------------------------------------------------

def build_packaging(coll, M):
    x, y = C4[0][0], PACKAGE_Y
    x0, x1, y0, y1 = x - 0.75, x + 0.75, y - 0.9, y + 0.9
    b = MeshBuilder()
    hw = BELT_WIDTH / 2 + 0.08
    b.box_minmax((x0, y0, 0), (x - hw, y1, 0.80), M["machine_white"], 0.01)
    b.box_minmax((x + hw, y0, 0), (x1, y1, 0.80), M["machine_white"], 0.01)
    b.box_minmax((x0, y0, 1.72), (x1, y1, 2.2), M["machine_white"], 0.015)
    b.box_minmax((x0 + 0.02, y0 - 0.005, 1.95), (x1 - 0.02, y0 + 0.02, 2.0), M["safety_yellow"])
    for px in (x0, x1 - 0.08):
        for py in (y0, y1 - 0.08):
            b.box_minmax((px, py, 0.8), (px + 0.08, py + 0.08, 1.72), M["machine_grey"])
    for px in (x0 + 0.01, x1 - 0.02):
        b.box_minmax((px, y0 + 0.08, 0.8), (px + 0.01, y1 - 0.08, 1.72), M["glass"])
    # Guide rods for the sealing head.
    for sx in (-0.22, 0.22):
        b.cylinder((x + sx, y, 1.5), 0.018, 0.5, M["chrome"], segments=10)
    _part("Packaging01_Body", coll, b, props={"obstacle": 1})

    sc = (x, y, 1.55)
    b = MeshBuilder(sc)
    b.box(sc, (0.42, 0.42, 0.10), M["machine_blue"], 0.01)
    b.cylinder((x, y + 0.12, 1.47), 0.07, 0.09, M["tape"], axis="X", segments=18)
    b.cylinder((x, y + 0.12, 1.47), 0.03, 0.10, M["steel_dark"], axis="X", segments=10)
    b.box((x, y - 0.1, 1.485), (0.12, 0.05, 0.03), M["steel_dark"])
    _part("Packaging01_Sealer", coll, b, props={"dynamic": 1}, location=sc)

    # Magazine of flat box blanks beside the machine.
    b = MeshBuilder()
    b.box_minmax((x1 + 0.15, y - 0.35, 0), (x1 + 0.75, y + 0.35, 0.75), M["steel_grey"], 0.01)
    for i in range(12):
        b.box((x1 + 0.45, y, 0.76 + i * 0.022), (0.52, 0.62, 0.018), M["cardboard"])
    _part("Packaging01_BlankMagazine", coll, b)
    status_lamp("Packaging01_StatusLamp", coll, M, (x1 - 0.1, y1 - 0.1, 2.2))
    hmi_panel("Packaging01_HMI", coll, M, (x1 + 0.5, y1 + 0.4, 1.2), 0.0)
    label_text("Packaging01_Label", coll, M, "PACK 01", (x, y0 - 0.006, 1.86), 0.12, mat="steel_dark")


# --------------------------------------------------------------------------
# Cartesian palletising gantry: bridge (X), carriage (Y), vertical head (Z)
# --------------------------------------------------------------------------

def build_palletizer(coll, M):
    px, py = PALLET_CENTER
    pick_x = C4[0][0]
    xa, xb = pick_x - 0.55, px + 0.9
    ya, yb = py - 1.1, py + 1.1
    b = MeshBuilder()
    for x in (xa, xb):
        for y in (ya, yb):
            b.box((x, y, 1.35), (0.12, 0.12, 2.7), M["safety_yellow"], 0.006)
            b.box((x, y, 0.01), (0.3, 0.3, 0.02), M["steel_dark"])
    for y in (ya, yb):
        b.box_minmax((xa - 0.06, y - 0.08, 2.6), (xb + 0.06, y + 0.08, 2.74), M["steel_grey"], 0.006)
        b.box_minmax((xa, y - 0.02, 2.74), (xb, y + 0.02, 2.77), M["chrome"])
    _part("Palletizer01_Frame", coll, b, props={"obstacle": 1})

    bc = (pick_x, py, 2.62)
    b = MeshBuilder(bc)
    b.box_minmax((pick_x - 0.09, ya - 0.05, 2.56), (pick_x + 0.09, yb + 0.05, 2.70), M["machine_blue"], 0.006)
    for y in (ya, yb):
        b.box_minmax((pick_x - 0.16, y - 0.1, 2.70), (pick_x + 0.16, y + 0.1, 2.82), M["steel_dark"], 0.005)
    bridge = _part("Palletizer01_Bridge", coll, b, props={"dynamic": 1}, location=bc)

    cc = (pick_x, py, 2.50)
    b = MeshBuilder(cc)
    b.box(cc, (0.30, 0.30, 0.22), M["steel_grey"], 0.01)
    b.cylinder((pick_x, py - 0.2, 2.55), 0.07, 0.12, M["steel_dark"], axis="Y", segments=16)
    carriage = make_object("Palletizer01_Carriage", b.to_mesh("Palletizer01_CarriageMesh"), coll,
                           location=(0, 0, cc[2] - bc[2]), parent=bridge, props={"dynamic": 1})

    hc = (pick_x, py, 1.40)
    b = MeshBuilder(hc)
    b.box((pick_x, py, 1.40 + 1.05), (0.10, 0.10, 2.1), M["alu"], 0.005)
    b.box((pick_x, py, 1.385), (0.32, 0.26, 0.03), M["steel_dark"], 0.004)
    for sx in (-0.09, 0.09):
        for sy in (-0.07, 0.07):
            b.cylinder((pick_x + sx, py + sy, 1.36), 0.03, 0.02, M["rubber"], segments=12)
    head = make_object("Palletizer01_Head", b.to_mesh("Palletizer01_HeadMesh"), coll,
                       location=(0, 0, hc[2] - cc[2]), parent=carriage, props={"dynamic": 1})
    make_empty("Palletizer01_TCP", coll, location=(0, 0, -0.05), parent=head)

    status_lamp("Palletizer01_StatusLamp", coll, M, (xb, ya, 2.78))
    hmi_panel("Palletizer01_HMI", coll, M, (xb + 0.45, yb + 0.1, 1.2), 0.0)


def build_machines(coll, M):
    build_cnc(coll, M)
    build_assembly(coll, M)
    build_inspection(coll, M)
    build_sorter(coll, M)
    build_packaging(coll, M)
    build_palletizer(coll, M)
