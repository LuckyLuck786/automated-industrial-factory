"""AS/RS high-bay store (feature 3): galvanised single-deep racks for tote bins,
a stacker crane (travelling mast, lifting carriage, two-stage telescopic forks)
and two powered roller P&D lanes through the south rack row.

Static structure goes to the Factory collection (rack rows, rails and lanes are
`obstacle`s); moving parts and bins go to Machines with `dynamic`. Each rack
slot has a bin node (visibility follows the slot table in C) and a marker
Spot_ASRS_<S|N><bay>_L<level> at the bin seat.
"""

from common import MeshBuilder, make_empty, make_object, rotate_mesh_x90, text_mesh
from layout import (ASRS_AISLE_Y, ASRS_BAY0_X, ASRS_BAY_PITCH, ASRS_BAYS, ASRS_BIN, ASRS_IN_X, ASRS_LANE_END_Y,
                    ASRS_LANE_TOP, ASRS_LEVEL0, ASRS_LEVEL_PITCH, ASRS_LEVELS, ASRS_NORTH_ROW, ASRS_OUT_X, ASRS_PD,
                    ASRS_RACK_TOP, ASRS_RAIL_X, ASRS_SLOT_Y, ASRS_SOUTH_ROW)
from machine_generator import status_lamp

SIDES = ("S", "N")
UPRIGHT = 0.08           # upright post section
RAIL_INSET = (0.26, 0.42)  # support rail extent from the bay centre (forks pass between the rails)
MAST_OFFSET = 0.50       # mast column east of the load centre
GUIDE_Z = 6.10           # top guide rail
LANE_WIDTH = 0.70
ROLLER_PITCH = 0.12
FENCE_HEIGHT = 1.9


def bay_x(b):
    return ASRS_BAY0_X + b * ASRS_BAY_PITCH


def seat_z(level):
    return ASRS_LEVEL0 + level * ASRS_LEVEL_PITCH


def lane_bays():
    return {round((x - ASRS_BAY0_X) / ASRS_BAY_PITCH) for x in (ASRS_OUT_X, ASRS_IN_X)}


def rack_row(name, coll, M, side):
    y0, y1 = ASRS_SOUTH_ROW if side == 0 else ASRS_NORTH_ROW
    b = MeshBuilder()
    xs = [bay_x(0) - ASRS_BAY_PITCH / 2 + i * ASRS_BAY_PITCH for i in range(ASRS_BAYS + 1)]
    for x in xs:
        for y in (y0, y1):
            b.box((x, y, ASRS_RACK_TOP / 2), (UPRIGHT, UPRIGHT, ASRS_RACK_TOP), M["galvanised"])
            b.box((x, y, 0.01), (0.16, 0.14, 0.02), M["steel_dark"])
        # frame bracing: horizontals and diagonals in the frame plane (Y-Z)
        z = 0.3
        while z < ASRS_RACK_TOP - 0.3:
            b.box((x, (y0 + y1) / 2, z), (0.04, y1 - y0, 0.04), M["galvanised"])
            b.cylinder_between((x, y0, z), (x, y1, min(z + 0.9, ASRS_RACK_TOP - 0.1)), 0.015, M["galvanised"],
                               segments=6)
            z += 0.9
        b.box((x, y1 if side == 0 else y0, 0.3), (0.12, 0.12, 0.6), M["safety_yellow"])  # aisle-side post guard
    skip = lane_bays() if side == 0 else set()
    for bay in range(ASRS_BAYS):
        cx = bay_x(bay)
        for level in range(ASRS_LEVELS):
            z = seat_z(level)
            for sx in (-1, 1):
                lo = cx + sx * RAIL_INSET[0]
                hi = cx + sx * RAIL_INSET[1]
                b.box_minmax((min(lo, hi), y0, z - 0.03), (max(lo, hi), y1, z), M["galvanised"])
            for y in (y0, y1):
                b.box((cx, y, z - 0.07), (ASRS_BAY_PITCH - UPRIGHT, 0.05, 0.10), M["robot_orange"])
        if bay not in skip:
            for y in (y0, y1):
                b.box((cx, y, 0.15), (ASRS_BAY_PITCH - UPRIGHT, 0.05, 0.08), M["robot_orange"])
        b.box((cx, (y0 + y1) / 2, ASRS_RACK_TOP - 0.03), (ASRS_BAY_PITCH, y1 - y0, 0.04), M["galvanised"])
    return make_object(name, b.to_mesh(name + "Mesh"), coll, props={"obstacle": 1})


def aisle(coll, M):
    """Floor rail, top guide rail on cross ties, end buffers and end-of-aisle fences."""
    x0, x1 = ASRS_RAIL_X
    ya, yb = ASRS_SOUTH_ROW[1], ASRS_NORTH_ROW[0]
    y = ASRS_AISLE_Y
    b = MeshBuilder()
    b.box_minmax((x0, y - 0.12, 0.0), (x1, y + 0.12, 0.02), M["steel_dark"])
    b.box_minmax((x0, y - 0.04, 0.02), (x1, y + 0.04, 0.12), M["steel_grey"])
    b.box_minmax((x0, y - 0.05, GUIDE_Z - 0.06), (x1, y + 0.05, GUIDE_Z + 0.06), M["steel_grey"])
    tx = x0 + 0.2
    while tx < x1:
        b.box((tx, y, ASRS_RACK_TOP + 0.08), (0.08, yb - ya + 0.2, 0.10), M["galvanised"])
        b.box((tx, y, (ASRS_RACK_TOP + GUIDE_Z) / 2 + 0.05), (0.05, 0.05, GUIDE_Z - ASRS_RACK_TOP), M["galvanised"])
        tx += 1.7
    for x, d in ((x0, 1), (x1, -1)):
        b.box((x + d * 0.12, y, 0.35), (0.24, 0.40, 0.50), M["safety_yellow"], 0.01)
        b.box((x + d * 0.26, y, 0.35), (0.06, 0.30, 0.30), M["rubber"])
        for py in (ya + 0.05, yb - 0.05):
            b.box((x, py, FENCE_HEIGHT / 2), (0.06, 0.06, FENCE_HEIGHT), M["safety_yellow"], 0.004)
        b.box((x, y, FENCE_HEIGHT - 0.03), (0.05, yb - ya, 0.05), M["safety_yellow"])
        b.facing_quad((x, ya, 0.15), (x, yb, 0.15), (x, yb, FENCE_HEIGHT - 0.05), (x, ya, FENCE_HEIGHT - 0.05),
                      (-d, 0, 0), M["fence"])
        b.facing_quad((x, yb, 0.15), (x, ya, 0.15), (x, ya, FENCE_HEIGHT - 0.05), (x, yb, FENCE_HEIGHT - 0.05),
                      (d, 0, 0), M["fence"])
    return make_object("ASRS_Aisle", b.to_mesh("ASRS_AisleMesh"), coll, props={"obstacle": 1})


def lanes(coll, M):
    """Two powered roller lanes, aisle face to the discharge end at y = ASRS_LANE_END_Y."""
    b = MeshBuilder()
    y1 = ASRS_SOUTH_ROW[1]
    y0 = ASRS_LANE_END_Y
    top = ASRS_LANE_TOP
    r = 0.03
    for x in (ASRS_OUT_X, ASRS_IN_X):
        for sx in (-1, 1):
            fx = x + sx * (LANE_WIDTH / 2 - 0.02)
            b.box_minmax((fx - 0.02, y0, top - 0.14), (fx + 0.02, y1, top + 0.03), M["steel_grey"])
        for ly in (y0 + 0.1, (y0 + y1) / 2, y1 - 0.1):
            for sx in (-1, 1):
                b.box((x + sx * (LANE_WIDTH / 2 - 0.05), ly, (top - 0.14) / 2), (0.05, 0.05, top - 0.14),
                      M["steel_grey"])
            b.box((x, ly, 0.2), (LANE_WIDTH - 0.1, 0.04, 0.04), M["steel_grey"])
        ry = y0 + 0.06
        while ry < y1 - 0.03:
            b.cylinder((x, ry, top - r), r, LANE_WIDTH - 0.06, M["chrome"], axis="X", segments=10)
            ry += ROLLER_PITCH
        b.box((x, y0 + 0.01, top + 0.05), (LANE_WIDTH - 0.1, 0.02, 0.10), M["safety_yellow"])  # end stop
        b.box((x + LANE_WIDTH / 2 + 0.02, (y0 + y1) / 2, top - 0.08), (0.04, 0.5, 0.12), M["machine_blue"])  # drive
    b.box_minmax((ASRS_IN_X - LANE_WIDTH / 2, y0 - 0.25, 0.0), (ASRS_OUT_X + LANE_WIDTH / 2, y0 - 0.05, 0.005),
                 M["hazard"])
    return make_object("ASRS_PD_Lanes", b.to_mesh("ASRS_PD_LanesMesh"), coll, props={"obstacle": 1})


def tote_mesh(M):
    w, d, h = ASRS_BIN
    t = 0.02
    b = MeshBuilder()
    b.box((0, 0, 0.015), (w - 0.04, d - 0.04, 0.03), M["tote_blue"])
    for sx in (-1, 1):
        b.box((sx * (w / 2 - t / 2), 0, h / 2), (t, d, h), M["tote_blue"])
        b.box((0, sx * (d / 2 - t / 2), h / 2), (w, t, h), M["tote_blue"])
        b.box((sx * (w / 2 + 0.005), 0, h - 0.02), (0.01, d - 0.1, 0.03), M["tote_blue"])  # rim
    return b.to_mesh("ASRS_ToteMesh")


def crane(coll, M, tote):
    hx, hy = ASRS_OUT_X, ASRS_AISLE_Y
    mx = hx + MAST_OFFSET
    b = MeshBuilder((hx, hy, 0.0))
    b.box((hx + 0.15, hy, 0.25), (1.30, 0.34, 0.22), M["safety_yellow"], 0.01)  # bottom truck
    for wx in (hx - 0.4, hx + 0.7):
        b.cylinder((wx, hy, 0.13), 0.1, 0.12, M["steel_dark"], axis="Y", segments=14)
    b.box((mx, hy, (0.36 + GUIDE_Z) / 2), (0.20, 0.26, GUIDE_Z - 0.36), M["safety_yellow"])  # mast
    b.box((mx, hy, GUIDE_Z - 0.12), (0.34, 0.34, 0.10), M["steel_dark"])  # top head
    for sy in (-0.09, 0.09):
        b.cylinder((mx, hy + sy, GUIDE_Z), 0.04, 0.06, M["rubber"], segments=10)
    b.box((mx + 0.2, hy, 0.75), (0.25, 0.30, 0.70), M["cabinet"], 0.01)  # drive cabinet
    mast = make_object("ASRS_Crane_Mast", b.to_mesh("ASRS_MastMesh"), coll, location=(hx, hy, 0.0),
                       props={"dynamic": 1})

    z = ASRS_LANE_TOP
    b = MeshBuilder((hx, hy, z))
    b.box((mx, hy, z - 0.05), (0.32, 0.36, 0.40), M["steel_dark"])          # slide on the mast
    b.box((hx + 0.1, hy, z - 0.10), (0.62, 0.78, 0.06), M["safety_yellow"])  # carriage deck
    b.box((hx, hy, z - 0.065), (0.40, 0.80, 0.03), M["steel_grey"])         # fork base stage
    carriage = make_object("ASRS_Crane_Carriage", b.to_mesh("ASRS_CarriageMesh"), coll, location=(0, 0, z),
                           parent=mast, props={"dynamic": 1})
    b = MeshBuilder((hx, hy, z))
    b.box((hx, hy, z - 0.035), (0.36, 0.78, 0.03), M["steel_grey"])
    mid = make_object("ASRS_Crane_ForkMid", b.to_mesh("ASRS_ForkMidMesh"), coll, location=(0, 0, 0),
                      parent=carriage, props={"dynamic": 1})
    b = MeshBuilder((hx, hy, z))
    b.box((hx, hy, z - 0.01), (0.32, 0.78, 0.02), M["alu"])
    top = make_object("ASRS_Crane_ForkTop", b.to_mesh("ASRS_ForkTopMesh"), coll, location=(0, 0, 0),
                      parent=mid, props={"dynamic": 1})
    make_object("ASRS_Crane_Load", tote, coll, location=(0, 0, 0), parent=top, props={"dynamic": 1})


def sign(coll, M):
    x, y, z = ASRS_OUT_X, ASRS_SOUTH_ROW[0] - 0.06, ASRS_RACK_TOP - 0.35
    b = MeshBuilder()
    b.box((x, y, z), (3.0, 0.04, 0.42), M["sign_board"], 0.01)
    b.box((x, y, z - 0.22), (3.0, 0.045, 0.03), M["safety_yellow"])
    make_object("ASRS_Sign", b.to_mesh("ASRS_SignMesh"), coll)
    me = text_mesh("ASRS_SignTextMesh", "AS/RS  HIGH-BAY STORE", 0.17, M["sign_text"], extrude=0.002)
    rotate_mesh_x90(me)
    make_object("ASRS_SignText", me, coll, location=(x, y - 0.025, z))


def build_asrs(factory, machines, M, markers):
    """Entry point called once from factory_generator.main()."""
    for side in (0, 1):
        rack_row(f"ASRS_Rack{SIDES[side]}", factory, M, side)
    aisle(factory, M)
    lanes(factory, M)
    sign(factory, M)
    tote = tote_mesh(M)
    crane(machines, M, tote)

    def mark(name, x, y, z):
        make_empty(name, factory, location=(x, y, z), parent=markers)

    for side in (0, 1):
        for bay in range(ASRS_BAYS):
            for level in range(ASRS_LEVELS):
                key = f"{SIDES[side]}{bay}_L{level}"
                pos = (bay_x(bay), ASRS_SLOT_Y[side], seat_z(level))
                mark(f"Spot_ASRS_{key}", *pos)
                make_object(f"ASRS_Bin_{key}", tote, machines, location=pos, props={"dynamic": 1, "noshadow": 1})
    mark("Spot_ASRS_Home", ASRS_OUT_X, ASRS_AISLE_Y, ASRS_LANE_TOP)
    mark("Spot_ASRS_PD", ASRS_PD[0], ASRS_PD[1], ASRS_LANE_TOP)
    mark("Spot_ASRS_PD_Drop", ASRS_OUT_X, ASRS_SLOT_Y[0], ASRS_LANE_TOP)
    mark("Spot_ASRS_In_Entry", ASRS_IN_X, ASRS_PD[1], ASRS_LANE_TOP)
    mark("Spot_ASRS_In_Pick", ASRS_IN_X, ASRS_SLOT_Y[0], ASRS_LANE_TOP)
    mark("Label_ASRS", ASRS_OUT_X, ASRS_SOUTH_ROW[0], ASRS_RACK_TOP + 0.6)
    pool = [(ASRS_OUT_X, ASRS_SLOT_Y[0]), (ASRS_OUT_X, ASRS_PD[1]), (ASRS_IN_X, ASRS_SLOT_Y[0]), (ASRS_IN_X, ASRS_PD[1])]
    for i, (x, y) in enumerate(pool):
        make_object(f"ASRS_Pool_{i}", tote, machines, location=(x, y, ASRS_LANE_TOP), props={"dynamic": 1})
    status_lamp("ASRS_StatusLamp", machines, M, (ASRS_OUT_X + 0.55, ASRS_LANE_END_Y + 0.15, 1.6), pole=1.6)
