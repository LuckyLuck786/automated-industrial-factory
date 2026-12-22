"""AGV fleet (feature 01): three under-ride AGVs, charging docks, load stands,
pallet and bin pools, painted guide paths and the roadmap markers.

Static parts (docks, stands, floor paint, markers) go to the Factory
collection. Everything that moves (AGVs, their lift decks and lights, the
pallets and bins they carry) goes to the Machines collection with the
`dynamic` flag; the C side poses them every frame.

Contract with src/agv_scene.c:
    Spot_AGV_<node>           roadmap node (empty, floor level)
    AGVLane_<a>_<b>           directed lane from node a to node b (empty at the midpoint)
    Spot_AGV_FGBuffer<k>      outbound pallet positions next to the finished-goods drop
    AGV0<n>_Body              chassis, origin at the floor centre, forward = +X
    AGV0<n>_Deck              lift deck (extras `travel` = lift stroke)
    AGV0<n>_Light             corner status lights (emissive, coloured by state)
    AGV0<n>_Battery           battery indicator (emissive, coloured by charge)
    AGV_Pallet_<k>, AGV_Bin_<k>  load pools, origin at the bottom centre, long side = +X
"""

import math

from mathutils import Euler

from common import MeshBuilder, make_empty, make_object
from layout import (AGV_COUNT, AGV_DECK_TOP, AGV_DOCKS, AGV_FG_BUFFER, AGV_LIFT, AGV_NODES, AGV_SEGMENTS,
                    AGV_SIZE, AGV_STAND_TOP, AGV_STANDS_ALONG_X, ASRS_BIN)

PALLET_POOL = 6
BIN_POOL = 6  # stand, carried and nested empties; must match AGV_BIN_POOL
RAIL_OFFSET = 0.53        # rail centre from the stand axis (AGV half width 0.45 + clearance)
RAIL_SIZE = (0.07, 0.06)  # rail width, depth
STAND_LENGTH = 1.0        # along the AGV heading
GUIDE_WIDTH = 0.05
GUIDE_Z = 0.004
CHASSIS_BOTTOM = 0.03
DOCK_CABINET_GAP = 0.85   # AGV centre to the charger cabinet face
BIN_SIZE = (1.2, 0.8, 0.05)  # transfer tray under the AS/RS tote
BIN_FLOOR = 0.03             # tote floor thickness; tray + floor must match AGV_BIN_FLOOR


def _node(name):
    return AGV_NODES[name]


def build_agv_body(n, coll, M):
    length, width = AGV_SIZE
    hl, hw = length / 2, width / 2
    deck_plate = 0.04
    body_top = AGV_DECK_TOP - deck_plate

    b = MeshBuilder()
    b.box_minmax((-hl + 0.04, -hw, CHASSIS_BOTTOM), (hl - 0.04, hw, body_top), M["agv_body"], 0.02)
    # Bumper strips front and rear (yellow/black safety edge).
    for sx in (-1, 1):
        b.box((sx * (hl - 0.02), 0, 0.12), (0.04, width - 0.06, 0.12), M["rubber"], 0.01)
        b.box((sx * (hl - 0.015), 0, 0.12), (0.03, width - 0.2, 0.03), M["hazard"])
    # Side skirts and drive wheels.
    for sy in (-1, 1):
        b.box((0, sy * (hw - 0.005), 0.07), (length - 0.2, 0.012, 0.06), M["steel_dark"])
        b.cylinder((0, sy * (hw - 0.07), 0.08), 0.08, 0.06, M["rubber"], axis="Y", segments=16)
    # Lidar puck in a notch at the front, below the deck plane.
    b.box((hl - 0.12, 0, body_top + 0.005), (0.16, 0.16, 0.01), M["steel_dark"])
    b.cylinder((hl - 0.12, 0, body_top + 0.035), 0.055, 0.05, M["steel_dark"], segments=20)
    b.cylinder((hl - 0.12, 0, body_top + 0.035), 0.057, 0.015, M["sensor_red"], segments=20)
    body = make_object(f"AGV{n:02d}_Body", b.to_mesh(f"AGV{n:02d}_BodyMesh"), coll, props={"dynamic": 1})

    b = MeshBuilder()
    b.box_minmax((-hl + 0.12, -hw + 0.06, body_top), (hl - 0.26, hw - 0.06, AGV_DECK_TOP), M["steel_grey"], 0.008)
    for x in (-0.3, 0.0, 0.3):
        b.box((x - 0.07, 0, AGV_DECK_TOP + 0.002), (0.4, width - 0.2, 0.004), M["rubber"])
    make_object(f"AGV{n:02d}_Deck", b.to_mesh(f"AGV{n:02d}_DeckMesh"), coll, parent=body,
                props={"dynamic": 1, "travel": AGV_LIFT})

    b = MeshBuilder()
    for sx in (-1, 1):
        for sy in (-1, 1):
            b.box((sx * (hl - 0.05), sy * (hw - 0.03), body_top - 0.04), (0.06, 0.04, 0.05), M["status_lamp"])
    make_object(f"AGV{n:02d}_Light", b.to_mesh(f"AGV{n:02d}_LightMesh"), coll, parent=body, props={"dynamic": 1})

    b = MeshBuilder()
    b.box((-hl + 0.035, 0.18, body_top - 0.06), (0.012, 0.22, 0.04), M["status_lamp"])
    make_object(f"AGV{n:02d}_Battery", b.to_mesh(f"AGV{n:02d}_BatteryMesh"), coll, parent=body,
                props={"dynamic": 1})
    return body


def pallet_load_mesh(M, key):
    b = MeshBuilder()
    for i in range(5):
        b.box((-0.5 + i * 0.25, 0, 0.135), (0.12, 1.0, 0.03), M["wood"])
    for x in (-0.55, 0.0, 0.55):
        for y in (-0.42, 0.0, 0.42):
            b.box((x, y, 0.07), (0.12, 0.14, 0.10), M["wood"])
        b.box((x, 0, 0.01), (0.12, 1.0, 0.02), M["wood"])
    return b.to_mesh(key)


def bin_mesh(M, key):
    """Transfer tray that spans the stand rails, carrying one open AS/RS tote. The C side draws the castings."""
    L, W, H = BIN_SIZE
    tw, td, th = ASRS_BIN
    b = MeshBuilder()
    b.box_minmax((-L / 2, -W / 2, 0.0), (L / 2, W / 2, H), M["galvanised"])
    t = 0.025
    b.box_minmax((-tw / 2, -td / 2, H), (tw / 2, td / 2, H + BIN_FLOOR), M["tote_blue"])
    for s in (-1, 1):
        b.box((s * (tw - t) / 2, 0, H + th / 2), (t, td, th), M["tote_blue"])
        b.box((0, s * (td - t) / 2, H + th / 2), (tw, t, th), M["tote_blue"])
    return b.to_mesh(key)


def stand_mesh(b, M, cx, cy, along_y):
    """Two rails parallel to the AGV heading with legs at their ends; the AGV drives between them."""
    for s in (-1, 1):
        for e in (-1, 1):
            if along_y:
                lx, ly = cx + s * RAIL_OFFSET, cy + e * (STAND_LENGTH / 2 - 0.04)
            else:
                lx, ly = cx + e * (STAND_LENGTH / 2 - 0.04), cy + s * RAIL_OFFSET
            b.box((lx, ly, AGV_STAND_TOP / 2), (0.07, 0.07, AGV_STAND_TOP), M["steel_blue"])
            b.box((lx, ly, 0.005), (0.14, 0.14, 0.01), M["steel_dark"])
        if along_y:
            b.box((cx + s * RAIL_OFFSET, cy, AGV_STAND_TOP - RAIL_SIZE[1] / 2), (RAIL_SIZE[0], STAND_LENGTH, RAIL_SIZE[1]),
                  M["safety_yellow"])
        else:
            b.box((cx, cy + s * RAIL_OFFSET, AGV_STAND_TOP - RAIL_SIZE[1] / 2), (STAND_LENGTH, RAIL_SIZE[0], RAIL_SIZE[1]),
                  M["safety_yellow"])


def build_docks(coll, M):
    for i, (x, y) in enumerate(AGV_DOCKS):
        b = MeshBuilder()
        cy = y - DOCK_CABINET_GAP - 0.15
        b.box((x, cy, 0.55), (0.7, 0.3, 1.1), M["machine_grey"], 0.01)
        b.box((x, cy + 0.151, 0.85), (0.3, 0.004, 0.18), M["screen_b"])
        b.box((x + 0.25, cy + 0.151, 1.0), (0.05, 0.004, 0.05), M["sensor_red"])
        # Floor contact plates under the parked AGV and a charging bay outline.
        for sx in (-0.2, 0.2):
            b.box((x + sx, y, 0.006), (0.08, 0.5, 0.012), M["agv_contact"])
        for (lo, hi) in (((x - 0.6, y - 0.75), (x - 0.55, y + 0.85)), ((x + 0.55, y - 0.75), (x + 0.6, y + 0.85)),
                         ((x - 0.6, y + 0.8), (x + 0.6, y + 0.85))):
            b.box_minmax((lo[0], lo[1], 0.0), (hi[0], hi[1], GUIDE_Z), M["agv_guide"])
        make_object(f"AGV_Dock{i + 1}", b.to_mesh(f"AGV_Dock{i + 1}Mesh"), coll)


def build_agv(factory, machines, M):
    # Roadmap markers.
    for name, (x, y) in AGV_NODES.items():
        make_empty(f"Spot_AGV_{name}", factory, location=(x, y, 0.0))
    for a, c in AGV_SEGMENTS:
        (ax, ay), (cx, cy) = _node(a), _node(c)
        mid = ((ax + cx) / 2, (ay + cy) / 2, 0.0)
        make_empty(f"AGVLane_{a}_{c}", factory, location=mid)
        make_empty(f"AGVLane_{c}_{a}", factory, location=mid)
    for k, (x, y) in enumerate(AGV_FG_BUFFER):
        make_empty(f"Spot_AGV_FGBuffer{k + 1}", factory, location=(x, y, 0.0))

    # Painted guide paths (thin, no shadow).
    b = MeshBuilder()
    for a, c in AGV_SEGMENTS:
        (ax, ay), (cx, cy) = _node(a), _node(c)
        length = math.hypot(cx - ax, cy - ay)
        ang = math.atan2(cy - ay, cx - ax)
        b.oriented_box(((ax + cx) / 2, (ay + cy) / 2, GUIDE_Z / 2), (length, GUIDE_WIDTH, GUIDE_Z),
                       Euler((0, 0, ang)), M["agv_guide"])
    for name, (x, y) in AGV_NODES.items():
        b.box((x, y, GUIDE_Z / 2 + 0.0005), (0.16, 0.16, GUIDE_Z), M["paint_white"])
    make_object("AGV_GuidePaths", b.to_mesh("AGV_GuidePathsMesh"), factory, props={"noshadow": 1})

    build_docks(factory, M)

    # Load stands: palletiser pick, finished-goods drop, raw-bin drop (rails along the approach).
    b = MeshBuilder()
    for name in ("PalletPick", "FinishedDrop", "RawDrop"):
        x, y = _node(name)
        stand_mesh(b, M, x, y, along_y=name not in AGV_STANDS_ALONG_X)
    make_object("AGV_Stands", b.to_mesh("AGV_StandsMesh"), factory)

    # Vehicles, parked at their docks facing the charger (south).
    for n in range(1, AGV_COUNT + 1):
        body = build_agv_body(n, machines, M)
        dx, dy = AGV_DOCKS[n - 1]
        body.location = (dx, dy, 0.0)
        body.rotation_euler = (0, 0, -math.pi / 2)

    # Load pools (hidden below the floor until the C side places them).
    for k in range(PALLET_POOL):
        make_object(f"AGV_Pallet_{k}", pallet_load_mesh(M, f"AGV_Pallet_{k}Mesh"), machines,
                    location=(0, 0, -2.0), props={"dynamic": 1})
    for k in range(BIN_POOL):
        make_object(f"AGV_Bin_{k}", bin_mesh(M, f"AGV_Bin_{k}Mesh"), machines,
                    location=(0, 0, -2.0), props={"dynamic": 1})
