"""Automated Industrial Factory: procedural scene generator.

Run headless from the project root:

    blender -b --factory-startup --python blender/factory_generator.py

Outputs
    blender/factory_scene.blend         editable Blender project
    blender/exports/factory.glb         building, conveyors, storage, markers
    blender/exports/machines.glb        CNC, assembly, inspection, sorting, packaging, palletiser
    blender/exports/robot.glb           Robot01 and Robot02 (six axes + box gripper)
    blender/exports/products.glb        product templates per production stage
    blender/exports/manifest.json       exported node names and flags
    assets/textures/*.png               generated textures
    assets/materials/materials.json     material parameters
"""

import json
import math
import os
import sys

import bpy

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

from common import (PROJECT_ROOT, MeshBuilder, collection, generate_textures, make_empty,  # noqa: E402
                    make_object, material_records, reset_scene, rotate_mesh_x90, text_mesh)
from andon_generator import build_andon, video_wall_screen  # noqa: E402  feature 12
from asrs_generator import build_asrs  # noqa: E402
from loader_generator import build_loader  # noqa: E402
from welding_generator import build_welding  # noqa: E402
from overhead_generator import build_overhead  # noqa: E402
from daylight_generator import build_daylight  # noqa: E402  feature 11
from conveyor_generator import build_belt_conveyor, build_curve_conveyor, build_roller_conveyor  # noqa: E402
from layout import (BELT_TOP, BELT_WIDTH, BUILDING_HEIGHT, BUILDING_X, BUILDING_Y, C1, C2, C3, C4,  # noqa: E402
                    CAP_FEEDER, CNC_FIXTURE, ASM_FIXTURE, COLUMN_X, CONTROL_ROOM, CURVE_CENTER,
                    CURVE_RADIUS, FINISHED_GOODS, INSPECT_X, MAINTENANCE, PACKAGE_Y, PALLET_CENTER,
                    RAW_STORAGE, REJECT_BIN, ROBOTS, SORTER_X, STATION_LABELS)
from machine_generator import TABLE_TOP, build_machines, status_lamp  # noqa: E402
from materials import build_materials  # noqa: E402
from robot_generator import build_robot  # noqa: E402
from agv_generator import build_agv  # noqa: E402
from layout import AGV_FORKLIFT_PARK, AGV_PALLET_DECK_Z, AGV_PALLET_GAP_HALF  # noqa: E402
from worker_generator import build_workers  # noqa: E402

EXPORT_DIR = os.path.join(PROJECT_ROOT, "blender", "exports")
ROOF = {"roof": 1, "noshadow": 1}
_shared = {}


def shared(key, build):
    if key not in _shared:
        _shared[key] = build()
    return _shared[key]


# --------------------------------------------------------------------------
# Building shell
# --------------------------------------------------------------------------

def build_shell(coll, M):
    x0, x1 = BUILDING_X
    y0, y1 = BUILDING_Y
    H = BUILDING_HEIGHT

    b = MeshBuilder()
    b.box_minmax((x0, y0, -0.25), (x1, y1, 0.0), M["concrete"])
    make_object("Factory_Floor", b.to_mesh("FloorMesh"), coll)

    b = MeshBuilder()
    b.facing_quad((-80, -70, -0.03), (80, -70, -0.03), (80, 70, -0.03), (-80, 70, -0.03), (0, 0, 1), M["asphalt"])
    make_object("Factory_Yard", b.to_mesh("YardMesh"), coll, props={"noshadow": 1})

    # Walls are single-sided quads facing inwards. Seen from outside they are
    # culled, so the overview camera looks straight into the building.
    walls = [
        ((x0, y1), (x1, y1), (0, -1, 0), []),
        ((x0, y0), (x1, y0), (0, 1, 0), []),
        ((x0, y0), (x0, y1), (1, 0, 0), [(7.0, 11.0, 4.6)]),
        ((x1, y0), (x1, y1), (-1, 0, 0), [(-13.0, -9.0, 4.6)]),
    ]
    b = MeshBuilder()
    for (ax, ay), (bx, by), n, doors in walls:
        along_x = ay == by
        lo, hi = (ax, bx) if along_x else (ay, by)

        def pt(u, z, ax=ax, ay=ay, along_x=along_x):
            return (u, ay, z) if along_x else (ax, u, z)

        cuts = sorted([lo, hi] + [d[0] for d in doors] + [d[1] for d in doors])
        for u0, u1 in zip(cuts[:-1], cuts[1:]):
            door = next((d for d in doors if abs(d[0] - u0) < 1e-6), None)
            z_low = door[2] if door else 0.0
            if door:
                b.facing_quad(pt(u0, 0), pt(u1, 0), pt(u1, z_low), pt(u0, z_low), n, M["shutter"])
            else:
                b.facing_quad(pt(u0, 0), pt(u1, 0), pt(u1, 1.2), pt(u0, 1.2), n, M["plinth"])
            b.facing_quad(pt(u0, max(1.2, z_low)), pt(u1, max(1.2, z_low)), pt(u1, 6.5), pt(u0, 6.5), n, M["wall"])
            b.facing_quad(pt(u0, 6.5), pt(u1, 6.5), pt(u1, 8.3), pt(u0, 8.3), n, M["glass"])
            b.facing_quad(pt(u0, 8.3), pt(u1, 8.3), pt(u1, H), pt(u0, H), n, M["wall"])
        # Window mullions every 4 m
        u = lo + 2.0
        while u < hi - 1.0:
            p = pt(u, 7.4)
            off = (n[0] * 0.03, n[1] * 0.03, 0)
            b.box((p[0] + off[0], p[1] + off[1], 7.4), (0.08 if along_x else 0.06, 0.06 if along_x else 0.08, 1.8),
                  M["steel_dark"])
            u += 4.0
    make_object("Factory_Walls", b.to_mesh("WallsMesh"), coll)

    # Dock door frames, bollards and hazard thresholds.
    b = MeshBuilder()
    for (wx, ya, yb, nx) in ((x0, 7.0, 11.0, 1), (x1, -13.0, -9.0, -1)):
        for yy in (ya, yb):
            b.box((wx + nx * 0.12, yy, 2.3), (0.2, 0.2, 4.6), M["safety_yellow"], 0.01)
            b.cylinder((wx + nx * 0.7, yy + (0.4 if yy == ya else -0.4), 0.55), 0.08, 1.1, M["safety_yellow"])
        b.box((wx + nx * 0.12, (ya + yb) / 2, 4.75), (0.25, yb - ya + 0.4, 0.3), M["steel_dark"])
        b.box((wx + nx * 0.6, (ya + yb) / 2, 0.003), (1.2, yb - ya, 0.006), M["hazard"])
    make_object("Factory_DockDoors", b.to_mesh("DockMesh"), coll)

    # Steel columns: interior row at y = 0 plus wall columns.
    def column_mesh():
        c = MeshBuilder()
        c.box((0, 0, H / 2), (0.36, 0.03, H), M["steel_blue"])
        for sy in (-0.17, 0.17):
            c.box((0, sy, H / 2), (0.36, 0.025, H), M["steel_blue"])
        c.box((0, 0, 0.6), (0.42, 0.42, 1.2), M["hazard"])
        c.box((0, 0, 0.02), (0.6, 0.6, 0.04), M["steel_dark"])
        return c.to_mesh("ColumnMesh")
    col = shared("column", column_mesh)
    n = 0
    for x in COLUMN_X:
        for y in (0.0, y0 + 0.25, y1 - 0.25):
            make_object(f"Factory_Column_{n:02d}", col, coll, location=(x, y, 0))
            n += 1
    for x in (x0 + 0.25, x1 - 0.25):
        for y in (-4.0, 4.0, 13.0):
            make_object(f"Factory_Column_{n:02d}", col, coll, location=(x, y, 0), rotation_z=math.pi / 2)
            n += 1

    # Roof trusses (spanning north-south), purlins, roof deck and skylights.
    def truss_mesh():
        t = MeshBuilder()
        span0, span1 = y0 + 0.3, y1 - 0.3
        t.box_minmax((-0.08, span0, H - 0.25), (0.08, span1, H - 0.1), M["steel_blue"])
        t.box_minmax((-0.06, span0, H - 1.5), (0.06, span1, H - 1.38), M["steel_blue"])
        steps = 16
        for i in range(steps):
            ya = span0 + (span1 - span0) * i / steps
            yb = span0 + (span1 - span0) * (i + 1) / steps
            za, zb = (H - 1.38, H - 0.25) if i % 2 == 0 else (H - 0.25, H - 1.38)
            t.cylinder_between((0, ya, za), (0, yb, zb), 0.04, M["steel_blue"], segments=6)
            t.box((0, ya, H - 0.8), (0.06, 0.06, 1.1), M["steel_blue"])
        return t.to_mesh("TrussMesh")
    truss = shared("truss", truss_mesh)
    for i, x in enumerate(COLUMN_X):
        make_object(f"Factory_Truss_{i:02d}", truss, coll, location=(x, 0, 0), props=ROOF)

    b = MeshBuilder()
    y = y0 + 1.5
    while y < y1:
        b.box_minmax((x0, y - 0.06, H - 0.12), (x1, y + 0.06, H - 0.02), M["steel_grey"])
        y += 3.0
    make_object("Factory_Purlins", b.to_mesh("PurlinMesh"), coll, props=ROOF)

    b = MeshBuilder()
    sky = [(-7.0, -5.0), (5.0, 7.0)]
    ys = [y0, sky[0][0], sky[0][1], sky[1][0], sky[1][1], y1]
    for i in range(len(ys) - 1):
        mat = M["skylight"] if i in (1, 3) else M["roof"]
        b.facing_quad((x0, ys[i], H), (x1, ys[i], H), (x1, ys[i + 1], H), (x0, ys[i + 1], H), (0, 0, -1), mat)
    make_object("Factory_RoofDeck", b.to_mesh("RoofMesh"), coll, props=ROOF)

    # High-bay lamps with marker empties for the renderer's point lights.
    def lamp_mesh():
        lm = MeshBuilder((0, 0, 8.4))
        lm.cylinder((0, 0, 8.55), 0.12, 0.18, M["steel_dark"], segments=16)
        lm.cylinder((0, 0, 8.38), 0.32, 0.16, M["galvanised"], segments=24, radius2=0.14)
        lm.cylinder((0, 0, 8.295), 0.29, 0.01, M["lamp"], segments=24)
        lm.cylinder((0, 0, 9.3), 0.008, 1.4, M["steel_dark"], segments=6)
        return lm.to_mesh("HighBayLampMesh")
    lamp = shared("lamp", lamp_mesh)
    markers = collection_markers(coll)
    k = 0
    for x in (-22.0, -14.0, -6.0, 2.0, 10.0, 18.0):
        for y in (-11.0, -3.0, 5.0, 12.0):
            make_object(f"Factory_Lamp_{k:02d}", lamp, coll, location=(x, y, 8.4), props=ROOF)
            make_empty(f"Lamp_{k:02d}", coll, location=(x, y, 8.1), parent=markers)
            k += 1


def collection_markers(coll):
    obj = bpy.data.objects.get("Markers")
    if obj is None:
        obj = make_empty("Markers", coll)
    return obj


# --------------------------------------------------------------------------
# Storage: pallets, loads, racks and forklifts
# --------------------------------------------------------------------------

def pallet_mesh(M):
    def build():
        b = MeshBuilder()
        for i in range(5):
            b.box((-0.5 + i * 0.25, 0, 0.135), (0.12, 1.0, 0.03), M["wood"])
        for x in (-0.55, 0.0, 0.55):
            for y in (-0.42, 0.0, 0.42):
                b.box((x, y, 0.07), (0.12, 0.14, 0.10), M["wood"])
            b.box((x, 0, 0.01), (0.12, 1.0, 0.02), M["wood"])
        return b.to_mesh("PalletMesh")
    return shared("pallet", build)


def load_boxes_mesh(M, layers=2, key="LoadBoxes"):
    def build():
        b = MeshBuilder()
        for layer in range(layers):
            for ix in range(3):
                for iy in range(3):
                    cx, cy, cz = -0.38 + ix * 0.38, -0.32 + iy * 0.32, 0.15 + 0.15 + layer * 0.30
                    b.box((cx, cy, cz), (0.37, 0.31, 0.29), M["cardboard"], 0.004)
                    b.box((cx, cy, cz + 0.146), (0.37, 0.06, 0.004), M["tape"])
        return b.to_mesh(key)
    return shared(key, build)


def load_castings_mesh(M):
    def build():
        b = MeshBuilder()
        # Galvanised stillage cage
        for x in (-0.57, 0.57):
            for y in (-0.47, 0.47):
                b.box((x, y, 0.15 + 0.35), (0.05, 0.05, 0.70), M["galvanised"])
        for z in (0.17, 0.84):
            for y in (-0.47, 0.47):
                b.box((0, y, z), (1.18, 0.04, 0.04), M["galvanised"])
            for x in (-0.57, 0.57):
                b.box((x, 0, z), (0.04, 0.98, 0.04), M["galvanised"])
        for layer in range(2):
            for ix in range(3):
                for iy in range(3):
                    b.box((-0.36 + ix * 0.36, -0.29 + iy * 0.29, 0.27 + layer * 0.21), (0.30, 0.24, 0.20),
                          M["cast_iron"], 0.01)
        return b.to_mesh("LoadCastingsMesh")
    return shared("castings", build)


def load_drums_mesh(M):
    def build():
        b = MeshBuilder()
        for x in (-0.28, 0.28):
            for y in (-0.24, 0.24):
                b.cylinder((x, y, 0.15 + 0.44), 0.23, 0.88, M["machine_blue"], segments=20)
                for z in (0.35, 0.85):
                    b.cylinder((x, y, 0.15 + z), 0.235, 0.03, M["steel_dark"], segments=20)
        return b.to_mesh("LoadDrumsMesh")
    return shared("drums", build)


def rack_bay_mesh(M, levels=4, bay=2.7, depth=1.1, key="RackBay"):
    def build():
        b = MeshBuilder()
        top = levels * 1.6 + 0.2
        for x in (-bay / 2, bay / 2):
            for y in (-depth / 2, depth / 2):
                b.box((x, y, top / 2), (0.09, 0.07, top), M["steel_blue"])
            for z in [0.4 + i * 0.8 for i in range(int(top / 0.8))]:
                b.box((x, 0, z), (0.04, depth, 0.04), M["steel_blue"])
        for lvl in range(1, levels):
            z = lvl * 1.6
            for y in (-depth / 2 + 0.04, depth / 2 - 0.04):
                b.box((0, y, z), (bay, 0.06, 0.12), M["robot_orange"])
            for xx in (-0.6, 0.6):
                b.box((xx, 0, z + 0.07), (0.04, depth, 0.02), M["galvanised"])
        return b.to_mesh(key)
    return shared(key, build)


def forklift_mesh(M):
    def build():
        b = MeshBuilder()
        b.box((0, 0, 0.55), (1.6, 1.05, 0.7), M["safety_yellow"], 0.05)
        b.box((-0.65, 0, 0.75), (0.45, 1.0, 0.6), M["steel_dark"], 0.04)
        b.box((-0.2, 0, 0.95), (0.5, 0.6, 0.12), M["chair"], 0.03)
        for x in (-0.75, 0.25):
            for y in (-0.48, 0.48):
                b.box((x, y, 1.55), (0.05, 0.05, 1.3), M["steel_dark"])
        b.box((-0.25, 0, 2.2), (1.05, 1.0, 0.05), M["steel_dark"])
        for y in (-0.3, 0.3):
            b.box((0.88, y, 1.45), (0.08, 0.08, 2.6), M["steel_dark"])
            b.box((1.45, y * 0.9, 0.08), (1.1, 0.12, 0.05), M["galvanised"])
        b.box((0.95, 0, 0.6), (0.06, 0.8, 0.9), M["steel_dark"])
        for x in (-0.55, 0.55):
            for y in (-0.5, 0.5):
                b.cylinder((x, y, 0.25), 0.25, 0.22, M["rubber"], axis="Y", segments=16)
        b.cylinder((-0.1, 0.25, 1.25), 0.12, 0.04, M["rubber"], axis="X", segments=12)
        return b.to_mesh("ForkliftMesh")
    return shared("forklift", build)


def build_storage(coll, M):
    pallet = pallet_mesh(M)
    loads = [load_boxes_mesh(M), load_castings_mesh(M), load_drums_mesh(M)]
    finished = load_boxes_mesh(M, layers=3, key="LoadFinished")
    bay = rack_bay_mesh(M)
    n = 0
    racks = 0

    def rack_row(prefix, x, y_start, bays, load_set, rot=math.pi / 2):
        nonlocal n, racks
        for i in range(bays):
            y = y_start + i * 2.75
            make_object(f"{prefix}_Rack_{racks:02d}", bay, coll, location=(x, y, 0), rotation_z=rot)
            racks += 1
            for lvl in range(4):
                for side in (-0.65, 0.65):
                    if (i * 7 + lvl * 3 + int(side > 0)) % 5 == 4:
                        continue  # leave some slots empty, as in a working store
                    z = lvl * 1.6 + (0.06 if lvl else 0.0)
                    make_object(f"{prefix}_Pallet_{n:03d}", pallet, coll, location=(x, y + side, z), rotation_z=rot)
                    load = load_set[(i + lvl + int(side > 0)) % len(load_set)]
                    make_object(f"{prefix}_Load_{n:03d}", load, coll, location=(x, y + side, z), rotation_z=rot)
                    n += 1

    rx0, rx1, ry0, ry1 = RAW_STORAGE
    rack_row("Raw", rx0 + 0.75, 12.2, 2, loads)
    rack_row("Raw", rx0 + 0.75, 3.4, 1, loads)
    rack_row("Raw", -21.6, 3.4, 5, loads)
    rack_row("Raw", -20.5, 3.4, 5, loads)
    # Staging pallets next to the infeed conveyor
    for i, (x, y) in enumerate(((-18.6, 7.6), (-18.6, 4.3), (-17.2, 4.3))):
        make_object(f"Raw_Staging_Pallet_{i}", pallet, coll, location=(x, y, 0))
        make_object(f"Raw_Staging_Load_{i}", loads[1], coll, location=(x, y, 0))

    fx0, fx1, fy0, fy1 = FINISHED_GOODS
    rack_row("Finished", fx1 - 0.75, -16.0, 2, [finished])
    rack_row("Finished", fx1 - 0.75, -8.0, 1, [finished])
    rack_row("Finished", 21.5, -16.0, 4, [finished])
    for i, (x, y) in enumerate(((19.8, -12.0), (19.8, -10.6))):
        make_object(f"Finished_Staging_Pallet_{i}", pallet, coll, location=(x, y, 0))
        make_object(f"Finished_Staging_Load_{i}", finished, coll, location=(x, y, 0))

    fork = forklift_mesh(M)
    make_object("Raw_Forklift", fork, coll, location=(-23.4, 9.0, 0), rotation_z=math.radians(-80))
    (fkx, fky), fk_yaw = AGV_FORKLIFT_PARK
    make_object("Finished_Forklift", fork, coll, location=(fkx, fky, 0), rotation_z=math.radians(fk_yaw))


# --------------------------------------------------------------------------
# Safety fencing, floor markings and signage
# --------------------------------------------------------------------------

def fence_run(prefix, coll, M, p0, p1, height=1.9):
    """Straight run of welded-mesh fence with yellow posts every <= 1.25 m."""
    (ax, ay), (bx, by) = p0, p1
    length = math.hypot(bx - ax, by - ay)
    segs = max(1, math.ceil(length / 1.25))
    b = MeshBuilder()
    ux, uy = (bx - ax) / length, (by - ay) / length
    nx, ny = -uy, ux
    for i in range(segs + 1):
        px, py = ax + ux * length * i / segs, ay + uy * length * i / segs
        b.box((px, py, height / 2), (0.06, 0.06, height), M["safety_yellow"], 0.004)
        b.box((px, py, 0.01), (0.14, 0.14, 0.02), M["steel_dark"])
    for z in (0.15, height - 0.03):
        b.cylinder_between((ax, ay, z), (bx, by, z), 0.018, M["safety_yellow"], segments=8)
    q = [(ax, ay, 0.15), (bx, by, 0.15), (bx, by, height - 0.03), (ax, ay, height - 0.03)]
    b.facing_quad(*q, (nx, ny, 0), M["fence"])
    return make_object(prefix, b.to_mesh(prefix + "Mesh"), coll, props={"obstacle": 1})


def fence_path(prefix, coll, M, points, gaps):
    """Polyline fence; `gaps` lists (segment index, t0, t1) openings for conveyors."""
    k = 0
    for i in range(len(points) - 1):
        a, b = points[i], points[i + 1]
        cuts = [(0.0, 1.0)]
        for gi, t0, t1 in gaps:
            if gi == i:
                cuts = [(c0, min(c1, t0)) for c0, c1 in cuts] + [(max(t0, t1), 1.0)]
        for t0, t1 in cuts:
            if t1 - t0 < 0.05:
                continue
            p0 = (a[0] + (b[0] - a[0]) * t0, a[1] + (b[1] - a[1]) * t0)
            p1 = (a[0] + (b[0] - a[0]) * t1, a[1] + (b[1] - a[1]) * t1)
            fence_run(f"{prefix}_{k:02d}", coll, M, p0, p1)
            k += 1


def _gap(a, b, centre, half=0.45):
    length = abs(b - a)
    t = (centre - a) / (b - a)
    return t - half / length, t + half / length


def build_safety(coll, M):
    # Robot cell 1: conveyors pass through the west (C1) and east (C2) fences at y = 6.
    t0, t1 = _gap(3.7, 9.6, 6.0)
    fence_path("Fence_Cell01", coll, M, [(-9.3, 9.6), (-10.5, 9.6), (-10.5, 3.7), (-5.5, 3.7), (-5.5, 9.6),
                                         (-6.7, 9.6)],
               [(1, 1 - t1, 1 - t0), (3, t0, t1), (2, 0.42, 0.58)])
    fence_path("Fence_Cell02", coll, M, [(1.5, 8.8), (1.5, 3.7), (6.5, 3.7), (6.5, 8.8), (1.5, 8.8)],
               [(0, 1 - (6.0 - 3.7 + 0.45) / 5.1, 1 - (6.0 - 3.7 - 0.45) / 5.1),
                (2, (6.0 - 3.7 - 0.45) / 5.1, (6.0 - 3.7 + 0.45) / 5.1), (1, 0.42, 0.58)])
    fence_path("Fence_Pallet", coll, M, [(15.6, -5.9), (15.6, -8.9), (20.3, -8.9), (20.3, -5.9), (15.6, -5.9)],
               [(1, (PALLET_CENTER[0] - AGV_PALLET_GAP_HALF - 15.6) / 4.7, (PALLET_CENTER[0] + AGV_PALLET_GAP_HALF - 15.6) / 4.7),
                (3, (20.3 - PALLET_CENTER[0] - AGV_PALLET_GAP_HALF) / 4.7, (20.3 - PALLET_CENTER[0] + AGV_PALLET_GAP_HALF) / 4.7),
                (3, (20.3 - 17.05) / 4.7, (20.3 - 16.15) / 4.7)])
    # Gate frames in the gaps left on the south sides of the robot cells.
    b = MeshBuilder()
    for cx in (-8.0, 4.0):
        for sx in (-0.42, 0.42):
            b.box((cx + sx, 3.7, 1.0), (0.08, 0.08, 2.0), M["safety_yellow"], 0.004)
        b.box((cx, 3.7, 2.0), (0.92, 0.08, 0.08), M["safety_yellow"], 0.004)
        b.box((cx + 0.3, 3.68, 1.1), (0.08, 0.04, 0.14), M["steel_dark"])
        b.box((cx + 0.3, 3.655, 1.13), (0.03, 0.01, 0.03), M["sensor_red"])
    make_object("Fence_Gates", b.to_mesh("FenceGatesMesh"), coll)

    # Floor: epoxy work zones, walkway lines, hazard bands around the cells.
    b = MeshBuilder()
    b.box_minmax((-18.2, 3.2, 0.0), (20.6, 10.2, 0.003), M["epoxy"])
    b.box_minmax((15.0, -9.4, 0.0), (20.6, 3.2, 0.003), M["epoxy"])
    for (lo, hi) in (((-18.2, 3.1), (14.8, 3.2)), ((-18.2, 10.2), (20.6, 10.3)), ((14.8, -9.4), (14.9, 3.1)),
                     ((-17.0, 1.75), (14.6, 1.85)), ((-17.0, -1.05), (14.6, -0.95)),
                     ((-17.0, -9.0), (-16.9, -0.95)), ((-15.1, -9.0), (-15.0, -1.05))):
        b.box_minmax((lo[0], lo[1], 0.0), (hi[0], hi[1], 0.005), M["paint_yellow"])
    for cx0, cx1 in ((-10.5, -5.5), (1.5, 6.5)):
        b.box_minmax((cx0, 3.42, 0.0), (cx1, 3.62, 0.006), M["hazard"])
    for i in range(6):
        b.box_minmax((-16.85, -8.6 + i * 1.2, 0.0), (-15.15, -8.2 + i * 1.2, 0.005), M["paint_white"])
    make_object("Factory_FloorMarkings", b.to_mesh("FloorMarkingsMesh"), coll, props={"noshadow": 1})

    # Warning signs on the cell fences.
    for name, pos, rot in (("Sign_Cell01", (-7.0, 3.66, 1.55), 0.0), ("Sign_Cell02", (5.0, 3.66, 1.55), 0.0),
                           ("Sign_Pallet", (18.0, -8.94, 1.55), 0.0)):
        b = MeshBuilder()
        b.box(pos, (0.5, 0.01, 0.36), M["safety_yellow"])
        b.box((pos[0], pos[1] - 0.006, pos[2] + 0.11), (0.48, 0.002, 0.07), M["steel_dark"])
        make_object(name, b.to_mesh(name + "Mesh"), coll)
        me = text_mesh(name + "_TextMesh", "DANGER  ROBOT", 0.055, M["steel_dark"], extrude=0.001)
        rotate_mesh_x90(me)
        make_object(name + "_Text", me, coll, location=(pos[0], pos[1] - 0.007, pos[2] - 0.04), rotation_z=rot)
        me = text_mesh(name + "_HeadMesh", "AUTHORISED ACCESS ONLY", 0.032, M["sign_text_yellow"], extrude=0.001)
        rotate_mesh_x90(me)
        make_object(name + "_Head", me, coll, location=(pos[0], pos[1] - 0.009, pos[2] + 0.11), rotation_z=rot)


def hanging_sign(name, coll, M, text, pos, char=0.16):
    width = 0.105 * len(text) * char / 0.16 + 0.5
    b = MeshBuilder()
    b.box(pos, (width, 0.06, char * 2.4), M["sign_board"], 0.01)
    b.box((pos[0], pos[1], pos[2] - char * 1.2 - 0.01), (width, 0.065, 0.025), M["safety_yellow"])
    for sx in (-width / 2 + 0.2, width / 2 - 0.2):
        b.cylinder((pos[0] + sx, pos[1], (pos[2] + 8.6) / 2), 0.008, 8.6 - pos[2], M["steel_dark"], segments=6)
    make_object(name, b.to_mesh(name + "Mesh"), coll)
    for i, (dy, rot) in enumerate(((-0.031, 0.0), (0.031, math.pi))):
        me = text_mesh(f"{name}_TextMesh{i}", text, char, M["sign_text"], extrude=0.002)
        rotate_mesh_x90(me)
        make_object(f"{name}_Text{i}", me, coll, location=(pos[0], pos[1] + dy, pos[2]), rotation_z=rot)


def build_signage(coll, M):
    hanging_sign("Sign_RawStorage", coll, M, "RAW MATERIAL STORAGE", (-21.8, 9.0, 5.2))
    hanging_sign("Sign_FinishedGoods", coll, M, "FINISHED GOODS", (22.8, -9.5, 5.2))
    hanging_sign("Sign_Line01", coll, M, "MACHINING   CELL 01", (-8.0, 2.9, 4.4), 0.14)
    hanging_sign("Sign_Line02", coll, M, "ASSEMBLY   CELL 02", (4.0, 2.9, 4.4), 0.14)
    hanging_sign("Sign_Line03", coll, M, "INSPECTION AND SORTING", (10.8, 4.6, 4.4), 0.14)
    hanging_sign("Sign_Line04", coll, M, "PACKAGING AND PALLETISING", (18.6, -3.2, 4.4), 0.14)
    hanging_sign("Sign_Maintenance", coll, M, "MAINTENANCE", (-1.0, -11.6, 4.0), 0.14)


# --------------------------------------------------------------------------
# Control room, maintenance section, utilities
# --------------------------------------------------------------------------

def build_control_room(coll, M):
    x0, x1, y0, y1 = CONTROL_ROOM
    h = 3.2
    b = MeshBuilder()
    # Glazed partition on the north and east sides (south and west are building walls).
    for (ax, ay), (bx, by) in (((x0, y1), (x1, y1)), ((x1, y1), (x1, y0))):
        length = math.hypot(bx - ax, by - ay)
        n = int(length / 1.5)
        for i in range(n + 1):
            px, py = ax + (bx - ax) * i / n, ay + (by - ay) * i / n
            b.box((px, py, h / 2), (0.07, 0.07, h), M["alu"])
        thick = (0.06, 0.0) if ax == bx else (0.0, 0.06)
        lo = (min(ax, bx) - thick[0], min(ay, by) - thick[1])
        hi = (max(ax, bx) + thick[0], max(ay, by) + thick[1])
        b.box_minmax((lo[0], lo[1], 0), (hi[0], hi[1], 0.9), M["machine_grey"])
        b.box_minmax((lo[0], lo[1], 2.8), (hi[0], hi[1], h), M["machine_grey"])
        b.box_minmax((lo[0] + thick[0] * 0.8, lo[1] + thick[1] * 0.8, 0.9),
                     (hi[0] - thick[0] * 0.8, hi[1] - thick[1] * 0.8, 2.8), M["glass"])
    b.facing_quad((x0, y0, h), (x1, y0, h), (x1, y1, h), (x0, y1, h), (0, 0, -1), M["roof"])
    b.box_minmax((x0, y0, 0), (x1, y1, 0.004), M["desk"])
    make_object("ControlRoom_Enclosure", b.to_mesh("ControlRoomEnclosureMesh"), coll)

    b = MeshBuilder()
    # Operator console: two desk runs with six monitors facing south-west.
    for i in range(3):
        cx = x0 + 2.4 + i * 1.6
        b.box((cx, -11.6, 0.74), (1.5, 0.8, 0.05), M["desk"], 0.01)
        b.box((cx, -11.3, 0.37), (1.4, 0.1, 0.70), M["steel_dark"])
        for sx in (-0.36, 0.36):
            b.box((cx + sx, -11.85, 0.77 + 0.02), (0.18, 0.12, 0.02), M["steel_dark"])
            b.box((cx + sx, -11.85, 0.95), (0.05, 0.05, 0.32), M["steel_dark"])
            b.box((cx + sx, -11.84, 1.28), (0.66, 0.04, 0.40), M["steel_dark"], 0.006)
            mat = M["screen_a"] if (i + int(sx > 0)) % 2 == 0 else M["screen_b"]
            b.facing_quad((cx + sx - 0.31, -11.862, 1.1), (cx + sx + 0.31, -11.862, 1.1),
                          (cx + sx + 0.31, -11.862, 1.46), (cx + sx - 0.31, -11.862, 1.46), (0, -1, 0), mat)
        # Chair
        b.cylinder((cx, -12.4, 0.25), 0.03, 0.45, M["steel_dark"], segments=8)
        b.box((cx, -12.4, 0.5), (0.5, 0.5, 0.08), M["chair"], 0.02)
        b.box((cx, -12.65, 0.85), (0.48, 0.07, 0.6), M["chair"], 0.02)
        b.cylinder((cx, -12.4, 0.04), 0.3, 0.04, M["steel_dark"], segments=10)
    # Video wall on the west wall, facing east.
    for r in range(2):
        for c in range(3):
            yc, zc = -14.8 + c * 1.25, 1.55 + r * 0.74
            b.box((x0 + 0.06, yc, zc), (0.06, 1.22, 0.71), M["steel_dark"])
    # Feature 12: the tile screens are one separate object with 0..1 UVs (live render-to-texture).
    video_wall_screen(coll, M, x0)
    # Electrical cabinets along the south wall.
    for i in range(5):
        cx = x0 + 1.0 + i * 0.82
        b.box((cx, y0 + 0.35, 1.05), (0.8, 0.6, 2.1), M["cabinet"], 0.01)
        b.box((cx, y0 + 0.651, 1.05), (0.005, 0.002, 1.9), M["steel_dark"])
        for j, mat in enumerate(("status_lamp", "sensor_red", "status_lamp")):
            b.cylinder((cx - 0.2 + j * 0.1, y0 + 0.655, 1.8), 0.015, 0.01, M[mat], axis="Y", segments=8)
    # Emergency stop panel at the door.
    b.box((x1 + 0.12, -9.6, 1.3), (0.12, 0.3, 0.4), M["safety_yellow"], 0.01)
    b.cylinder((x1 + 0.2, -9.6, 1.3), 0.06, 0.05, M["safety_red"], axis="X", segments=16)
    make_object("ControlRoom_Equipment", b.to_mesh("ControlRoomEquipmentMesh"), coll)
    status_lamp("ControlRoom_StatusLamp", coll, M, (x1 + 0.1, y1, 3.2))


def build_maintenance(coll, M):
    x0, x1, y0, y1 = MAINTENANCE
    b = MeshBuilder()
    b.box_minmax((x0, y0, 0.0), (x1, y1, 0.004), M["epoxy"])
    for (lo, hi) in (((x0, y1 - 0.05), (x1, y1 + 0.05)), ((x0 - 0.05, y0), (x0 + 0.05, y1))):
        b.box_minmax((lo[0], lo[1], 0), (hi[0], hi[1], 0.006), M["paint_yellow"])
    # Low barrier rail on the open sides.
    for x in [x0 + i * 2.0 for i in range(6)]:
        b.cylinder((x, y1, 0.5), 0.04, 1.0, M["safety_yellow"], segments=10)
    b.cylinder_between((x0, y1, 0.95), (x1, y1, 0.95), 0.03, M["safety_yellow"], segments=8)
    # Workbenches with tool boards.
    for i in range(2):
        cx = x0 + 1.6 + i * 3.2
        b.box((cx, y0 + 0.5, 0.88), (2.0, 0.8, 0.06), M["desk"], 0.01)
        for sx in (-0.9, 0.9):
            b.box((cx + sx, y0 + 0.5, 0.44), (0.06, 0.7, 0.85), M["steel_grey"])
        b.box((cx, y0 + 0.08, 1.6), (2.0, 0.04, 1.1), M["steel_dark"])
        for t in range(7):
            b.box((cx - 0.8 + t * 0.26, y0 + 0.11, 1.6 + (t % 3) * 0.2), (0.04, 0.02, 0.32), M["chrome"])
        b.box((cx + 0.5, y0 + 0.5, 0.97), (0.3, 0.2, 0.12), M["machine_blue"], 0.01)
    # Tool cabinets and a spare-parts rack.
    for i in range(3):
        b.box((x1 - 2.4 + i * 0.75, y0 + 0.4, 0.55), (0.7, 0.6, 1.1), M["red_tool"], 0.01)
        for d in range(5):
            b.box((x1 - 2.4 + i * 0.75, y0 + 0.705, 0.18 + d * 0.2), (0.62, 0.01, 0.015), M["chrome"])
    b.box((x1 - 0.5, y1 - 1.5, 1.0), (0.6, 2.4, 2.0), M["steel_blue"])
    for z in (0.4, 1.0, 1.6):
        b.box((x1 - 0.5, y1 - 1.5, z), (0.62, 2.42, 0.03), M["galvanised"])
        for k in range(4):
            b.box((x1 - 0.5, y1 - 2.4 + k * 0.6, z + 0.12), (0.4, 0.45, 0.2), M["machine_blue"], 0.01)
    # Air compressor unit
    b.box((x0 + 0.9, y1 - 1.2, 0.6), (1.2, 0.8, 1.2), M["machine_blue"], 0.02)
    b.cylinder((x0 + 0.9, y1 - 2.4, 0.4), 0.35, 1.4, M["machine_grey"], axis="X", segments=20)
    make_object("Maintenance_Area", b.to_mesh("MaintenanceMesh"), coll)


def build_utilities(coll, M):
    x0, x1 = BUILDING_X
    y1 = BUILDING_Y[1]
    b = MeshBuilder()
    # Electrical distribution cabinets along the north wall, with hazard keep-clear zone.
    for i in range(8):
        cx = -14.0 + i * 0.85
        b.box((cx, y1 - 0.35, 1.05), (0.82, 0.6, 2.1), M["cabinet"], 0.01)
        b.box((cx, y1 - 0.65, 1.05), (0.005, 0.002, 1.9), M["steel_dark"])
        b.cylinder((cx - 0.25, y1 - 0.655, 1.85), 0.015, 0.01, M["status_lamp"], axis="Y", segments=8)
        b.box((cx, y1 - 0.12, 5.0), (0.3, 0.1, 5.8), M["galvanised"])
    b.box_minmax((-14.45, y1 - 1.7, 0), (-7.6, y1 - 0.65, 0.005), M["hazard"])
    # Process pipes on the north wall: water (blue), fire main (red), gas (yellow).
    for z, mat in ((5.4, "pipe_blue"), (5.8, "pipe_red"), (6.2, "pipe_yellow")):
        b.cylinder_between((x0 + 0.5, y1 - 0.4, z), (x1 - 0.5, y1 - 0.4, z), 0.09, M[mat], segments=14)
    for x in range(int(x0) + 2, int(x1) - 1, 4):
        b.box((x, y1 - 0.25, 5.8), (0.08, 0.3, 1.1), M["steel_dark"])
    # Drops from the main to the machine cells.
    for x in (-8.0, 4.0, 12.0):
        b.cylinder_between((x, y1 - 0.4, 5.4), (x, 11.0, 5.4), 0.05, M["pipe_blue"], segments=10)
        b.cylinder_between((x, 11.0, 5.4), (x, 11.0, 2.6), 0.05, M["pipe_blue"], segments=10)
    # Cable tray running over the production line.
    b.box_minmax((-17.5, 8.8, 3.6), (16.6, 9.2, 3.66), M["galvanised"])
    for x in range(-17, 16, 3):
        b.cylinder((x, 9.0, 6.8), 0.01, 6.4, M["steel_dark"], segments=6)
    make_object("Factory_Utilities", b.to_mesh("UtilitiesMesh"), coll)


# --------------------------------------------------------------------------
# Conveyors and markers
# --------------------------------------------------------------------------

def build_conveyors(coll, M):
    build_belt_conveyor("C1", C1[0], C1[1], coll, M)
    build_belt_conveyor("C2", C2[0], C2[1], coll, M)
    build_belt_conveyor("C3", C3[0], C3[1], coll, M)
    build_curve_conveyor("CV", CURVE_CENTER, CURVE_RADIUS, 90.0, 0.0, coll, M)
    build_roller_conveyor("C4", C4[0], C4[1], coll, M)


def build_markers(coll):
    root = collection_markers(coll)

    def mark(name, x, y, z):
        make_empty(name, coll, location=(x, y, z), parent=root)

    for key, (a, b) in (("C1", C1), ("C2", C2), ("C3", C3), ("C4", C4)):
        mark(f"Path_{key}_Start", a[0], a[1], BELT_TOP)
        mark(f"Path_{key}_End", b[0], b[1], BELT_TOP)
    # Cubic Bezier approximation of the quarter circle (k = 0.5523 R).
    cx, cy = CURVE_CENTER
    k = 0.5523 * CURVE_RADIUS
    pts = [(cx, cy + CURVE_RADIUS), (cx + k, cy + CURVE_RADIUS), (cx + CURVE_RADIUS, cy + k), (cx + CURVE_RADIUS, cy)]
    for i, (x, y) in enumerate(pts):
        mark(f"Path_CV_P{i}", x, y, BELT_TOP)
    mark("Spot_CNC_Fixture", CNC_FIXTURE[0], CNC_FIXTURE[1], TABLE_TOP)
    mark("Spot_ASM_Fixture", ASM_FIXTURE[0], ASM_FIXTURE[1], TABLE_TOP)
    mark("Spot_Cap_Feeder", CAP_FEEDER[0], CAP_FEEDER[1], TABLE_TOP)
    mark("Spot_Inspect", INSPECT_X, C3[0][1], BELT_TOP)
    mark("Spot_Sorter", SORTER_X, C3[0][1], BELT_TOP)
    mark("Spot_Reject_Chute", SORTER_X, C3[0][1] + BELT_WIDTH / 2 + 0.06, BELT_TOP - 0.02)
    mark("Spot_Reject_Bin", REJECT_BIN[0], REJECT_BIN[1], 0.06)
    mark("Spot_Package", C4[0][0], PACKAGE_Y, BELT_TOP)
    mark("Spot_Pallet", PALLET_CENTER[0], PALLET_CENTER[1], AGV_PALLET_DECK_Z)
    for name, (pos, _text) in STATION_LABELS.items():
        mark(name, *pos)


# --------------------------------------------------------------------------
# Product templates (one per production stage)
# --------------------------------------------------------------------------

def build_products(coll, M):
    L, W, H = 0.30, 0.24, 0.20
    b = MeshBuilder()
    b.box((0, 0, H / 2), (L, W, H), M["cast_iron"], 0.012)
    b.box((0, 0, H / 2), (L + 0.006, W + 0.006, 0.008), M["steel_dark"])
    for x in (-0.07, 0.07):
        b.cylinder((x, 0, H + 0.01), 0.018, 0.02, M["cast_iron"], segments=10)
    make_object("Product_Raw", b.to_mesh("ProductRawMesh"), coll)

    b = MeshBuilder()
    b.box((0, 0, H / 2), (L, W, H), M["machined"], 0.008)
    b.cylinder((0, 0, H + 0.001), 0.045, 0.002, M["steel_dark"], segments=24)
    for y in (-W / 2 - 0.001, W / 2 + 0.001):
        b.box((0.0, y, H * 0.55), (0.14, 0.002, 0.06), M["steel_dark"])
    for x in (-0.11, 0.11):
        for y in (-0.08, 0.08):
            b.cylinder((x, y, H + 0.001), 0.01, 0.002, M["steel_dark"], segments=10)
    make_object("Product_Machined", b.to_mesh("ProductMachinedMesh"), coll)

    b = MeshBuilder()
    b.cylinder((0, 0, 0.025), 0.06, 0.05, M["cap"], segments=24)
    b.cylinder((0, 0, 0.06), 0.03, 0.02, M["cap"], segments=16)
    make_object("Product_Cap", b.to_mesh("ProductCapMesh"), coll)

    b = MeshBuilder()
    BL, BW, BH = 0.36, 0.30, 0.27
    b.box((0, 0, BH / 2), (BL, BW, BH), M["cardboard"], 0.004)
    b.box((0, 0, BH + 0.0015), (BL, 0.07, 0.003), M["tape"])
    for x in (-BL / 2 - 0.0015, BL / 2 + 0.0015):
        b.box((x, 0, BH - 0.05), (0.003, 0.07, 0.1), M["tape"])
    make_object("Product_Box", b.to_mesh("ProductBoxMesh"), coll)

    b = MeshBuilder()
    b.box((0.07, 0.03, H + 0.0015), (0.08, 0.06, 0.003), M["defect"])
    b.box((0.02, -0.04, H + 0.0015), (0.12, 0.008, 0.003), M["defect"])
    make_object("Product_DefectMark", b.to_mesh("ProductDefectMarkMesh"), coll)


# --------------------------------------------------------------------------
# Export
# --------------------------------------------------------------------------

def export_collection(coll, path):
    for obj in bpy.context.view_layer.objects:
        obj.select_set(False)
    for obj in coll.all_objects:
        obj.select_set(True)
    bpy.ops.export_scene.gltf(filepath=path, export_format="GLB", use_selection=True, export_extras=True,
                              export_yup=True, export_apply=True, export_animations=False,
                              export_cameras=False, export_lights=False, export_materials="EXPORT",
                              export_image_format="AUTO")


def main():
    reset_scene()
    tex = generate_textures()
    M = build_materials(tex)

    factory = collection("Factory")
    machines = collection("Machines")
    robots = collection("Robots")
    products = collection("Products")

    build_shell(factory, M)
    build_storage(factory, M)
    build_safety(factory, M)
    build_signage(factory, M)
    build_control_room(factory, M)
    build_maintenance(factory, M)
    build_utilities(factory, M)
    build_conveyors(factory, M)
    build_markers(factory)
    build_asrs(factory, machines, M, collection_markers(factory))
    build_welding(factory, machines, robots, products, M, fence_run, build_robot)  # feature 04
    build_overhead(factory, machines, M, collection_markers(factory))
    build_andon(factory, M)  # feature 12
    build_daylight(factory, collection_markers(factory))  # feature 11: skylight markers
    build_machines(machines, M)
    build_workers(factory, machines)
    for name, (pos, yaw) in ROBOTS.items():
        build_robot(name, pos, yaw, robots, M)
    build_products(products, M)
    build_agv(factory, machines, M)
    build_loader(factory, machines, M)

    os.makedirs(EXPORT_DIR, exist_ok=True)
    manifest = {}
    for coll, fname in ((factory, "factory.glb"), (machines, "machines.glb"), (robots, "robot.glb"),
                        (products, "products.glb")):
        path = os.path.join(EXPORT_DIR, fname)
        export_collection(coll, path)
        manifest[fname] = [
            {"name": o.name, "type": o.type, "flags": {k: o[k] for k in o.keys() if not k.startswith("_")}}
            for o in sorted(coll.all_objects, key=lambda o: o.name)]
        print(f"exported {fname}: {len(coll.all_objects)} objects")

    with open(os.path.join(EXPORT_DIR, "manifest.json"), "w") as f:
        json.dump(manifest, f, indent=1)
    mat_dir = os.path.join(PROJECT_ROOT, "assets", "materials")
    os.makedirs(mat_dir, exist_ok=True)
    with open(os.path.join(mat_dir, "materials.json"), "w") as f:
        json.dump(material_records(), f, indent=1)

    bpy.ops.wm.save_as_mainfile(filepath=os.path.join(PROJECT_ROOT, "blender", "factory_scene.blend"),
                                compress=True)
    print("factory generation complete")


if __name__ == "__main__":
    main()
