"""Conveyor generator: belt conveyors, powered roller conveyors and a
90-degree roller curve.

Every conveyor is modelled along its local +X axis and then placed with a
yaw rotation, so belt UVs always run along the direction of travel. Belts
and rollers are separate objects flagged `dynamic`; the C application
scrolls belt UVs and spins rollers about their local Blender Y axis
(OpenGL local Z) at the simulated conveyor speed.
"""

import math

from common import MeshBuilder, make_object
from layout import BELT_TOP, BELT_WIDTH

LEG_SPACING = 1.6
_cache = {}


def _cached(key, build):
    if key not in _cache:
        _cache[key] = build()
    return _cache[key]


def _leg_pair_mesh(M, width):
    def build():
        b = MeshBuilder()
        top = BELT_TOP - 0.13
        for y in (-width / 2 - 0.02, width / 2 + 0.02):
            b.box((0, y, top / 2), (0.05, 0.05, top), M["steel_grey"], bevel=0.004)
            b.box((0, y, 0.006), (0.12, 0.12, 0.012), M["steel_dark"])
        b.box((0, 0, 0.25), (0.04, width + 0.04, 0.04), M["steel_grey"], bevel=0.003)
        b.box((0, 0, top - 0.03), (0.05, width + 0.06, 0.05), M["steel_grey"], bevel=0.003)
        return b.to_mesh(f"ConveyorLegs_{width:.2f}")
    return _cached(("legs", width), build)


def _roller_mesh(M, radius, length, key):
    def build():
        b = MeshBuilder()
        b.cylinder((0, 0, 0), radius, length, M["chrome"], axis="Y", segments=16)
        b.cylinder((0, 0, 0), radius * 0.45, length + 0.03, M["steel_dark"], axis="Y", segments=8)
        return b.to_mesh(key)
    return _cached(("roller", radius, length, key), build)


def _photo_eye(b, x, width, M):
    """Through-beam sensor pair on both side rails."""
    for side in (-1, 1):
        y = side * (width / 2 + 0.07)
        b.box((x, y, BELT_TOP + 0.08), (0.04, 0.04, 0.10), M["safety_yellow"], bevel=0.004)
        b.box((x, y - side * 0.021, BELT_TOP + 0.10), (0.012, 0.004, 0.012), M["sensor_red"])


def build_belt_conveyor(name, start, end, coll, M):
    dx, dy = end[0] - start[0], end[1] - start[1]
    length = math.hypot(dx, dy)
    yaw = math.atan2(dy, dx)
    w = BELT_WIDTH

    frame = MeshBuilder()
    # Aluminium side profiles with a dark slot line
    for side in (-1, 1):
        y = side * (w / 2 + 0.025)
        frame.box((length / 2, y, BELT_TOP - 0.06), (length, 0.05, 0.12), M["alu"], bevel=0.006)
        frame.box((length / 2, side * (w / 2 + 0.051), BELT_TOP - 0.06), (length - 0.02, 0.004, 0.012),
                  M["steel_dark"])
        # Low side guide rail on short posts
        for px in [0.25 + i * 0.9 for i in range(int((length - 0.3) / 0.9) + 1)]:
            frame.box((px, side * (w / 2 + 0.04), BELT_TOP + 0.04), (0.02, 0.02, 0.10), M["steel_dark"])
        frame.box((length / 2, side * (w / 2 + 0.04), BELT_TOP + 0.09), (length - 0.1, 0.025, 0.025),
                  M["chrome"], bevel=0.003)
    # Drive gear motor hanging under the discharge end
    frame.box((length - 0.25, -w / 2 - 0.16, BELT_TOP - 0.16), (0.22, 0.20, 0.20), M["machine_blue"], bevel=0.01)
    frame.cylinder((length - 0.25, -w / 2 - 0.36, BELT_TOP - 0.16), 0.08, 0.22, M["machine_blue"], axis="Y")
    frame.cylinder((length - 0.25, -w / 2 - 0.48, BELT_TOP - 0.16), 0.06, 0.03, M["steel_dark"], axis="Y")
    _photo_eye(frame, length - 0.30, w, M)
    _photo_eye(frame, 0.35, w, M)
    root = make_object(f"{name}_Frame", frame.to_mesh(f"{name}_FrameMesh"), coll,
                       location=(start[0], start[1], 0.0), rotation_z=yaw, props={"obstacle": 1})

    belt = MeshBuilder()
    belt.box((length / 2, 0, BELT_TOP - 0.015), (length - 0.06, w, 0.03), M["belt"])
    make_object(f"{name}_Belt", belt.to_mesh(f"{name}_BeltMesh"), coll, parent=root,
                props={"dynamic": 1, "scroll": 0.5})

    roller = _roller_mesh(M, 0.05, w + 0.01, "BeltDrum")
    for i, x in enumerate((0.05, length - 0.05)):
        make_object(f"{name}_Roller_{i:02d}", roller, coll, location=(x, 0, BELT_TOP - 0.05), parent=root,
                    props={"dynamic": 1, "roller": 0.05})

    legs = _leg_pair_mesh(M, w)
    count = max(2, int(length / LEG_SPACING) + 1)
    for i in range(count):
        x = 0.2 + (length - 0.4) * i / (count - 1)
        make_object(f"{name}_Legs_{i:02d}", legs, coll, location=(x, 0, 0), parent=root)
    return root


def build_roller_conveyor(name, start, end, coll, M, pitch=0.105):
    dx, dy = end[0] - start[0], end[1] - start[1]
    length = math.hypot(dx, dy)
    yaw = math.atan2(dy, dx)
    w = BELT_WIDTH
    r = 0.03

    frame = MeshBuilder()
    for side in (-1, 1):
        y = side * (w / 2 + 0.03)
        frame.box((length / 2, y, BELT_TOP - 0.05), (length, 0.04, 0.10), M["steel_grey"], bevel=0.005)
        frame.box((length / 2, side * (w / 2 + 0.045), BELT_TOP + 0.07), (length - 0.1, 0.025, 0.025),
                  M["chrome"], bevel=0.003)
        for px in [0.2 + i * 0.8 for i in range(int((length - 0.25) / 0.8) + 1)]:
            frame.box((px, side * (w / 2 + 0.045), BELT_TOP + 0.02), (0.02, 0.02, 0.10), M["steel_dark"])
    # Line-shaft drive cover along one side
    frame.box((length / 2, -w / 2 - 0.10, BELT_TOP - 0.07), (length - 0.1, 0.10, 0.10), M["safety_yellow"],
              bevel=0.006)
    _photo_eye(frame, length - 0.30, w, M)
    root = make_object(f"{name}_Frame", frame.to_mesh(f"{name}_FrameMesh"), coll,
                       location=(start[0], start[1], 0.0), rotation_z=yaw, props={"obstacle": 1})

    roller = _roller_mesh(M, r, w, "Roller30")
    n = int((length - 0.06) / pitch)
    for i in range(n):
        x = 0.05 + i * pitch
        make_object(f"{name}_Roller_{i:03d}", roller, coll, location=(x, 0, BELT_TOP - r), parent=root,
                    props={"dynamic": 1, "roller": r})

    legs = _leg_pair_mesh(M, w)
    count = max(2, int(length / LEG_SPACING) + 1)
    for i in range(count):
        x = 0.2 + (length - 0.4) * i / (count - 1)
        make_object(f"{name}_Legs_{i:02d}", legs, coll, location=(x, 0, 0), parent=root)
    return root


def build_curve_conveyor(name, center, radius, angle0_deg, angle1_deg, coll, M):
    """Roller curve around `center`, from angle0 to angle1 (degrees, CCW from +X)."""
    w = BELT_WIDTH
    r = 0.03
    a0, a1 = math.radians(angle0_deg), math.radians(angle1_deg)
    root_mesh = MeshBuilder()
    steps = 18
    for i in range(steps):
        t0 = a0 + (a1 - a0) * i / steps
        t1 = a0 + (a1 - a0) * (i + 1) / steps
        for rad in (radius - w / 2 - 0.03, radius + w / 2 + 0.03):
            p0 = (math.cos(t0) * rad, math.sin(t0) * rad, BELT_TOP - 0.05)
            p1 = (math.cos(t1) * rad, math.sin(t1) * rad, BELT_TOP - 0.05)
            root_mesh.cylinder_between(p0, p1, 0.045, M["steel_grey"], segments=6)
        for rad in (radius - w / 2 - 0.045, radius + w / 2 + 0.045):
            p0 = (math.cos(t0) * rad, math.sin(t0) * rad, BELT_TOP + 0.07)
            p1 = (math.cos(t1) * rad, math.sin(t1) * rad, BELT_TOP + 0.07)
            root_mesh.cylinder_between(p0, p1, 0.012, M["chrome"], segments=6)
    for t in (a0, (a0 + a1) / 2, a1):
        for rad in (radius - w / 2 - 0.03, radius + w / 2 + 0.03):
            x, y = math.cos(t) * rad, math.sin(t) * rad
            root_mesh.box((x, y, (BELT_TOP - 0.1) / 2), (0.05, 0.05, BELT_TOP - 0.1), M["steel_grey"])
            root_mesh.box((x, y, 0.006), (0.12, 0.12, 0.012), M["steel_dark"])
    root = make_object(f"{name}_Frame", root_mesh.to_mesh(f"{name}_FrameMesh"), coll,
                       location=(center[0], center[1], 0.0), props={"obstacle": 1})

    # Rollers are radial: rotate the roller (axis local Y) so local Y points outwards.
    roller = _roller_mesh(M, r, w, "RollerCurve")
    arc = abs(a1 - a0) * radius
    n = int(arc / 0.11)
    for i in range(n + 1):
        t = a0 + (a1 - a0) * i / n
        make_object(f"{name}_Roller_{i:02d}", roller, coll,
                    location=(math.cos(t) * radius, math.sin(t) * radius, BELT_TOP - r),
                    rotation_z=t - math.pi / 2, parent=root, props={"dynamic": 1, "roller": r})
    return root
