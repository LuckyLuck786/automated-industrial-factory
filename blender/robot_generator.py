"""Six-axis articulated robot with a two-jaw parallel box gripper.

Kinematic structure (robot-local Blender frame, arm pointing +X at q = 0):

    joint  object                 pivot (x, y, z)     axis (Blender)  axis (OpenGL)
    J1     RobotNN_J1_Turret      (0.00, 0, 0.37)     +Z              +Y   base yaw
    J2     RobotNN_J2_UpperArm    (0.20, 0, 0.82)     +Y              -Z   shoulder
    J3     RobotNN_J3_Elbow       (0.20, 0, 1.72)     +Y              -Z   elbow
    J4     RobotNN_J4_Forearm     (0.50, 0, 1.84)     +X              +X   wrist roll
    J5     RobotNN_J5_Wrist       (1.12, 0, 1.84)     +Y              -Z   wrist pitch
    J6     RobotNN_J6_Flange      (1.26, 0, 1.84)     +X              +X   tool roll
    TCP    RobotNN_TCP            (1.52, 0, 1.84)

Each joint object is the direct child of the previous one with an identity
rest rotation, so its glTF local transform is a pure translation (the joint
offset). The C application reads these offsets to build its kinematic model
and multiplies each node by R(axis, q) at run time.

The gripper jaws (RobotNN_GripperLeft / Right) are direct children of J6 and
slide along Blender Y (OpenGL local Z).
"""

import math

from common import MeshBuilder, make_empty, make_object, text_mesh, rotate_mesh_x90

PIVOTS = {
    "J1": (0.00, 0.0, 0.37),
    "J2": (0.20, 0.0, 0.82),
    "J3": (0.20, 0.0, 1.72),
    "J4": (0.50, 0.0, 1.84),
    "J5": (1.12, 0.0, 1.84),
    "J6": (1.26, 0.0, 1.84),
    "TCP": (1.52, 0.0, 1.84),
}
JAW_ORIGIN = (1.51, 0.1975, 1.84)
_meshes = {}


def _rel(a, b):
    return tuple(x - y for x, y in zip(a, b))


def _build_meshes(M):
    o, d, al, ch, rb = M["robot_orange"], M["robot_dark"], M["alu"], M["chrome"], M["rubber"]
    meshes = {}

    b = MeshBuilder((0, 0, 0))
    b.box((0, 0, 0.025), (1.0, 1.0, 0.05), M["steel_dark"], bevel=0.01)
    for sx in (-0.42, 0.42):
        for sy in (-0.42, 0.42):
            b.cylinder((sx, sy, 0.065), 0.03, 0.03, ch, segments=6)
    b.cylinder((0, 0, 0.21), 0.34, 0.32, o, segments=32)
    b.cylinder((0, 0, 0.06), 0.37, 0.02, d, segments=32)
    b.cylinder((0, 0, 0.36), 0.31, 0.03, d, segments=32)
    b.box((-0.36, 0, 0.18), (0.14, 0.26, 0.18), d, bevel=0.015)
    b.cylinder((-0.45, 0.0, 0.16), 0.035, 0.10, rb, axis="X", segments=10)
    b.cylinder((-0.40, 0.40, 0.30), 0.018, 0.50, d, segments=8)
    meshes["Base"] = b.to_mesh("RobotBaseMesh")

    b = MeshBuilder(PIVOTS["J1"])
    b.cylinder((0, 0, 0.42), 0.30, 0.10, d, segments=32)
    b.box((0.05, 0, 0.62), (0.56, 0.50, 0.34), o, bevel=0.04)
    b.cylinder((0.20, 0, 0.82), 0.19, 0.58, o, axis="Y", segments=28)
    for y in (-0.30, 0.30):
        b.cylinder((0.20, y, 0.82), 0.14, 0.04, d, axis="Y", segments=24)
    b.cylinder((0.20, -0.40, 0.82), 0.10, 0.18, d, axis="Y", segments=20)
    b.cylinder((0.20, -0.50, 0.82), 0.07, 0.03, o, axis="Y", segments=20)
    b.cylinder((-0.20, 0.12, 0.70), 0.08, 0.24, d, segments=18)
    b.box((-0.20, -0.16, 0.62), (0.10, 0.10, 0.20), d, bevel=0.01)
    meshes["J1"] = b.to_mesh("RobotTurretMesh")

    b = MeshBuilder(PIVOTS["J2"])
    b.box((0.20, 0, 1.27), (0.22, 0.26, 0.92), o, bevel=0.045)
    for y in (-0.132, 0.132):
        b.box((0.20, y, 1.27), (0.15, 0.01, 0.66), d)
    b.cylinder((0.20, 0, 0.82), 0.17, 0.34, o, axis="Y", segments=24)
    b.cylinder((0.20, 0, 1.72), 0.15, 0.42, o, axis="Y", segments=24)
    for y in (-0.22, 0.22):
        b.cylinder((0.20, y, 1.72), 0.11, 0.03, d, axis="Y", segments=20)
    b.cylinder_between((0.04, 0.20, 0.95), (0.11, 0.20, 1.48), 0.045, d, segments=14)
    b.cylinder_between((0.11, 0.20, 1.48), (0.16, 0.20, 1.66), 0.018, ch, segments=10)
    b.cylinder_between((0.06, -0.17, 0.95), (0.08, -0.17, 1.62), 0.024, rb, segments=10)
    meshes["J2"] = b.to_mesh("RobotUpperArmMesh")

    b = MeshBuilder(PIVOTS["J3"])
    b.box((0.34, 0, 1.84), (0.56, 0.30, 0.30), o, bevel=0.035)
    b.cylinder((0.00, 0, 1.86), 0.10, 0.16, d, axis="X", segments=20)
    b.cylinder((0.26, 0, 2.03), 0.07, 0.30, d, axis="X", segments=18)
    b.cylinder((0.62, 0, 1.84), 0.125, 0.04, d, axis="X", segments=24)
    meshes["J3"] = b.to_mesh("RobotElbowMesh")

    b = MeshBuilder(PIVOTS["J4"])
    b.cylinder((0.58, 0, 1.84), 0.112, 0.08, d, axis="X", segments=24)
    b.cylinder((0.84, 0, 1.84), 0.10, 0.44, o, axis="X", segments=24, radius2=0.08)
    for y in (-0.075, 0.075):
        b.box((1.10, y, 1.84), (0.10, 0.025, 0.16), o, bevel=0.008)
    b.cylinder_between((0.66, 0, 1.955), (1.00, 0, 1.93), 0.018, rb, segments=10)
    meshes["J4"] = b.to_mesh("RobotForearmMesh")

    b = MeshBuilder(PIVOTS["J5"])
    b.cylinder((1.12, 0, 1.84), 0.075, 0.125, d, axis="Y", segments=20)
    b.box((1.20, 0, 1.84), (0.10, 0.11, 0.12), o, bevel=0.02)
    meshes["J5"] = b.to_mesh("RobotWristMesh")

    b = MeshBuilder(PIVOTS["J6"])
    b.cylinder((1.27, 0, 1.84), 0.065, 0.025, ch, axis="X", segments=24)
    b.cylinder((1.285, 0, 1.84), 0.08, 0.012, M["steel_dark"], axis="X", segments=24)
    meshes["J6"] = b.to_mesh("RobotFlangeMesh")

    # Box gripper housing: rectangular aluminium body, guide rails, actuator.
    b = MeshBuilder(PIVOTS["J6"])
    b.box((1.355, 0, 1.84), (0.13, 0.46, 0.15), al, bevel=0.01)
    for y in (-0.235, 0.235):
        b.box((1.355, y, 1.84), (0.12, 0.012, 0.13), d)
    for z in (1.80, 1.88):
        b.cylinder((1.435, 0, z), 0.011, 0.44, ch, axis="Y", segments=10)
    b.box((1.43, 0, 1.84), (0.03, 0.08, 0.06), d, bevel=0.004)
    for y in (-0.10, 0.10):
        b.cylinder((1.33, y, 1.925), 0.012, 0.03, ch, segments=8)
    meshes["Housing"] = b.to_mesh("RobotGripperHousingMesh")

    # Jaw: slider block on the rails, finger plate and rubber contact pad.
    for side, sign in (("Left", 1.0), ("Right", -1.0)):
        origin = (JAW_ORIGIN[0], sign * JAW_ORIGIN[1], JAW_ORIGIN[2])
        b = MeshBuilder(origin)

        def yr(a, c):
            return (min(sign * a, sign * c), max(sign * a, sign * c))
        y0, y1 = yr(0.18, 0.215)
        b.box_minmax((1.42, y0, 1.77), (1.47, y1, 1.91), M["steel_dark"], bevel=0.003)
        y0, y1 = yr(0.188, 0.205)
        b.box_minmax((1.47, y0, 1.79), (1.60, y1, 1.89), al, bevel=0.003)
        y0, y1 = yr(0.180, 0.188)
        b.box_minmax((1.48, y0, 1.795), (1.60, y1, 1.885), rb)
        meshes["Jaw" + side] = b.to_mesh(f"RobotJaw{side}Mesh")

    b = MeshBuilder((-0.40, 0.40, 0.60))
    b.cylinder((-0.40, 0.40, 0.60), 0.045, 0.09, M["status_lamp"], segments=16)
    meshes["Lamp"] = b.to_mesh("RobotStatusLampMesh")
    return meshes


TORCH_TCP = (1.605, 0.0, 1.84)  # MIG torch: wire tip 15 mm beyond the nozzle, on the J6 axis


def _build_torch_meshes(M):
    """Straight MIG torch on the J6 flange, wire feeder and hose package on the forearm."""
    meshes = {}
    b = MeshBuilder(PIVOTS["J6"])
    b.cylinder((1.325, 0, 1.84), 0.048, 0.07, M["robot_dark"], axis="X", segments=20)   # collision sensor
    b.cylinder((1.43, 0, 1.84), 0.022, 0.14, M["rubber"], axis="X", segments=14)        # insulated neck
    b.cylinder((1.555, 0, 1.84), 0.017, 0.07, M["weld_copper"], axis="X", segments=16, radius2=0.012)
    b.cylinder((1.597, 0, 1.84), 0.0012, 0.016, M["chrome"], axis="X", segments=6)      # filler wire
    meshes["Torch"] = b.to_mesh("RobotTorchMesh")

    b = MeshBuilder(PIVOTS["J4"])
    b.box((0.70, 0, 2.03), (0.30, 0.20, 0.16), M["weld_blue"], bevel=0.01)              # wire feeder
    b.cylinder((0.70, -0.105, 2.03), 0.07, 0.02, M["steel_dark"], axis="Y", segments=18)
    b.cylinder_between((0.86, 0, 2.02), (1.04, 0, 1.96), 0.024, M["rubber"], segments=10)  # hose to the hollow wrist
    b.cylinder_between((1.04, 0, 1.96), (1.12, 0, 1.92), 0.024, M["rubber"], segments=10)
    meshes["Feeder"] = b.to_mesh("RobotWireFeederMesh")
    return meshes


def build_robot(prefix, location, yaw_deg, coll, M, tool="gripper"):
    """tool: "gripper" (box gripper, RobotNN_Gripper*) or "torch" (MIG torch, RobotNN_Torch)."""
    if not _meshes:
        _meshes.update(_build_meshes(M))
    m = _meshes
    base = make_object(f"{prefix}_Base", m["Base"], coll, location=(location[0], location[1], 0.0),
                       rotation_z=math.radians(yaw_deg))
    make_object(f"{prefix}_StatusLamp", m["Lamp"], coll, location=(-0.40, 0.40, 0.60), parent=base,
                props={"dynamic": 1})

    chain = [("J1", "J1_Turret"), ("J2", "J2_UpperArm"), ("J3", "J3_Elbow"),
             ("J4", "J4_Forearm"), ("J5", "J5_Wrist"), ("J6", "J6_Flange")]
    parent, parent_pivot = base, (0.0, 0.0, 0.0)
    joints = {}
    for key, name in chain:
        obj = make_object(f"{prefix}_{name}", m[key], coll, location=_rel(PIVOTS[key], parent_pivot),
                          parent=parent, props={"dynamic": 1})
        joints[key] = obj
        parent, parent_pivot = obj, PIVOTS[key]

    j6 = joints["J6"]
    if tool == "torch":
        if "Torch" not in m:
            m.update(_build_torch_meshes(M))
        make_object(f"{prefix}_Torch", m["Torch"], coll, parent=j6)
        make_object(f"{prefix}_WireFeeder", m["Feeder"], coll, parent=joints["J4"])
        make_empty(f"{prefix}_TCP", coll, location=_rel(TORCH_TCP, PIVOTS["J6"]), parent=j6)
    else:
        _build_gripper(prefix, coll, m, j6)

    # Robot number on both sides of the turret.
    label = prefix.replace("Robot", "R")
    for i, (y, rot) in enumerate(((-0.252, 0.0), (0.252, math.pi))):
        me = text_mesh(f"{prefix}_LabelMesh{i}", label, 0.12, M["sign_text"], extrude=0.002)
        rotate_mesh_x90(me)
        make_object(f"{prefix}_Label{i}", me, coll, location=(0.05, y, 0.62 - 0.37), rotation_z=rot,
                    parent=joints["J1"])
    return base


def _build_gripper(prefix, coll, m, j6):
    make_object(f"{prefix}_GripperHousing", m["Housing"], coll, parent=j6)
    for side, sign in (("Left", 1.0), ("Right", -1.0)):
        origin = (JAW_ORIGIN[0], sign * JAW_ORIGIN[1], JAW_ORIGIN[2])
        make_object(f"{prefix}_Gripper{side}", m["Jaw" + side], coll, location=_rel(origin, PIVOTS["J6"]),
                    parent=j6, props={"dynamic": 1})
    make_empty(f"{prefix}_TCP", coll, location=_rel(PIVOTS["TCP"], PIVOTS["J6"]), parent=j6)
