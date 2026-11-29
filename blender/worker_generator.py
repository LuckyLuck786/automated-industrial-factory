"""Human workers and gate light curtains (feature 2).

Each worker is a node hierarchy with pivots at the joints, so the C side can
pose it by forward kinematics (local = T(joint offset) * R(joint angles)):

    Pelvis (root, at hip height)
      Spine > Chest > Neck > Head
              Chest > ShoulderL > UpperArmL > ForearmL > HandL > Tablet
              Chest > ShoulderR > UpperArmR > ForearmR > HandR
      ThighL > ShinL > FootL
      ThighR > ShinR > FootR

The worker faces +X with its left side at +Y. Every child has identity rest
rotation; its location is the joint offset from the parent joint. Nodes are
named WorkerNN_<Part> (src/workers.c, worker_part_name).
"""

import bpy

from common import MeshBuilder, make_empty, make_object, material
from layout import LIGHT_CURTAIN_HEIGHT, LIGHT_CURTAINS, WORKER_START, WORKER_WAYPOINTS

# Joint offsets (metres) from the parent joint. Leg lengths are read back by
# the C side from these rest offsets (WorkerBody).
HIP_DROP = 0.04
THIGH = 0.44
SHIN = 0.40
ANKLE = 0.06
PELVIS_Z = HIP_DROP + THIGH + SHIN + ANKLE
HIP_HALF = 0.095
SHOULDER_IN = 0.07
SHOULDER_OUT = 0.13
UPPER_ARM = 0.29
FOREARM = 0.26

OFFSETS = {
    "Spine": ("Pelvis", (0.0, 0.0, 0.08)),
    "Chest": ("Spine", (0.0, 0.0, 0.22)),
    "Neck": ("Chest", (0.0, 0.0, 0.24)),
    "Head": ("Neck", (0.0, 0.0, 0.08)),
    "ShoulderL": ("Chest", (0.0, SHOULDER_IN, 0.20)),
    "UpperArmL": ("ShoulderL", (0.0, SHOULDER_OUT, 0.0)),
    "ForearmL": ("UpperArmL", (0.0, 0.0, -UPPER_ARM)),
    "HandL": ("ForearmL", (0.0, 0.0, -FOREARM)),
    "Tablet": ("HandL", (0.035, 0.0, -0.10)),
    "ShoulderR": ("Chest", (0.0, -SHOULDER_IN, 0.20)),
    "UpperArmR": ("ShoulderR", (0.0, -SHOULDER_OUT, 0.0)),
    "ForearmR": ("UpperArmR", (0.0, 0.0, -UPPER_ARM)),
    "HandR": ("ForearmR", (0.0, 0.0, -FOREARM)),
    "ThighL": ("Pelvis", (0.0, HIP_HALF, -HIP_DROP)),
    "ShinL": ("ThighL", (0.0, 0.0, -THIGH)),
    "FootL": ("ShinL", (0.0, 0.0, -SHIN)),
    "ThighR": ("Pelvis", (0.0, -HIP_HALF, -HIP_DROP)),
    "ShinR": ("ThighR", (0.0, 0.0, -THIGH)),
    "FootR": ("ShinR", (0.0, 0.0, -SHIN)),
}
ORDER = ["Spine", "Chest", "Neck", "Head", "ShoulderL", "UpperArmL", "ForearmL", "HandL", "Tablet",
         "ShoulderR", "UpperArmR", "ForearmR", "HandR", "ThighL", "ShinL", "FootL", "ThighR", "ShinR", "FootR"]

# name, role, hi-vis vest colour, hard-hat colour, skin tone
CREW = [
    ("Worker01", "operator", (0.95, 0.40, 0.06), (0.93, 0.72, 0.06), (0.80, 0.62, 0.48)),
    ("Worker02", "technician", (0.82, 0.90, 0.12), (0.10, 0.28, 0.66), (0.52, 0.36, 0.26)),
    ("Worker03", "inspector", (0.42, 0.80, 0.16), (0.14, 0.52, 0.24), (0.70, 0.52, 0.40)),
    ("Worker04", "supervisor", (0.92, 0.24, 0.08), (0.92, 0.92, 0.90), (0.42, 0.29, 0.21)),
]
SEG = 10  # low-poly limbs


def _shared_materials():
    return {
        "shirt": material("M_WorkerShirt", (0.10, 0.15, 0.26), 0.0, 0.8),
        "trousers": material("M_WorkerTrousers", (0.07, 0.09, 0.14), 0.0, 0.85),
        "reflective": material("M_WorkerReflective", (0.86, 0.87, 0.87), 0.6, 0.25),
        "boots": material("M_WorkerBoots", (0.07, 0.05, 0.04), 0.0, 0.6),
        "gloves": material("M_WorkerGloves", (0.20, 0.21, 0.22), 0.0, 0.8),
        "glasses": material("M_WorkerSafetyGlasses", (0.12, 0.16, 0.18), 0.3, 0.1),
        "tablet": material("M_WorkerTablet", (0.08, 0.08, 0.09), 0.4, 0.4),
        "tablet_screen": material("M_WorkerTabletScreen", (0.02, 0.03, 0.04), 0.0, 0.2,
                                  emission=(0.35, 0.65, 0.95), emission_strength=1.2),
    }


def _part_mesh(part, key, S, vest, helmet, skin):
    b = MeshBuilder()
    if part == "Pelvis":
        b.box((0, 0, -0.01), (0.20, 0.33, 0.16), S["trousers"], 0.03)
    elif part == "Spine":
        b.box((0, 0, 0.11), (0.20, 0.33, 0.22), vest, 0.03)
        b.box((0, 0, 0.06), (0.206, 0.336, 0.035), S["reflective"])
    elif part == "Chest":
        b.box((0, 0, 0.10), (0.22, 0.37, 0.22), vest, 0.04)
        b.box((0, 0, 0.12), (0.226, 0.376, 0.035), S["reflective"])
        b.box((0, 0, 0.215), (0.16, 0.28, 0.05), S["shirt"], 0.02)
    elif part == "Neck":
        b.cylinder((0, 0, 0.04), 0.048, 0.09, skin, segments=SEG)
    elif part == "Head":
        b.cylinder((0.01, 0, 0.105), 0.092, 0.21, skin, segments=14)
        b.cylinder((0.01, 0, 0.245), 0.118, 0.10, helmet, segments=16, radius2=0.085)
        b.cylinder((0.03, 0, 0.198), 0.135, 0.014, helmet, segments=16)
        b.box((0.098, 0, 0.125), (0.02, 0.17, 0.035), S["glasses"], 0.005)
    elif part.startswith("Shoulder"):
        side = 1 if part.endswith("L") else -1
        b.box((0, side * 0.06, -0.02), (0.12, 0.11, 0.10), S["shirt"], 0.03)
    elif part.startswith("UpperArm"):
        b.cylinder((0, 0, -UPPER_ARM / 2), 0.045, UPPER_ARM, S["shirt"], segments=SEG, radius2=0.052)
    elif part.startswith("Forearm"):
        b.cylinder((0, 0, -FOREARM / 2), 0.036, FOREARM, S["shirt"], segments=SEG, radius2=0.043)
    elif part.startswith("Hand"):
        b.box((0, 0, -0.07), (0.07, 0.04, 0.13), S["gloves"], 0.012)
    elif part == "Tablet":
        b.box((0, 0, 0), (0.012, 0.20, 0.27), S["tablet"], 0.006)
        b.facing_quad((0.0065, -0.088, -0.12), (0.0065, 0.088, -0.12), (0.0065, 0.088, 0.12),
                      (0.0065, -0.088, 0.12), (1, 0, 0), S["tablet_screen"])
    elif part.startswith("Thigh"):
        b.cylinder((0, 0, -THIGH / 2), 0.062, THIGH, S["trousers"], segments=SEG, radius2=0.078)
    elif part.startswith("Shin"):
        b.cylinder((0, 0, -SHIN / 2), 0.05, SHIN, S["trousers"], segments=SEG, radius2=0.06)
        b.cylinder((0, 0, -0.12), 0.06, 0.04, S["reflective"], segments=SEG)
    elif part.startswith("Foot"):
        b.box((0.05, 0, -ANKLE + 0.035), (0.27, 0.11, 0.07), S["boots"], 0.02)
        b.cylinder((0, 0, 0.0), 0.058, 0.09, S["boots"], segments=SEG)
    return b.to_mesh(key)


def _build_worker(name, coll, S, vest_rgb, helmet_rgb, skin_rgb):
    vest = material(f"M_WorkerVest_{name}", vest_rgb, 0.0, 0.6)
    helmet = material(f"M_WorkerHelmet_{name}", helmet_rgb, 0.1, 0.35)
    skin = material(f"M_WorkerSkin_{name}", skin_rgb, 0.0, 0.7)
    x, y = WORKER_WAYPOINTS[WORKER_START[name]]
    objs = {"Pelvis": make_object(f"{name}_Pelvis", _part_mesh("Pelvis", f"{name}_PelvisMesh", S, vest, helmet, skin),
                                  coll, location=(x, y, PELVIS_Z), props={"dynamic": 1})}
    for part in ORDER:
        parent, offset = OFFSETS[part]
        mesh = _part_mesh(part, f"{name}_{part}Mesh", S, vest, helmet, skin)
        objs[part] = make_object(f"{name}_{part}", mesh, coll, location=offset, parent=objs[parent])


def _build_light_curtains(factory, machines):
    post = material("M_LightCurtainHousing", (0.12, 0.12, 0.13), 0.4, 0.4)
    cap = material("M_SafetyYellowPaint", (0.96, 0.72, 0.04), 0.1, 0.45)
    beam = material("M_LightCurtainBeam", (0.35, 0.02, 0.02), 0.0, 0.4, emission=(1.0, 0.04, 0.03),
                    emission_strength=1.0)
    z0, z1 = LIGHT_CURTAIN_HEIGHT
    for key, (a, b) in LIGHT_CURTAINS.items():
        m = MeshBuilder()
        for (px, py) in (a, b):
            m.box((px, py, (z0 + z1) / 2), (0.04, 0.05, z1 - z0), post, 0.005)
            m.box((px, py, z1 + 0.02), (0.05, 0.06, 0.04), cap)
        make_object(f"LightCurtain{key}_Columns", m.to_mesh(f"LightCurtain{key}ColumnsMesh"), factory)
        m = MeshBuilder()
        n = 8
        for k in range(n):
            z = z0 + 0.1 + (z1 - z0 - 0.2) * k / (n - 1)
            m.cylinder_between((a[0] + 0.02, a[1], z), (b[0] - 0.02, b[1], z), 0.004, beam, segments=4)
        make_object(f"LightCurtain{key}_Beams", m.to_mesh(f"LightCurtain{key}BeamsMesh"), machines,
                    props={"dynamic": 1, "noshadow": 1})


def build_workers(factory, machines):
    """Workers and light curtains (Machines, dynamic); walkway markers (Factory)."""
    root = bpy.data.objects.get("Markers")
    if root is None:
        raise RuntimeError("build_workers must run after build_markers (no 'Markers' empty)")
    for name, (x, y) in WORKER_WAYPOINTS.items():
        make_empty(f"Spot_Worker_{name}", factory, location=(x, y, 0.0), parent=root)
    for key, (a, b) in LIGHT_CURTAINS.items():
        make_empty(f"Spot_Worker_Curtain{key}_A", factory, location=(a[0], a[1], 0.0), parent=root)
        make_empty(f"Spot_Worker_Curtain{key}_B", factory, location=(b[0], b[1], 0.0), parent=root)
    S = _shared_materials()
    for name, _role, vest, helmet, skin in CREW:
        _build_worker(name, machines, S, vest, helmet, skin)
    _build_light_curtains(factory, machines)
