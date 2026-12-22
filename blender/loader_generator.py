"""Infeed loader: gantry with a telescopic magnetic tool that moves raw castings
from the tote on the C1 drop stand to conveyor C1, and empties to a stack.

Static frame: Factory collection (only the posts are obstacles, AGVs pass under
the beam). Moving chain, Machines collection, all with identity rest rotation:
Loader_Carriage (along the beam) > Loader_Head (cross slide) > Loader_Stage
(half the lift stroke) > Loader_Tool (other half). Spot_Loader_Tool is the
centre of the tool face at rest, Spot_Loader_Stack the empties position.
"""

from common import MeshBuilder, make_empty, make_object
from layout import (LOADER_BEAM_X, LOADER_BEAM_Z, LOADER_POST_Y, LOADER_REST_Y, LOADER_STACK, LOADER_TOOL_Z)

POST = 0.12


def build_loader(factory, machines, M):
    x, (y0, y1), z = LOADER_BEAM_X, LOADER_POST_Y, LOADER_BEAM_Z
    for name, y in (("S", y0), ("N", y1)):
        b = MeshBuilder()
        b.box((x, y, z / 2), (POST, POST, z), M["safety_yellow"], 0.005)
        b.box((x, y, 0.01), (0.26, 0.16, 0.02), M["steel_dark"])
        make_object(f"Loader_Post{name}", b.to_mesh(f"Loader_Post{name}Mesh"), factory, props={"obstacle": 1})
    b = MeshBuilder()
    b.box((x, (y0 + y1) / 2, z + 0.09), (0.16, y1 - y0 + 0.2, 0.18), M["steel_blue"], 0.006)
    for sx in (-1, 1):
        b.box((x + sx * 0.05, (y0 + y1) / 2, z - 0.01), (0.03, y1 - y0 - 0.2, 0.02), M["alu"])
    make_object("Loader_Beam", b.to_mesh("Loader_BeamMesh"), factory)
    # Floor marking of the empties stack.
    b = MeshBuilder()
    sx, sy = LOADER_STACK
    for (lo, hi) in (((-0.5, -0.68), (0.5, -0.63)), ((-0.5, 0.63), (0.5, 0.68)), ((-0.5, -0.63), (-0.45, 0.63)),
                     ((0.45, -0.63), (0.5, 0.63))):
        b.box_minmax((sx + lo[0], sy + lo[1], 0.0), (sx + hi[0], sy + hi[1], 0.006), M["paint_yellow"])
    make_object("Loader_StackMarking", b.to_mesh("Loader_StackMarkingMesh"), factory, props={"noshadow": 1})

    # Vertices are in world coordinates; every pivot is the world origin.
    y = LOADER_REST_Y
    dyn = {"dynamic": 1}
    b = MeshBuilder()
    b.box((x, y, z - 0.06), (0.62, 0.26, 0.08), M["machine_grey"], 0.008)
    b.box((x + 0.2, y, z + 0.09), (0.12, 0.2, 0.22), M["steel_dark"], 0.008)  # drive beside the beam
    carriage = make_object("Loader_Carriage", b.to_mesh("Loader_CarriageMesh"), machines, props=dyn)
    b = MeshBuilder()
    b.box((x, y, z - 0.15), (0.24, 0.24, 0.10), M["steel_dark"], 0.008)
    b.box((x, y, z - 0.45), (0.16, 0.16, 0.5), M["machine_grey"], 0.006)
    head = make_object("Loader_Head", b.to_mesh("Loader_HeadMesh"), machines, parent=carriage, props=dyn)
    b = MeshBuilder()
    b.box((x, y, LOADER_TOOL_Z + 0.52), (0.11, 0.11, 0.72), M["alu"], 0.004)
    stage = make_object("Loader_Stage", b.to_mesh("Loader_StageMesh"), machines, parent=head, props=dyn)
    b = MeshBuilder()
    b.box((x, y, LOADER_TOOL_Z + 0.42), (0.07, 0.07, 0.76), M["steel_grey"], 0.003)
    b.box((x, y, LOADER_TOOL_Z + 0.055), (0.22, 0.16, 0.05), M["robot_orange"], 0.008)
    b.box((x, y, LOADER_TOOL_Z + 0.015), (0.24, 0.18, 0.03), M["steel_dark"], 0.004)  # magnet plate
    make_object("Loader_Tool", b.to_mesh("Loader_ToolMesh"), machines, parent=stage, props=dyn)

    make_empty("Spot_Loader_Tool", factory, location=(x, y, LOADER_TOOL_Z))
    make_empty("Spot_Loader_Stack", factory, location=(sx, sy, 0.0))
