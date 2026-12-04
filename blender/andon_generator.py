"""Feature 12: live screens. The control-room video wall surface and the andon board.

Both screens are separate objects flagged `dynamic` (so the C renderer draws them
per node instead of merging them into a static batch) and `noshadow`. Their UVs
run 0..1 over the whole texture with v = 1 at the top edge in Blender, which the
glTF exporter turns into v = 0 at the top, the same convention as an image. The
C application binds a render-to-texture target as their emissive map.

Nodes read by the C side (src/factory_scene.c):
    ControlRoom_VideoWallScreen   six tiles on the control-room west wall, facing east
    Andon_ScreenSouth             andon face seen from the main aisle (faces -Y)
    Andon_ScreenNorth             andon face seen from the line (faces +Y)
"""

import bmesh
import bpy

from common import MeshBuilder, make_object
from layout import ANDON_CENTER, ANDON_SCREEN, ANDON_TRUSS_Z

SCREEN_PROPS = {"dynamic": 1, "noshadow": 1}

# Video wall tiles: 3 columns x 2 rows on the west wall (positions of the existing bezels).
WALL_COLS, WALL_ROWS = 3, 2
WALL_TILE_Y0, WALL_TILE_PITCH_Y = -14.8, 1.25
WALL_TILE_Z0, WALL_TILE_PITCH_Z = 1.55, 0.74
WALL_TILE_HALF = (0.58, 0.33)      # active area half width, half height
WALL_FACE_OFFSET = 0.095           # in front of the wall, 5 mm proud of the bezel box

ANDON_HOUSING = (0.16, 0.08)       # depth, bezel border around the active area
ANDON_CHAIN_RADIUS = 0.009


def textured_quads(name, quads, mat):
    """Mesh of quads, each given as four (position, uv) corners in counter-clockwise order."""
    bm = bmesh.new()
    uv = bm.loops.layers.uv.new()
    for corners in quads:
        verts = [bm.verts.new(p) for p, _ in corners]
        face = bm.faces.new(verts)
        for loop, (_, t) in zip(face.loops, corners):
            loop[uv].uv = t
    me = bpy.data.meshes.new(name)
    bm.to_mesh(me)
    bm.free()
    me.materials.append(mat)
    return me


def video_wall_screen(coll, M, x0):
    """One object for all six tiles; each tile shows its own sixth of the texture."""
    x = x0 + WALL_FACE_OFFSET
    hw, hh = WALL_TILE_HALF
    quads = []
    for r in range(WALL_ROWS):          # r = 0 bottom row
        for c in range(WALL_COLS):      # c = 0 south end (left as seen from the room)
            yc, zc = WALL_TILE_Y0 + c * WALL_TILE_PITCH_Y, WALL_TILE_Z0 + r * WALL_TILE_PITCH_Z
            u0, u1 = c / WALL_COLS, (c + 1) / WALL_COLS
            v0, v1 = r / WALL_ROWS, (r + 1) / WALL_ROWS
            # Facing +X (east): counter-clockwise seen from the east is y up then z up.
            quads.append((((x, yc - hw, zc - hh), (u0, v0)), ((x, yc + hw, zc - hh), (u1, v0)),
                          ((x, yc + hw, zc + hh), (u1, v1)), ((x, yc - hw, zc + hh), (u0, v1))))
    me = textured_quads("ControlRoomVideoWallScreenMesh", quads, M["video_screen"])
    make_object("ControlRoom_VideoWallScreen", me, coll, props=dict(SCREEN_PROPS))


def build_andon(coll, M):
    """Double-sided andon display hanging over the main aisle from the roof truss."""
    cx, cy, cz = ANDON_CENTER
    w, h = ANDON_SCREEN
    depth, border = ANDON_HOUSING
    hw, hh = w / 2, h / 2

    b = MeshBuilder()
    b.box((cx, cy, cz), (w + 2 * border, depth, h + 2 * border), M["andon_housing"], 0.01)
    top = cz + hh + border
    # Spreader strut clamped under the truss bottom chord, two chains down to the housing.
    b.box((cx, cy, ANDON_TRUSS_Z - 0.03), (w, 0.05, 0.05), M["galvanised"])
    b.box((cx, cy, ANDON_TRUSS_Z - 0.01), (0.16, 0.14, 0.03), M["steel_dark"])
    for sx in (-hw + 0.15, hw - 0.15):
        b.cylinder((cx + sx, cy, (top + ANDON_TRUSS_Z) / 2), ANDON_CHAIN_RADIUS, ANDON_TRUSS_Z - top,
                   M["galvanised"], segments=6)
        b.box((cx + sx, cy, top + 0.02), (0.06, 0.03, 0.04), M["steel_dark"])
    make_object("Andon_Board", b.to_mesh("AndonBoardMesh"), coll)

    eps = 0.002
    ys, yn = cy - depth / 2 - eps, cy + depth / 2 + eps
    # South face (normal -Y): the viewer looks north, so u grows towards +X.
    south = [(((cx - hw, ys, cz - hh), (0, 0)), ((cx + hw, ys, cz - hh), (1, 0)),
              ((cx + hw, ys, cz + hh), (1, 1)), ((cx - hw, ys, cz + hh), (0, 1)))]
    # North face (normal +Y): the viewer looks south, so u grows towards -X.
    north = [(((cx + hw, yn, cz - hh), (0, 0)), ((cx - hw, yn, cz - hh), (1, 0)),
              ((cx - hw, yn, cz + hh), (1, 1)), ((cx + hw, yn, cz + hh), (0, 1)))]
    make_object("Andon_ScreenSouth", textured_quads("AndonScreenSouthMesh", south, M["video_screen"]), coll,
                props=dict(SCREEN_PROPS))
    make_object("Andon_ScreenNorth", textured_quads("AndonScreenNorthMesh", north, M["video_screen"]), coll,
                props=dict(SCREEN_PROPS))
