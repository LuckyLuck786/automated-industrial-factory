"""Shared helpers for the procedural factory generator.

Everything here runs inside Blender's bundled Python (bpy, bmesh, numpy).
Geometry is built with bmesh directly rather than bpy.ops, which keeps the
generator fast and independent of the user interface context.
"""

import math
import os

import bmesh
import bpy
import numpy as np
from mathutils import Matrix, Vector

PROJECT_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
TEXTURE_DIR = os.path.join(PROJECT_ROOT, "assets", "textures")

# Material name -> (material, uv tile size in metres)
_MATERIALS = {}
_IMAGES = {}


# --------------------------------------------------------------------------
# Scene and collections
# --------------------------------------------------------------------------

def reset_scene():
    bpy.ops.wm.read_factory_settings(use_empty=True)
    _MATERIALS.clear()
    _IMAGES.clear()
    scene = bpy.context.scene
    scene.unit_settings.system = "METRIC"
    scene.render.engine = "BLENDER_EEVEE"


def collection(name):
    coll = bpy.data.collections.get(name)
    if coll is None:
        coll = bpy.data.collections.new(name)
        bpy.context.scene.collection.children.link(coll)
    return coll


def make_object(name, mesh, coll, location=(0, 0, 0), rotation_z=0.0, parent=None, props=None):
    """Create an object. With a parent, `location` is relative to the parent."""
    if bpy.data.objects.get(name) is not None:
        raise ValueError(f"duplicate object name: {name}")
    obj = bpy.data.objects.new(name, mesh)
    coll.objects.link(obj)
    if parent is not None:
        obj.parent = parent
    obj.location = location
    obj.rotation_euler = (0.0, 0.0, rotation_z)
    for key, value in (props or {}).items():
        obj[key] = value
    return obj


def make_empty(name, coll, location=(0, 0, 0), parent=None, props=None):
    obj = make_object(name, None, coll, location, 0.0, parent, props)
    obj.empty_display_type = "PLAIN_AXES"
    obj.empty_display_size = 0.15
    return obj


# --------------------------------------------------------------------------
# Procedural textures (numpy) saved as PNG under assets/textures
# --------------------------------------------------------------------------

def _value_noise(size, cells, rng):
    """Tileable value noise: random lattice values with smooth interpolation."""
    grid = rng.random((cells, cells))
    x = np.arange(size) * cells / size
    i0 = np.floor(x).astype(int)
    f = x - i0
    i1 = (i0 + 1) % cells
    f = f * f * (3 - 2 * f)
    a = grid[i0][:, i0]
    b = grid[i0][:, i1]
    c = grid[i1][:, i0]
    d = grid[i1][:, i1]
    fx = f[None, :]
    fy = f[:, None]
    top = a * (1 - fx) + b * fx
    bottom = c * (1 - fx) + d * fx
    return top * (1 - fy) + bottom * fy


def fbm(size, base_cells, octaves, seed, persistence=0.5):
    rng = np.random.default_rng(seed)
    total = np.zeros((size, size))
    amp, norm, cells = 1.0, 0.0, base_cells
    for _ in range(octaves):
        total += amp * _value_noise(size, cells, rng)
        norm += amp
        amp *= persistence
        cells *= 2
    return total / norm


def save_texture(name, rgba):
    """rgba: (h, w, 4) float array, row 0 = top. Saves PNG and returns a bpy image."""
    os.makedirs(TEXTURE_DIR, exist_ok=True)
    h, w, _ = rgba.shape
    img = bpy.data.images.new(name, w, h, alpha=True)
    flipped = np.clip(rgba[::-1], 0.0, 1.0).astype(np.float32)  # Blender rows go bottom-up
    img.pixels.foreach_set(flipped.ravel())
    path = os.path.join(TEXTURE_DIR, name + ".png")
    img.filepath_raw = path
    img.file_format = "PNG"
    img.save()
    _IMAGES[name] = img
    return img


def _rgb(base, value):
    """Grey-scale field `value` (h, w) tinted by `base` colour -> (h, w, 4)."""
    h, w = value.shape
    out = np.ones((h, w, 4))
    for i in range(3):
        out[:, :, i] = base[i] * value
    return out


def generate_textures():
    """All textures used by the factory. Deterministic (fixed seeds)."""
    tex = {}

    # Polished concrete floor, 4 m tile, saw-cut joints at the tile edges.
    n = 1024
    v = 0.92 + 0.12 * (fbm(n, 4, 6, 1) - 0.5) + 0.05 * (fbm(n, 32, 3, 2) - 0.5)
    rng = np.random.default_rng(3)
    speck = rng.random((n, n))
    v -= 0.10 * (speck > 0.995)
    v += 0.06 * (speck < 0.004)
    stains = fbm(n, 3, 3, 4)
    v -= 0.08 * np.clip((stains - 0.62) * 4, 0, 1)
    v[:3, :] *= 0.55
    v[:, :3] *= 0.55
    tex["concrete"] = save_texture("concrete_floor", _rgb((0.56, 0.56, 0.55), v))

    # Safety hazard stripes (yellow / black at 45 degrees).
    n = 256
    yy, xx = np.mgrid[0:n, 0:n]
    stripe = ((xx + yy) // (n // 4)) % 2
    wear = 0.9 + 0.1 * fbm(n, 8, 3, 5)
    img = np.ones((n, n, 4))
    yellow = np.array([0.96, 0.74, 0.04])
    black = np.array([0.04, 0.04, 0.04])
    for i in range(3):
        img[:, :, i] = np.where(stripe == 0, yellow[i], black[i]) * wear
    tex["hazard"] = save_texture("hazard_stripes", img)

    # Rubber conveyor belt with transverse ribs (ribs run across U).
    n = 256
    yy, xx = np.mgrid[0:n, 0:n]
    ribs = (np.sin(xx / n * 2 * math.pi * 16) > 0.55).astype(float)
    v = 0.55 + 0.25 * ribs + 0.15 * (fbm(n, 16, 3, 6) - 0.5)
    tex["belt"] = save_texture("belt_rubber", _rgb((0.11, 0.11, 0.115), v))

    # Brushed metal: noise stretched along one axis.
    n = 512
    rng = np.random.default_rng(7)
    rows = rng.random(n)
    streak = np.repeat(rows[:, None], n, axis=1)
    streak = 0.6 * streak + 0.4 * fbm(n, 64, 2, 8)
    v = 0.86 + 0.14 * streak
    tex["brushed"] = save_texture("brushed_metal", _rgb((0.78, 0.79, 0.80), v))

    # Cardboard with fibres and faint corrugation.
    n = 512
    yy, xx = np.mgrid[0:n, 0:n]
    corr = 0.03 * np.sin(yy / n * 2 * math.pi * 40)
    v = 0.9 + 0.12 * (fbm(n, 24, 4, 9) - 0.5) + corr
    tex["cardboard"] = save_texture("cardboard", _rgb((0.66, 0.50, 0.32), v))

    # Corrugated wall cladding: vertical trapezoidal ribs, 1 m tile.
    n = 512
    yy, xx = np.mgrid[0:n, 0:n]
    phase = (xx % (n // 5)) / (n // 5)
    rib = np.clip(np.abs(phase - 0.5) * 4 - 0.6, 0, 1)
    v = 0.82 + 0.16 * rib + 0.06 * (fbm(n, 8, 3, 10) - 0.5)
    tex["wall"] = save_texture("wall_cladding", _rgb((0.70, 0.73, 0.76), v))

    # Roof deck seen from inside: same profile, lighter.
    v = 0.86 + 0.12 * rib + 0.04 * (fbm(n, 8, 3, 11) - 0.5)
    tex["roof"] = save_texture("roof_deck", _rgb((0.80, 0.81, 0.82), v))

    # Roller shutter door: horizontal slats.
    slat = (np.sin(yy / n * 2 * math.pi * 24) > -0.7).astype(float)
    v = 0.6 + 0.3 * slat + 0.05 * (fbm(n, 8, 2, 12) - 0.5)
    tex["shutter"] = save_texture("roller_shutter", _rgb((0.62, 0.64, 0.66), v))

    # Pallet wood grain.
    n = 256
    yy, xx = np.mgrid[0:n, 0:n]
    grain = np.sin((yy / n) * 60 + 6 * fbm(n, 4, 3, 13))
    v = 0.85 + 0.12 * grain + 0.08 * (fbm(n, 16, 3, 14) - 0.5)
    tex["wood"] = save_texture("pallet_wood", _rgb((0.62, 0.47, 0.30), v))

    # Welded wire mesh with alpha (fence infill), 0.25 m tile.
    n = 256
    yy, xx = np.mgrid[0:n, 0:n]
    wire = ((xx % 32) < 3) | ((yy % 32) < 3)
    img = np.zeros((n, n, 4))
    img[:, :, 0] = 0.12
    img[:, :, 1] = 0.12
    img[:, :, 2] = 0.12
    img[:, :, 3] = wire.astype(float)
    tex["fence"] = save_texture("fence_mesh", img)

    # Asphalt for the yard outside the building.
    n = 512
    v = 0.8 + 0.25 * (fbm(n, 32, 4, 15) - 0.5)
    tex["asphalt"] = save_texture("asphalt", _rgb((0.20, 0.20, 0.21), v))

    tex["screen_a"] = save_texture("screen_scada_a", _scada_screen(1))
    tex["screen_b"] = save_texture("screen_scada_b", _scada_screen(2))
    tex.update(generate_normal_maps())
    return tex


# --------------------------------------------------------------------------
# Feature 10: tangent-space normal maps from procedural height fields
# --------------------------------------------------------------------------

# Height-to-slope gain per map: the tangent-space normal is (-k dh/du, -k dh/dv, 1)
# with dh in height units per texel (central differences).
NORMAL_GAIN_CONCRETE = 3.0
NORMAL_GAIN_EPOXY = 1.6
NORMAL_GAIN_BRUSHED = 0.35
NORMAL_GAIN_CHECKER = 2.0
NORMAL_GAIN_RUBBER = 1.5
NORMAL_GAIN_CARDBOARD = 0.8
CONCRETE_CRACK_HALF_WIDTH = 0.008  # band of the crack noise that becomes a groove
CONCRETE_CRACK_DEPTH = 0.8
CHECKER_LUGS_PER_TILE = 8          # diamond lugs along each side of a tile
RUBBER_NUBS_PER_TILE = 8


def normal_map(height, gain):
    """Tangent-space normal map (h, w, 4) from a tileable height field, row 0 = top.

    Central differences with wrap-around, so the map tiles like the height field.
    Convention: +X = right (u), +Y = up the image (OpenGL), +Z = out of the surface;
    stored as n * 0.5 + 0.5 in a linear (Non-Color) image.
    """
    dh_du = (np.roll(height, -1, axis=1) - np.roll(height, 1, axis=1)) * 0.5
    dh_dup = (np.roll(height, 1, axis=0) - np.roll(height, -1, axis=0)) * 0.5  # row above minus row below
    n = np.stack([-gain * dh_du, -gain * dh_dup, np.ones_like(height)], axis=-1)
    n /= np.linalg.norm(n, axis=-1, keepdims=True)
    out = np.ones(height.shape + (4,))
    out[:, :, :3] = n * 0.5 + 0.5
    return out


def _save_normal(name, height, gain):
    img = save_texture(name, normal_map(height, gain))
    img.colorspace_settings.name = "Non-Color"
    return img


def generate_normal_maps():
    """Normal maps for floor, epoxy, metals, checker plate, rubber and cardboard."""
    tex = {}

    # Concrete floor (same 4 m tile as the albedo): fine grain, hairline cracks and
    # the saw-cut joints along the tile edges.
    n = 1024
    grain = fbm(n, 128, 3, 21)
    crack_field = fbm(n, 6, 4, 22)
    cracks = np.clip(1.0 - np.abs(crack_field - 0.5) / CONCRETE_CRACK_HALF_WIDTH, 0.0, 1.0)
    h = 0.6 * grain - CONCRETE_CRACK_DEPTH * cracks
    h[:3, :] -= 1.0
    h[:, :3] -= 1.0
    tex["concrete_n"] = _save_normal("concrete_floor_normal", h, NORMAL_GAIN_CONCRETE)

    # Epoxy coating: soft orange-peel ripple, 1 m tile.
    n = 512
    tex["epoxy_n"] = _save_normal("epoxy_orange_peel_normal", fbm(n, 48, 2, 23), NORMAL_GAIN_EPOXY)

    # Brushed steel / aluminium: random scratches along one direction (matches the albedo).
    rng = np.random.default_rng(24)
    rows = np.repeat(rng.random(n)[:, None], n, axis=1)
    tex["brushed_n"] = _save_normal("brushed_metal_normal", 0.7 * rows + 0.3 * fbm(n, 64, 2, 25),
                                    NORMAL_GAIN_BRUSHED)

    # Diamond checker plate: raised elongated lugs, alternating +-45 degrees.
    n = 256
    cell = n // CHECKER_LUGS_PER_TILE
    yy, xx = np.mgrid[0:n, 0:n]
    cx = (xx % cell) / cell * 2.0 - 1.0
    cy = (yy % cell) / cell * 2.0 - 1.0
    flip = np.where(((xx // cell) + (yy // cell)) % 2 == 0, 1.0, -1.0)
    s = math.sqrt(0.5)
    ax = (cx + flip * cy) * s
    ay = (-flip * cx + cy) * s
    d = np.sqrt((ax / 0.85) ** 2 + (ay / 0.22) ** 2)
    lug = np.clip((1.0 - d) / 0.3, 0.0, 1.0)
    tex["checker_n"] = _save_normal("checker_plate_normal", lug * lug * (3 - 2 * lug), NORMAL_GAIN_CHECKER)

    # Rubber gripper pads: a grid of small domed nubs.
    cell = n // RUBBER_NUBS_PER_TILE
    rx = (xx % cell) / cell * 2.0 - 1.0
    ry = (yy % cell) / cell * 2.0 - 1.0
    nub = np.sqrt(np.clip(1.0 - (rx * rx + ry * ry) / 0.36, 0.0, 1.0))
    tex["rubber_n"] = _save_normal("rubber_grip_normal", nub * cell * 0.15, NORMAL_GAIN_RUBBER)

    # Corrugated cardboard: flutes under the liner (40 per tile, as in the albedo) and fibres.
    n = 512
    yy, xx = np.mgrid[0:n, 0:n]
    h = 0.5 + 0.5 * np.sin(yy / n * 2 * math.pi * 40) + 0.4 * fbm(n, 24, 4, 26)
    tex["cardboard_n"] = _save_normal("cardboard_normal", h, NORMAL_GAIN_CARDBOARD)
    return tex


def _scada_screen(seed):
    """A monitoring screen: framed panels, bar charts, a trend line, status tiles."""
    w, h = 512, 320
    rng = np.random.default_rng(seed)
    img = np.zeros((h, w, 4))
    img[:, :, 3] = 1.0
    img[:, :, :3] = (0.02, 0.05, 0.08)

    def rect(x0, y0, x1, y1, color):
        img[y0:y1, x0:x1, :3] = color

    def frame(x0, y0, x1, y1):
        c = (0.22, 0.27, 0.32)
        rect(x0, y0, x1, y0 + 2, c)
        rect(x0, y1 - 2, x1, y1, c)
        rect(x0, y0, x0 + 2, y1, c)
        rect(x1 - 2, y0, x1, y1, c)

    rect(0, 0, w, 22, (0.10, 0.13, 0.16))  # title bar
    rect(8, 7, 120, 15, (0.85, 0.66, 0.10))
    frame(8, 30, 250, 180)
    for i in range(8):  # bar chart
        bh = int(20 + rng.random() * 120)
        rect(20 + i * 28, 172 - bh, 40 + i * 28, 172, (0.18, 0.55, 0.85))
    frame(262, 30, 504, 180)
    pts = np.cumsum(rng.normal(0, 6, 220)) + 110
    pts = np.clip(pts, 40, 170).astype(int)
    for i, py in enumerate(pts):  # trend line
        rect(272 + i, py, 274 + i, py + 2, (0.30, 0.80, 0.40))
    frame(8, 190, 504, 312)
    colors = [(0.20, 0.70, 0.30), (0.20, 0.70, 0.30), (0.85, 0.66, 0.10), (0.20, 0.70, 0.30),
              (0.80, 0.18, 0.15), (0.20, 0.70, 0.30)]
    for i, c in enumerate(colors):  # status tiles
        rect(20 + i * 80, 205, 88 + i * 80, 245, c)
        rect(20 + i * 80, 255, 88 + i * 80, 262, (0.45, 0.50, 0.55))
        rect(20 + i * 80, 270, 70 + i * 80, 277, (0.30, 0.35, 0.40))
    return img


# --------------------------------------------------------------------------
# Materials (Principled BSDF -> glTF pbrMetallicRoughness)
# --------------------------------------------------------------------------

def material(name, color=(0.8, 0.8, 0.8), metallic=0.0, roughness=0.5, image=None,
             emission=None, emission_strength=1.0, alpha=1.0, uv_scale=1.0,
             emissive_image=None, alpha_from_image=False, double_sided=None, normal_image=None,
             normal_strength=1.0):
    if name in _MATERIALS:
        return _MATERIALS[name][0]
    mat = bpy.data.materials.new(name)
    mat.use_nodes = True
    nodes = mat.node_tree.nodes
    links = mat.node_tree.links
    bsdf = nodes.get("Principled BSDF")
    bsdf.inputs["Base Color"].default_value = (*color, 1.0)
    bsdf.inputs["Metallic"].default_value = metallic
    bsdf.inputs["Roughness"].default_value = roughness
    if image is not None:
        node = nodes.new("ShaderNodeTexImage")
        node.image = image
        links.new(node.outputs["Color"], bsdf.inputs["Base Color"])
        if alpha_from_image:
            links.new(node.outputs["Alpha"], bsdf.inputs["Alpha"])
    if emissive_image is not None:
        node = nodes.new("ShaderNodeTexImage")
        node.image = emissive_image
        links.new(node.outputs["Color"], bsdf.inputs["Emission Color"])
        bsdf.inputs["Emission Strength"].default_value = emission_strength
    elif emission is not None:
        bsdf.inputs["Emission Color"].default_value = (*emission, 1.0)
        bsdf.inputs["Emission Strength"].default_value = emission_strength
    if normal_image is not None:  # feature 10: exported as glTF normalTexture (scale = strength)
        tn = nodes.new("ShaderNodeTexImage")
        tn.image = normal_image
        tn.image.colorspace_settings.name = "Non-Color"
        nm = nodes.new("ShaderNodeNormalMap")
        nm.inputs["Strength"].default_value = normal_strength
        links.new(tn.outputs["Color"], nm.inputs["Color"])
        links.new(nm.outputs["Normal"], bsdf.inputs["Normal"])
    if alpha < 1.0:
        bsdf.inputs["Alpha"].default_value = alpha
    if alpha < 1.0 or alpha_from_image:
        mat.surface_render_method = "BLENDED"
    if double_sided is None:
        double_sided = alpha < 1.0 or alpha_from_image
    # glTF doubleSided = not backface culling. Opaque surfaces are single sided,
    # which is what lets the overview camera see through the outer walls.
    mat.use_backface_culling = not double_sided
    mat.diffuse_color = (*color, alpha)
    _MATERIALS[name] = (mat, uv_scale)
    return mat


def material_records():
    """Material parameters for assets/materials/materials.json."""
    out = []
    for name, (mat, uv_scale) in sorted(_MATERIALS.items()):
        bsdf = mat.node_tree.nodes.get("Principled BSDF")
        tex = [n.image.name for n in mat.node_tree.nodes if n.type == "TEX_IMAGE" and n.image]
        out.append({
            "name": name,
            "base_color": list(bsdf.inputs["Base Color"].default_value)[:3],
            "metallic": bsdf.inputs["Metallic"].default_value,
            "roughness": bsdf.inputs["Roughness"].default_value,
            "alpha": bsdf.inputs["Alpha"].default_value,
            "emission_strength": bsdf.inputs["Emission Strength"].default_value,
            "textures": tex,
            "uv_tile_m": uv_scale,
        })
    return out


# --------------------------------------------------------------------------
# Mesh building
# --------------------------------------------------------------------------

class MeshBuilder:
    """Accumulates primitives into one bmesh, with per-face material slots.

    Coordinates are in the part's local frame; `origin` is subtracted so the
    object's pivot can sit anywhere (for example at a robot joint axis).
    """

    def __init__(self, origin=(0.0, 0.0, 0.0)):
        self.bm = bmesh.new()
        self.origin = Vector(origin)
        self.materials = []

    def _slot(self, mat):
        if mat not in self.materials:
            self.materials.append(mat)
        return self.materials.index(mat)

    def _faces_of(self, verts):
        faces = set()
        for v in verts:
            faces.update(v.link_faces)
        return faces

    def _finish_primitive(self, verts, mat, bevel):
        faces = self._faces_of(verts)
        idx = self._slot(mat)
        for f in faces:
            f.material_index = idx
        if bevel > 0.0:
            edges = set()
            for f in faces:
                edges.update(f.edges)
            bmesh.ops.bevel(self.bm, geom=list(edges), offset=bevel, offset_type="OFFSET",
                            segments=1, profile=0.5, affect="EDGES", clamp_overlap=True)

    def box(self, center, size, mat, bevel=0.0):
        c = Vector(center) - self.origin
        m = Matrix.Translation(c) @ Matrix.Diagonal((size[0], size[1], size[2], 1.0))
        res = bmesh.ops.create_cube(self.bm, size=1.0, matrix=m)
        self._finish_primitive(res["verts"], mat, bevel)

    def box_minmax(self, lo, hi, mat, bevel=0.0):
        center = [(a + b) * 0.5 for a, b in zip(lo, hi)]
        size = [abs(b - a) for a, b in zip(lo, hi)]
        self.box(center, size, mat, bevel)

    def oriented_box(self, center, size, rotation, mat, bevel=0.0):
        """Box rotated by `rotation` (a mathutils Euler or 3x3 Matrix) about its centre."""
        rot = rotation.to_matrix() if hasattr(rotation, "to_matrix") else rotation
        m = Matrix.Translation(Vector(center) - self.origin) @ rot.to_4x4() @ \
            Matrix.Diagonal((size[0], size[1], size[2], 1.0))
        res = bmesh.ops.create_cube(self.bm, size=1.0, matrix=m)
        self._finish_primitive(res["verts"], mat, bevel)

    def tri(self, p0, p1, p2, mat):
        vs = [self.bm.verts.new(Vector(p) - self.origin) for p in (p0, p1, p2)]
        f = self.bm.faces.new(vs)
        f.material_index = self._slot(mat)

    def facing_quad(self, p0, p1, p2, p3, normal, mat):
        """Quad whose front face points along `normal` (vertex order is fixed up)."""
        a, b, c = Vector(p0), Vector(p1), Vector(p2)
        if (b - a).cross(c - a).dot(Vector(normal)) < 0:
            p0, p1, p2, p3 = p3, p2, p1, p0
        self.quad(p0, p1, p2, p3, mat)

    def cylinder(self, center, radius, depth, mat, axis="Z", segments=24, radius2=None, smooth=True):
        c = Vector(center) - self.origin
        rot = {
            "Z": Matrix.Identity(4),
            "X": Matrix.Rotation(math.pi / 2, 4, "Y"),
            "Y": Matrix.Rotation(math.pi / 2, 4, "X"),
        }[axis]
        m = Matrix.Translation(c) @ rot
        res = bmesh.ops.create_cone(self.bm, cap_ends=True, cap_tris=False, segments=segments,
                                    radius1=radius, radius2=radius if radius2 is None else radius2,
                                    depth=depth, matrix=m)
        faces = self._faces_of(res["verts"])
        idx = self._slot(mat)
        axis_vec = rot.to_3x3() @ Vector((0, 0, 1))
        self.bm.normal_update()
        for f in faces:
            f.material_index = idx
            f.smooth = smooth and abs(f.normal.dot(axis_vec)) < 0.5

    def cylinder_between(self, p0, p1, radius, mat, segments=16):
        """Cylinder whose axis runs from p0 to p1 (any direction)."""
        a, b = Vector(p0), Vector(p1)
        d = b - a
        length = d.length
        rot = d.to_track_quat("Z", "Y").to_matrix().to_4x4()
        m = Matrix.Translation((a + b) * 0.5 - self.origin) @ rot
        res = bmesh.ops.create_cone(self.bm, cap_ends=True, cap_tris=False, segments=segments,
                                    radius1=radius, radius2=radius, depth=length, matrix=m)
        faces = self._faces_of(res["verts"])
        idx = self._slot(mat)
        self.bm.normal_update()
        axis = d.normalized()
        for f in faces:
            f.material_index = idx
            f.smooth = abs(f.normal.dot(axis)) < 0.5

    def quad(self, p0, p1, p2, p3, mat):
        """Single-sided quad; the front face follows p0 -> p1 -> p2 counter-clockwise."""
        vs = [self.bm.verts.new(Vector(p) - self.origin) for p in (p0, p1, p2, p3)]
        f = self.bm.faces.new(vs)
        f.material_index = self._slot(mat)

    def to_mesh(self, name):
        bm = self.bm
        bm.normal_update()
        uv = bm.loops.layers.uv.verify()
        scales = [_MATERIALS.get(m.name, (m, 1.0))[1] for m in self.materials]
        for f in bm.faces:
            n = f.normal
            ax = max(range(3), key=lambda i: abs(n[i]))
            s = scales[f.material_index] if f.material_index < len(scales) else 1.0
            for loop in f.loops:
                co = loop.vert.co + self.origin  # project in part space for seamless tiling
                if ax == 2:
                    u, v = co.x, co.y
                elif ax == 0:
                    u, v = co.y, co.z
                else:
                    u, v = co.x, co.z
                loop[uv].uv = (u / s, v / s)
        me = bpy.data.meshes.new(name)
        bm.to_mesh(me)
        bm.free()
        for m in self.materials:
            me.materials.append(m)
        return me


def text_mesh(name, body, size, mat, extrude=0.004, align="CENTER"):
    """Convert a 3D text object into a mesh (font: Blender's bundled sans)."""
    curve = bpy.data.curves.new(name + "_curve", "FONT")
    curve.body = body
    curve.size = size
    curve.extrude = extrude
    curve.align_x = align
    curve.align_y = "CENTER"
    tmp = bpy.data.objects.new(name + "_tmp", curve)
    bpy.context.scene.collection.objects.link(tmp)
    depsgraph = bpy.context.evaluated_depsgraph_get()
    me = bpy.data.meshes.new_from_object(tmp.evaluated_get(depsgraph))
    me.name = name
    bpy.data.objects.remove(tmp)
    bpy.data.curves.remove(curve)
    me.materials.clear()
    me.materials.append(mat)
    return me


def rotate_mesh_x90(me):
    """Stand a flat text mesh upright: XY plane -> XZ plane, facing -Y."""
    me.transform(Matrix.Rotation(math.pi / 2, 4, "X"))
