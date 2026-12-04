"""Skylight markers for the light shafts (feature 11).

The roof deck is built in factory_generator.build_shell with the skylight glass as
quads of material M_SkylightGlass. This module reads those faces back from the
generated mesh (so the strip positions keep a single source of truth) and adds one
marker empty per skylight strip: Skylight_<NN> at the strip centre, scaled to the
strip half-size in x and y (z scale SKYLIGHT_MARKER_THICKNESS). The C side
(src/shafts.c) turns each marker into a light-shaft volume.
"""

from mathutils import Vector

from common import make_empty

ROOF_DECK = "Factory_RoofDeck"
SKYLIGHT_MATERIAL = "M_SkylightGlass"
SKYLIGHT_MARKER_THICKNESS = 0.01
MERGE_GAP = 0.05  # faces closer than this in y belong to the same strip


def skylight_strips(roof):
    """World-space (min, max) corners of each skylight strip, merged by y range."""
    mesh = roof.data
    glass = {i for i, slot in enumerate(roof.material_slots)
             if slot.material is not None and slot.material.name == SKYLIGHT_MATERIAL}
    if not glass:
        raise ValueError(f"{ROOF_DECK} has no {SKYLIGHT_MATERIAL} faces")
    boxes = []
    for poly in mesh.polygons:
        if poly.material_index not in glass:
            continue
        pts = [roof.matrix_world @ mesh.vertices[v].co for v in poly.vertices]
        lo = Vector((min(p.x for p in pts), min(p.y for p in pts), min(p.z for p in pts)))
        hi = Vector((max(p.x for p in pts), max(p.y for p in pts), max(p.z for p in pts)))
        boxes.append([lo, hi])
    boxes.sort(key=lambda b: b[0].y)
    strips = []
    for lo, hi in boxes:
        if strips and lo.y <= strips[-1][1].y + MERGE_GAP:
            s = strips[-1]
            s[0] = Vector((min(s[0].x, lo.x), min(s[0].y, lo.y), min(s[0].z, lo.z)))
            s[1] = Vector((max(s[1].x, hi.x), max(s[1].y, hi.y), max(s[1].z, hi.z)))
        else:
            strips.append([lo.copy(), hi.copy()])
    return strips


def build_daylight(factory, markers):
    import bpy
    roof = bpy.data.objects.get(ROOF_DECK)
    if roof is None:
        raise ValueError(f"missing object {ROOF_DECK}")
    for i, (lo, hi) in enumerate(skylight_strips(roof)):
        centre = (lo + hi) * 0.5
        marker = make_empty(f"Skylight_{i:02d}", factory, location=tuple(centre), parent=markers)
        marker.scale = ((hi.x - lo.x) * 0.5, (hi.y - lo.y) * 0.5, SKYLIGHT_MARKER_THICKNESS)
